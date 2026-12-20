/**
 * This file is part of RB.
 *
 * Copyright (C) 2026 XIAPROJECTS SRL
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as published
 * by the Free Software Foundation, version 3.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU Affero General Public License for more details.
 *
 * You should have received a copy of the GNU Affero General Public License
 * along with this program. If not, see <https://www.gnu.org/licenses/>.
 *
 * rs_baro_bmp388.c - Bosch BMP388 and BMP390 barometers.
 *
 * From roastbeef ba56ecbe sensors/bmp388 (the integer compensation of Bosch's
 * BMP3-Sensor-API) with RB-01's oversampling, pressure 2x, temperature 8x. Two
 * differences: the IIR filter is on, as slow as the BMP280's, and normal mode at 25 Hz instead of a forced measurement for each read, so
 * pressure and temperature belong together and nothing waits.
 */
#include <string.h>

#include "rs_bmp388.h"
#include "rs_config.h"
#include "rs_sensor.h"

#define REG_ID 0x00
#define REG_STATUS 0x03 /* then pressure 3, temperature 3 */
#define REG_PWR_CTRL 0x1B
#define REG_OSR 0x1C
#define REG_ODR 0x1D
#define REG_CONFIG 0x1F
#define REG_CAL 0x31
#define REG_CMD 0x7E

#define PWR_NORMAL 0x33 /* both sensors, normal mode */
#define OSR 0x19        /* pressure 2x, temperature 8x: 21 ms */
#define ODR_25HZ 0x03
#define IIR_31 0x0A /* 1.3 s at 25 Hz; the BMP280 with IIR 16 takes about the same */
#define DATA_READY 0x60

_Static_assert(sizeof(rs_bmp388_cal_t) <= RS_STATE_WORDS * 4, "state too large");

void rs_bmp388_parse_cal(const uint8_t r[21], rs_bmp388_cal_t *c)
{
    c->t1 = (uint16_t)rs_le16(&r[0]);
    c->t2 = (uint16_t)rs_le16(&r[2]);
    c->t3 = (int8_t)r[4];
    c->p1 = rs_le16(&r[5]);
    c->p2 = rs_le16(&r[7]);
    c->p3 = (int8_t)r[9];
    c->p4 = (int8_t)r[10];
    c->p5 = (uint16_t)rs_le16(&r[11]);
    c->p6 = (uint16_t)rs_le16(&r[13]);
    c->p7 = (int8_t)r[15];
    c->p8 = (int8_t)r[16];
    c->p9 = rs_le16(&r[17]);
    c->p10 = (int8_t)r[19];
    c->p11 = (int8_t)r[20];
}

int64_t rs_bmp388_compensate(const rs_bmp388_cal_t *c, uint32_t raw_t, uint32_t raw_p, int32_t *temp_c100)
{
    int64_t d1 = (int64_t)raw_t - 256 * (int64_t)c->t1;
    int64_t lin = (c->t2 * d1 * 262144 + d1 * d1 * c->t3) / 4294967296;
    if (temp_c100)
        *temp_c100 = (int32_t)(lin * 25 / 16384);

    int64_t p = raw_p;
    int64_t lin2 = lin * lin;
    int64_t lin3 = lin2 / 64 * lin / 256;
    int64_t offset = c->p5 * ((int64_t)1 << 47) + c->p8 * lin3 / 32 + c->p7 * lin2 * 16 + c->p6 * lin * 4194304;
    int64_t sens = (c->p1 - 16384) * ((int64_t)1 << 46) + c->p4 * lin3 / 32 + c->p3 * lin2 * 4 +
                   (c->p2 - 16384) * lin * 2097152;
    int64_t a = sens / 16777216 * p;
    int64_t b = (c->p10 * lin + 65536 * (int64_t)c->p9) * p / 8192;
    b = p * (b / 10) / 512 * 10; /* as Bosch: it would overflow otherwise */
    int64_t e = c->p11 * (p * p) / 65536 * p / 128;
    int64_t sum = offset / 4 + a + b + e;
    return sum > 0 ? (int64_t)((uint64_t)sum * 25 / 1099511627776u) : 0;
}

#if RS_DRIVER_BMP388
static bool configured(const rb_mag_bus_t *bus, uint8_t addr)
{
    uint8_t c[5];
    return bus->read(bus->ctx, addr, REG_PWR_CTRL, c, sizeof(c)) == RB_MAG_OK && c[0] == PWR_NORMAL && c[1] == OSR &&
           c[2] == ODR_25HZ && c[4] == IIR_31;
}

static bool probe(const rb_mag_bus_t *bus, uint8_t addr)
{
    uint8_t id = 0;
    return bus->read(bus->ctx, addr, REG_ID, &id, 1) == RB_MAG_OK && (id == 0x50 || id == 0x60); /* 388, 390 */
}

static int init(const rb_mag_bus_t *bus, uint8_t addr, void *state)
{
    uint8_t cal[21];
    if (!rs_write1(bus, addr, REG_CMD, 0xB6))
        return RB_MAG_ERR_BUS;
    bus->delay_ms(bus->ctx, 10);
    if (bus->read(bus->ctx, addr, REG_CAL, cal, sizeof(cal)) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    rs_bmp388_parse_cal(cal, state);
    const rs_bmp388_cal_t *c = state;
    if (c->t1 == 0 || c->t1 == 0xFFFF || c->p5 == 0 || c->p5 == 0xFFFF)
        return RB_MAG_ERR_BUS; /* blank calibration: every pressure would be wrong */
    if (!rs_write1(bus, addr, REG_OSR, OSR) || !rs_write1(bus, addr, REG_ODR, ODR_25HZ) ||
        !rs_write1(bus, addr, REG_CONFIG, IIR_31) || !rs_write1(bus, addr, REG_PWR_CTRL, PWR_NORMAL))
        return RB_MAG_ERR_BUS;
    return configured(bus, addr) ? RB_MAG_OK : RB_MAG_ERR_BUS;
}

static int read(const rb_mag_bus_t *bus, uint8_t addr, void *state, float *out)
{
    uint8_t d[7];
    if (!configured(bus, addr) || bus->read(bus->ctx, addr, REG_STATUS, d, sizeof(d)) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    if ((d[0] & DATA_READY) != DATA_READY)
        return RB_MAG_NO_DATA; /* reading clears it: no old value twice */
    uint32_t p = d[1] | (uint32_t)d[2] << 8 | (uint32_t)d[3] << 16;
    uint32_t t = d[4] | (uint32_t)d[5] << 8 | (uint32_t)d[6] << 16;
    int32_t c100;
    int64_t pa100 = rs_bmp388_compensate(state, t, p, &c100);
    if (pa100 <= 0 || pa100 > 20000000)
        return RB_MAG_ERR_BUS;
    out[0] = (float)pa100 / 100.0f;
    out[1] = (float)c100 / 100.0f;
    return RB_MAG_OK;
}

const rs_driver_t rs_baro_bmp388 = {
    .name = "BMP388/390",
    .addrs = {0x76, 0x77},
    .probe = probe,
    .init = init,
    .read = read,
};
#endif
