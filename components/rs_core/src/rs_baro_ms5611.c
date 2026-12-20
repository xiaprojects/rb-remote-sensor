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
 * rs_baro_ms5611.c - TE MS5611-01BA barometer (GY-63).
 *
 * From roastbeef ba56ecbe sensors/ms5611.go. It has commands instead of registers and
 * no chip ID: it is recognised by the CRC of its calibration PROM. Until that matches
 * it only gets PROM reads, which any other chip takes for a register address.
 *
 * Each read waits for two conversions, 20 ms in all. The node reads it twice a second.
 */
#include <stddef.h>

#include "rs_ms5611.h"
#include "rs_config.h"
#include "rs_sensor.h"

#define CMD_RESET 0x1E
#define CMD_PROM 0xA0
#define CMD_D1 0x48 /* pressure, OSR 4096 */
#define CMD_D2 0x58 /* temperature, OSR 4096 */
#define CMD_ADC 0x00
#define CONVERSION_MS 10 /* 9.04 ms */

#define PROM_SIZE (8 * sizeof(uint16_t))
_Static_assert(PROM_SIZE <= RS_STATE_WORDS * 4, "state too large");

uint8_t rs_ms5611_crc4(const uint16_t prom[8])
{
    uint16_t rem = 0;
    for (int i = 0; i < 16; i++)
    {
        uint16_t w = i / 2 == 7 ? prom[7] & 0xFF00 : prom[i / 2];
        rem ^= i % 2 ? w & 0x00FF : w >> 8;
        for (int bit = 0; bit < 8; bit++)
            rem = (uint16_t)(rem & 0x8000 ? rem << 1 ^ 0x3000 : rem << 1);
    }
    return rem >> 12 & 0x0F;
}

bool rs_ms5611_prom_ok(const uint16_t prom[8])
{
    for (int i = 1; i <= 6; i++)
        if (prom[i] == 0 || prom[i] == 0xFFFF)
            return false; /* an all-zero PROM has a matching CRC */
    return rs_ms5611_crc4(prom) == (prom[7] & 0x0F);
}

/* Go's shifts of negative numbers round down: so do these, in GCC */
int32_t rs_ms5611_compensate(const uint16_t c[8], uint32_t d1, uint32_t d2, int32_t *temp_c100)
{
    int64_t dt = (int64_t)d2 - (int64_t)c[5] * 256;
    int64_t t = 2000 + (dt * c[6] >> 23);
    int64_t off = (int64_t)c[2] * 65536 + (c[4] * dt >> 7);
    int64_t sens = (int64_t)c[1] * 32768 + (c[3] * dt >> 8);
    if (t < 2000)
    {
        int64_t t2 = dt * dt >> 31;
        int64_t d = (t - 2000) * (t - 2000);
        int64_t off2 = 5 * d >> 1, sens2 = 5 * d >> 2;
        if (t < -1500)
        {
            d = (t + 1500) * (t + 1500);
            off2 += 7 * d;
            sens2 += 11 * d >> 1;
        }
        t -= t2;
        off -= off2;
        sens -= sens2;
    }
    *temp_c100 = (int32_t)t;
    return (int32_t)(((d1 * sens >> 21) - off) >> 15);
}

#if RS_DRIVER_MS5611
static bool command(const rb_mag_bus_t *bus, uint8_t addr, uint8_t cmd)
{
    return bus->write(bus->ctx, addr, cmd, NULL, 0) == RB_MAG_OK;
}

static bool read_prom(const rb_mag_bus_t *bus, uint8_t addr, uint16_t prom[8])
{
    for (int i = 0; i < 8; i++)
    {
        uint8_t d[2];
        if (!command(bus, addr, (uint8_t)(CMD_PROM + 2 * i)) || bus->receive(bus->ctx, addr, d, 2) != RB_MAG_OK)
            return false;
        prom[i] = (uint16_t)rs_be16(d);
    }
    return rs_ms5611_prom_ok(prom);
}

static bool convert(const rb_mag_bus_t *bus, uint8_t addr, uint8_t cmd, uint32_t *v)
{
    uint8_t d[3];
    if (!command(bus, addr, cmd))
        return false;
    bus->delay_ms(bus->ctx, CONVERSION_MS);
    if (!command(bus, addr, CMD_ADC) || bus->receive(bus->ctx, addr, d, 3) != RB_MAG_OK)
        return false;
    *v = (uint32_t)d[0] << 16 | (uint32_t)d[1] << 8 | d[2];
    return *v != 0; /* 0: the conversion never ran or was cut short */
}

static bool probe(const rb_mag_bus_t *bus, uint8_t addr)
{
    uint16_t prom[8];
    return bus->receive != NULL && read_prom(bus, addr, prom);
}

static int init(const rb_mag_bus_t *bus, uint8_t addr, void *state)
{
    if (!command(bus, addr, CMD_RESET))
        return RB_MAG_ERR_BUS;
    bus->delay_ms(bus->ctx, 3);
    return read_prom(bus, addr, state) ? RB_MAG_OK : RB_MAG_ERR_BUS;
}

static int read(const rb_mag_bus_t *bus, uint8_t addr, void *state, float *out)
{
    uint32_t d1, d2;
    int32_t c100;
    if (!convert(bus, addr, CMD_D2, &d2) || !convert(bus, addr, CMD_D1, &d1))
        return RB_MAG_ERR_BUS;
    out[0] = (float)rs_ms5611_compensate(state, d1, d2, &c100);
    out[1] = (float)c100 / 100.0f;
    return RB_MAG_OK;
}

const rs_driver_t rs_baro_ms5611 = {
    .name = "MS5611",
    .addrs = {0x77, 0x76},
    .probe = probe,
    .init = init,
    .read = read,
};
#endif
