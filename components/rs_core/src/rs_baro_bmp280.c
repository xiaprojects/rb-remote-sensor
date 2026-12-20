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
 * rs_baro_bmp280.c - Bosch BMP280 (and the pressure part of a BME280).
 *
 * Compensation ported from rb-esp 2bb67c4, main/BMP280/BMP280.c (the datasheet's
 * 64-bit integer code). Not ported: its register setup, which starts normal mode
 * and only then writes the filter register, a write the datasheet says may be
 * ignored. The settings are those of RB-01, roastbeef sensors/bmp280.go: 16x / 16x
 * oversampling, 63 ms standby, IIR 16, so that both lag alike.
 */
#include "rs_bmp280.h"
#include "rs_config.h"
#include "rs_sensor.h"

#define REG_CAL 0x88
#define REG_ID 0xD0
#define REG_RESET 0xE0
#define REG_STATUS 0xF3 /* status, ctrl_meas, config, (unused), press 3, temp 3 */
#define REG_CTRL_MEAS 0xF4
#define REG_CONFIG 0xF5

#define CTRL_MEAS 0xB7 /* temperature 16x, pressure 16x, normal mode */
#define CONFIG 0x30    /* 62.5 ms standby, IIR 16 */
#define ADC_SKIPPED 0x80000

_Static_assert(sizeof(rs_bmp280_cal_t) <= RS_STATE_WORDS * 4, "state too large");

void rs_bmp280_parse_cal(const uint8_t reg[24], rs_bmp280_cal_t *cal)
{
    for (int i = 0; i < 12; i++)
    {
        uint16_t u = (uint16_t)(reg[2 * i + 1] << 8 | reg[2 * i]);
        int32_t v = (i == 0 || i == 3) ? (int32_t)u : (int32_t)(int16_t)u;
        if (i < 3)
            cal->t[i] = v;
        else
            cal->p[i - 3] = v;
    }
}

uint32_t rs_bmp280_compensate(const rs_bmp280_cal_t *cal, int32_t adc_t, int32_t adc_p, int32_t *temp_c100)
{
    /* Datasheet 3.11.3 and 8.2. Products instead of left shifts of negatives. */
    const int32_t *T = cal->t, *P = cal->p;
    int32_t v1 = (((adc_t >> 3) - T[0] * 2) * T[1]) >> 11;
    int32_t v2 = (((((adc_t >> 4) - T[0]) * ((adc_t >> 4) - T[0])) >> 12) * T[2]) >> 14;
    int32_t t_fine = v1 + v2;
    if (temp_c100)
        *temp_c100 = (t_fine * 5 + 128) >> 8;

    int64_t var1 = (int64_t)t_fine - 128000;
    int64_t var2 = var1 * var1 * P[5];
    var2 += var1 * P[4] * ((int64_t)1 << 17);
    var2 += P[3] * ((int64_t)1 << 35);
    var1 = ((var1 * var1 * P[2]) >> 8) + var1 * P[1] * 4096;
    var1 = ((((int64_t)1 << 47) + var1) * P[0]) >> 33;
    if (var1 == 0)
        return 0;
    int64_t p = 1048576 - adc_p;
    p = (p * ((int64_t)1 << 31) - var2) * 3125 / var1;
    var1 = (P[8] * (p >> 13) * (p >> 13)) >> 25;
    var2 = (P[7] * p) >> 19;
    p = ((p + var1 + var2) >> 8) + P[6] * 16;
    return p > 0 && p <= UINT32_MAX ? (uint32_t)p : 0;
}

#if RS_DRIVER_BMP280
static bool probe(const rb_mag_bus_t *bus, uint8_t addr)
{
    uint8_t id = 0;
    if (bus->read(bus->ctx, addr, REG_ID, &id, 1) != RB_MAG_OK)
        return false;
    return (id >= 0x56 && id <= 0x58) || id == 0x60; /* BMP280, BME280 */
}

static int init(const rb_mag_bus_t *bus, uint8_t addr, void *state)
{
    uint8_t cal[24];
    const uint8_t reset = 0xB6, cfg = CONFIG, ctrl = CTRL_MEAS;
    if (bus->write(bus->ctx, addr, REG_RESET, &reset, 1) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    bus->delay_ms(bus->ctx, 10);
    if (bus->read(bus->ctx, addr, REG_CAL, cal, sizeof(cal)) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    rs_bmp280_parse_cal(cal, state);
    const rs_bmp280_cal_t *c = state;
    if (c->t[0] == 0 || c->p[0] == 0 || (c->t[0] == 0xFFFF && c->p[0] == 0xFFFF))
        return RB_MAG_ERR_BUS; /* blank calibration: every pressure would be wrong */
    if (bus->write(bus->ctx, addr, REG_CONFIG, &cfg, 1) != RB_MAG_OK || /* while asleep */
        bus->write(bus->ctx, addr, REG_CTRL_MEAS, &ctrl, 1) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    return RB_MAG_OK;
}

static int read(const rb_mag_bus_t *bus, uint8_t addr, void *state, float *out)
{
    uint8_t d[10];
    if (bus->read(bus->ctx, addr, REG_STATUS, d, sizeof(d)) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    if (d[1] != CTRL_MEAS || d[2] != CONFIG)
        return RB_MAG_ERR_BUS; /* it reset by itself and sleeps: the data are old */
    int32_t adc_p = (int32_t)d[4] << 12 | d[5] << 4 | d[6] >> 4;
    int32_t adc_t = (int32_t)d[7] << 12 | d[8] << 4 | d[9] >> 4;
    if (adc_p == ADC_SKIPPED || adc_t == ADC_SKIPPED)
        return RB_MAG_NO_DATA; /* the first measurement is not finished */
    int32_t c100;
    uint32_t pa256 = rs_bmp280_compensate(state, adc_t, adc_p, &c100);
    if (pa256 == 0)
        return RB_MAG_ERR_BUS;
    out[0] = (float)pa256 / 256.0f;
    out[1] = (float)c100 / 100.0f;
    return RB_MAG_OK;
}

const rs_driver_t rs_baro_bmp280 = {
    .name = "BMP280",
    .addrs = {0x76, 0x77},
    .probe = probe,
    .init = init,
    .read = read,
};
#endif
