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
 * rs_imu_bmi088.c - Bosch BMI088: an accelerometer and a gyro in one package, each
 * with its own address.
 *
 * From roastbeef ba56ecbe sensors/bmi08x.go, the BMI088 half: 6 g at 5 Hz and
 * 125 deg/s at 12 Hz, or 12 g and 1000 deg/s (RS_AEROBATIC). The gyro filter is its
 * slowest; the accelerometer's slower ones need an output under the 20 Hz loop. Added: the configuration is read back with each sample, and a
 * chip that stopped is an error.
 */
#include "rs_config.h"

#if RS_DRIVER_BMI088
#include "rs_sensor.h"

#define ACC_DATA 0x12 /* little-endian */
#define ACC_CONF 0x40 /* then ACC_RANGE */
#define ACC_RANGE 0x41
#define ACC_PWR_CONF 0x7C /* then ACC_PWR_CTRL */
#define ACC_PWR_CTRL 0x7D
#define ACC_SOFTRESET 0x7E
#define GYR_DATA 0x02
#define GYR_RANGE 0x0F /* then GYRO_BANDWIDTH, GYRO_LPM1 */
#define GYR_BANDWIDTH 0x10
#define GYR_LPM1 0x11
#define GYR_SOFTRESET 0x14

#define ACC_50HZ_OSR4 0x87
#define GYR_100HZ_12HZ 0x05 /* bit 7 always reads 1 */
#if RS_AEROBATIC
#define ACC_RANGE_VAL 0x02
#define GYR_RANGE_VAL 0x01
#define MAX_G 12.0f
#define MAX_DPS 1000.0f
#else
#define ACC_RANGE_VAL 0x01
#define GYR_RANGE_VAL 0x04
#define MAX_G 6.0f
#define MAX_DPS 125.0f
#endif
#define G_PER_LSB (MAX_G / 32768.0f)
#define DPS_PER_LSB (MAX_DPS / 32768.0f)

typedef struct
{
    rs_frozen_t frozen;
    uint8_t gyro;
} state_t;
_Static_assert(sizeof(state_t) <= RS_STATE_WORDS * 4, "state too large");

static uint8_t find_gyro(const rb_mag_bus_t *bus)
{
    for (uint8_t a = 0x68; a <= 0x69; a++)
    {
        uint8_t id = 0;
        if (bus->read(bus->ctx, a, 0x00, &id, 1) == RB_MAG_OK && id == 0x0F)
            return a;
    }
    return 0;
}

static bool configured(const rb_mag_bus_t *bus, uint8_t acc, uint8_t gyro)
{
    uint8_t a[2], p[2], g[3];
    return bus->read(bus->ctx, acc, ACC_CONF, a, 2) == RB_MAG_OK && a[0] == ACC_50HZ_OSR4 &&
           (a[1] & 0x03) == ACC_RANGE_VAL && bus->read(bus->ctx, acc, ACC_PWR_CONF, p, 2) == RB_MAG_OK && p[0] == 0x00 &&
           p[1] == 0x04 && bus->read(bus->ctx, gyro, GYR_RANGE, g, 3) == RB_MAG_OK && g[0] == GYR_RANGE_VAL &&
           (g[1] & 0x7F) == GYR_100HZ_12HZ && g[2] == 0x00;
}

/* Both dies, before anything is written */
static bool probe(const rb_mag_bus_t *bus, uint8_t addr)
{
    uint8_t id = 0;
    return bus->read(bus->ctx, addr, 0x00, &id, 1) == RB_MAG_OK && id == 0x1E && find_gyro(bus) != 0;
}

static int init(const rb_mag_bus_t *bus, uint8_t addr, void *state)
{
    state_t *st = state;
    uint8_t gyro = st->gyro = find_gyro(bus);
    if (gyro == 0 || !rs_write1(bus, gyro, GYR_SOFTRESET, 0xB6) || !rs_write1(bus, addr, ACC_SOFTRESET, 0xB6))
        return RB_MAG_ERR_BUS;
    bus->delay_ms(bus->ctx, 35);
    if (!rs_write1(bus, gyro, GYR_LPM1, 0x00) || !rs_write1(bus, gyro, GYR_RANGE, GYR_RANGE_VAL) ||
        !rs_write1(bus, gyro, GYR_BANDWIDTH, GYR_100HZ_12HZ))
        return RB_MAG_ERR_BUS;
    /* The accelerometer powers up suspended and off */
    static const uint8_t steps[][3] = {
        {ACC_PWR_CONF, 0x00, 5}, {ACC_PWR_CTRL, 0x04, 5}, {ACC_CONF, ACC_50HZ_OSR4, 1}, {ACC_RANGE, ACC_RANGE_VAL, 1}};
    for (unsigned i = 0; i < sizeof(steps) / sizeof(steps[0]); i++)
    {
        if (!rs_write1(bus, addr, steps[i][0], steps[i][1]))
            return RB_MAG_ERR_BUS;
        bus->delay_ms(bus->ctx, steps[i][2]);
    }
    bus->delay_ms(bus->ctx, 50);
    return configured(bus, addr, gyro) ? RB_MAG_OK : RB_MAG_ERR_BUS;
}

static int read(const rb_mag_bus_t *bus, uint8_t addr, void *state, float *out)
{
    state_t *st = state;
    uint8_t d[12];
    if (!configured(bus, addr, st->gyro) || bus->read(bus->ctx, addr, ACC_DATA, d, 6) != RB_MAG_OK ||
        bus->read(bus->ctx, st->gyro, GYR_DATA, d + 6, 6) != RB_MAG_OK || rs_frozen(&st->frozen, d))
        return RB_MAG_ERR_BUS;
    for (int k = 0; k < 3; k++)
    {
        out[k] = rs_le16(&d[2 * k]) * G_PER_LSB;
        out[3 + k] = rs_le16(&d[6 + 2 * k]) * DPS_PER_LSB;
    }
    return RB_MAG_OK;
}

static const char *chip_at(const rb_mag_bus_t *bus, uint8_t addr, uint8_t at)
{
    return at == addr ? "BMI088" : at == find_gyro(bus) ? "BMI088 gyro" : NULL;
}

const rs_driver_t rs_imu_bmi088 = {
    .name = "BMI088",
    .addrs = {0x18, 0x19}, /* of the accelerometer */
    .probe = probe,
    .init = init,
    .read = read,
    .gyro_max_dps = MAX_DPS,
    .chip_at = chip_at,
};
#endif
