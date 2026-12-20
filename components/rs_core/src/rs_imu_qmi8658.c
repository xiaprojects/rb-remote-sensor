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
 * rs_imu_qmi8658.c - QST QMI8658A / QMI8658C accelerometer and gyro, the RB-02's.
 *
 * From roastbeef ba56ecbe sensors/qmi8658.go, not from rb-esp, whose driver is mixed
 * with its screen and settings: 8 g and 128 deg/s, or 16 g and 1024 deg/s
 * (RS_AEROBATIC), 224 Hz with its slowest filter, 6 Hz. The RB-02 runs the chip at 30 Hz with a much lower filter. Added: the
 * configuration is read back with each sample.
 */
#include "rs_config.h"

#if RS_DRIVER_QMI8658
#include "rs_sensor.h"

#define REG_WHO_AM_I 0x00
#define REG_REVISION 0x01
#define REG_CTRL1 0x02 /* to CTRL7, 0x08 */
#define REG_CTRL7 0x08
#define REG_COUNT 0x30 /* sample counter 3, temperature 2, accel 6, gyro 6: little-endian */

#if RS_AEROBATIC
#define ACCEL_224HZ 0x35 /* 16 g */
#define GYRO_224HZ 0x65  /* 1024 deg/s */
#define LSB_PER_G 2048.0f
#define LSB_PER_DPS 32.0f
#define MAX_DPS 1024.0f
#else
#define ACCEL_224HZ 0x25 /* 8 g */
#define GYRO_224HZ 0x35  /* 128 deg/s */
#define LSB_PER_G 4096.0f
#define LSB_PER_DPS 256.0f
#define MAX_DPS 128.0f
#endif
#define STOPPED_READS 3 /* the same sample counter: at 224 Hz a 50 ms loop sees 11 new ones */

typedef struct
{
    uint32_t count;
    uint8_t same;
} state_t;
_Static_assert(sizeof(state_t) <= RS_STATE_WORDS * 4, "state too large");

/* Register offset from CTRL1, value */
static const uint8_t config[][2] = {
    {0, 0x40}, /* auto-increment, little-endian */
    {1, ACCEL_224HZ},
    {2, GYRO_224HZ},
    {4, 0x11}, /* both filters at 2.66 % of the rate */
    {6, 0x03}, /* both sensors on: the last one */
};
#define CONFIGS (sizeof(config) / sizeof(config[0]))

static bool configured(const rb_mag_bus_t *bus, uint8_t addr)
{
    uint8_t c[7];
    if (bus->read(bus->ctx, addr, REG_CTRL1, c, sizeof(c)) != RB_MAG_OK)
        return false;
    for (unsigned i = 0; i < CONFIGS; i++)
        if (c[config[i][0]] != config[i][1])
            return false;
    return true;
}

static uint32_t counter(const uint8_t *d)
{
    return d[0] | (uint32_t)d[1] << 8 | (uint32_t)d[2] << 16;
}

static bool probe(const rb_mag_bus_t *bus, uint8_t addr)
{
    /* One at a time: auto-increment is off at power-on. The ID 0x05 alone is weak at an
     * address battery chargers use too. */
    uint8_t id = 0, rev = 0;
    return bus->read(bus->ctx, addr, REG_WHO_AM_I, &id, 1) == RB_MAG_OK && id == 0x05 &&
           bus->read(bus->ctx, addr, REG_REVISION, &rev, 1) == RB_MAG_OK && ((rev & 0xF0) == 0x70 || rev == 0x68);
}

static int init(const rb_mag_bus_t *bus, uint8_t addr, void *state)
{
    state_t *st = state;
    uint8_t d[3];
    /* Everything used is written with the sensors off, so no reset is needed */
    if (!rs_write1(bus, addr, REG_CTRL7, 0x00))
        return RB_MAG_ERR_BUS;
    for (unsigned i = 0; i < CONFIGS; i++)
        if (!rs_write1(bus, addr, (uint8_t)(REG_CTRL1 + config[i][0]), config[i][1]))
            return RB_MAG_ERR_BUS;
    bus->delay_ms(bus->ctx, 170); /* gyro start-up */
    if (!configured(bus, addr) || bus->read(bus->ctx, addr, REG_COUNT, d, sizeof(d)) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    st->count = counter(d);
    return RB_MAG_OK;
}

static int read(const rb_mag_bus_t *bus, uint8_t addr, void *state, float *out)
{
    state_t *st = state;
    uint8_t d[17], again[3];
    if (!configured(bus, addr))
        return RB_MAG_ERR_BUS;
    /* A sample that lands during the read mixes the bytes of two */
    for (int tries = 3;; tries--)
    {
        if (tries == 0 || bus->read(bus->ctx, addr, REG_COUNT, d, sizeof(d)) != RB_MAG_OK ||
            bus->read(bus->ctx, addr, REG_COUNT, again, sizeof(again)) != RB_MAG_OK)
            return RB_MAG_ERR_BUS;
        if (counter(d) == counter(again))
            break;
    }
    if (counter(d) == st->count)
    {
        if (st->same < STOPPED_READS)
            st->same++;
        return st->same >= STOPPED_READS ? RB_MAG_ERR_BUS : RB_MAG_NO_DATA;
    }
    st->count = counter(d);
    st->same = 0;
    for (int k = 0; k < 3; k++)
    {
        out[k] = rs_le16(&d[5 + 2 * k]) / LSB_PER_G;
        out[3 + k] = rs_le16(&d[11 + 2 * k]) / LSB_PER_DPS;
    }
    return RB_MAG_OK;
}

const rs_driver_t rs_imu_qmi8658 = {
    .name = "QMI8658",
    .addrs = {0x6B, 0x6A}, /* SA0 low is the higher one */
    .probe = probe,
    .init = init,
    .read = read,
    .gyro_max_dps = MAX_DPS,
};
#endif
