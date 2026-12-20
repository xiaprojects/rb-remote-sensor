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
 * rs_imu_icm42688.c - TDK InvenSense ICM-42688-P accelerometer and gyro.
 *
 * From roastbeef ba56ecbe sensors/icm42688.go: 50 Hz output with a 10 Hz filter, the
 * slowest it has. 8 g and 125 deg/s, or 16 g and 1000 deg/s (RS_AEROBATIC). Added: the configuration is read back
 * with each sample, and a chip that stopped is an error.
 */
#include "rs_config.h"

#if RS_DRIVER_ICM42688
#include "rs_sensor.h"

#define REG_DEVICE_CONFIG 0x11
#define REG_ACCEL_DATA 0x1F /* accel 3, gyro 3: big-endian */
#define REG_PWR_MGMT0 0x4E  /* then GYRO_CONFIG0, ACCEL_CONFIG0, GYRO_CONFIG1, GYRO_ACCEL_CONFIG0 */
#define REG_GYRO_CONFIG0 0x4F
#define REG_ACCEL_CONFIG0 0x50
#define REG_GYRO_ACCEL_CONFIG0 0x52
#define REG_WHO_AM_I 0x75
#define REG_BANK_SEL 0x76

#define PWR_LOW_NOISE 0x0F
#define FILTER_10HZ 0x77
#if RS_AEROBATIC
#define GYRO_50HZ 0x29  /* 1000 deg/s */
#define ACCEL_50HZ 0x09 /* 16 g */
#define LSB_PER_G 2048.0f
#define LSB_PER_DPS 32.8f
#define MAX_DPS 1000.0f
#else
#define GYRO_50HZ 0x89  /* 125 deg/s */
#define ACCEL_50HZ 0x29 /* 8 g */
#define LSB_PER_G 4096.0f
#define LSB_PER_DPS 262.0f
#define MAX_DPS 125.0f
#endif
#define NOT_READY -32768

_Static_assert(sizeof(rs_frozen_t) <= RS_STATE_WORDS * 4, "state too large");

static bool configured(const rb_mag_bus_t *bus, uint8_t addr)
{
    uint8_t c[5];
    return bus->read(bus->ctx, addr, REG_PWR_MGMT0, c, sizeof(c)) == RB_MAG_OK && c[0] == PWR_LOW_NOISE &&
           c[1] == GYRO_50HZ && c[2] == ACCEL_50HZ && c[4] == FILTER_10HZ;
}

static bool probe(const rb_mag_bus_t *bus, uint8_t addr)
{
    uint8_t id = 0;
    return bus->read(bus->ctx, addr, REG_WHO_AM_I, &id, 1) == RB_MAG_OK && id == 0x47;
}

static int init(const rb_mag_bus_t *bus, uint8_t addr, void *state)
{
    (void)state; /* zeroed by the slot */
    if (!rs_write1(bus, addr, REG_BANK_SEL, 0x00) || !rs_write1(bus, addr, REG_DEVICE_CONFIG, 0x01))
        return RB_MAG_ERR_BUS;
    bus->delay_ms(bus->ctx, 2);
    if (!rs_write1(bus, addr, REG_GYRO_CONFIG0, GYRO_50HZ) ||
        !rs_write1(bus, addr, REG_ACCEL_CONFIG0, ACCEL_50HZ) ||
        !rs_write1(bus, addr, REG_GYRO_ACCEL_CONFIG0, FILTER_10HZ) ||
        !rs_write1(bus, addr, REG_PWR_MGMT0, PWR_LOW_NOISE))
        return RB_MAG_ERR_BUS;
    bus->delay_ms(bus->ctx, 50); /* 45 ms for the gyro */
    return configured(bus, addr) ? RB_MAG_OK : RB_MAG_ERR_BUS;
}

static int read(const rb_mag_bus_t *bus, uint8_t addr, void *state, float *out)
{
    uint8_t d[12];
    if (!configured(bus, addr) || bus->read(bus->ctx, addr, REG_ACCEL_DATA, d, sizeof(d)) != RB_MAG_OK ||
        rs_frozen(state, d))
        return RB_MAG_ERR_BUS;
    for (int k = 0; k < 6; k++)
    {
        int16_t v = rs_be16(&d[2 * k]);
        if (v == NOT_READY)
            return RB_MAG_ERR_BUS;
        out[k] = v / (k < 3 ? LSB_PER_G : LSB_PER_DPS);
    }
    return RB_MAG_OK;
}

const rs_driver_t rs_imu_icm42688 = {
    .name = "ICM-42688-P",
    .addrs = {0x68, 0x69},
    .probe = probe,
    .init = init,
    .read = read,
    .gyro_max_dps = MAX_DPS,
};
#endif
