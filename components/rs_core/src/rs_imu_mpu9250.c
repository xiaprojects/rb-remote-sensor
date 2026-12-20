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
 * rs_imu_mpu9250.c - InvenSense MPU-9250 / MPU-9255 / MPU-6500, accelerometer and gyro.
 *
 * The register sequence follows goflying mpu9250/mpu9250.go (0803329):
 * Copyright (c) 2016 Eric Westphal, MIT license, see LICENSE.goflying.
 * The magnetometer of the MPU-9250 / 9255 is mag_ak8963.c; init() opens the bypass
 * that makes it visible.
 *
 * 8 g and 250 deg/s, its smallest gyro range, or 16 g and 1000 deg/s (RS_AEROBATIC).
 * Both chip filters at 5 Hz, the slowest, against engine vibration (owner, 2026-12-20);
 * they delay by about 33 ms.
 *
 * A chip that resets by itself comes back awake at 2 g and 250 deg/s, and its data
 * would look alive and be wrong. So each read checks the configuration first.
 */
#include "rs_config.h"

#if RS_DRIVER_MPU9250
#include "rs_sensor.h"

#include <string.h>

#define REG_SMPLRT_DIV 0x19
#define REG_CONFIG 0x1A /* then GYRO_CONFIG, ACCEL_CONFIG, ACCEL_CONFIG_2 */
#define REG_FIFO_EN 0x23
#define REG_INT_PIN_CFG 0x37
#define REG_INT_ENABLE 0x38
#define REG_ACCEL_XOUT_H 0x3B /* accel 3, temperature, gyro 3: big-endian */
#define REG_USER_CTRL 0x6A
#define REG_PWR_MGMT_1 0x6B
#define REG_PWR_MGMT_2 0x6C
#define REG_WHO_AM_I 0x75

#if RS_AEROBATIC
#define GYRO_RANGE 0x10 /* 1000 deg/s */
#define ACCEL_RANGE 0x18 /* 16 g */
#define LSB_PER_G 2048.0f
#define LSB_PER_DPS 32.8f
#define MAX_DPS 1000.0f
#else
#define GYRO_RANGE 0x00 /* 250 deg/s */
#define ACCEL_RANGE 0x10 /* 8 g */
#define LSB_PER_G 4096.0f
#define LSB_PER_DPS 131.0f
#define MAX_DPS 250.0f
#endif

/* Gyro filter 5 Hz, ranges, accelerometer filter 5 Hz */
static const uint8_t config[4] = {0x06, GYRO_RANGE, ACCEL_RANGE, 0x06};

_Static_assert(sizeof(rs_frozen_t) <= RS_STATE_WORDS * 4, "state too large");

static bool configured(const rb_mag_bus_t *bus, uint8_t addr)
{
    uint8_t c[4] = {0};
    if (bus->read(bus->ctx, addr, REG_CONFIG, c, sizeof(c)) != RB_MAG_OK)
        return false;
    for (unsigned i = 0; i < sizeof(c); i++)
        if (c[i] != config[i])
            return false;
    return true;
}

static bool probe(const rb_mag_bus_t *bus, uint8_t addr)
{
    uint8_t id = 0;
    if (bus->read(bus->ctx, addr, REG_WHO_AM_I, &id, 1) != RB_MAG_OK)
        return false;
    return id == 0x71 || id == 0x73 || id == 0x70; /* 9250, 9255, 6500 */
}

static int init(const rb_mag_bus_t *bus, uint8_t addr, void *state)
{
    (void)state; /* zeroed by the slot */
    if (!rs_write1(bus, addr, REG_PWR_MGMT_1, 0x80))
        return RB_MAG_ERR_BUS;
    bus->delay_ms(bus->ctx, 100);
    if (!rs_write1(bus, addr, REG_PWR_MGMT_1, 0x01) || /* awake, gyro PLL clock */
        !rs_write1(bus, addr, REG_PWR_MGMT_2, 0x00) || /* accelerometer and gyro on */
        bus->write(bus->ctx, addr, REG_CONFIG, config, sizeof(config)) != RB_MAG_OK ||
        !rs_write1(bus, addr, REG_SMPLRT_DIV, 4) || /* 200 Hz */
        !rs_write1(bus, addr, REG_FIFO_EN, 0x00) ||
        !rs_write1(bus, addr, REG_INT_ENABLE, 0x00) ||
        !rs_write1(bus, addr, REG_USER_CTRL, 0x00) || /* its I2C master off, then the bypass */
        !rs_write1(bus, addr, REG_INT_PIN_CFG, 0x02))
        return RB_MAG_ERR_BUS;
    bus->delay_ms(bus->ctx, 100); /* gyro start-up, and the 5 Hz filter */
    return configured(bus, addr) ? RB_MAG_OK : RB_MAG_ERR_BUS;
}

static int read(const rb_mag_bus_t *bus, uint8_t addr, void *state, float *out)
{
    uint8_t d[14];
    if (!configured(bus, addr) || bus->read(bus->ctx, addr, REG_ACCEL_XOUT_H, d, sizeof(d)) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    uint8_t motion[12]; /* without the temperature in the middle */
    memcpy(motion, d, 6);
    memcpy(motion + 6, d + 8, 6);
    if (rs_frozen(state, motion))
        return RB_MAG_ERR_BUS;
    for (int k = 0; k < 3; k++)
    {
        out[k] = rs_be16(&d[2 * k]) / LSB_PER_G;
        out[3 + k] = rs_be16(&d[8 + 2 * k]) / LSB_PER_DPS;
    }
    return RB_MAG_OK;
}

static const char *chip_at(const rb_mag_bus_t *bus, uint8_t addr, uint8_t at)
{
    uint8_t id = 0;
    if (at != addr)
        return NULL;
    if (bus->read(bus->ctx, addr, REG_WHO_AM_I, &id, 1) != RB_MAG_OK)
        return "MPU-9250";
    return id == 0x70 ? "MPU-6500 (no compass)" : id == 0x73 ? "MPU-9255" : "MPU-9250";
}

const rs_driver_t rs_imu_mpu9250 = {
    .name = "MPU-9250",
    .addrs = {0x68, 0x69},
    .probe = probe,
    .init = init,
    .read = read,
    .gyro_max_dps = MAX_DPS,
    .chip_at = chip_at,
};
#endif
