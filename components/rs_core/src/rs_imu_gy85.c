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
 * rs_imu_gy85.c - ITG-3200 / ITG-3205 gyro with an ADXL345 accelerometer: the GY-85,
 * or the two on separate boards with the axes aligned.
 *
 * From roastbeef 17ea4f14 sensors/gy85.go. Different on purpose: the gyro filter is 5 Hz,
 * its slowest, at 200 Hz output, and the configuration is read back with each sample.
 * The ADXL345 has no filter of its own setting: its band is half the output rate, so 25 Hz,
 * the slowest above the 20 Hz loop, gives 12.5 Hz. Always 2000 deg/s: the gyro has no other
 * range. 8 g, or 16 g (RS_AEROBATIC), both at 3.9 mg per count.
 *
 * The magnetometer of a GY-85 has its own driver: HMC5883L, QMC5883L or QMC5883P.
 */
#include "rs_config.h"

#if RS_DRIVER_GY85
#include "rs_sensor.h"

/* ITG-3205 */
#define GYR_WHO_AM_I 0x00 /* 110100 in bits 6:1, bit 0 is not defined */
#define GYR_SMPLRT_DIV 0x15 /* then DLPF_FS */
#define GYR_DLPF_FS 0x16
#define GYR_DATA 0x1D /* X, Y, Z big-endian */
#define GYR_PWR_MGM 0x3E
#define GYR_200HZ 4       /* 1 kHz / (4 + 1) */
#define GYR_2000DPS_5HZ 0x1E
#define GYR_PLL_X 0x01    /* awake, clock from the X gyro */
#define LSB_PER_DPS 14.375f

/* ADXL345 */
#define ACC_DEVID 0x00 /* 0xE5 */
#define ACC_BW_RATE 0x2C /* then POWER_CTL */
#define ACC_POWER_CTL 0x2D
#define ACC_DATA_FORMAT 0x31
#define ACC_DATA 0x32 /* X, Y, Z little-endian: one burst, or two samples mix */
#define ACC_FIFO_CTL 0x38
#define ACC_25HZ 0x08
#define ACC_MEASURE 0x08
#define G_PER_LSB 0.0039f
#if RS_AEROBATIC
#define ACC_RANGE 0x0B /* full resolution, 16 g */
#else
#define ACC_RANGE 0x0A /* full resolution, 8 g */
#endif

typedef struct
{
    rs_frozen_t frozen;
    uint8_t acc;
} state_t;
_Static_assert(sizeof(state_t) <= RS_STATE_WORDS * 4, "state too large");

static uint8_t find_acc(const rb_mag_bus_t *bus)
{
    static const uint8_t addrs[] = {0x53, 0x1D};
    for (unsigned i = 0; i < sizeof(addrs); i++)
    {
        uint8_t id = 0;
        if (bus->read(bus->ctx, addrs[i], ACC_DEVID, &id, 1) == RB_MAG_OK && id == 0xE5)
            return addrs[i];
    }
    return 0;
}

static bool configured(const rb_mag_bus_t *bus, uint8_t gyro, uint8_t acc)
{
    uint8_t g[2], p, a[2], f;
    return bus->read(bus->ctx, gyro, GYR_SMPLRT_DIV, g, 2) == RB_MAG_OK && g[0] == GYR_200HZ &&
           g[1] == GYR_2000DPS_5HZ && bus->read(bus->ctx, gyro, GYR_PWR_MGM, &p, 1) == RB_MAG_OK && p == GYR_PLL_X &&
           bus->read(bus->ctx, acc, ACC_BW_RATE, a, 2) == RB_MAG_OK && a[0] == ACC_25HZ && a[1] == ACC_MEASURE &&
           bus->read(bus->ctx, acc, ACC_DATA_FORMAT, &f, 1) == RB_MAG_OK && f == ACC_RANGE;
}

/* Both chips, before anything is written */
static bool probe(const rb_mag_bus_t *bus, uint8_t addr)
{
    uint8_t id = 0;
    return bus->read(bus->ctx, addr, GYR_WHO_AM_I, &id, 1) == RB_MAG_OK && (id & 0x7E) == 0x68 && find_acc(bus) != 0;
}

static int init(const rb_mag_bus_t *bus, uint8_t addr, void *state)
{
    state_t *st = state;
    uint8_t acc = st->acc = find_acc(bus);
    if (acc == 0 || !rs_write1(bus, addr, GYR_PWR_MGM, GYR_PLL_X))
        return RB_MAG_ERR_BUS;
    bus->delay_ms(bus->ctx, 100);
    if (!rs_write1(bus, addr, GYR_DLPF_FS, GYR_2000DPS_5HZ) || !rs_write1(bus, addr, GYR_SMPLRT_DIV, GYR_200HZ) ||
        !rs_write1(bus, acc, ACC_DATA_FORMAT, ACC_RANGE) || !rs_write1(bus, acc, ACC_BW_RATE, ACC_25HZ) ||
        !rs_write1(bus, acc, ACC_FIFO_CTL, 0x00) || !rs_write1(bus, acc, ACC_POWER_CTL, ACC_MEASURE))
        return RB_MAG_ERR_BUS;
    bus->delay_ms(bus->ctx, 100);
    return configured(bus, addr, acc) ? RB_MAG_OK : RB_MAG_ERR_BUS;
}

static int read(const rb_mag_bus_t *bus, uint8_t addr, void *state, float *out)
{
    state_t *st = state;
    uint8_t d[12];
    if (!configured(bus, addr, st->acc) || bus->read(bus->ctx, st->acc, ACC_DATA, d, 6) != RB_MAG_OK ||
        bus->read(bus->ctx, addr, GYR_DATA, d + 6, 6) != RB_MAG_OK || rs_frozen(&st->frozen, d))
        return RB_MAG_ERR_BUS;
    for (int k = 0; k < 3; k++)
    {
        out[k] = rs_le16(&d[2 * k]) * G_PER_LSB;
        out[3 + k] = rs_be16(&d[6 + 2 * k]) / LSB_PER_DPS;
    }
    return RB_MAG_OK;
}

static const char *chip_at(const rb_mag_bus_t *bus, uint8_t addr, uint8_t at)
{
    return at == addr ? "ITG3205 gyro" : at == find_acc(bus) ? "ADXL345" : NULL;
}

const rs_driver_t rs_imu_gy85 = {
    .name = "ITG3205+ADXL345",
    .addrs = {0x68, 0x69}, /* of the gyro */
    .probe = probe,
    .init = init,
    .read = read,
    .gyro_max_dps = 2000.0f,
    .chip_at = chip_at,
};
#endif
