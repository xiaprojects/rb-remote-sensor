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
 * rs_sensor.h - sensor plugins.
 *
 * One chip, one file, one line in the registry (rs_registry.c). Magnetometers keep
 * rb-esp's own interface, RB_Mag.h, which has the same shape.
 *
 * A driver identifies the chip by reading only, initialises it, and returns
 * samples in the chip's own frame: g, deg/s, Pa, deg C. An error never leaves a
 * usable-looking sample: the caller uses out[] only on RB_MAG_OK.
 */
#ifndef RS_SENSOR_H
#define RS_SENSOR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rs_config.h"
#include "RB_Mag.h" /* rb_mag_bus_t and the return codes, for every chip */

#define RS_STATE_WORDS 24

typedef struct
{
    const char *name;
    uint8_t addrs[2]; /* candidate addresses, 0: none */
    bool (*probe)(const rb_mag_bus_t *bus, uint8_t addr); /* reads only */
    int (*init)(const rb_mag_bus_t *bus, uint8_t addr, void *state);
    int (*read)(const rb_mag_bus_t *bus, uint8_t addr, void *state, float *out);
    float gyro_max_dps; /* IMU: the range. A gyro at its end has lost the attitude. */
    /* The chip at address at, if it belongs to this sensor, found at addr; else NULL.
     * Optional: without it, name at addr. */
    const char *(*chip_at)(const rb_mag_bus_t *bus, uint8_t addr, uint8_t at);
} rs_driver_t;

/* IMU: out[0..2] accelerometer g, out[3..5] gyro deg/s, chip X Y Z */
extern const rs_driver_t rs_imu_mpu9250;
extern const rs_driver_t rs_imu_icm42688;
extern const rs_driver_t rs_imu_qmi8658;
extern const rs_driver_t rs_imu_bmi088;
extern const rs_driver_t rs_imu_gy85;
/* Barometer: out[0] Pa, out[1] deg C (of the chip, not the outside air) */
extern const rs_driver_t rs_baro_bmp280;
extern const rs_driver_t rs_baro_bmp388;
extern const rs_driver_t rs_baro_ms5611;
/* Pitot: out[0] differential pressure Pa, before the zero offset */
extern const rs_driver_t rs_pitot_ms4525do;

/* The compiled-in drivers of each kind, NULL-terminated */
extern const rs_driver_t *const rs_imu_drivers[];
extern const rs_driver_t *const rs_baro_drivers[];
extern const rs_driver_t *const rs_pitot_drivers[];

/* For the drivers */
static inline bool rs_write1(const rb_mag_bus_t *bus, uint8_t addr, uint8_t reg, uint8_t v)
{
    return bus->write(bus->ctx, addr, reg, &v, 1) == RB_MAG_OK;
}
static inline int16_t rs_be16(const uint8_t *d)
{
    return (int16_t)(uint16_t)(d[0] << 8 | d[1]);
}
static inline int16_t rs_le16(const uint8_t *d)
{
    return (int16_t)(uint16_t)(d[1] << 8 | d[0]);
}
/* The same 12 bytes of an IMU for 1 s: it has stopped, as noise alone moves them */
#define RS_FROZEN_READS 20
typedef struct
{
    uint8_t last[12];
    uint8_t same;
} rs_frozen_t;
bool rs_frozen(rs_frozen_t *f, const uint8_t d[12]);

/* One sensor of a kind: whichever of its drivers answers. A chip that fails
 * RB_MAG_MAX_FAILURES reads in a row is given up and probed again every
 * RB_MAG_REPROBE_MS, so a dead chip never holds the loop. */
typedef struct
{
    const rs_driver_t *const *drivers;
    const rs_driver_t *driver; /* NULL: never found */
    uint8_t addr;
    bool online;
    bool probed;
    uint8_t failures;
    uint32_t last_probe_ms;
    uint32_t read_errors;
    uint32_t state[RS_STATE_WORDS];
} rs_slot_t;

void rs_slot_init(rs_slot_t *slot, const rs_driver_t *const *drivers);
int rs_slot_poll(rs_slot_t *slot, const rb_mag_bus_t *bus, uint32_t now_ms, float *out);

#endif
