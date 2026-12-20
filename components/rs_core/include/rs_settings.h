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
 * rs_settings.h - what survives a power cycle.
 *
 * One blob. The compass part is RB02_CompassSettings of rb-esp 2bb67c4
 * (RB02_CompassStore.[ch]) without the calibration date: a node has no clock.
 * A blob that fails a check is not used: the node then has no calibration.
 */
#ifndef RS_SETTINGS_H
#define RS_SETTINGS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "RB02_Compass.h"
#include "ms4525do_rb.h"

/* 3 adds imu_axes at the end. A stored 2 is read, with the axes of the template. */
#define RS_SETTINGS_VERSION 3
#define RS_CAL_CENTRE_MAX_UT 4912.0f /* the widest range of the chips: AK8963 */
#define RS_MOUNT_SKEW_MAX_DEG 50.0f
#define RS_PANEL_MAX_DEG 64
#define RS_FILTER_MAX 25
#define RS_BARO_ADJ_MAX_PA 500

typedef struct
{
    uint16_t version;
    uint16_t size;
    /* Attitude */
    int8_t panel[3];   /* roll, pitch, yaw, degrees */
    uint8_t filter[3]; /* accelerometer, gyro, output */
    /* Air data */
    int16_t baro_adj_pa;
    uint8_t pitot_filter;
    /* GPS: the rate tried first, the others follow. 0: port off */
    uint32_t gps_baud;
    /* Compass */
    RB02_CompassCal cal;
    float cal_residual_pct;
    uint16_t cal_samples;
    uint8_t cal_level; /* 1: a level calibration, the vertical field comes from dip_deg */
    uint8_t mounting;  /* RB02_Compass_MountMatrix() */
    uint8_t compass_filter;
    float mount_skew_deg;
    float heading_offset;
    float variation_east; /* used to align to a GPS track */
    float dip_deg;
    /* Version 3 from here: the chip axes of the IMU to the right, nose and up. 0 0 0: the template's. */
    int8_t imu_axes[3];
    uint8_t reserved;
} rs_settings_t;

/* Where the blob lives: NVS on the node, memory in the tests */
typedef struct
{
    bool (*load)(void *ctx, void *data, size_t size); /* false: nothing of that size stored */
    bool (*save)(void *ctx, const void *data, size_t size);
    void *ctx;
} rs_storage_t;

void rs_settings_defaults(rs_settings_t *s);
/* 0 or one of the rates of GPSBAUD */
bool rs_settings_gps_baud_ok(uint32_t baud);
/* Three different axes and right handed: a mirrored frame would read left for right */
bool rs_settings_axes_ok(const int8_t axes[3]);
bool rs_settings_sane(const rs_settings_t *s);
/* false, and the defaults, if nothing usable is stored */
bool rs_settings_load(rs_settings_t *s, const rs_storage_t *storage);
bool rs_settings_save(const rs_settings_t *s, const rs_storage_t *storage);

#endif
