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
 * rs_ahrs.h - attitude from an accelerometer and a gyro.
 *
 * The processing of rb-esp 2bb67c4 main/QMI8658/QMI8658.c, getAccelerometer() to
 * getAttitude(), without its globals. Same filters, constants and signs.
 *
 * Vectors are in rb-esp's order, which is also that of the $RBATT fields:
 *   accel {up, right wing, nose} g, +1 up at rest
 *   gyro  {about up, about the right wing, about the nose} deg/s: positive
 *         turning left, nose going up, right wing going down
 */
#ifndef RS_AHRS_H
#define RS_AHRS_H

#include <stdbool.h>
#include <stdint.h>

#include "RB02_AttitudeMath.h"
#include "madgwick.h"

/* What an RB-02 runs with nothing stored (RB02.c, the NVS defaults). The 1/250 that
 * RB02_DriverFactory.c gives AttitudeBalanceAlpha is overwritten at boot: with it
 * the filter shakes by 1 to 3 degrees standing still. */
#define RS_AHRS_FILTER_ACCEL 3
#define RS_AHRS_FILTER_GYRO 10
#define RS_AHRS_FILTER_OUT 5
#define RS_AHRS_ALPHA_BASE (230.0f / 250.0f)
#define RS_AHRS_YAW_RATE_ALPHA 0.01f
/* CAGE gives up after this many rejected windows; at boot it never does */
#define RS_AHRS_CAGE_WINDOWS 6
/* The filter starts level and finds the real attitude at about 9 deg/s. It may be
 * published after this long in agreement with the direction of the accelerometer. */
#define RS_AHRS_SETTLE_S 3.0f
#define RS_AHRS_SETTLE_DEG 5.0f
/* How far from 1 g it may be meanwhile. Wide on purpose (owner, 2026-12-20): MPU-6500s
 * read 1.10 g at rest. The filter's own limits are RB02_ATT_LOAD_FULL and _ZERO. */
#define RS_AHRS_SETTLE_LOAD 1.0f
/* A longer gap between samples restarts the filter: its gyro angle is lost */
#define RS_AHRS_MAX_GAP_S 0.5f

typedef struct
{
    /* Settings */
    float filter_accel, filter_gyro, filter_out; /* N: (N * old + new) / (N + 1) */
    float alpha_base;
    float panel[3]; /* roll, pitch, yaw of the mounting, degrees. Below 1 degree each: ignored */

    /* Outputs */
    float accel[3]; /* filtered and aligned */
    float gyro[3];  /* filtered, aligned, bias removed */
    float pitch, roll, yaw; /* degrees; yaw grows turning left, arbitrary origin */
    float yaw_rate; /* deg/s, negative turning right */
    bool bias_ok;   /* a gyro calibration was accepted since boot */

    /* State */
    madgwick_t filter;
    float accel_lp[3], gyro_lp[3]; /* filtered, not aligned */
    float bias[3];
    float load;
    float q_out[4];
    float settled_s;
    bool started;
    bool calibrating;
    uint16_t windows_left; /* 0: until accepted */
    RB02_GyroCal cal;
} rs_ahrs_t;

void rs_ahrs_init(rs_ahrs_t *a);
/* Calibrate the gyro: max_windows 0 tries until a window is accepted. The
 * previous bias stays in use until then. */
void rs_ahrs_calibrate(rs_ahrs_t *a, uint16_t window_samples, uint16_t max_windows);
/* The samples stopped: forget the attitude, keep the bias */
void rs_ahrs_restart(rs_ahrs_t *a);
/* The attitude cannot be trusted any more: it must agree with gravity for RS_AHRS_SETTLE_S again */
void rs_ahrs_unsettle(rs_ahrs_t *a);
/* One sample, in the order above. along / right: horizontal acceleration from
 * GPS in g, 0 without one. Returns the verdict of a calibration window that
 * ended with this sample, else RB02_GYROCAL_COLLECTING. */
RB02_GyroCalResult rs_ahrs_step(rs_ahrs_t *a, const float accel[3], const float gyro[3], float dt, float along,
                                float right);
/* Bias accepted, filter settled, values finite: the attitude may be sent */
bool rs_ahrs_valid(const rs_ahrs_t *a);

#endif
