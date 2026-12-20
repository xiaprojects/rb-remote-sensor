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
 * rs_ahrs.c - see rs_ahrs.h.
 */
#include "rs_ahrs.h"

#include <math.h>
#include <string.h>

#define DEG2RAD (3.14159265359f / 180.0f)

void rs_ahrs_init(rs_ahrs_t *a)
{
    memset(a, 0, sizeof(*a));
    a->filter_accel = RS_AHRS_FILTER_ACCEL;
    a->filter_gyro = RS_AHRS_FILTER_GYRO;
    a->filter_out = RS_AHRS_FILTER_OUT;
    a->alpha_base = RS_AHRS_ALPHA_BASE;
    rs_ahrs_restart(a);
}

void rs_ahrs_calibrate(rs_ahrs_t *a, uint16_t window_samples, uint16_t max_windows)
{
    RB02_GyroCal_Start(&a->cal, window_samples);
    a->windows_left = max_windows;
    a->calibrating = true;
}

void rs_ahrs_restart(rs_ahrs_t *a)
{
    madgwick_init(&a->filter);
    memset(a->q_out, 0, sizeof(a->q_out));
    a->load = 1.0f;
    a->settled_s = 0.0f;
    a->yaw = 0.0f;
    a->yaw_rate = 0.0f;
    a->started = false;
    if (a->calibrating)
        RB02_GyroCal_Start(&a->cal, a->cal.window);
}

void rs_ahrs_unsettle(rs_ahrs_t *a)
{
    a->settled_s = 0.0f;
}

/* PanelAlignmentMatrixApply(): in and out are {up, right, nose} */
static void align(const float panel[3], const float in[3], float out[3])
{
    if ((int)panel[0] == 0 && (int)panel[1] == 0 && (int)panel[2] == 0)
    {
        memcpy(out, in, 3 * sizeof(float));
        return;
    }
    float cr = cosf(panel[0] * DEG2RAD), sr = sinf(panel[0] * DEG2RAD);
    float cp = cosf(panel[1] * DEG2RAD), sp = sinf(panel[1] * DEG2RAD);
    float x = in[2], y = in[1], z = in[0];
    out[2] = cp * x + sr * sp * y - cr * sp * z;
    out[1] = cr * y + sr * z;
    out[0] = sp * x - sr * cp * y + cr * cp * z;
}

static RB02_GyroCalResult calibrate_step(rs_ahrs_t *a, const float measured[3])
{
    if (!a->calibrating)
        return RB02_GYROCAL_COLLECTING;
    RB02_GyroCalResult r = RB02_GyroCal_Add(&a->cal, measured[0], measured[1], measured[2]);
    if (r == RB02_GYROCAL_ACCEPTED)
    {
        for (int k = 0; k < 3; k++)
            a->bias[k] = -a->cal.mean[k];
        a->bias_ok = true;
        a->calibrating = false;
    }
    else if (r == RB02_GYROCAL_REJECTED && a->windows_left > 0 && --a->windows_left == 0)
        a->calibrating = false;
    return r;
}

/* The filter's up axis against the accelerometer (right, nose, up), as a cosine */
static float gravity_agreement(const float q[4], float ax, float ay, float az)
{
    float norm = sqrtf(ax * ax + ay * ay + az * az);
    float up = 2.0f * (q[1] * q[3] - q[0] * q[2]) * ax + 2.0f * (q[2] * q[3] + q[0] * q[1]) * ay +
               (1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2])) * az;
    return norm > 0.0f ? up / norm : -1.0f;
}

static float unwrap(float delta)
{
    if (delta > 180.0f)
        delta -= 360.0f;
    if (delta < -180.0f)
        delta += 360.0f;
    return delta;
}

RB02_GyroCalResult rs_ahrs_step(rs_ahrs_t *a, const float accel[3], const float gyro[3], float dt, float along,
                                float right)
{
    if (!(dt > 0.0f))
        return RB02_GYROCAL_COLLECTING;
    if (a->started && dt > RS_AHRS_MAX_GAP_S)
    {
        rs_ahrs_restart(a);
        dt = a->filter.dt; /* a normal step: the gap itself would throw the attitude off */
    }
    if (!a->started)
    {
        /* Start the low passes on the first sample, not on 0 */
        memcpy(a->accel_lp, accel, sizeof(a->accel_lp));
        memcpy(a->gyro_lp, gyro, sizeof(a->gyro_lp));
    }
    for (int k = 0; k < 3; k++)
    {
        a->accel_lp[k] = (a->filter_accel * a->accel_lp[k] + accel[k]) / (a->filter_accel + 1.0f);
        a->gyro_lp[k] = (a->filter_gyro * a->gyro_lp[k] + gyro[k]) / (a->filter_gyro + 1.0f);
    }
    float measured[3];
    align(a->panel, a->accel_lp, a->accel);
    align(a->panel, a->gyro_lp, measured);
    RB02_GyroCalResult verdict = calibrate_step(a, measured);
    for (int k = 0; k < 3; k++)
        a->gyro[k] = measured[k] + a->bias[k];

    float gps[3];
    RB02_Att_GpsCompensation(a->filter.q, along, right, gps);
    float ax = a->accel[1] - gps[0]; /* right wing */
    float ay = a->accel[2] - gps[1]; /* nose */
    float az = a->accel[0] - gps[2]; /* up */
    a->load = (a->load * 5.0f + sqrtf(ax * ax + ay * ay + az * az)) / 6.0f;
    a->filter.alpha = RB02_Att_AlphaForLoad(a->load, a->alpha_base);
    a->filter.dt = dt;
    madgwick_update(&a->filter, a->gyro[1] * DEG2RAD, a->gyro[2] * DEG2RAD, a->gyro[0] * DEG2RAD, ax, ay, az);

    float raw_pitch, raw_roll, yaw, out_yaw;
    RB02_Att_EulerAviation(a->filter.q, &raw_pitch, &raw_roll, &yaw);
    if (a->started)
        a->yaw_rate = RS_AHRS_YAW_RATE_ALPHA * (unwrap(yaw - a->yaw) / dt) +
                      (1.0f - RS_AHRS_YAW_RATE_ALPHA) * a->yaw_rate;
    a->yaw = yaw;
    RB02_Att_SmoothQuaternion(a->q_out, a->filter.q, a->filter_out);
    RB02_Att_EulerAviation(a->q_out, &a->pitch, &a->roll, &out_yaw);

    if (a->settled_s < RS_AHRS_SETTLE_S && fabsf(a->load - 1.0f) <= RS_AHRS_SETTLE_LOAD &&
        gravity_agreement(a->filter.q, ax, ay, az) >= cosf(RS_AHRS_SETTLE_DEG * DEG2RAD))
        a->settled_s += dt;
    a->started = true;
    return verdict;
}

bool rs_ahrs_valid(const rs_ahrs_t *a)
{
    return a->bias_ok && a->started && a->settled_s >= RS_AHRS_SETTLE_S && isfinite(a->pitch) && isfinite(a->roll) &&
           isfinite(a->yaw) && isfinite(a->yaw_rate) && isfinite(a->accel[0]) && isfinite(a->accel[1]) &&
           isfinite(a->accel[2]);
}
