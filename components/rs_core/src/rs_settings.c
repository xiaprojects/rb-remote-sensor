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
 * rs_settings.c - see rs_settings.h.
 */
#include "rs_settings.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "rs_ahrs.h"

void rs_settings_defaults(rs_settings_t *s)
{
    memset(s, 0, sizeof(*s));
    s->version = RS_SETTINGS_VERSION;
    s->size = sizeof(*s);
    s->filter[0] = RS_AHRS_FILTER_ACCEL;
    s->filter[1] = RS_AHRS_FILTER_GYRO;
    s->filter[2] = RS_AHRS_FILTER_OUT;
    s->pitot_filter = MS4525_FILTER_DEFAULT;
    s->gps_baud = 9600;
    s->mounting = RB02_COMPASS_MOUNTING_DEFAULT;
    s->compass_filter = RB02_COMPASS_FILTER_DEFAULT;
    s->dip_deg = RB02_COMPASS_DIP_DEFAULT_DEG;
}

static bool within(float v, float limit)
{
    return fabsf(v) <= limit; /* false for NAN */
}

bool rs_settings_gps_baud_ok(uint32_t baud)
{
    return baud == 0 || baud == 4800 || baud == 9600 || baud == 19200 || baud == 38400 || baud == 115200;
}

bool rs_settings_axes_ok(const int8_t axes[3])
{
    int m[3][3] = {{0}};
    for (int r = 0; r < 3; r++)
    {
        int a = abs(axes[r]);
        if (a < 1 || a > 3)
            return false;
        m[r][a - 1] = axes[r] > 0 ? 1 : -1;
    }
    int det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
              m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    return det == 1;
}

bool rs_settings_sane(const rs_settings_t *s)
{
    if (s->version != RS_SETTINGS_VERSION || s->size != sizeof(*s))
        return false;
    for (int k = 0; k < 3; k++)
        if (s->panel[k] < -RS_PANEL_MAX_DEG || s->panel[k] > RS_PANEL_MAX_DEG || s->filter[k] > RS_FILTER_MAX)
            return false;
    if (s->baro_adj_pa < -RS_BARO_ADJ_MAX_PA || s->baro_adj_pa > RS_BARO_ADJ_MAX_PA)
        return false;
    if (s->pitot_filter > MS4525_FILTER_MAX || !rs_settings_gps_baud_ok(s->gps_baud))
        return false;
    if (s->mounting >= RB02_COMPASS_MOUNTINGS || s->compass_filter > RB02_COMPASS_FILTER_MAX || s->cal_level > 1)
        return false;
    if (!within(s->mount_skew_deg, RS_MOUNT_SKEW_MAX_DEG) || !within(s->heading_offset, 360.0f) ||
        !within(s->variation_east, 180.0f) || !within(s->dip_deg, 89.0f))
        return false;
    if ((s->imu_axes[0] != 0 || s->imu_axes[1] != 0 || s->imu_axes[2] != 0) && !rs_settings_axes_ok(s->imu_axes))
        return false;
    if (s->cal.valid)
        for (int k = 0; k < 3; k++)
            if (!isfinite(s->cal.offset[k]) || !isfinite(s->cal.scale[k]) || !(s->cal.scale[k] > 0.0f))
                return false;
    return true;
}

bool rs_settings_load(rs_settings_t *s, const rs_storage_t *storage)
{
    if (storage->load(storage->ctx, s, sizeof(*s)) && rs_settings_sane(s))
        return true;
    /* Version 2: the same up to imu_axes. Its compass calibration must survive an update. */
    const size_t v2 = offsetof(rs_settings_t, imu_axes);
    memset(s, 0, sizeof(*s));
    if (storage->load(storage->ctx, s, v2) && s->version == 2 && s->size == v2)
    {
        s->version = RS_SETTINGS_VERSION;
        s->size = sizeof(*s);
        memset(s->imu_axes, 0, sizeof(*s) - v2);
        if (rs_settings_sane(s))
            return true;
    }
    rs_settings_defaults(s);
    return false;
}

bool rs_settings_save(const rs_settings_t *s, const rs_storage_t *storage)
{
    return rs_settings_sane(s) && storage->save(storage->ctx, s, sizeof(*s));
}
