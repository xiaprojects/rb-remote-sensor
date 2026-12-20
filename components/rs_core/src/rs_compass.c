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
 * rs_compass.c - see rs_compass.h.
 */
#include "rs_compass.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "rs_config.h"

#define DEG2RAD 0.0174533f

static void range_restart(rs_compass_t *c)
{
    c->have_range = c->range_said = c->range_valid = false;
}

static void say(rs_compass_t *c, rs_level_t level, const char *line)
{
    if (c->log)
        c->log(c->log_ctx, level, "MAG", line);
}

static void say_fit(rs_compass_t *c, const char *what, float number)
{
    char line[96];
    snprintf(line, sizeof(line), "%s %s %.2f", what, RB02_Compass_FitName(c->fit), number);
    say(c, c->fit == RB02_COMPASS_FIT_OK ? RS_INFO : RS_WARNING, line);
}

void rs_compass_apply(rs_compass_t *c)
{
    const rs_settings_t *s = c->settings;
    RB02_Compass_SetCalibration(&c->compass, &s->cal);
    RB02_Compass_SetMountingSkew(&c->compass, s->mounting, s->mount_skew_deg);
    c->compass.headingOffset = s->heading_offset;
    RB02_Compass_SetLevel(&c->compass, s->cal_level != 0, s->dip_deg);
    c->compass.smoothAlpha = RB02_Compass_FilterAlpha(s->compass_filter);
}

void rs_compass_init(rs_compass_t *c, rs_settings_t *settings, rs_log_fn log, void *log_ctx)
{
    memset(c, 0, sizeof(*c));
    c->settings = settings;
    c->log = log;
    c->log_ctx = log_ctx;
    RB_MagRegistry_Init(&c->mag);
    RB02_Compass_Init(&c->compass);
    rs_compass_apply(c);
}

static void stop(rs_compass_t *c, rs_compass_state_t next)
{
    RB02_CompassCollector_Stop(&c->collector);
    c->compass.collecting = false;
    c->swing_holding = false;
    c->state = next;
}

void rs_compass_stop(rs_compass_t *c)
{
    if (c->state == RS_COMPASS_IDLE)
        return;
    stop(c, RS_COMPASS_IDLE);
    say(c, RS_INFO, "calibration cancelled");
}

void rs_compass_mount_axes(uint8_t mounting, int8_t axes[3])
{
    static const struct
    {
        uint8_t row; /* of body FRD */
        int8_t sign;
    } want[3] = {{1, 1}, {0, 1}, {2, -1}}; /* right, nose, up */
    float m[3][3];
    RB02_Compass_MountMatrix(mounting, m);
    for (int k = 0; k < 3; k++)
        for (int chip = 0; chip < 3; chip++)
            if (fabsf(m[want[k].row][chip]) > 0.5f)
                axes[k] = (int8_t)((m[want[k].row][chip] > 0 ? 1 : -1) * want[k].sign * (chip + 1));
}

bool rs_compass_mounting(const int8_t axes[3], uint8_t *mounting)
{
    for (uint8_t i = 0; i < RB02_COMPASS_MOUNTINGS; i++)
    {
        int8_t a[3];
        rs_compass_mount_axes(i, a);
        if (memcmp(a, axes, sizeof(a)) == 0)
        {
            *mounting = i;
            return true;
        }
    }
    return false;
}

/* A fit ended. true: accepted, the settings are already changed. */
static bool conclude(rs_compass_t *c, const char *what, float number)
{
    say_fit(c, what, number);
    bool ok = c->fit == RB02_COMPASS_FIT_OK;
    stop(c, ok ? RS_COMPASS_IDLE : RS_COMPASS_REJECTED);
    if (ok)
        rs_compass_apply(c);
    return ok;
}

static bool finish_swing(rs_compass_t *c)
{
    RB02_CompassSwingResult r;
    rs_settings_t *s = c->settings;
    c->fit = RB02_Compass_Swing(&s->cal, c->points, s->dip_deg, &r);
    if (c->fit == RB02_COMPASS_FIT_OK)
    {
        /* North went into the skew: no heading offset is left */
        s->mounting = r.mounting;
        s->mount_skew_deg = r.skewDeg;
        s->heading_offset = 0.0f;
        s->cal = r.cal;
    }
    return conclude(c, "swing", r.errDeg);
}

static void start_turning(rs_compass_t *c, bool level, bool in_flight)
{
    stop(c, RS_COMPASS_TURNING);
    range_restart(c);
    c->level = level;
    c->in_flight = in_flight;
    if (level)
        RB02_CompassCollector_StartLevel(&c->collector, c->samples, RB02_COMPASS_CAL_MAX_SAMPLES);
    else
        RB02_CompassCollector_Start(&c->collector, c->samples, RB02_COMPASS_CAL_MAX_SAMPLES);
    c->compass.collecting = true;
    say(c, RS_INFO, level ? "level calibration, turn it flat" : "calibration, turn it banked both ways");
}

bool rs_compass_command(rs_compass_t *c, rs_cmd_id_t cmd, const rs_compass_attitude_t *att)
{
    rs_settings_t *s = c->settings;
    switch (cmd)
    {
    case RS_CMD_MAGCAL_START:
        if (att->gps_speed_kmh < 0.0f)
        {
            /* It would collect nothing, and leave the old calibration switched off */
            say(c, RS_WARNING, "in-flight calibration refused, no GPS fix");
            return false;
        }
        start_turning(c, false, true);
        return false;
    case RS_CMD_MAGCAL_GROUND:
    case RS_CMD_MAGCAL_LEVEL:
        start_turning(c, cmd == RS_CMD_MAGCAL_LEVEL, false);
        return false;
    case RS_CMD_MAGALIGN:
        if (c->state != RS_COMPASS_IDLE || !s->cal.valid || !c->compass.valid || !att->valid ||
            !(att->gps_speed_kmh > RS_COMPASS_FLIGHT_MIN_SPEED_KMH) ||
            !(fabsf(att->roll) < RS_COMPASS_ALIGN_MAX_ROLL_DEG))
        {
            say(c, RS_WARNING, "align refused, needs heading, level wings, GPS over 55 km/h");
            return false;
        }
        s->heading_offset = RB02_Compass_DiffDeg(
            RB02_Compass_AlignOffset(s->heading_offset, c->compass.heading, att->gps_track, s->variation_east), 0.0f);
        c->compass.headingOffset = s->heading_offset;
        c->compass.haveHeading = false; /* no slow swing to the new value */
        say(c, RS_INFO, "aligned to the GPS track");
        return true;
    case RS_CMD_MAGCAL_CANCEL:
        stop(c, RS_COMPASS_IDLE);
        say(c, RS_INFO, "calibration cancelled");
        return false;
    case RS_CMD_MAGCAL_RESET:
        stop(c, RS_COMPASS_IDLE);
        range_restart(c);
        s->cal = (RB02_CompassCal){0};
        s->cal_residual_pct = 0.0f;
        s->cal_samples = 0;
        s->cal_level = 0;
        rs_compass_apply(c);
        say(c, RS_INFO, "calibration deleted");
        return true;
    case RS_CMD_MAGSWING_START:
        /* The points are read through a 3D calibration, the vertical axis included */
        if (c->state != RS_COMPASS_IDLE || !s->cal.valid || s->cal_level)
        {
            say(c, RS_WARNING, "swing refused, calibrate with GROUND first");
            return false;
        }
        memset(c->points, 0, sizeof(c->points));
        c->swing_next = 0;
        c->state = RS_COMPASS_SWING;
        say(c, RS_INFO, "swing, MARK on north, east, south, west");
        return false;
    case RS_CMD_MAGSWING_MARK:
        if (c->state != RS_COMPASS_SWING || c->swing_holding || !att->valid)
            return false;
        c->swing_holding = true;
        c->swing_held = 0;
        memset(c->swing_sum, 0, sizeof(c->swing_sum));
        c->swing_gyro0 = -att->yaw;
        return false;
    case RS_CMD_MAGCAL_ACCEPT:
        /* Ends a swing with the points taken. A good fit needs no ACCEPT here. */
        if (c->state == RS_COMPASS_SWING && !c->swing_holding && c->swing_next >= 2)
            return finish_swing(c);
        return false;
    default:
        return false;
    }
}

/* One sample while a swing point is held: dropped if tilted or turning */
static bool swing_sample(rs_compass_t *c, const float raw[3], const rs_compass_attitude_t *att)
{
    float turned = RB02_Compass_DiffDeg(-att->yaw, c->swing_gyro0);
    if (!RB02_Compass_GroundAttitudeOk(att->pitch, att->roll) || fabsf(turned) > RS_COMPASS_SWING_MAX_TURN_DEG)
    {
        c->swing_holding = false;
        say(c, RS_WARNING, "swing point dropped, it moved: MARK again");
        return false;
    }
    for (int k = 0; k < 3; k++)
        c->swing_sum[k] += raw[k];
    c->swing_sum[3] += att->pitch;
    c->swing_sum[4] += att->roll;
    c->swing_sum[5] += turned;
    if (++c->swing_held < RS_COMPASS_SWING_SAMPLES)
        return false;
    RB02_CompassSwingPoint *p = &c->points[c->swing_next++];
    for (int k = 0; k < 3; k++)
        p->raw[k] = (float)(c->swing_sum[k] / c->swing_held);
    p->pitch = (float)(c->swing_sum[3] / c->swing_held);
    p->roll = (float)(c->swing_sum[4] / c->swing_held);
    p->gyro = RB02_Compass_NormalizeDeg(c->swing_gyro0 + (float)(c->swing_sum[5] / c->swing_held));
    p->taken = true;
    c->swing_holding = false;
    say(c, RS_INFO, "swing point taken");
    return c->swing_next >= RB02_COMPASS_SWING_POINTS && finish_swing(c);
}

static bool rock_sample(rs_compass_t *c, const float raw[3], const rs_compass_attitude_t *att)
{
    float tilt = fmaxf(fabsf(att->pitch), fabsf(att->roll));
    if (++c->rock_tick % RS_COMPASS_ROCK_DECIMATE != 0 || tilt < RB02_COMPASS_LEVEL_TILT_MIN_DEG ||
        tilt >= RB02_COMPASS_LEVEL_TILT_MAX_DEG)
        return false;
    memcpy(c->rock_raw[c->rock_count], raw, sizeof(c->rock_raw[0]));
    c->rock_pitch[c->rock_count] = att->pitch;
    c->rock_roll[c->rock_count] = att->roll;
    c->rock_gyro[c->rock_count] = -att->yaw;
    if (++c->rock_count < RB02_COMPASS_LEVEL_TILT_SAMPLES)
        return false;

    rs_settings_t *s = c->settings;
    uint8_t forward = c->level_mounting;
    float spread = 0.0f;
    c->fit = RB02_Compass_LevelForward(&c->level_cal, c->level_mounting, (const float(*)[3])c->rock_raw,
                                       c->rock_pitch, c->rock_roll, c->rock_gyro, c->rock_count,
                                       tanf(s->dip_deg * DEG2RAD), &forward, &spread);
    if (c->fit == RB02_COMPASS_FIT_OK)
    {
        s->cal = c->level_cal;
        s->cal_residual_pct = c->level_residual;
        s->cal_samples = c->collector.count;
        s->cal_level = 1;
        s->mounting = forward;
        s->mount_skew_deg = 0.0f;
        s->heading_offset = 0.0f; /* forward was a guess until now */
    }
    return conclude(c, "rocking", spread);
}

static bool turn_sample(rs_compass_t *c, const float raw[3], const rs_compass_attitude_t *att)
{
    bool tilted = fabsf(att->roll) >= RB02_COMPASS_LEVEL_MAX_TILT_DEG ||
                  fabsf(att->pitch) >= RB02_COMPASS_LEVEL_MAX_TILT_DEG;
    bool fast = !c->in_flight || att->gps_speed_kmh > RS_COMPASS_FLIGHT_MIN_SPEED_KMH;
    if (!(c->level && tilted) && RB02_CompassCollector_Add(&c->collector, raw, -att->yaw, att->roll, fast))
        c->headings[c->collector.count - 1] = -att->yaw;
    if (!RB02_CompassCollector_Ready(&c->collector) && c->collector.count < c->collector.capacity)
        return false;

    rs_settings_t *s = c->settings;
    RB02_CompassCal cal = {0};
    float residual = NAN;
    if (c->level)
    {
        c->fit = RB02_CompassCollector_FitLevel(&c->collector, c->headings, &c->level_cal, &c->level_mounting,
                                                &c->level_residual);
        if (c->fit != RB02_COMPASS_FIT_OK)
            return conclude(c, "level turn", c->level_residual);
        say_fit(c, "level turn, now tilt it all ways:", c->level_residual);
        c->rock_count = 0;
        c->rock_tick = 0;
        c->state = RS_COMPASS_ROCKING;
        return false;
    }
    c->fit = RB02_CompassCollector_Fit(&c->collector, &cal, &residual);
    if (c->fit == RB02_COMPASS_FIT_OK)
    {
        s->cal = cal;
        s->cal_residual_pct = residual;
        s->cal_samples = c->collector.count;
        s->cal_level = 0;
    }
    if (cal.valid)
    {
        /* Also of a rejected one: it tells a weak axis from a bad turn */
        char line[96];
        snprintf(line, sizeof(line), "half axes %.1f %.1f %.1f; centre %.1f %.1f %.1f uT", cal.scale[0], cal.scale[1],
                 cal.scale[2], cal.offset[0], cal.offset[1], cal.offset[2]);
        say(c, RS_INFO, line);
        if (c->fit == RB02_COMPASS_FIT_OK &&
            fmaxf(cal.scale[0], fmaxf(cal.scale[1], cal.scale[2])) >
                RB02_COMPASS_CAL_SCALE_RATIO_MAX * fminf(cal.scale[0], fminf(cal.scale[1], cal.scale[2])))
            say(c, RS_WARNING, "axes very unequal, normalised: check the heading");
    }
    return conclude(c, "calibration", residual);
}

/* Once, when the chip is first found. It blocks for up to half a second, so never while
 * there is an attitude to send. It only reports: a calibration judges the axes by itself. */
static void self_test(rs_compass_t *c, const rb_mag_bus_t *bus)
{
    const rb_mag_driver_t *d = c->mag.driver;
    c->tested = true;
    if (d->self_test == NULL)
        return;
    rb_mag_self_test_t t;
    char line[64];
    if (d->self_test(bus, &c->mag.st, &t) != RB_MAG_OK)
    {
        say(c, RS_WARNING, "self test not completed");
        return;
    }
    snprintf(line, sizeof(line), "self test %s, X %d Y %d Z %d", t.pass ? "ok" : "FAILED", t.counts[0], t.counts[1],
             t.counts[2]);
    say(c, t.pass ? RS_INFO : RS_ERROR, line);
}

/* RS_MAG_BEFORE_CAL: the field centred with the range of each axis. Nothing is stored and no
 * calibration reads it. */
static void range_sample(rs_compass_t *c, const float raw[3])
{
    for (int k = 0; k < 3; k++)
    {
        c->range_min[k] = c->have_range ? fminf(c->range_min[k], raw[k]) : raw[k];
        c->range_max[k] = c->have_range ? fmaxf(c->range_max[k], raw[k]) : raw[k];
    }
    c->have_range = true;
    RB02_CompassCal cal = {.valid = true};
    float least = INFINITY, most = 0.0f;
    for (int k = 0; k < 3; k++)
    {
        cal.offset[k] = (c->range_max[k] + c->range_min[k]) / 2;
        cal.scale[k] = (c->range_max[k] - c->range_min[k]) / 2;
        least = fminf(least, cal.scale[k]);
        most = fmaxf(most, cal.scale[k]);
    }
    c->range_valid = least >= RB02_COMPASS_CAL_SCALE_MIN_UT && most <= RB02_COMPASS_CAL_SCALE_MAX_UT &&
                     RB02_Compass_BodyField(&cal, (const float(*)[3])c->compass.mount, false, 0.0f, 0.0f, 0.0f, raw,
                                            c->range_body);
    if (c->range_valid && !c->range_said)
    {
        c->range_said = true;
        say(c, RS_INFO, "axis ranges seen, normalised field sent without heading");
    }
}

bool rs_compass_step(rs_compass_t *c, const rb_mag_bus_t *bus, uint32_t now_ms, const rs_compass_attitude_t *att)
{
    float raw[3];
    int r = RB_MagRegistry_Poll(&c->mag, bus, now_ms, raw);
    if (!c->mag.online)
        range_restart(c); /* the next chip may be another one */
    if (c->mag.online && !c->tested && !att->valid)
    {
        self_test(c, bus);
        return false;
    }
    if (r != RB_MAG_OK)
    {
        if (!c->mag.online)
            RB02_Compass_Invalidate(&c->compass);
        return false;
    }
    if (!att->valid)
    {
        /* No tilt to compensate with, so no heading */
        c->range_valid = false;
        RB02_Compass_Invalidate(&c->compass);
        return false;
    }
    RB02_Compass_Update(&c->compass, raw, att->pitch, att->roll);
    if (c->compass.lastGate != RB02_COMPASS_GATE_OK)
    {
        c->range_valid = false;
        return false; /* a spike is not part of the field */
    }
    if (RS_MAG_BEFORE_CAL)
        range_sample(c, raw);
    switch (c->state)
    {
    case RS_COMPASS_TURNING:
        return turn_sample(c, raw, att);
    case RS_COMPASS_ROCKING:
        return rock_sample(c, raw, att);
    case RS_COMPASS_SWING:
        return c->swing_holding && swing_sample(c, raw, att);
    default:
        return false;
    }
}

bool rs_compass_field(const rs_compass_t *c, float mag_ut[3], float *heading)
{
    if (!c->mag.online)
        return false;
    if (c->state != RS_COMPASS_IDLE || !c->settings->cal.valid)
    {
        for (int k = 0; k < 3; k++)
            mag_ut[k] = c->range_body[k] * RS_COMPASS_NOMINAL_FIELD_UT;
        *heading = NAN;
        return c->range_valid;
    }
    if (!c->compass.valid)
        return false;
    for (int k = 0; k < 3; k++)
        mag_ut[k] = c->compass.body[k] * RS_COMPASS_NOMINAL_FIELD_UT;
    *heading = c->compass.heading;
    return true;
}
