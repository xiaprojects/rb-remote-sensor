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
 * rs_compass.h - the magnetometer on the node: chip, heading, calibration.
 *
 * The state machine of rb-esp 2bb67c4 main/RB/RB02_CompassService.c, without its
 * screen, globals, GPS functions and USB dumps. One difference, decided for a
 * node with no display: a good fit is applied and saved at once, with no ACCEPT.
 * Field 16 of $RBATT stays empty from the start of a calibration until it
 * succeeds, so seeing it filled means the calibration finished well. A rejected
 * one leaves it empty until it is repeated, or cancelled, which brings the
 * previous calibration back.
 */
#ifndef RS_COMPASS_H
#define RS_COMPASS_H

#include <stdbool.h>
#include <stdint.h>

#include "RB02_Compass.h"
#include "RB_Mag.h"
#include "rs_cmd.h"
#include "rs_sentence.h"
#include "rs_settings.h"

/* body[] is a direction: the sentence wants uT (RB02_COMPASS_NOMINAL_FIELD_UT) */
#define RS_COMPASS_NOMINAL_FIELD_UT 50.0f
#define RS_COMPASS_ROCK_DECIMATE 4   /* 5 samples a second at 20 Hz */
#define RS_COMPASS_SWING_SAMPLES 40  /* 2 s held still at 20 Hz */
#define RS_COMPASS_SWING_MAX_TURN_DEG 3.0f
/* RB02_CompassService.h: START samples only above this ground speed, never parked or
 * taxiing. ALIGN needs it too, and level wings. */
#define RS_COMPASS_FLIGHT_MIN_SPEED_KMH 55.0f
#define RS_COMPASS_ALIGN_MAX_ROLL_DEG 5.0f
/* RS_MAG_BEFORE_CAL: each half range must be within RB02_COMPASS_CAL_SCALE_MIN_UT and _MAX_UT,
 * as the half axes of a calibration. Unequal ones are normalised. */

typedef enum
{
    RS_COMPASS_IDLE = 0,
    RS_COMPASS_TURNING, /* START, GROUND: turns in both bank directions; LEVEL: one flat turn */
    RS_COMPASS_ROCKING, /* LEVEL, second step: tilt it 10 to 45 degrees, all ways */
    RS_COMPASS_SWING,   /* MARK on north, east, south, west */
    RS_COMPASS_REJECTED,
} rs_compass_state_t;

typedef struct
{
    float pitch, roll, yaw; /* degrees, yaw grows turning left */
    bool valid;
    float gps_speed_kmh; /* negative: no GPS */
    float gps_track;     /* degrees true, only meaningful with a speed */
} rs_compass_attitude_t;

typedef struct
{
    rs_settings_t *settings; /* shared with the node, which saves them */
    rs_log_fn log;
    void *log_ctx;

    rb_mag_registry_t mag;
    bool tested; /* the chip's self test was run */
    RB02_Compass compass;
    float range_min[3], range_max[3]; /* chip axes, uT, since the start or the last calibration command */
    bool have_range;
    bool range_said;
    bool range_valid; /* range_body is of the last sample */
    float range_body[3];
    rs_compass_state_t state;
    RB02_CompassFitResult fit; /* the last verdict */

    bool level;
    bool in_flight;
    RB02_CompassCollector collector;
    float samples[RB02_COMPASS_CAL_MAX_SAMPLES][3];
    float headings[RB02_COMPASS_CAL_MAX_SAMPLES];
    RB02_CompassCal level_cal;
    float level_residual;
    uint8_t level_mounting;

    uint16_t rock_count, rock_tick;
    float rock_raw[RB02_COMPASS_LEVEL_TILT_SAMPLES][3];
    float rock_pitch[RB02_COMPASS_LEVEL_TILT_SAMPLES];
    float rock_roll[RB02_COMPASS_LEVEL_TILT_SAMPLES];
    float rock_gyro[RB02_COMPASS_LEVEL_TILT_SAMPLES];

    RB02_CompassSwingPoint points[RB02_COMPASS_SWING_POINTS];
    uint8_t swing_next;
    bool swing_holding;
    uint16_t swing_held;
    float swing_gyro0;
    double swing_sum[6]; /* raw x y z, pitch, roll, gyro - swing_gyro0 */
} rs_compass_t;

void rs_compass_init(rs_compass_t *c, rs_settings_t *settings, rs_log_fn log, void *log_ctx);
/* After the settings changed */
void rs_compass_apply(rs_compass_t *c);
/* A MAGCAL, MAGSWING or MAGALIGN command. true: the settings changed, save them. */
bool rs_compass_command(rs_compass_t *c, rs_cmd_id_t cmd, const rs_compass_attitude_t *att);
/* Where the magnetometer's chip axes point: to the right, nose and up, as imu_axes. The
 * mountings of RB02_Compass_MountMatrix(), the mirrored ones included. */
void rs_compass_mount_axes(uint8_t mounting, int8_t axes[3]);
bool rs_compass_mounting(const int8_t axes[3], uint8_t *mounting); /* false: not three different axes */
/* Ends a calibration or a swing in progress, as MAGCAL,CANCEL */
void rs_compass_stop(rs_compass_t *c);
/* One loop: poll the chip, update the heading, feed a calibration. true: a
 * calibration succeeded and changed the settings, save them. */
bool rs_compass_step(rs_compass_t *c, const rb_mag_bus_t *bus, uint32_t now_ms, const rs_compass_attitude_t *att);
/* Fields 13-16. false: leave them empty. heading NAN: only field 16 is empty, the vector is not
 * calibrated (RS_MAG_BEFORE_CAL). */
bool rs_compass_field(const rs_compass_t *c, float mag_ut[3], float *heading);

#endif
