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
 * rs_gps.h - an optional GPS receiver that sends NMEA on a serial port.
 *
 * Only RMC is read: speed and track. The horizontal acceleration is computed as in
 * rb-esp 2bb67c4 main/RB/RB02.c, nmea_RMC_UpdatedValueFor(): same formulas, limits
 * and clamps. Different on purpose:
 * - a sentence without a good checksum, or with status V, is not a fix;
 * - the acceleration goes back to 0 RS_GPS_FRESH_MS after the last fix. The RB-02
 *   keeps the last one for as long as the GPS is silent;
 * - at rest or without a track there is no acceleration. As in the RB-02, a fix that repeats the last
 *   position, or the last speed and track, keeps the acceleration (RB02_GpsRate.h);
 * - no lateral acceleration on the first fix with a track: there is no turn to
 *   measure yet. The RB-02 measures it from a track of 0.
 */
#ifndef RS_GPS_H
#define RS_GPS_H

#include <stdbool.h>
#include <stdint.h>

#include "RB02_GpsRate.h"
#include "rs_cmd.h"

#define RS_GPS_FRESH_MS 3000 /* also the longest step between fixes, as GPS_COMP_MAX_DT_MS */
/* Under this the GPS neither corrects nor needs a track. 3 km/h in the RB-02, but a u-blox 7 lying
 * still indoors read up to 6 km/h, without a track or with a random one: false turns of 1.2 g.
 * A turn at 10 deg/s at this speed is 0.05 g, 3 degrees. */
#define RS_GPS_MIN_SPEED_KMH 10.0f
#define RS_GPS_MAX_ALONG_G 1.5f
#define RS_GPS_MAX_RIGHT_G 2.0f
/* Looking for the rate: try the next one after this long without a good sentence */
#define RS_GPS_TRY_MS 2500
#define RS_GPS_LOST_MS 10000 /* once a rate has worked */

typedef struct
{
    bool fix; /* the last RMC was valid */
    bool have_track; /* and moving: standing still, RB-01 sends 0.0 */
    float speed_kmh, track; /* track: degrees true */
    float along, right;     /* g */
    float turn_rate;        /* deg/s of track, positive turning right */
    uint32_t fix_ms;        /* when it arrived */
    int32_t fix_of_day;     /* its UTC, ms */
    RB02_GpsRate real;      /* which fixes are really new, and how many per second */
    float used_speed_kmh, used_track; /* of the last fix that was */
    bool used_have_track;

    rs_line_t line;
    uint32_t first_baud, baud;
    uint8_t next;
    bool heard; /* a good sentence at this rate */
    uint32_t heard_ms;
} rs_gps_t;

/* baud: the rate to try first, 0 for no GPS port */
void rs_gps_init(rs_gps_t *g, uint32_t baud, uint32_t now_ms);
/* A line from elsewhere, whose checksum is good */
void rs_gps_line(rs_gps_t *g, const char *line, uint32_t now_ms);
/* One received byte. Returns the line, without CR LF, when it completes one with a good
 * checksum, whatever the sentence; valid until the next call. */
const char *rs_gps_push(rs_gps_t *g, char c, uint32_t now_ms);
void rs_gps_receive(rs_gps_t *g, const char *data, int len, uint32_t now_ms);
/* The rate the port should have now, 0: off */
uint32_t rs_gps_baud(rs_gps_t *g, uint32_t now_ms);
bool rs_gps_fresh(const rs_gps_t *g, uint32_t now_ms);

#endif
