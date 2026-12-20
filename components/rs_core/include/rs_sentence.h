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
 * rs_sentence.h - $RBATT, $RBAIR, the EMS sentences and $RBDIA.
 *
 * Formats of rb-esp 2bb67c4 main/RB/RB09_Slave.c, with the fields a node has no
 * source for left empty. docs/protocol.md lists them.
 */
#ifndef RS_SENTENCE_H
#define RS_SENTENCE_H

#include <stdbool.h>
#include <stddef.h>

#define RS_SENTENCE_MAX 192

/* $RBDIA,level,component,text: a message for a person. No master decides on it whether data is
 * valid: that stays the presence of $RBATT and the others. */
typedef enum
{
    RS_INFO = 0,
    RS_WARNING = 1,
    RS_ERROR = 2,
} rs_level_t;
/* component: "SYS", "I2C", "ACC" (accelerometer and gyro), "MAG", "BARO", "PITOT", "ATT", "GNSS",
 * or the probe of an EMS node ("EGT1") */
typedef void (*rs_log_fn)(void *ctx, rs_level_t level, const char *component, const char *text);
#define RS_COMPONENT_MAX 5
#define RS_TEXT_MAX 62 /* with the longest component, 82 characters in all: the NMEA limit */

typedef struct
{
    float roll, pitch, yaw;
    bool hide_tilt; /* roll and pitch stay empty */
    float accel[3]; /* up, right, nose */
    float gyro[3];  /* about up, right, nose */
    float turn_rate;
    bool have_compass;
    float mag[3]; /* uT, body FRD */
    float compass; /* NAN: unknown, field 16 stays empty and the vector is sent */
} rs_attitude_t;

/* The whole sentence with checksum and CR LF. Returns its length, or 0 and an
 * empty buffer if a value is not finite or out of RB-01's range, or size is
 * too small: then there is nothing to send. */
int rs_sentence_attitude(char *buf, size_t size, const rs_attitude_t *att);
/* ias_kmh negative: no airspeed, the field is empty */
int rs_sentence_air(char *buf, size_t size, float pressure_pa, float vs_fpm, float ias_kmh);
/* $RBCYL: four cylinders, whole degrees C, as RB-01 writes it. NAN: the field is empty.
 * 0 if all are. */
int rs_sentence_cylinders(char *buf, size_t size, const float cht[4], const float egt[4]);
/* $RBEMS with the outside air temperature only. 0 for NAN. */
int rs_sentence_oat(char *buf, size_t size, float celsius);
/* $RBDIA. In the text a comma becomes a semicolon, any other character NMEA reserves a space,
 * and what is over RS_TEXT_MAX is cut. 0 without a text or with a bad level or component. */
int rs_sentence_message(char *buf, size_t size, rs_level_t level, const char *component, const char *text);

#endif
