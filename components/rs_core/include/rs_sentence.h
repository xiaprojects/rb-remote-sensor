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
 * rs_sentence.h - $RBATT, $RBAIR, the EMS sentences, $RBDIA, $RBDSP and $RBCMD,NAV.
 *
 * Formats of rb-esp 2bb67c4 main/RB/RB09_Slave.c, with the fields a node has no
 * source for left empty. docs/protocol.md lists them.
 */
#ifndef RS_SENTENCE_H
#define RS_SENTENCE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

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

/* The hello $RBDSP: who the node is. Format: rb-platform docs/remote-commands.md. */
#define RS_HELLO_EVERY 200 /* loops of 50 ms: 10 s */
#define RS_PRODUCT 11
#define RS_CMD_PROTOCOL 1
/* The command groups a model obeys, field 16 */
#define RS_CMD_GROUPS_SENSOR 0x2AF0
#define RS_CMD_GROUP_GPSPORT 0x0100 /* and this with a GPS port of its own */
#define RS_CMD_GROUPS_EMS 0x3000
#define RS_CMD_GROUPS_KNOB 0 /* it obeys nothing */

/* What the build and the boot know. NULL: unknown, the field is empty. */
typedef struct
{
    const char *version;
    const char *image; /* the released file name without the version: a master finds the update with it */
    const char *chip;
    int reset_reason;
} rs_identity_t;

/* The keys of a knob node, rb-platform docs/display-control/interfaces.md part A */
typedef enum
{
    RS_KEY_UP = 0, /* knob, a step to the left */
    RS_KEY_DOWN,   /* to the right */
    RS_KEY_PUSH,
    RS_KEY_A,
    RS_KEY_B,
    RS_KEY_C,
    RS_KEY_D,
    RS_KEYS
} rs_key_t;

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
/* $RBDSP. A text with any character but letters, digits, '.', '-' and '_' is sent as unknown,
 * never changed or cut: a part of an image name could name another firmware. */
int rs_sentence_hello(char *buf, size_t size, const rs_identity_t *id, const char *serial, uint32_t uptime_s,
                      uint16_t groups);
/* $RBCMD,NAV with an empty display name: the node does not know the displays. 0 for no key. */
int rs_sentence_nav(char *buf, size_t size, rs_key_t key);
/* Whether a sentence that does not fit in the USB buffer may throw away all that waits there.
 * Only for sensor data: a GNSS sentence, a message or a hello never costs an attitude. */
bool rs_sentence_flushes(const char *sentence);

#endif
