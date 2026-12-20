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
 * rs_cmd.h - the $RBCMD input.
 *
 * $RBCMD,<command>[,<value>...]*hh, specified in rb-esp
 * docs/tech-debt/rbcmd-display-settings.md. Strict on purpose: the line that feeds
 * the node may carry anything, RB-01's own sentences included. A line that is not
 * exactly a known command with a good checksum and values in range is dropped.
 */
#ifndef RS_CMD_H
#define RS_CMD_H

#include <stdbool.h>
#include <stdint.h>

#define RS_CMD_LINE_MAX 80 /* 82 with CR LF */

typedef struct
{
    char buf[RS_CMD_LINE_MAX + 1];
    uint8_t len;
    bool skip; /* too long: drop until the line ends */
} rs_line_t;

/* One received byte. Returns the line when it completes one, else NULL; the
 * string is valid until the next call. */
const char *rs_line_push(rs_line_t *l, char c);

typedef enum
{
    RS_CMD_NONE = 0,
    RS_CMD_CAGE,
    RS_CMD_PANEL, /* i[0..2] roll, pitch, yaw */
    RS_CMD_FILT,  /* i[0..2] accelerometer, gyro, output */
    RS_CMD_MAGCAL_START, /* in flight */
    RS_CMD_MAGCAL_GROUND,
    RS_CMD_MAGCAL_LEVEL,
    RS_CMD_MAGCAL_ACCEPT,
    RS_CMD_MAGCAL_CANCEL,
    RS_CMD_MAGCAL_RESET,
    RS_CMD_MAGSWING_START,
    RS_CMD_MAGSWING_MARK,
    RS_CMD_MAGMOUNT, /* i[0] */
    RS_CMD_MAGOFS,   /* f, absolute */
    RS_CMD_MAGVAR,   /* f */
    RS_CMD_MAGDIP,   /* f */
    RS_CMD_MAGFILT,  /* i[0] */
    RS_CMD_MAGALIGN,
    RS_CMD_BAROADJ,  /* i[0] Pa */
    RS_CMD_IASZERO,
    RS_CMD_IASFILT,  /* i[0] */
    RS_CMD_GPSBAUD,  /* i[0], 0: port off */
    RS_CMD_GPSCOMP,  /* i[0], not saved */
    RS_CMD_ATTRATE,  /* i[0] Hz, not saved */
    RS_CMD_CALIBRATION, /* reply with the two lines below, which can be sent back as they are */
    RS_CMD_MAG_WRITE,   /* v[0..2] centre, v[3..5] half axes, uT, chip X Y Z; v[6] 1: a level calibration */
    RS_CMD_AXIS_WRITE,  /* axes[0..2] IMU, axes[3..5] magnetometer: chip axis to the right, nose, up;
                         * v[0] skew of the magnetometer, v[1] heading offset, degrees */
    RS_CMD_TCCAL,    /* EMS model. i[0] probe, f scale, offset */
    RS_CMD_RESET_ALL,
} rs_cmd_id_t;

typedef struct
{
    rs_cmd_id_t id;
    int i[3];
    float f;
    float offset;
    float v[7];
    int8_t axes[6];
} rs_cmd_t;

/* serial: this unit's, which RESET,ALL must name. false: not a command for us. */
bool rs_cmd_parse(const char *line, const char *serial, rs_cmd_t *cmd);

#endif
