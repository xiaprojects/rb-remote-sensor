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
 * rs_cmd.c - see rs_cmd.h.
 */
#include "rs_cmd.h"

#include <string.h>

#include "rs_ems.h"
#include "rs_nmea.h"
#include "rs_settings.h"

const char *rs_line_push(rs_line_t *l, char c)
{
    if (c == '\r' || c == '\n')
    {
        bool complete = !l->skip && l->len > 0;
        l->buf[l->len] = '\0';
        l->len = 0;
        l->skip = false;
        return complete ? l->buf : NULL;
    }
    if (c == '$') /* a new sentence, whatever was left of the last one */
    {
        l->len = 0;
        l->skip = false;
    }
    if (l->skip || l->len >= RS_CMD_LINE_MAX || c == '\0')
    {
        l->skip = true;
        return NULL;
    }
    l->buf[l->len++] = c;
    return NULL;
}

static bool integer(const char *s, int min, int max, int *out)
{
    float f;
    if (strchr(s, '.') != NULL || !rs_nmea_number(s, (float)min, (float)max, &f))
        return false;
    *out = (int)f;
    return true;
}

static bool is(const char *a, const char *b)
{
    return strcmp(a, b) == 0;
}

static rs_cmd_id_t magcal(const char *v)
{
    return is(v, "START")    ? RS_CMD_MAGCAL_START
           : is(v, "GROUND") ? RS_CMD_MAGCAL_GROUND
           : is(v, "LEVEL")  ? RS_CMD_MAGCAL_LEVEL
           : is(v, "ACCEPT") ? RS_CMD_MAGCAL_ACCEPT
           : is(v, "CANCEL") ? RS_CMD_MAGCAL_CANCEL
           : is(v, "RESET")  ? RS_CMD_MAGCAL_RESET
                             : RS_CMD_NONE;
}

static bool three(char **v, int min, int max, int *out)
{
    return integer(v[0], min, max, &out[0]) && integer(v[1], min, max, &out[1]) && integer(v[2], min, max, &out[2]);
}

/* "CALIBRATION=1;2;3", exactly n numbers within the limit */
static bool calibration(char *s, float *out, int n, float limit)
{
    static const char key[] = "CALIBRATION=";
    if (strncmp(s, key, sizeof(key) - 1) != 0)
        return false;
    s += sizeof(key) - 1;
    for (int k = 0; k < n; k++)
    {
        char *end = strchr(s, ';');
        if ((end == NULL) != (k == n - 1))
            return false;
        if (end != NULL)
            *end = '\0';
        if (!rs_nmea_number(s, -limit, limit, &out[k]))
            return false;
        s = end + 1; /* not used after the last */
    }
    return true;
}

static bool mag_write(char *s, rs_cmd_t *cmd)
{
    if (!calibration(s, cmd->v, 7, RS_CAL_CENTRE_MAX_UT) || (cmd->v[6] != 0.0f && cmd->v[6] != 1.0f))
        return false;
    float least = cmd->v[6] != 0.0f ? RB02_COMPASS_LEVEL_SCALE_MIN_UT : RB02_COMPASS_CAL_SCALE_MIN_UT;
    for (int k = 3; k < 6; k++)
        if (!(cmd->v[k] >= least && cmd->v[k] <= RB02_COMPASS_CAL_SCALE_MAX_UT))
            return false;
    return true;
}

static bool axis_write(char *s, rs_cmd_t *cmd)
{
    float v[8];
    if (!calibration(s, v, 8, 180.0f) || !(v[6] >= -RS_MOUNT_SKEW_MAX_DEG && v[6] <= RS_MOUNT_SKEW_MAX_DEG))
        return false;
    for (int k = 0; k < 6; k++)
    {
        if (!(v[k] >= -3.0f && v[k] <= 3.0f) || v[k] != (float)(int)v[k] || v[k] == 0.0f)
            return false;
        cmd->axes[k] = (int8_t)v[k];
    }
    cmd->v[0] = v[6];
    cmd->v[1] = v[7];
    return true;
}

static rs_cmd_id_t decode(const char *name, char **v, int n, const char *serial, rs_cmd_t *cmd)
{
    if (n == 0)
        return is(name, "CAGE")       ? RS_CMD_CAGE
               : is(name, "MAGALIGN") ? RS_CMD_MAGALIGN
               : is(name, "IASZERO")  ? RS_CMD_IASZERO
               : is(name, "CALIBRATION") ? RS_CMD_CALIBRATION
                                      : RS_CMD_NONE;
    if (n == 1)
    {
        if (is(name, "MAG"))
            return mag_write(v[0], cmd) ? RS_CMD_MAG_WRITE : RS_CMD_NONE;
        if (is(name, "AXIS"))
            return axis_write(v[0], cmd) ? RS_CMD_AXIS_WRITE : RS_CMD_NONE;
        if (is(name, "MAGCAL"))
            return magcal(v[0]);
        if (is(name, "MAGSWING"))
            return is(v[0], "START") ? RS_CMD_MAGSWING_START : is(v[0], "MARK") ? RS_CMD_MAGSWING_MARK : RS_CMD_NONE;
        if (is(name, "MAGMOUNT") && integer(v[0], 0, RB02_COMPASS_MOUNTINGS - 1, &cmd->i[0]))
            return RS_CMD_MAGMOUNT;
        if (is(name, "MAGFILT") && integer(v[0], 0, RB02_COMPASS_FILTER_MAX, &cmd->i[0]))
            return RS_CMD_MAGFILT;
        if (is(name, "MAGOFS") && rs_nmea_number(v[0], -180.0f, 180.0f, &cmd->f))
            return RS_CMD_MAGOFS;
        if (is(name, "MAGVAR") && rs_nmea_number(v[0], -90.0f, 90.0f, &cmd->f))
            return RS_CMD_MAGVAR;
        if (is(name, "MAGDIP") && rs_nmea_number(v[0], -85.0f, 85.0f, &cmd->f))
            return RS_CMD_MAGDIP;
        if (is(name, "BAROADJ") && integer(v[0], -RS_BARO_ADJ_MAX_PA, RS_BARO_ADJ_MAX_PA, &cmd->i[0]))
            return RS_CMD_BAROADJ;
        if (is(name, "IASFILT") && integer(v[0], 0, MS4525_FILTER_MAX, &cmd->i[0]))
            return RS_CMD_IASFILT;
        if (is(name, "GPSCOMP") && integer(v[0], 0, 1, &cmd->i[0]))
            return RS_CMD_GPSCOMP;
        if (is(name, "ATTRATE") && integer(v[0], 2, 100, &cmd->i[0]))
            return RS_CMD_ATTRATE;
        if (is(name, "GPSBAUD") && integer(v[0], 0, 115200, &cmd->i[0]) && rs_settings_gps_baud_ok((uint32_t)cmd->i[0]))
            return RS_CMD_GPSBAUD;
    }
    if (n == 2 && is(name, "RESET") && is(v[0], "ALL") && serial != NULL && serial[0] != '\0' && is(v[1], serial))
        return RS_CMD_RESET_ALL;
    if (n == 3 && is(name, "PANEL") && three(v, -RS_PANEL_MAX_DEG, RS_PANEL_MAX_DEG, cmd->i))
        return RS_CMD_PANEL;
    if (n == 3 && is(name, "FILT") && three(v, 0, RS_FILTER_MAX, cmd->i))
        return RS_CMD_FILT;
    if (n == 3 && is(name, "TCCAL") && (cmd->i[0] = rs_ems_probe(v[0])) >= 0 &&
        rs_nmea_number(v[1], RS_EMS_SCALE_MIN, RS_EMS_SCALE_MAX, &cmd->f) &&
        rs_nmea_number(v[2], -RS_EMS_OFFSET_MAX, RS_EMS_OFFSET_MAX, &cmd->offset))
        return RS_CMD_TCCAL;
    return RS_CMD_NONE;
}

bool rs_cmd_parse(const char *line, const char *serial, rs_cmd_t *cmd)
{
    memset(cmd, 0, sizeof(*cmd));
    size_t len = strlen(line);
    if (len > RS_CMD_LINE_MAX || strncmp(line, "$RBCMD,", 7) != 0)
        return false;
    const char *star = strchr(line, '*');
    if (!rs_nmea_valid(line))
        return false;

    char buf[RS_CMD_LINE_MAX + 1];
    size_t body = (size_t)(star - line) - 7;
    memcpy(buf, line + 7, body);
    buf[body] = '\0';
    char *field[4];
    int n = 0;
    for (char *p = buf; p != NULL; n++)
    {
        if (n == 4)
            return false;
        field[n] = p;
        p = strchr(p, ',');
        if (p != NULL)
            *p++ = '\0';
    }
    cmd->id = decode(field[0], &field[1], n - 1, serial, cmd);
    return cmd->id != RS_CMD_NONE;
}
