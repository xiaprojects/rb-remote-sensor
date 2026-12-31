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
 * rs_gps.c - see rs_gps.h.
 */
#include "rs_gps.h"

#include <string.h>

#include "rs_nmea.h"

#define DEG2RAD (3.14159265359f / 180.0f)
#define G 9.81f

static const uint32_t rates[] = {9600, 38400, 115200, 57600, 19200, 4800};
#define RATES (sizeof(rates) / sizeof(rates[0]))

void rs_gps_init(rs_gps_t *g, uint32_t baud, uint32_t now_ms)
{
    memset(g, 0, sizeof(*g));
    g->first_baud = g->baud = baud;
    g->heard_ms = now_ms;
    RB02_GpsRate_Init(&g->real);
}

uint32_t rs_gps_baud(rs_gps_t *g, uint32_t now_ms)
{
    if (g->first_baud != 0 && (uint32_t)(now_ms - g->heard_ms) > (g->heard ? RS_GPS_LOST_MS : RS_GPS_TRY_MS))
    {
        if (rates[g->next] == g->baud)
            g->next = (uint8_t)((g->next + 1) % RATES);
        g->baud = rates[g->next];
        g->next = (uint8_t)((g->next + 1) % RATES);
        g->heard = false;
        g->heard_ms = now_ms;
        memset(&g->line, 0, sizeof(g->line));
    }
    return g->baud;
}

bool rs_gps_fresh(const rs_gps_t *g, uint32_t now_ms)
{
    return g->fix && (uint32_t)(now_ms - g->fix_ms) <= RS_GPS_FRESH_MS;
}

static float clamp(float v, float limit)
{
    return v > limit ? limit : v < -limit ? -limit : v;
}

/* hhmmss[.s...], any number of decimals, in ms. -1: not a time. */
static int32_t time_of_day(const char *s)
{
    int32_t v[3];
    for (int k = 0; k < 3; k++, s += 2)
    {
        if (s[0] < '0' || s[0] > '9' || s[1] < '0' || s[1] > '9')
            return -1;
        v[k] = (s[0] - '0') * 10 + s[1] - '0';
    }
    if (v[0] > 23 || v[1] > 59 || v[2] > 60 || (*s != '\0' && *s != '.'))
        return -1;
    int32_t ms = ((v[0] * 60 + v[1]) * 60 + v[2]) * 1000;
    if (*s == '.')
        s++;
    for (int32_t unit = 100; *s != '\0'; s++, unit /= 10)
    {
        if (*s < '0' || *s > '9')
            return -1;
        ms += (*s - '0') * unit;
    }
    return ms;
}

static void take_fix(rs_gps_t *g, int32_t of_day, float lat, float lon, float speed, bool have_track, float track,
                     uint32_t now_ms)
{
    if (g->fix && of_day == g->fix_of_day)
        return; /* the same fix again: not news */
    if (!g->fix)
        RB02_GpsRate_Init(&g->real); /* no step across a loss */
    int32_t dt_ms;
    RB02_GpsRateResult news = RB02_GpsRate_Add(&g->real, of_day, now_ms, lat, lon, speed, track, &dt_ms);
    bool moving = have_track && speed > RS_GPS_MIN_SPEED_KMH;
    g->fix = true;
    g->fix_ms = now_ms;
    g->fix_of_day = of_day;
    g->speed_kmh = speed;
    g->have_track = have_track;
    g->track = track;
    if (news == RB02_GPSRATE_HOLD && moving)
        return; /* a repetition: the turn goes on, its step is not over yet */
    /* The step is that of the fixes, not of their arrival */
    float dt = (float)dt_ms / 1000.0f;
    g->along = g->right = g->turn_rate = 0.0f;
    if (dt_ms > 0 && dt_ms <= RS_GPS_FRESH_MS && moving)
    {
        g->along = clamp((speed - g->used_speed_kmh) / dt / 3.6f / G, RS_GPS_MAX_ALONG_G);
        if (g->used_have_track)
        {
            float turned = track - g->used_track;
            if (turned > 180.0f)
                turned -= 360.0f;
            if (turned < -180.0f)
                turned += 360.0f;
            g->turn_rate = turned / dt;
            g->right = clamp(speed * g->turn_rate * DEG2RAD / 3.6f / G, RS_GPS_MAX_RIGHT_G);
        }
    }
    if (news != RB02_GPSRATE_NEW)
        return; /* the next new fix is compared with the last new one */
    g->used_speed_kmh = speed;
    g->used_have_track = have_track;
    g->used_track = track;
}

/* The minutes of ddmm.mmmm or dddmm.mmmm: enough to see a change of a few millimetres in a float */
static float minutes(const char *s)
{
    const char *dot = strchr(s, '.');
    float v = 0.0f;
    if (dot == NULL || dot - s < 2 || !rs_nmea_number(dot - 2, 0.0f, 60.0f, &v))
        return 0.0f;
    return v;
}

void rs_gps_line(rs_gps_t *g, const char *line, uint32_t now_ms)
{
    g->heard = true;
    g->heard_ms = now_ms;
    if (strlen(line) < 7 || strncmp(line + 3, "RMC,", 4) != 0) /* GP, GN, GL, GA... */
        return;

    /* $xxRMC,time,status,lat,N,lon,E,knots,track,... */
    char buf[RS_CMD_LINE_MAX + 1];
    strcpy(buf, line);
    *strchr(buf, '*') = '\0';
    char *field[9];
    int n = 0;
    for (char *p = buf; p != NULL && n < 9; n++)
    {
        field[n] = p;
        p = strchr(p, ',');
        if (p != NULL)
            *p++ = '\0';
    }
    float knots, track = 0.0f;
    int32_t of_day = n == 9 ? time_of_day(field[1]) : -1;
    if (of_day < 0 || strcmp(field[2], "A") != 0 || !rs_nmea_number(field[7], 0.0f, 1000.0f, &knots))
    {
        g->fix = g->have_track = false;
        g->along = g->right = g->turn_rate = 0.0f;
        return;
    }
    /* Standing still, receivers leave the track empty and RB-01 sends 0 */
    bool have_track = rs_nmea_number(field[8], 0.0f, 360.0f, &track) && knots * 1.852f > RS_GPS_MIN_SPEED_KMH;
    take_fix(g, of_day, minutes(field[3]), minutes(field[5]), knots * 1.852f, have_track, track, now_ms);
}

const char *rs_gps_push(rs_gps_t *g, char c, uint32_t now_ms)
{
    const char *line = rs_line_push(&g->line, c);
    if (line == NULL || !rs_nmea_valid(line))
        return NULL;
    rs_gps_line(g, line, now_ms);
    return line;
}

void rs_gps_receive(rs_gps_t *g, const char *data, int len, uint32_t now_ms)
{
    for (int i = 0; i < len; i++)
        rs_gps_push(g, data[i], now_ms);
}
