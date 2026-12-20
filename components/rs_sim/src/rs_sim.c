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
 * rs_sim.c - see rs_sim.h.
 *
 * At speed 0 the motion is made of tilts: the accelerometer reads gravity only. With a
 * speed it also reads the acceleration of the flight path, horizontal only.
 */
#include "rs_sim.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "rs_bmp280.h"
#include "rs_nmea.h"

#define PI 3.14159265358979323846
#define D2R (PI / 180.0)

const float rs_sim_hard_iron[3] = {12.0f, -8.0f, 20.0f}; /* uT, AK8963 axes */
const float rs_sim_half_axis[3] = {48.0f, 46.0f, 51.0f};
const float rs_sim_gyro_offset[3] = {1.2f, -0.8f, 0.5f}; /* deg/s, MPU axes */

#define DIP_DEG 60.0

/* The datasheet's example calibration */
static const uint16_t bmp_cal[12] = {27504, 26435,  (uint16_t)-1000, 36477, (uint16_t)-10685, 3024,
                                     2855,  140,    (uint16_t)-7,    15500, (uint16_t)-14600, 6000};
#define BMP_ADC_T 519888 /* 25.08 deg C */

void rs_sim_demo(double t, rs_sim_truth_t *truth)
{
    *truth = (rs_sim_truth_t){.heading = 90.0f, .altitude_ft = 1000.0f};
    t -= 12.0;
    if (t <= 0.0)
        return;
    double c = fmod(t, 100.0);
    /* Roll: 5 s in, 40 s at 25, 10 s through level, 40 s at -25, 5 s out */
    double bank = c < 5 ? c / 5 : c < 45 ? 1 : c < 55 ? (50 - c) / 5 : c < 95 ? -1 : (c - 100) / 5;
    /* 10 deg/s at full bank: the integral of bank over the cycle */
    double turn = c < 5    ? c * c / 10
                  : c < 45 ? c - 2.5
                  : c < 55 ? 45 - (50 - c) * (50 - c) / 10
                  : c < 95 ? 42.5 - (c - 55)
                           : (c - 100) * (c - 100) / 10;
    truth->roll = (float)(25.0 * bank);
    truth->pitch = (float)(8.0 * sin(t * 2 * PI / 17.0));
    truth->heading = (float)fmod(90.0 + 10.0 * turn, 360.0);
    truth->altitude_ft = (float)(1000.0 + 500.0 * (1.0 - cos(t * 2 * PI / 120.0)));
}

/* Columns: the right wing, nose and up axes in east, north, up */
static void attitude(const rs_sim_truth_t *a, double m[3][3])
{
    double h = a->heading * D2R, p = a->pitch * D2R, r = a->roll * D2R;
    double nose[3] = {sin(h) * cos(p), cos(h) * cos(p), sin(p)};
    double right0[3] = {cos(h), -sin(h), 0};
    double up0[3] = {-sin(h) * sin(p), -cos(h) * sin(p), cos(p)};
    for (int k = 0; k < 3; k++)
    {
        m[k][0] = right0[k] * cos(r) - up0[k] * sin(r);
        m[k][1] = nose[k];
        m[k][2] = right0[k] * sin(r) + up0[k] * cos(r);
    }
}

/* g, east and north */
static void path_acceleration(const rs_sim_t *s, double t, double a[2])
{
    const double h = 0.01;
    double v[2][2];
    for (int i = 0; i < 2; i++)
    {
        rs_sim_truth_t p;
        s->motion(t + (i ? h : -h), &p);
        v[i][0] = p.speed_kmh / 3.6 * sin(p.heading * D2R);
        v[i][1] = p.speed_kmh / 3.6 * cos(p.heading * D2R);
    }
    for (int k = 0; k < 2; k++)
        a[k] = (v[1][k] - v[0][k]) / (2 * h) / 9.81;
}

int rs_sim_gps(const rs_sim_t *s, double t, char *buf, int size)
{
    rs_sim_truth_t p;
    s->motion(t, &p);
    char track[16] = "";
    if (p.speed_kmh > 3.0f)
        snprintf(track, sizeof(track), "%.2f", p.heading);
    int cs = (int)lrint(fmod(t, 86400.0) * 100.0);
    int n = snprintf(buf, (size_t)size, "$GNRMC,%02d%02d%02d.%02d,A,4530.00000,N,00900.00000,E,%.3f,%s,191226,,,A",
                     cs / 360000 % 24, cs / 6000 % 60, cs / 100 % 60, cs % 100, p.speed_kmh / 1.852, track);
    return n + snprintf(buf + n, (size_t)(size - n), "*%02X\r\n", rs_nmea_checksum(buf));
}

static double noise(rs_sim_t *s, double amplitude)
{
    s->noise = s->noise * 1664525u + 1013904223u;
    return ((s->noise >> 8) / (double)(1u << 24) * 2.0 - 1.0) * amplitude;
}

static int16_t clip(double v)
{
    return (int16_t)lrint(fmax(-32768.0, fmin(32767.0, v)));
}

static void be16(uint8_t *p, int16_t v)
{
    p[0] = (uint8_t)((uint16_t)v >> 8);
    p[1] = (uint8_t)v;
}

static void adc20(uint8_t *p, int32_t v)
{
    p[0] = (uint8_t)(v >> 12);
    p[1] = (uint8_t)(v >> 4);
    p[2] = (uint8_t)(v << 4);
}

void rs_sim_set_time(rs_sim_t *s, double t)
{
    s->t = t;
    if (s->frozen)
        return;
    rs_sim_truth_t a, b;
    double m[3][3], m2[3][3];
    const double h = 0.001;
    s->motion(t, &a);
    s->motion(t + h, &b);
    attitude(&a, m);
    attitude(&b, m2);

    /* Body rates: M' = M [w]x */
    double w[3] = {0};
    for (int k = 0; k < 3; k++)
    {
        w[0] += m[k][2] * (m2[k][1] - m[k][1]) / h;
        w[1] += m[k][0] * (m2[k][2] - m[k][2]) / h;
        w[2] += m[k][1] * (m2[k][0] - m[k][0]) / h;
    }
    /* Chip X right, Y nose, Z up. The scales follow the registers, as in the chip. */
    double g_range = 2 << (s->mpu[0x1C] >> 3 & 3), dps_range = 250 << (s->mpu[0x1B] >> 3 & 3);
    double path[2];
    path_acceleration(s, t, path);
    for (int k = 0; k < 3; k++)
    {
        double g = m[2][k] + m[0][k] * path[0] + m[1][k] * path[1];
        be16(&s->mpu[0x3B + 2 * k], clip((g + noise(s, 0.004)) * 32768.0 / g_range));
        be16(&s->mpu[0x43 + 2 * k],
             clip((w[k] / D2R + rs_sim_gyro_offset[k] + noise(s, 0.08)) * 32750.0 / dps_range));
    }

    /* AK8963 X is the nose, Y the right wing, Z down; little-endian */
    double north = cos(DIP_DEG * D2R), down = sin(DIP_DEG * D2R);
    double field[3];
    for (int k = 0; k < 3; k++)
        field[k] = m[1][k] * north - m[2][k] * down; /* right, nose, up */
    double ak[3] = {field[1], field[0], -field[2]};
    for (int k = 0; k < 3; k++)
    {
        int16_t v = clip((ak[k] * rs_sim_half_axis[k] + rs_sim_hard_iron[k] + noise(s, 0.4)) / 0.15);
        s->ak[3 + 2 * k] = (uint8_t)v;
        s->ak[4 + 2 * k] = (uint8_t)((uint16_t)v >> 8);
    }
    if ((s->ak[0x0A] & 0x0F) == 0x08 && (s->ak[0x0C] & 0x40)) /* its self test: a field along Z */
        for (int k = 0; k < 3; k++)
        {
            int16_t v = k < 2 ? 20 : -1800;
            s->ak[3 + 2 * k] = (uint8_t)v;
            s->ak[4 + 2 * k] = (uint8_t)((uint16_t)v >> 8);
        }
    s->ak[0x02] = 0x01; /* data ready */
    s->ak[0x09] = 0x10;

    /* The raw pressure that compensates to this altitude */
    double pa = 101325.0 * pow(1.0 - a.altitude_ft / 145366.45, 1.0 / 0.190284) + noise(s, 0.3);
    rs_bmp280_cal_t cal;
    rs_bmp280_parse_cal(&s->bmp[0x88], &cal);
    int32_t lo = 0, hi = 0xFFFFF; /* the pressure falls as the reading grows */
    while (lo < hi)
    {
        int32_t mid = (lo + hi) / 2;
        if (rs_bmp280_compensate(&cal, BMP_ADC_T, mid, NULL) > pa * 256.0)
            lo = mid + 1;
        else
            hi = mid;
    }
    /* MS4525DO, type A, +/- 1 psi */
    double v = a.speed_kmh / 3.6, dp = 0.5 * 1.225 * v * v + s->pitot_zero_pa;
    uint16_t counts = (uint16_t)lrint((0.1 + 0.8 * (dp + 6894.757) / (2 * 6894.757)) * 16383.0);
    s->pitot_frame[0] = (uint8_t)(counts >> 8);
    s->pitot_frame[1] = (uint8_t)counts;
    s->pitot_frame[2] = 0x80; /* 25 deg C */
    if ((s->bmp[0xF4] & 3) == 3)
    {
        adc20(&s->bmp[0xF7], lo);
        adc20(&s->bmp[0xFA], BMP_ADC_T);
    }
}

static void reset_mpu(rs_sim_t *s)
{
    memset(s->mpu, 0, sizeof(s->mpu));
    s->mpu[0x75] = 0x71;
    s->mpu[0x6B] = 0x01;
}

static void reset_bmp(rs_sim_t *s)
{
    memset(s->bmp, 0, sizeof(s->bmp));
    s->bmp[0xD0] = 0x58;
    for (int i = 0; i < 12; i++)
    {
        s->bmp[0x88 + 2 * i] = (uint8_t)bmp_cal[i];
        s->bmp[0x89 + 2 * i] = (uint8_t)(bmp_cal[i] >> 8);
    }
    s->bmp[0xF7] = s->bmp[0xFA] = 0x80;
}

static uint8_t *device(rs_sim_t *s, uint8_t addr)
{
    if (addr == 0x68 && !s->mpu_dead)
        return s->mpu;
    /* The AK8963 is behind the MPU: its bypass must be open */
    if (addr == 0x0C && !s->ak_dead && !s->mpu_dead && (s->mpu[0x37] & 0x02) && !(s->mpu[0x6A] & 0x20))
        return s->ak;
    if (addr == 0x76 && !s->bmp_dead)
        return s->bmp;
    return NULL;
}

static int bus_read(void *ctx, uint8_t addr, uint8_t reg, uint8_t *data, uint32_t len)
{
    const uint8_t *d = device(ctx, addr);
    if (d == NULL || reg + len > 256)
        return RB_MAG_ERR_BUS;
    memcpy(data, d + reg, len);
    return RB_MAG_OK;
}

static int bus_write(void *ctx, uint8_t addr, uint8_t reg, const uint8_t *data, uint32_t len)
{
    rs_sim_t *s = ctx;
    uint8_t *d = device(s, addr);
    if (d == NULL || reg + len > 256)
        return RB_MAG_ERR_BUS;
    if (len > 0 && d == s->mpu && reg == 0x6B && (data[0] & 0x80))
        reset_mpu(s);
    else if (len > 0 && d == s->bmp && reg == 0xE0 && data[0] == 0xB6)
        reset_bmp(s);
    else if (len > 0)
        memcpy(d + reg, data, len);
    return RB_MAG_OK;
}

static int bus_receive(void *ctx, uint8_t addr, uint8_t *data, uint32_t len)
{
    const rs_sim_t *s = ctx;
    if (addr != 0x28 || !s->pitot || len > sizeof(s->pitot_frame))
        return RB_MAG_ERR_BUS;
    memcpy(data, s->pitot_frame, len);
    return RB_MAG_OK;
}

static int bus_ping(void *ctx, uint8_t addr)
{
    const rs_sim_t *s = ctx;
    return device(ctx, addr) != NULL || (addr == 0x28 && s->pitot) ? RB_MAG_OK : RB_MAG_NO_DATA;
}

static void bus_delay(void *ctx, uint32_t ms)
{
    /* The chips go on measuring, with the registers just written */
    rs_sim_t *s = ctx;
    (void)ms;
    rs_sim_set_time(s, s->t);
}

void rs_sim_init(rs_sim_t *s, rs_sim_motion_t motion)
{
    memset(s, 0, sizeof(*s));
    s->motion = motion ? motion : rs_sim_demo;
    s->noise = 1;
    s->ak[0x00] = 0x48;
    s->ak[0x10] = s->ak[0x11] = s->ak[0x12] = 128; /* sensitivity adjustment 1 */
    reset_mpu(s);
    reset_bmp(s);
    s->bus = (rb_mag_bus_t){.read = bus_read, .write = bus_write, .delay_ms = bus_delay, .ctx = s, .receive = bus_receive,
                            .ping = bus_ping};
    rs_sim_set_time(s, 0.0);
}
