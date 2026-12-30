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
 * rs_sim_flight.c - see rs_sim_flight.h.
 */
#include "rs_sim_flight.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "rs_nmea.h"

#define PI 3.14159265358979323846
#define D2R (PI / 180.0)
#define G 9.81
#define FT 0.3048

#define HOME_LAT 45.5
#define HOME_LON 9.0
#define FIELD_FT 500.0f
#define ROLL_IN_S 8.0 /* from wings level to the bank of a turn, and back */
#define LIFT_KMH 90.0f /* below it the wheels carry the aircraft: no bank, no pitch */
#define FLY_KMH 120.0f

/* A left-hand circuit from a runway to the north. Speed and altitude go smoothly from the
 * end of one leg to the end of the next; a turn is coordinated. */
static const struct
{
    float seconds, kmh, ft, turn, power;
} legs[] = {
    {20, 0, 500, 0, 0},         /* parked facing north: the gyro calibration */
    {8, 0, 500, 90, 0.25f},     /* a compass swing on the spot, for MAGSWING and MAGCAL,LEVEL */
    {10, 0, 500, 0, 0.25f},     /* held on east */
    {8, 0, 500, 90, 0.25f},
    {10, 0, 500, 0, 0.25f},     /* south */
    {8, 0, 500, 90, 0.25f},
    {10, 0, 500, 0, 0.25f},     /* west */
    {8, 0, 500, 90, 0.25f},
    {15, 0, 500, 0, 0.5f},      /* run-up */
    {12, 20, 500, 0, 0.3f},     /* taxi */
    {10, 20, 500, 0, 0.3f},
    {12, 0, 500, 0, 0.25f},
    {22, 110, 500, 0, 1},       /* take-off */
    {14, 130, 650, 0, 1},
    {62.35f, 150, 1500, 0, 0.9f}, /* climb */
    {22, 150, 1700, -90, 0.9f}, /* crosswind */
    {15, 160, 1900, 0, 0.9f},
    {23, 170, 2150, -90, 0.9f}, /* downwind */
    {20, 180, 2500, 0, 0.9f},
    {70, 180, 2500, 360, 0.7f}, /* a full turn each way: MAGCAL,START needs both */
    {15, 180, 2500, 0, 0.65f},
    {70, 180, 2500, -360, 0.7f},
    {15, 180, 2500, 0, 0.65f},
    {60, 170, 1500, 0, 0.35f},  /* descent */
    {23, 150, 1400, -90, 0.4f}, /* base */
    {17.9f, 140, 1200, 0, 0.4f},
    {22, 130, 1000, -90, 0.4f},  /* final */
    {72.6f, 115, 520, 0, 0.35f},
    {6, 100, 500, 0, 0.25f},    /* touchdown */
    {20, 20, 500, 0, 0.25f},
    {10, 20, 500, 0, 0.25f},
    {12, 0, 500, 0, 0.25f},
    {15, 0, 500, 0, 0},         /* parked, engine stopped */
};
#define LEGS (int)(sizeof(legs) / sizeof(legs[0]))

/* 0 to 1 with no jump in the rate */
static double smooth(double u)
{
    u = fmax(0, fmin(1, u));
    return u * u * (3 - 2 * u);
}

/* Its integral */
static double smooth_area(double u)
{
    return u * u * u - u * u * u * u / 2;
}

double rs_sim_circuit_seconds(void)
{
    double sum = 0;
    for (int k = 0; k < LEGS; k++)
        sum += legs[k].seconds;
    return sum;
}

/* The leg at that time, and the time in it */
static int leg_at(double *t)
{
    *t = fmod(fmax(0, *t), rs_sim_circuit_seconds());
    int k = 0;
    while (k < LEGS - 1 && *t >= legs[k].seconds)
        *t -= legs[k++].seconds;
    return k;
}

float rs_sim_circuit_power(double t)
{
    return legs[leg_at(&t)].power;
}

void rs_sim_circuit(double t, rs_sim_truth_t *truth)
{
    int k = leg_at(&t);
    double T = legs[k].seconds, part = smooth(t / T);
    double kmh0 = k > 0 ? legs[k - 1].kmh : 0, ft0 = k > 0 ? legs[k - 1].ft : FIELD_FT;
    double v = (kmh0 + (legs[k].kmh - kmh0) * part) / 3.6;
    double climb = (legs[k].ft - ft0) * FT * 6 * (t / T) * (1 - t / T) / T; /* m/s */

    double heading = 0, rate = 0; /* degrees, deg/s */
    for (int i = 0; i < k; i++)
        heading += legs[i].turn;
    if (legs[k].turn != 0)
    {
        double in = fmin(ROLL_IN_S, T / 2), most = legs[k].turn / (T - in), left = T - t;
        rate = most * smooth(fmin(t, left) / in);
        heading += t < in      ? most * in * smooth_area(t / in)
                   : left < in ? legs[k].turn - most * in * smooth_area(left / in)
                               : most * (t - in / 2);
    }
    double air = smooth((v * 3.6 - LIFT_KMH) / (FLY_KMH - LIFT_KMH));
    /* Angle of attack: 2 degrees at 180 km/h */
    double alpha = air > 0 ? 2.0 * (50.0 * 50.0) / (v * v) : 0;
    truth->roll = (float)(air * atan(v * rate * D2R / G) / D2R);
    truth->pitch = (float)(air > 0 ? air * (asin(climb / v) / D2R + alpha) : 0);
    truth->heading = (float)fmod(heading + 720.0, 360.0);
    truth->altitude_ft = (float)(ft0 + (legs[k].ft - ft0) * part);
    truth->speed_kmh = (float)(v * 3.6);
}

/* ---- GNSS receiver ------------------------------------------------------------- */

static void receiver_says(rs_sim_flight_t *f, const char *body)
{
    char line[100];
    int n = snprintf(line, sizeof(line), "%s*%02X\r\n", body, rs_nmea_checksum(body));
    rs_node_receive_gps(&f->node, line, n, f->now_us);
}

/* ddmm.mmmmm, or dddmm.mmmmm */
static void angle(char *buf, size_t size, double degrees, int width)
{
    long units = lrint(fabs(degrees) * 6000000.0); /* so that no minute reads 60 */
    snprintf(buf, size, "%0*ld%02ld.%05ld", width, units / 6000000, units / 100000 % 60, units % 100000);
}

static void send_fix(rs_sim_flight_t *f, bool all)
{
    if (rs_node_gps_baud(&f->node, f->now_us) != RS_SIM_GPS_BAUD)
        return; /* unreadable, or the port is off */
    static const char *const view[] = {
        "$GPGSV,3,1,10,02,68,121,44,05,41,065,42,07,33,310,40,09,22,187,37",
        "$GPGSV,3,2,10,13,55,248,45,15,17,042,34,20,48,142,43,24,12,275,31",
        "$GPGSV,3,3,10,29,61,015,46,30,08,335,",
    };
    const rs_sim_truth_t *p = &f->fix.truth;
    bool fix = f->fix.t >= RS_SIM_GPS_START_S;
    long cs = lrint(fmod(f->fix.t, 86400.0) * 100.0) % 8640000;
    char utc[16], lat[16], lon[16], body[96], track[16] = "";
    snprintf(utc, sizeof(utc), "%02ld%02ld%02ld.%02ld", cs / 360000, cs / 6000 % 60, cs / 100 % 60, cs % 100);
    if (fix)
    {
        angle(lat, sizeof(lat), HOME_LAT + f->fix.north_m / 111320.0, 2);
        angle(lon, sizeof(lon), HOME_LON + f->fix.east_m / (111320.0 * cos(HOME_LAT * D2R)), 3);
        if (p->speed_kmh > 3.0f)
            snprintf(track, sizeof(track), "%.2f", p->heading >= 359.995f ? 0.0 : p->heading);
        snprintf(body, sizeof(body), "$GNRMC,%s,A,%s,N,%s,E,%.3f,%s,191226,,,A", utc, lat, lon, p->speed_kmh / 1.852, track);
    }
    else
        snprintf(body, sizeof(body), "$GNRMC,%s,V,,,,,,,191226,,,N", utc);
    receiver_says(f, body);
    if (!all)
        return;
    if (fix)
        snprintf(body, sizeof(body), "$GNGGA,%s,%s,N,%s,E,1,09,0.92,%.1f,M,47.0,M,,", utc, lat, lon, p->altitude_ft * FT);
    else
        snprintf(body, sizeof(body), "$GNGGA,%s,,,,,0,00,99.99,,,,,,", utc);
    receiver_says(f, body);
    receiver_says(f, fix ? "$GNGSA,A,3,02,05,07,09,13,15,20,24,29,,,,1.70,0.92,1.43"
                         : "$GNGSA,A,1,,,,,,,,,,,,,99.99,99.99,99.99");
    for (int k = 0; k < 3; k++)
        receiver_says(f, view[k]);
}

/* Five fixes a second, the sentences 0.1 s after each: with one, as many receivers send, the
 * roll of the node lags by 10 degrees when a turn starts. The rest once a second. */
static void step_receiver(rs_sim_flight_t *f, double t)
{
    uint32_t k = f->loops % 4;
    if (k == 0)
    {
        f->fix.t = t;
        rs_sim_circuit(t, &f->fix.truth);
        f->fix.north_m = f->north_m;
        f->fix.east_m = f->east_m;
    }
    else if (k == 2)
        send_fix(f, f->loops % 20 == 2);
}

/* ---- Position and engine -------------------------------------------------------- */

static float lag(float value, float target, double dt, double tau)
{
    return (float)(target + (value - target) * exp(-dt / tau));
}

static void step_world(rs_sim_flight_t *f, double t)
{
    double dt = t - f->last_s, lap = rs_sim_circuit_seconds();
    rs_sim_truth_t p;
    rs_sim_circuit(t - dt / 2, &p);
    f->north_m += p.speed_kmh / 3.6 * cos(p.heading * D2R) * dt;
    f->east_m += p.speed_kmh / 3.6 * sin(p.heading * D2R) * dt;
    if (floor(t / lap) != floor(f->last_s / lap))
        f->north_m = f->east_m = 0; /* it ends a few metres from where it started: no drift over the hours */

    float power = rs_sim_circuit_power(t), oat = 15.0f - 0.00198f * p.altitude_ft;
    f->egt = lag(f->egt, power > 0 ? 430 + 330 * power : oat, dt, 8);
    f->cht = lag(f->cht, power > 0 ? 80 + 105 * power : oat, dt, 60);
    for (int k = 0; k < 4; k++)
    {
        /* The cylinders differ in proportion, so that a cold engine is equally cold */
        f->probes.celsius[RS_EMS_EGT1 + k] = oat + (f->egt - oat) * (1 + 0.02f * (float)k);
        f->probes.celsius[RS_EMS_CHT1 + k] = oat + (f->cht - oat) * (1 + 0.04f * (float)k);
    }
    f->probes.celsius[RS_EMS_OAT] = oat;
    f->last_s = t;
}

/* ---- The keys ------------------------------------------------------------------- */

uint8_t rs_sim_contacts(int64_t ms)
{
    int64_t at = ms % RS_SIM_KEYS_EVERY_MS - RS_SIM_KEYS_FROM_MS;
    int key = (int)(at / RS_SIM_KEY_MS), t = (int)(at % RS_SIM_KEY_MS);
    if (at < 0 || key >= RS_KEYS)
        return 0;
    if (key >= RS_KEY_PUSH) /* closed for 0.15 s */
    {
        bool closed = t < 150, bounce = t < 4 || (t >= 150 && t < 154);
        return (bounce ? t % 2 == 0 : closed) ? (uint8_t)(1u << (RS_CONTACT_PUSH + key - RS_KEY_PUSH)) : 0;
    }
    /* A click: a whole cycle, 20 ms for each quarter. To the right contact A closes first */
    const uint8_t a = 1u << RS_CONTACT_KNOB_A, b = 1u << RS_CONTACT_KNOB_B;
    const uint8_t first = key == RS_KEY_DOWN ? a : b;
    const uint8_t phase[] = {0, first, a | b, (a | b) ^ first, 0};
    int quarter = t / 20;
    if (quarter >= 4)
        return 0;
    return phase[t % 20 < 4 && t % 2 == 1 ? quarter : quarter + 1];
}

static bool all_read(void *ctx)
{
    rs_sim_flight_t *f = ctx;
    return f->cfg.all_read == NULL || f->cfg.all_read(f->cfg.ctx);
}

static void discard(void *ctx)
{
    rs_sim_flight_t *f = ctx;
    if (f->cfg.discard != NULL)
        f->cfg.discard(f->cfg.ctx);
}

/* Every millisecond since the last loop, as the timer of a knob node */
static void step_keys(rs_sim_flight_t *f)
{
    rs_knob_node_step(&f->keys, f->now_us);
    int64_t now_ms = f->now_us / 1000;
    if (now_ms - f->contacts_ms > 1000)
        f->contacts_ms = now_ms - 1000;
    while (f->contacts_ms < now_ms)
    {
        int64_t ms = ++f->contacts_ms;
        rs_key_t keys[RS_KNOB_KEYS_MAX];
        int n = rs_knob_sample(&f->knob, rs_sim_contacts(ms), (uint32_t)ms, keys);
        for (int k = 0; k < n; k++)
            rs_knob_node_key(&f->keys, keys[k], ms * 1000, f->now_us);
    }
}

/* ---- The three nodes on one line ------------------------------------------------ */

/* One unit, so one hello: the sensor node's, with the groups of both */
static void node_send(void *ctx, const char *sentence, int len)
{
    rs_sim_flight_t *f = ctx;
    char buf[RS_SENTENCE_MAX];
    if (strncmp(sentence, "$RBDSP,", 7) == 0)
    {
        len = rs_sentence_hello(buf, sizeof(buf), &f->cfg.id, f->cfg.serial, (uint32_t)(f->now_us / 1000000),
                                RS_CMD_GROUPS_SENSOR | RS_CMD_GROUP_GPSPORT | RS_CMD_GROUPS_EMS);
        sentence = buf;
    }
    if (len > 0)
        f->cfg.send(f->cfg.ctx, sentence, len);
}

/* Of the engine node and the knob node */
static void other_send(void *ctx, const char *sentence, int len)
{
    rs_sim_flight_t *f = ctx;
    if (strncmp(sentence, "$RBDSP,", 7) != 0)
        f->cfg.send(f->cfg.ctx, sentence, len);
}

static void on_log(void *ctx, rs_level_t level, const char *component, const char *text)
{
    rs_sim_flight_t *f = ctx;
    if (f->cfg.log != NULL)
        f->cfg.log(f->cfg.ctx, level, component, text);
}

/* A new unit has a heading at once, as an installed one. RESET,ALL and MAGCAL,RESET are
 * stored, so after them it has none until it is calibrated. */
static bool load_or_calibrated(void *ctx, void *data, size_t size)
{
    rs_sim_flight_t *f = ctx;
    if (f->cfg.storage.load(f->cfg.storage.ctx, data, size))
        return true;
    rs_settings_t s;
    if (size != sizeof(s))
        return false;
    rs_settings_defaults(&s);
    for (int k = 0; k < 3; k++)
    {
        s.cal.offset[k] = rs_sim_hard_iron[k];
        s.cal.scale[k] = rs_sim_half_axis[k];
    }
    s.cal.valid = true;
    memcpy(data, &s, sizeof(s));
    return true;
}

static bool save(void *ctx, const void *data, size_t size)
{
    rs_sim_flight_t *f = ctx;
    return f->cfg.storage.save(f->cfg.storage.ctx, data, size);
}

void rs_sim_flight_init(rs_sim_flight_t *f, const rs_sim_flight_config_t *cfg)
{
    memset(f, 0, sizeof(*f));
    f->cfg = *cfg;
    f->egt = f->cht = 14.0f;
    rs_sim_init(&f->sensors, rs_sim_circuit);
    f->sensors.pitot = true;
    f->sensors.pitot_zero_pa = 20.0f;
    rs_sim_tc_init(&f->probes);
    const rs_node_config_t node = {
        .gnss = RS_GNSS_UART, /* as in the aircraft: without a fix no roll and pitch */
        .bus = &f->sensors.bus,
        .storage = {load_or_calibrated, save, f},
        .send = node_send,
        .log = on_log,
        .ctx = f,
        .imu_axes = {1, 2, 3},
        .serial = cfg->serial,
        .id = cfg->id,
    };
    rs_node_init(&f->node, &node);
    const rs_ems_config_t ems = {
        .spi = f->probes.bus,
        .fitted = (1u << RS_EMS_PROBES) - 1,
        .send = other_send,
        .log = on_log,
        .ctx = f,
        .storage = cfg->ems_storage,
        .serial = cfg->serial,
        .id = cfg->id,
    };
    rs_ems_init(&f->ems, &ems);
    const rs_knob_node_config_t keys = {
        .send = other_send,
        .all_read = all_read,
        .discard = discard,
        .ctx = f,
        .serial_number = cfg->serial,
        .id = cfg->id,
    };
    rs_knob_init(&f->knob, false);
    rs_knob_node_init(&f->keys, &keys);
}

void rs_sim_flight_step(rs_sim_flight_t *f, int64_t now_us)
{
    double t = (double)now_us / 1e6;
    f->now_us = now_us;
    if (f->loops % RS_HELLO_EVERY == 1) /* again and again: who connects later must see it too */
        on_log(f, RS_WARNING, "SYS", "SIMULATED FLIGHT, NOT FOR FLIGHT");
    step_keys(f);
    step_world(f, t);
    step_receiver(f, t);
    rs_sim_set_time(&f->sensors, t);
    rs_node_step(&f->node, now_us);
    rs_ems_step(&f->ems, now_us);
    f->loops++;
}

void rs_sim_flight_receive(rs_sim_flight_t *f, const char *data, int len)
{
    rs_node_receive(&f->node, data, len);
    rs_ems_receive(&f->ems, data, len);
}
