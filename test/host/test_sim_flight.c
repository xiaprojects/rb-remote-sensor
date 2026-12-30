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
 * test_sim_flight.c - the simulated flight of RB-11-C3-SIM-BENCH: what it sends agrees with
 * the flight, and it obeys every command of docs/protocol.md.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fixture_lines.h"
#include "rs_nmea.h"
#include "rs_sim_flight.h"
#include "unity.h"

#define SERIAL "F412FA9C1E20"

static rs_sim_flight_t f;
static int64_t now_us;
static unsigned char stored[2][512];
static bool have[2];
static int att_n, air_n, cyl_n, ems_n, hello_n, rmc_n, gnss_n;
static char last[5][24][FIXTURE_FIELD_MAX]; /* the fields of the last $RBATT, $RBAIR, $RBCYL, $RBEMS, RMC */
enum { ATT, AIR, CYL, EMS, RMC };
static char hello[RS_SENTENCE_MAX];
static char said[1 << 16];
static char keys[4096]; /* "UP DOWN " */
static double key_s[1000];
static int key_n;

static float num(int sentence, int field) { return (float)atof(last[sentence][field]); }
static bool has(int sentence, int field) { return last[sentence][field][0] != '\0'; }

static void take(int which, const char *s, int fields, int *count)
{
    memset(last[which], 0, sizeof(last[which]));
    TEST_ASSERT_EQUAL_INT_MESSAGE(fields, fixture_fields(s, last[which], 24), s);
    (*count)++;
}

static void on_send(void *ctx, const char *s, int len)
{
    (void)ctx;
    TEST_ASSERT_EQUAL_INT((int)strlen(s), len);
    char line[RS_SENTENCE_MAX];
    snprintf(line, sizeof(line), "%.*s", len - 2, s);
    TEST_ASSERT_TRUE_MESSAGE(rs_nmea_valid(line), s);
    if (strncmp(s, "$RBATT,", 7) == 0)
        take(ATT, s, 19, &att_n);
    else if (strncmp(s, "$RBAIR,", 7) == 0)
        take(AIR, s, 8, &air_n);
    else if (strncmp(s, "$RBCYL,", 7) == 0)
        take(CYL, s, 9, &cyl_n);
    else if (strncmp(s, "$RBEMS,", 7) == 0)
        take(EMS, s, 11, &ems_n);
    else if (strncmp(s, "$RBDSP,", 7) == 0)
    {
        hello_n++;
        strcpy(hello, s);
    }
    else if (strncmp(s, "$RBCMD,NAV,,", 12) == 0)
    {
        TEST_ASSERT_TRUE(key_n < 1000);
        key_s[key_n++] = now_us / 1e6;
        size_t used = strlen(keys);
        snprintf(keys + used, sizeof(keys) - used, "%.*s ", (int)strcspn(s + 12, "*"), s + 12);
    }
    else
    {
        TEST_ASSERT_EQUAL_INT_MESSAGE(0, strncmp(s, "$G", 2), s);
        TEST_ASSERT_TRUE_MESSAGE(len <= 82, s);
        gnss_n++;
        if (strncmp(s, "$GNRMC,", 7) == 0)
            take(RMC, s, 13, &rmc_n);
    }
}

static void on_log(void *ctx, rs_level_t level, const char *component, const char *text)
{
    (void)ctx;
    size_t used = strlen(said);
    snprintf(said + used, sizeof(said) - used, "%d,%s,%s\n", (int)level, component, text);
    if (getenv("RS_TEST_VERBOSE"))
        printf("%8.2f %d %s: %s\n", now_us / 1e6, (int)level, component, text);
}

static bool mem_load(void *ctx, void *d, size_t n)
{
    int k = *(int *)ctx;
    if (have[k])
        memcpy(d, stored[k], n);
    return have[k];
}
static bool mem_save(void *ctx, const void *d, size_t n)
{
    int k = *(int *)ctx;
    TEST_ASSERT_TRUE(n <= sizeof(stored[k]));
    memcpy(stored[k], d, n);
    return have[k] = true;
}

static void boot(void)
{
    static int key[2] = {0, 1};
    const rs_sim_flight_config_t cfg = {
        .send = on_send,
        .log = on_log,
        .storage = {mem_load, mem_save, &key[0]},
        .ems_storage = {mem_load, mem_save, &key[1]},
        .serial = SERIAL,
        .id = {.version = "1.0", .image = "RB-11-C3-SIM-BENCH", .chip = "esp32c3", .reset_reason = 1},
    };
    now_us = 0;
    rs_sim_flight_init(&f, &cfg);
}

static void run(double seconds)
{
    for (int i = 0; i < (int)lrint(seconds * 20); i++)
    {
        now_us += 50000;
        rs_sim_flight_step(&f, now_us);
    }
}
static void run_to(double t) { run(t - now_us / 1e6); }

static void command(const char *text)
{
    char body[100], line[110];
    snprintf(body, sizeof(body), "$RBCMD,%s", text);
    int n = snprintf(line, sizeof(line), "%s*%02X\r\n", body, rs_nmea_checksum(body));
    said[0] = '\0';
    rs_sim_flight_receive(&f, line, n);
    TEST_ASSERT_NOT_NULL_MESSAGE(strstr(said, body), "not confirmed");
}

void setUp(void)
{
    have[0] = have[1] = false;
    att_n = air_n = cyl_n = ems_n = hello_n = rmc_n = gnss_n = 0;
    said[0] = hello[0] = keys[0] = '\0';
    key_n = 0;
    memset(last, 0, sizeof(last));
    boot();
}
void tearDown(void) {}

static float diff(float a, float b) { return remainderf(a - b, 360.0f); }

/* The legs, by the flight itself: the first moment it is so */
static double when(bool (*so)(const rs_sim_truth_t *), double from)
{
    rs_sim_truth_t p;
    for (double t = from; t < from + rs_sim_circuit_seconds(); t += 0.1)
    {
        rs_sim_circuit(t, &p);
        if (so(&p))
            return t;
    }
    TEST_FAIL_MESSAGE("never");
    return 0;
}
static bool airborne(const rs_sim_truth_t *p) { return p->altitude_ft > 600; }
static bool landed(const rs_sim_truth_t *p) { return p->altitude_ft < 500.5f; }
static bool banked_right(const rs_sim_truth_t *p) { return p->roll > 20; }
static bool level_cruise(const rs_sim_truth_t *p) { return p->altitude_ft > 2499.9f && fabsf(p->roll) < 0.1f; }

static void test_circuit_is_smooth_and_closes(void)
{
    double lap = rs_sim_circuit_seconds(), north = 0, east = 0;
    rs_sim_truth_t a, b;
    rs_sim_circuit(0, &a);
    for (double t = 0.01; t <= lap + 0.005; t += 0.01, a = b)
    {
        rs_sim_circuit(t, &b);
        TEST_ASSERT_TRUE(fabsf(b.roll - a.roll) < 0.2f && fabsf(b.pitch - a.pitch) < 0.1f);
        TEST_ASSERT_TRUE(fabsf(diff(b.heading, a.heading)) < 0.25f && fabsf(b.altitude_ft - a.altitude_ft) < 0.4f);
        TEST_ASSERT_TRUE(fabsf(b.speed_kmh - a.speed_kmh) < 0.15f);
        TEST_ASSERT_TRUE(fabsf(b.roll) < 30 && fabsf(b.pitch) < 16);
        if (b.speed_kmh < 90)
            TEST_ASSERT_TRUE(b.roll == 0 && b.pitch == 0 && fabsf(b.altitude_ft - 500) < 0.01f);
        north += b.speed_kmh / 3.6 * cos(b.heading * M_PI / 180) * 0.01;
        east += b.speed_kmh / 3.6 * sin(b.heading * M_PI / 180) * 0.01;
    }
    TEST_ASSERT_TRUE_MESSAGE(hypot(north, east) < 30, "it lands where it took off");
}

/* Two laps, so the join between them too */
static void test_sentences_agree_with_the_flight(void)
{
    float roll = 0, pitch = 0, ground_pitch = 0, compass = 0, alt = 0, g = 0, ias = 0;
    run(30);
    TEST_ASSERT_TRUE(has(ATT, 1) && has(ATT, 16));
    att_n = air_n = cyl_n = ems_n = rmc_n = gnss_n = hello_n = 0;
    double lap = rs_sim_circuit_seconds();
    int seconds = (int)(2 * lap);
    float most_g = 0, egt = 0;
    for (int i = 0; i < seconds * 10; i++)
    {
        run(0.1);
        rs_sim_truth_t p;
        TEST_ASSERT_TRUE_MESSAGE(has(ATT, 1) && has(ATT, 16), "roll, pitch and compass all the time");
        rs_sim_circuit(now_us / 1e6 - 0.45, &p); /* the output filters lag */
        roll = fmaxf(roll, fabsf(num(ATT, 1) - p.roll));
        /* Under 10 km/h the node does not take the acceleration off: starting to roll is a pitch up */
        float *worst = p.speed_kmh < 100 ? &ground_pitch : &pitch;
        *worst = fmaxf(*worst, fabsf(num(ATT, 2) - p.pitch));
        compass = fmaxf(compass, fabsf(diff(num(ATT, 16), p.heading)));
        g = fmaxf(g, fabsf(num(ATT, 4) - 1 / cosf(p.roll * (float)M_PI / 180)));
        most_g = fmaxf(most_g, num(ATT, 4));
        egt = fmaxf(egt, num(CYL, 5));
        rs_sim_circuit(now_us / 1e6 - 0.25, &p);
        alt = fmaxf(alt, fabsf(rs_pressure_altitude_ft(num(AIR, 1) * 3386.39f) - p.altitude_ft));
        if (p.speed_kmh > 60)
            ias = fmaxf(ias, fabsf(num(AIR, 5) - p.speed_kmh));
    }
    if (getenv("RS_TEST_VERBOSE"))
        printf("worst: roll %.2f pitch %.2f (rolling %.2f) compass %.2f g %.3f altitude %.1f ias %.1f; most g %.2f\n", roll, pitch, ground_pitch, compass, g,
               alt, ias, most_g);
    TEST_ASSERT_TRUE(roll < 2 && pitch < 3 && ground_pitch < 9 && compass < 8);
    TEST_ASSERT_TRUE(g < 0.1f && most_g > 1.1f && alt < 15 && ias < 10);
    TEST_ASSERT_TRUE(egt > 700);
    TEST_ASSERT_INT_WITHIN(1, seconds * 10, att_n);
    TEST_ASSERT_INT_WITHIN(1, seconds * 2, air_n);
    TEST_ASSERT_INT_WITHIN(1, seconds, cyl_n);
    TEST_ASSERT_INT_WITHIN(1, seconds, ems_n);
    TEST_ASSERT_INT_WITHIN(2, seconds * 5, rmc_n);
    TEST_ASSERT_INT_WITHIN(12, seconds * 10, gnss_n);
    TEST_ASSERT_INT_WITHIN(1, seconds / 10, hello_n);
}

static void test_hello_names_one_unit_with_both_groups(void)
{
    run(0.05);
    TEST_ASSERT_EQUAL_INT(1, hello_n);
    TEST_ASSERT_NOT_NULL_MESSAGE(strstr(hello, ",1,3BF0,esp32c3,RB-11-C3-SIM-BENCH*"), hello);
    TEST_ASSERT_NOT_NULL(strstr(hello, SERIAL));
    run(1);
    TEST_ASSERT_NOT_NULL(strstr(said, "1,SYS,SIMULATED FLIGHT, NOT FOR FLIGHT"));
}

/* All seven, once a minute, through the real decoder with a bounce on every contact.
 * Covers: RBP-015-10, RBP-015-12 */
static void test_presses_every_key_once_a_minute(void)
{
    run(29.9);
    TEST_ASSERT_EQUAL_STRING("", keys);
    run_to(60);
    TEST_ASSERT_EQUAL_STRING("UP DOWN PUSH A B C D ", keys);
    for (int k = 0; k < RS_KEYS; k++)
        TEST_ASSERT_FLOAT_WITHIN(0.15f, 30 + 2 * k, key_s[k]);
    run_to(120);
    TEST_ASSERT_EQUAL_STRING("UP DOWN PUSH A B C D UP DOWN PUSH A B C D ", keys);
}

static int thrown_away;
static bool never_read(void *ctx) { (void)ctx; return false; }
static void count_discard(void *ctx) { (void)ctx; thrown_away++; }

/* Covers: RBP-015-14 */
static void test_unread_port_is_emptied(void)
{
    run(10); /* no port to ask: nothing to throw away */
    thrown_away = 0;
    f.cfg.all_read = never_read;
    f.cfg.discard = count_discard;
    run(0.2);
    TEST_ASSERT_EQUAL_INT(0, thrown_away);
    run(0.05); /* 250 ms at most, with loops of 50 */
    TEST_ASSERT_EQUAL_INT(1, thrown_away);
}

static void test_receiver_finds_its_fix_and_moves(void)
{
    run(3);
    TEST_ASSERT_EQUAL_STRING("V", last[RMC][2]);
    TEST_ASSERT_FALSE(has(ATT, 1));
    run(4);
    TEST_ASSERT_EQUAL_STRING("A", last[RMC][2]);
    TEST_ASSERT_EQUAL_STRING("4530.00000", last[RMC][3]);
    TEST_ASSERT_EQUAL_STRING("00900.00000", last[RMC][5]);
    run_to(when(level_cruise, 0));
    TEST_ASSERT_FLOAT_WITHIN(0.6f, 180 / 1.852f, num(RMC, 7));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 180, num(RMC, 8));
    TEST_ASSERT_TRUE(num(RMC, 5) < 859.9f); /* west of the runway */
}

static void test_attitude_commands(void)
{
    run(30);
    command("ATTRATE,5");
    att_n = 0;
    run(10);
    TEST_ASSERT_INT_WITHIN(1, 50, att_n);
    command("ATTRATE,10");
    command("GPSCOMP,0");
    run(1);
    TEST_ASSERT_TRUE(!has(ATT, 1) && has(ATT, 4));
    command("GPSCOMP,1");
    run(11);
    TEST_ASSERT_TRUE(has(ATT, 1));
    command("PANEL,5,0,0");
    run(8);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 5, fabsf(num(ATT, 1)));
    command("PANEL,0,0,0");
    command("FILT,3,10,0");
    TEST_ASSERT_EQUAL_FLOAT(0, f.node.ahrs.filter_out);
    boot(); /* on the ground again */
    run(15);
    command("CAGE");
    TEST_ASSERT_TRUE(f.node.ahrs.calibrating);
    run(5);
    TEST_ASSERT_FALSE(f.node.ahrs.calibrating);
}

static void test_air_and_receiver_commands(void)
{
    run(15);
    float before = num(AIR, 1);
    command("BAROADJ,100");
    run(8);
    TEST_ASSERT_FLOAT_WITHIN(0.003f, before + 0.02953f, num(AIR, 1));
    command("IASFILT,5");
    TEST_ASSERT_EQUAL_FLOAT(1 / 6.0f, f.node.ias.filter_alpha);
    TEST_ASSERT_FLOAT_WITHIN(1, 20, f.node.ias.zero_offset_pa);
    f.sensors.pitot_zero_pa = 60; /* it drifted */
    run(3);
    TEST_ASSERT_TRUE(num(AIR, 5) > 20);
    command("IASZERO");
    run(5);
    TEST_ASSERT_EQUAL_FLOAT(0, num(AIR, 5));
    command("GPSBAUD,0");
    gnss_n = 0;
    run(5);
    TEST_ASSERT_EQUAL_INT(0, gnss_n);
    TEST_ASSERT_FALSE(has(ATT, 1));
    command("GPSBAUD,38400"); /* not its rate: the node searches for the right one */
    run(40);
    TEST_ASSERT_TRUE(gnss_n > 0 && has(ATT, 1));
}

static void test_compass_settings(void)
{
    run(30);
    command("MAGOFS,20");
    run(3);
    TEST_ASSERT_FLOAT_WITHIN(3, diff(20 + f.node.compass.compass.heading, 20), num(ATT, 16));
    TEST_ASSERT_EQUAL_FLOAT(20, f.node.settings.heading_offset);
    command("MAGVAR,3");
    command("MAGDIP,61");
    command("MAGFILT,7");
    TEST_ASSERT_TRUE(f.node.settings.variation_east == 3 && f.node.settings.dip_deg == 61);
    TEST_ASSERT_EQUAL_UINT8(7, f.node.settings.compass_filter);
    command("MAGVAR,0");
    run_to(when(level_cruise, when(banked_right, 0)) + 5); /* between the two full turns */
    command("MAGALIGN");
    TEST_ASSERT_NOT_NULL_MESSAGE(strstr(said, "aligned"), said);
    run(3);
    TEST_ASSERT_FLOAT_WITHIN(4, 0, diff(num(ATT, 16), 180));
    command("MAGMOUNT,3");
    TEST_ASSERT_EQUAL_UINT8(3, f.node.settings.mounting);
}

static void test_reads_and_writes_the_calibration(void)
{
    run(30);
    command("CALIBRATION");
    TEST_ASSERT_NOT_NULL(strstr(said, "0,MAG,CALIBRATION=12.00;-8.00;20.00;48.00;46.00;51.00;0\n"));
    TEST_ASSERT_NOT_NULL(strstr(said, "0,AXIS,CALIBRATION=1;2;3;2;1;-3;0.00;0.00\n"));
    command("MAGCAL,RESET");
    run(1);
    TEST_ASSERT_FALSE(has(ATT, 16));
    boot();
    run(30);
    TEST_ASSERT_FALSE_MESSAGE(has(ATT, 16), "deleted stays deleted");
    command("MAG,CALIBRATION=12.00;-8.00;20.00;48.00;46.00;51.00;0");
    run(1);
    TEST_ASSERT_TRUE(has(ATT, 16));
    command("AXIS,CALIBRATION=1;2;3;2;1;-3;0.00;10.00");
    TEST_ASSERT_EQUAL_FLOAT(10, f.node.settings.heading_offset);
}

/* MAGCAL,START after take-off, or GROUND: done by the two full turns */
static void calibrate(const char *cmd)
{
    boot();
    run_to(when(airborne, 0));
    command("MAGCAL,RESET");
    command(cmd);
    run(2);
    TEST_ASSERT_FALSE(has(ATT, 16));
    run_to(when(landed, now_us / 1e6));
    TEST_ASSERT_TRUE_MESSAGE(has(ATT, 16), cmd);
    TEST_ASSERT_EQUAL_UINT8(0, f.node.settings.cal_level);
    for (int k = 0; k < 3; k++)
        TEST_ASSERT_FLOAT_WITHIN(4.0f, rs_sim_hard_iron[k], f.node.settings.cal.offset[k]);
}
static void test_calibration_in_flight(void)
{
    calibrate("MAGCAL,START");
    calibrate("MAGCAL,GROUND");
}

static void test_calibration_cancelled(void)
{
    run_to(when(banked_right, 0));
    command("MAGCAL,START");
    run(1);
    TEST_ASSERT_FALSE(has(ATT, 16));
    command("MAGCAL,CANCEL");
    run(1);
    TEST_ASSERT_TRUE_MESSAGE(has(ATT, 16), "the old one is back");
}

/* The turn on the spot, then the banks of the flight */
static void test_level_calibration(void)
{
    run(18);
    command("MAGCAL,LEVEL");
    run_to(when(landed, when(airborne, 0)));
    TEST_ASSERT_TRUE(has(ATT, 16));
    TEST_ASSERT_EQUAL_UINT8(1, f.node.settings.cal_level);
    TEST_ASSERT_FLOAT_WITHIN(10, 0, diff(num(ATT, 16), 0));
}

/* Parked on north, then held 10 s on east, south and west */
static void test_swing(void)
{
    run(12);
    command("MAGMOUNT,5"); /* wrong: the swing finds the right one */
    command("MAGSWING,START");
    static const double marks[] = {14, 31, 49, 67};
    for (int k = 0; k < 4; k++)
    {
        run_to(marks[k]);
        command("MAGSWING,MARK");
    }
    run(3);
    TEST_ASSERT_EQUAL_UINT8(RB02_COMPASS_MOUNTING_DEFAULT, f.node.settings.mounting);
    TEST_ASSERT_FLOAT_WITHIN(5, 0, diff(num(ATT, 16), 270));

    boot();
    run(12);
    command("MAGMOUNT,5");
    command("MAGSWING,START");
    for (int k = 0; k < 3; k++)
    {
        run_to(marks[k]);
        command("MAGSWING,MARK");
        run(3);
    }
    command("MAGCAL,ACCEPT"); /* with the points taken */
    TEST_ASSERT_EQUAL_UINT8(RB02_COMPASS_MOUNTING_DEFAULT, f.node.settings.mounting);
}

static void test_engine_and_reset(void)
{
    run_to(when(level_cruise, 0) + 40); /* the power is steady, the temperature too */
    command("TCCAL,EGT1,0.93,10");
    run(2);
    TEST_ASSERT_FLOAT_WITHIN(4, f.probes.celsius[RS_EMS_EGT1] * 0.93f + 10, num(CYL, 5));
    TEST_ASSERT_FLOAT_WITHIN(1.1f, 15 - 1.98f * 2.5f, num(EMS, 6));
    boot();
    TEST_ASSERT_EQUAL_FLOAT(0.93f, f.ems.settings.scale[0]);
    run(30);
    command("RESET,ALL," SERIAL);
    run(1);
    TEST_ASSERT_EQUAL_FLOAT(1, f.ems.settings.scale[0]);
    TEST_ASSERT_FALSE(has(ATT, 16));
    run(12); /* the GPS starts again */
    TEST_ASSERT_TRUE(has(ATT, 1));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_circuit_is_smooth_and_closes);
    RUN_TEST(test_sentences_agree_with_the_flight);
    RUN_TEST(test_hello_names_one_unit_with_both_groups);
    RUN_TEST(test_presses_every_key_once_a_minute);
    RUN_TEST(test_unread_port_is_emptied);
    RUN_TEST(test_receiver_finds_its_fix_and_moves);
    RUN_TEST(test_attitude_commands);
    RUN_TEST(test_air_and_receiver_commands);
    RUN_TEST(test_compass_settings);
    RUN_TEST(test_reads_and_writes_the_calibration);
    RUN_TEST(test_calibration_in_flight);
    RUN_TEST(test_calibration_cancelled);
    RUN_TEST(test_level_calibration);
    RUN_TEST(test_swing);
    RUN_TEST(test_engine_and_reset);
    return UNITY_END();
}
