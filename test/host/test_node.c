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
 * test_node.c - the whole node against the simulated GY-91: the code the firmware runs.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fixture_lines.h"
#include "rs_nmea.h"
#include "rs_config.h"
#include "rs_node.h"
#include "rs_sentence.h"
#include "rs_sim.h"
#include "unity.h"

static rs_sim_t sim;
static rs_node_t node;
static int64_t now_us;
static rs_settings_t stored;
static bool have_stored;
static int saves;

static int att_count, air_count;
static float att[19], air[8]; /* [k]: field k of the last sentence */
static bool att_has[19], air_has[8];

static int hello_count;
static char hello[RS_SENTENCE_MAX]; /* the last one */

static int gnss_count;
static char gnss[8192]; /* what was passed through */

static void split(const char *s, float *v, bool *has, int n)
{
    char f[24][FIXTURE_FIELD_MAX];
    TEST_ASSERT_EQUAL_INT_MESSAGE(n, fixture_fields(s, f, 24), s);
    for (int i = 1; i < n; i++)
    {
        has[i] = f[i][0] != '\0';
        v[i] = (float)atof(f[i]);
    }
}

static void on_send(void *ctx, const char *s, int len)
{
    (void)ctx;
    TEST_ASSERT_EQUAL_INT((int)strlen(s), len);
    TEST_ASSERT_EQUAL_STRING("\r\n", s + len - 2);
    unsigned cs;
    TEST_ASSERT_EQUAL_INT(1, sscanf(strchr(s, '*') + 1, "%2X", &cs));
    TEST_ASSERT_EQUAL_HEX8(rs_nmea_checksum(s), cs);
    if (strncmp(s, "$RBATT,", 7) == 0)
    {
        att_count++;
        split(s, att, att_has, 19);
        TEST_ASSERT_TRUE_MESSAGE(att_has[1] == att_has[2], "one alone: RB-01 rejects the sentence");
        TEST_ASSERT_TRUE(att_has[3]);
    }
    else if (strncmp(s, "$RBDSP,", 7) == 0)
    {
        hello_count++;
        strcpy(hello, s);
    }
    else if (strncmp(s, "$RB", 3) != 0)
    {
        gnss_count++;
        if (strlen(gnss) + strlen(s) < sizeof(gnss))
            strcat(gnss, s);
    }
    else
    {
        TEST_ASSERT_EQUAL_INT(0, strncmp(s, "$RBAIR,", 7));
        air_count++;
        split(s, air, air_has, 8);
    }
}

static char said[8192]; /* what the node logged, a line each */

static void on_log(void *ctx, rs_level_t level, const char *component, const char *line)
{
    (void)ctx;
    if (strncmp(line, "$RBCMD", 6) != 0)
        TEST_ASSERT_TRUE_MESSAGE(strlen(line) <= RS_TEXT_MAX, line); /* else $RBDIA cuts it */
    size_t used = strlen(said);
    snprintf(said + used, sizeof(said) - used, "%d,%s,%s\n", (int)level, component, line);
    if (getenv("RS_TEST_VERBOSE"))
        printf("%8.2f %d %s: %s\n", now_us / 1e6, (int)level, component, line);
}

static bool mem_load(void *ctx, void *d, size_t n)
{
    (void)ctx;
    if (have_stored)
        memcpy(d, &stored, n);
    return have_stored;
}
static bool mem_save(void *ctx, const void *d, size_t n)
{
    (void)ctx;
    memcpy(&stored, d, n);
    saves++;
    return have_stored = true;
}

static rs_gnss_t gnss_from;

static void boot(void)
{
    const rs_node_config_t cfg = {
        .gnss = gnss_from,
        .bus = &sim.bus,
        .storage = {mem_load, mem_save, NULL},
        .send = on_send,
        .log = on_log,
        .imu_axes = {1, 2, 3},
        .serial = "F412FA9C1E20",
        .id = {.version = "1.0", .image = "RB-11-C3-GY91-GNSS-USB", .chip = "esp32c3", .reset_reason = 1},
    };
    rs_node_init(&node, &cfg);
}

static void run(double seconds)
{
    for (int i = 0; i < (int)lrint(seconds * 20); i++)
    {
        now_us += 50000;
        rs_sim_set_time(&sim, now_us / 1e6);
        rs_node_step(&node, now_us);
    }
}

static void command(const char *body)
{
    char line[100];
    int n = snprintf(line, sizeof(line), "%s*%02X\r\n", body, rs_nmea_checksum(body));
    rs_node_receive(&node, line, n);
}

static void motion_still(double t, rs_sim_truth_t *truth)
{
    (void)t;
    *truth = (rs_sim_truth_t){.heading = 45, .altitude_ft = 2000};
}

void setUp(void)
{
    now_us = 0;
    have_stored = false;
    saves = att_count = air_count = gnss_count = hello_count = 0;
    gnss[0] = said[0] = '\0';
    gnss_from = RS_GNSS_BENCH; /* most tests look at roll and pitch without a GPS */
    rs_sim_init(&sim, NULL);
    boot();
}
void tearDown(void) {}

static float diff(float a, float b)
{
    return remainderf(a - b, 360.0f);
}

static void test_silent_until_calibrated_then_follows_the_truth(void)
{
    run(4.9);
    TEST_ASSERT_EQUAL_INT(0, att_count); /* the gyro is still being calibrated */
    run(3);
    TEST_ASSERT_TRUE(att_count > 0);
    TEST_ASSERT_TRUE(air_count > 0);
    run(4);
    att_count = air_count = 0;
    float worst_roll = 0, worst_pitch = 0, worst_turn = 0;
    for (int s = 0; s < 1000; s++) /* 100 s */
    {
        run(0.1);
        rs_sim_truth_t truth, later;
        rs_sim_demo(now_us / 1e6 - 0.45, &truth); /* the output filters lag */
        worst_roll = fmaxf(worst_roll, fabsf(att[1] - truth.roll));
        worst_pitch = fmaxf(worst_pitch, fabsf(att[2] - truth.pitch));
        TEST_ASSERT_FALSE_MESSAGE((att_has[13] && !RS_MAG_BEFORE_CAL) || att_has[16], "no compass before a calibration");
        TEST_ASSERT_FALSE(att_has[10] || att_has[11] || att_has[12] || att_has[17]);
        rs_sim_demo(now_us / 1e6 + 0.05, &later);
        if (s == 350 || s == 850) /* 30 s into each turn: field 18 has settled */
            worst_turn = fmaxf(worst_turn, fabsf(att[18] + (s == 350 ? 10 : -10)));
    }
    TEST_ASSERT_EQUAL_INT(1000, att_count);
    TEST_ASSERT_EQUAL_INT(200, air_count);
    if (getenv("RS_TEST_VERBOSE"))
        printf("worst: roll %.2f pitch %.2f turn rate %.2f\n", worst_roll, worst_pitch, worst_turn);
    TEST_ASSERT_TRUE(worst_roll < 3.0f);
    TEST_ASSERT_TRUE(worst_pitch < 2.0f);
    TEST_ASSERT_TRUE_MESSAGE(worst_turn < 1.5f, "turn rate: negative turning right");
}

static void test_air_data(void)
{
    rs_sim_init(&sim, motion_still);
    boot();
    run(15);
    TEST_ASSERT_FLOAT_WITHIN(0.002f, 27.8210f, air[1]); /* 2000 ft ISA */
    TEST_ASSERT_FLOAT_WITHIN(15.0f, 0.0f, air[4]);
    TEST_ASSERT_FALSE(air_has[2] || air_has[3] || air_has[5] || air_has[6] || air_has[7]);
    command("$RBCMD,BAROADJ,100");
    run(6);
    TEST_ASSERT_FLOAT_WITHIN(0.002f, 27.8210f + 0.02953f, air[1]);
    TEST_ASSERT_FLOAT_WITHIN(15.0f, 0.0f, air[4]);
}

static void test_compass_fields_appear_when_the_calibration_finishes(void)
{
    run(12);
    command("$RBCMD,MAGCAL,GROUND");
    int waited = 0;
    while (!att_has[16] && waited++ < 220)
        run(1);
    if (getenv("RS_TEST_VERBOSE"))
        printf("calibrated after %d s\n", waited);
    TEST_ASSERT_TRUE(att_has[13] && att_has[14] && att_has[15] && att_has[16]);
    TEST_ASSERT_EQUAL_INT(1, saves);
    for (int k = 0; k < 3; k++)
        TEST_ASSERT_FLOAT_WITHIN(2.0f, rs_sim_hard_iron[k], stored.cal.offset[k]);
    float half[3], centre[3];
    const char *told = strstr(said, "0,MAG,half axes ");
    TEST_ASSERT_NOT_NULL(told);
    TEST_ASSERT_EQUAL_INT(6, sscanf(told, "0,MAG,half axes %f %f %f; centre %f %f %f uT", &half[0], &half[1], &half[2],
                                    &centre[0], &centre[1], &centre[2]));
    for (int k = 0; k < 3; k++)
    {
        TEST_ASSERT_FLOAT_WITHIN(0.06f, stored.cal.scale[k], half[k]);
        TEST_ASSERT_FLOAT_WITHIN(0.06f, stored.cal.offset[k], centre[k]);
    }

    float worst = 0;
    for (int s = 0; s < 1000; s++)
    {
        run(0.1);
        rs_sim_truth_t truth;
        rs_sim_demo(now_us / 1e6 - 0.15, &truth);
        TEST_ASSERT_TRUE(att_has[16]);
        worst = fmaxf(worst, fabsf(diff(att[16], truth.heading)));
        TEST_ASSERT_FLOAT_WITHIN(1.0f, 50.0f, sqrtf(att[13] * att[13] + att[14] * att[14] + att[15] * att[15]));
    }
    if (getenv("RS_TEST_VERBOSE"))
        printf("worst heading error %.1f\n", worst);
    TEST_ASSERT_TRUE(worst < 8.0f);

    /* It survives a power cycle */
    rs_sim_init(&sim, motion_still);
    now_us = 0;
    boot();
    run(12);
    TEST_ASSERT_TRUE(att_has[16]);
    TEST_ASSERT_FLOAT_WITHIN(4.0f, 45.0f, att[16]);

    /* Empty while calibrating again; cancelled, the old one is back */
    command("$RBCMD,MAGCAL,GROUND");
    run(1);
    TEST_ASSERT_FALSE(att_has[13] || att_has[16]);
    command("$RBCMD,MAGCAL,CANCEL");
    run(1);
    TEST_ASSERT_TRUE(att_has[16]);
    command("$RBCMD,MAGCAL,RESET");
    run(1);
    TEST_ASSERT_FALSE(att_has[16]);
    TEST_ASSERT_FALSE(stored.cal.valid);
}

/* Turned all ways by hand for two minutes, then still and level on 045 */
static void motion_all_ways(double t, rs_sim_truth_t *truth)
{
    *truth = (rs_sim_truth_t){.heading = 45, .altitude_ft = 500};
    if (t > 12 && t < 132)
    {
        truth->heading = (float)fmod(45 + (t - 12) * 9, 360);
        truth->roll = remainderf((float)(t - 12) * 15, 360);
        truth->pitch = (float)(70 * sin((t - 12) * 0.31));
    }
}

/* RS_MAG_BEFORE_CAL: fields 13-15 with the axis ranges, and never a heading */
static void test_field_before_a_calibration(void)
{
    rs_sim_init(&sim, motion_still); /* no range at all */
    boot();
    for (int s = 0; s < 300; s++)
    {
        run(0.1);
        TEST_ASSERT_FALSE(att_has[13] || att_has[16]);
    }
    rs_sim_init(&sim, motion_all_ways);
    now_us = 0;
    boot();
    bool seen = false;
    for (int s = 0; s < 1600; s++)
    {
        run(0.1);
        TEST_ASSERT_FALSE_MESSAGE(att_has[16], "no heading before a calibration");
        TEST_ASSERT_TRUE(att_has[13] == att_has[14] && att_has[13] == att_has[15]);
        seen = seen || att_has[13];
    }
    TEST_ASSERT_EQUAL_INT(RS_MAG_BEFORE_CAL, seen);
    TEST_ASSERT_EQUAL_INT(RS_MAG_BEFORE_CAL, att_has[13]);
    TEST_ASSERT_EQUAL_INT(RS_MAG_BEFORE_CAL, strstr(said, "axis ranges seen") != NULL);
    TEST_ASSERT_EQUAL_INT(0, saves);
    if (!RS_MAG_BEFORE_CAL)
        return;
    float heading = atan2f(-att[14], att[13]) * 57.29578f;
    if (getenv("RS_TEST_VERBOSE"))
        printf("from the ranges: heading %.1f, field %.2f %.2f %.2f\n", heading, att[13], att[14], att[15]);
    TEST_ASSERT_FLOAT_WITHIN(10.0f, 45.0f, heading);
    TEST_ASSERT_TRUE(att[15] > 0); /* down, in the north */
    command("$RBCMD,MAGCAL,GROUND"); /* starts the ranges again */
    run(1);
    TEST_ASSERT_FALSE(att_has[13]);
}

/* A rejected fit must not look like a finished one, even with an old calibration */
static void test_rejected_calibration_leaves_the_fields_empty(void)
{
    rs_settings_defaults(&stored);
    for (int k = 0; k < 3; k++)
    {
        stored.cal.offset[k] = rs_sim_hard_iron[k];
        stored.cal.scale[k] = rs_sim_half_axis[k];
    }
    stored.cal.valid = true;
    have_stored = true;
    boot();
    run(12);
    TEST_ASSERT_TRUE(att_has[16]);
    command("$RBCMD,MAGCAL,LEVEL"); /* and then turned banked: not a flat turn */
    node.compass.fit = RB02_COMPASS_FIT_RESIDUAL_HIGH;
    node.compass.state = RS_COMPASS_REJECTED;
    run(5);
    TEST_ASSERT_FALSE(att_has[13] || att_has[16]);
    TEST_ASSERT_EQUAL_INT(0, saves);
    command("$RBCMD,MAGCAL,CANCEL");
    run(1);
    TEST_ASSERT_TRUE(att_has[16]);
}

/* A flat turn, then rocking */
static void motion_level_cal(double t, rs_sim_truth_t *truth)
{
    *truth = (rs_sim_truth_t){.altitude_ft = 500};
    if (t > 12)
        truth->heading = (float)fmod(fmin(t - 12, 45) * 10, 360);
    if (t > 60)
    {
        truth->roll = (float)(20 * sin((t - 60) * 0.8));
        truth->pitch = (float)(20 * sin((t - 60) * 0.5));
    }
}

static void test_level_calibration(void)
{
    rs_sim_init(&sim, motion_level_cal);
    boot();
    run(11);
    command("$RBCMD,MAGCAL,LEVEL");
    run(45);
    TEST_ASSERT_FALSE(att_has[16]);
    run(40);
    TEST_ASSERT_TRUE(att_has[16]);
    TEST_ASSERT_EQUAL_UINT8(1, stored.cal_level);
    TEST_ASSERT_FLOAT_WITHIN(10.0f, 0.0f, diff(att[16], 90.0f));
}

/* North, east, south, west, 10 s each */
static void motion_swing(double t, rs_sim_truth_t *truth)
{
    *truth = (rs_sim_truth_t){.altitude_ft = 500};
    if (t > 12)
    {
        double k = floor((t - 12) / 10), in = (t - 12) - 10 * k;
        truth->heading = (float)fmod(90 * (k + fmax(0, in - 5) / 5), 360);
    }
}

static void test_swing(void)
{
    rs_settings_defaults(&stored);
    for (int k = 0; k < 3; k++)
    {
        stored.cal.offset[k] = rs_sim_hard_iron[k];
        stored.cal.scale[k] = rs_sim_half_axis[k];
    }
    stored.cal.valid = true;
    stored.mounting = 5; /* wrong: the swing finds the right one */
    have_stored = true;
    rs_sim_init(&sim, motion_swing);
    boot();
    run(12);
    command("$RBCMD,MAGSWING,START");
    for (int k = 0; k < 4; k++)
    {
        run(1.5);
        command("$RBCMD,MAGSWING,MARK");
        run(8.5);
    }
    TEST_ASSERT_EQUAL_INT(1, saves);
    TEST_ASSERT_EQUAL_UINT8(RB02_COMPASS_MOUNTING_DEFAULT, stored.mounting);
    TEST_ASSERT_TRUE(att_has[16]);
}

static void test_dead_imu_is_silence_and_it_comes_back(void)
{
    rs_sim_init(&sim, motion_still);
    boot();
    run(12);
    sim.mpu_dead = true;
    run(0.2);
    att_count = 0;
    air_count = 0;
    run(10);
    TEST_ASSERT_EQUAL_INT(0, att_count);
    TEST_ASSERT_EQUAL_INT(20, air_count); /* the others go on */
    sim.mpu_dead = false;
    run(8.5); /* up to 5 s to the next probe, 3 s to settle */
    att_count = 0;
    run(5);
    TEST_ASSERT_TRUE_MESSAGE(att_count >= 45, "back without a power cycle, the gyro bias kept");
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, att[1]);
}

static void test_frozen_sensor_is_silence(void)
{
    rs_sim_init(&sim, motion_still);
    boot();
    run(12);
    sim.frozen = true;
    run(1.5);
    att_count = 0;
    run(3);
    TEST_ASSERT_EQUAL_INT(0, att_count);
}

/* A chip that resets by itself is awake at 2 g and 250 deg/s: live, wrong data */
static void test_chip_that_lost_its_configuration_is_silence(void)
{
    rs_sim_init(&sim, motion_still);
    boot();
    run(12);
    const uint8_t v = 0x80, r = 0xB6;
    sim.bus.write(sim.bus.ctx, 0x68, 0x6B, &v, 1);
    sim.bus.write(sim.bus.ctx, 0x76, 0xE0, &r, 1);
    run(0.1);
    att_count = air_count = 0;
    run(0.5);
    TEST_ASSERT_EQUAL_INT(0, att_count);
    run(2);
    air_count = 0;
    run(3);
    TEST_ASSERT_EQUAL_INT(0, air_count);
    run(15); /* found, set up again, settled */
    att_count = air_count = 0;
    run(2);
    TEST_ASSERT_TRUE(att_count >= 19);
    TEST_ASSERT_TRUE(air_count >= 3);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 1.0f, att[4]);
}

static void test_dead_baro_and_mag_leave_the_attitude_alone(void)
{
    rs_sim_init(&sim, motion_still);
    sim.bmp_dead = sim.ak_dead = true;
    boot();
    run(12);
    att_count = 0;
    run(10);
    TEST_ASSERT_EQUAL_INT(100, att_count);
    TEST_ASSERT_EQUAL_INT(0, air_count);
}

static void test_no_sensor_at_all_is_silence(void)
{
    sim.mpu_dead = sim.ak_dead = sim.bmp_dead = true;
    boot();
    run(60);
    TEST_ASSERT_EQUAL_INT(0, att_count + air_count);
}

#define SAID(text) TEST_ASSERT_NOT_NULL_MESSAGE(strstr(said, text), said)
#define NOT_SAID(text) TEST_ASSERT_NULL_MESSAGE(strstr(said, text), said)

static int ping_fault(void *ctx, uint8_t addr)
{
    (void)ctx, (void)addr;
    return RB_MAG_ERR_BUS;
}
static int ping_all(void *ctx, uint8_t addr)
{
    (void)ctx, (void)addr;
    return RB_MAG_OK;
}

static void test_scan_says_what_is_on_the_bus(void)
{
    rs_sim_init(&sim, motion_still);
    boot();
    run(9.9);
    SAID("0,I2C,0x0C AK8963\n");
    SAID("0,I2C,0x68 MPU-9250\n");
    SAID("0,I2C,0x76 BMP280\n");
    SAID("0,ACC,MPU-9250 at 0x68\n");
    SAID("0,MAG,self test ok, X 20 Y 20 Z -1800\n");
    NOT_SAID("2,");
    NOT_SAID("not recognised");
    said[0] = '\0'; /* again every 10 s, for a monitor opened later */
    run(10);
    SAID("0,I2C,0x68 MPU-9250\n");
    SAID("0,ATT,ok\n");

    /* A chip with an ID nobody knows, as on some GY-91 clones */
    rs_sim_init(&sim, motion_still);
    sim.mpu[0x75] = 0x68;
    sim.pitot = true;
    said[0] = '\0';
    boot();
    run(9.9);
    SAID("1,I2C,0x68 not recognised, ID 00=");
    SAID(" 75=68 D0=");
    SAID("0,I2C,0x28 MS4525DO\n");
    SAID("2,ACC,not found\n");
    SAID("2,ATT,none, no accelerometer and gyro\n");
}

static void test_scan_of_a_bad_bus(void)
{
    sim.mpu_dead = sim.ak_dead = sim.bmp_dead = true;
    boot();
    run(9.9);
    SAID("2,I2C,no chip answers\n");
    sim.bus.ping = ping_fault;
    said[0] = '\0';
    boot();
    run(9.9);
    SAID("2,I2C,bus fault");
    sim.bus.ping = ping_all; /* SDA held low acknowledges every address */
    said[0] = '\0';
    boot();
    run(9.9);
    SAID("2,I2C,bus fault");
    NOT_SAID("I2C,0x");
}

/* The chip turned on the board gives the same attitude once imu_axes says how */
static void test_mounting_axes(void)
{
    rs_node_config_t cfg = node.cfg;
    cfg.imu_axes[1] = -2; /* mirrored */
    rs_node_init(&node, &cfg);
    run(15);
    TEST_ASSERT_EQUAL_INT(0, att_count);

    /* Board turned half a turn: chip X to the left wing, Y aft. Pitch and roll change sign. */
    cfg.imu_axes[0] = -1;
    cfg.imu_axes[1] = -2;
    rs_sim_init(&sim, NULL);
    now_us = 0;
    rs_node_init(&node, &cfg);
    run(12 + 30);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, -25.0f, att[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, cosf(25 * 0.0174533f), att[4] / cosf(att[2] * 0.0174533f));
}

/* The last reply of a component, as a command */
static void reply(const char *component, char *body, size_t size)
{
    char key[32];
    snprintf(key, sizeof(key), "0,%s,CALIBRATION=", component);
    const char *found = NULL;
    for (const char *p = said; (p = strstr(p, key)) != NULL; p++)
        found = p;
    TEST_ASSERT_NOT_NULL_MESSAGE(found, key);
    snprintf(body, size, "$RBCMD,%.*s", (int)strcspn(found + 2, "\n"), found + 2);
}

static void test_calibration_is_read_and_written(void)
{
    char mag[100], axis[100], again[100];
    rs_sim_init(&sim, motion_still);
    boot();
    run(12);
    command("$RBCMD,CALIBRATION");
    reply("MAG", mag, sizeof(mag));
    reply("AXIS", axis, sizeof(axis));
    TEST_ASSERT_EQUAL_STRING("$RBCMD,MAG,CALIBRATION=", mag); /* none */
    TEST_ASSERT_EQUAL_STRING("$RBCMD,AXIS,CALIBRATION=1;2;3;2;1;-3;0.00;0.00", axis);
    TEST_ASSERT_EQUAL_INT(0, saves);

    /* Written to a node with none: a heading, also after a power cycle */
    snprintf(mag, sizeof(mag), "$RBCMD,MAG,CALIBRATION=%.2f;%.2f;%.2f;%.2f;%.2f;%.2f;0", rs_sim_hard_iron[0],
             rs_sim_hard_iron[1], rs_sim_hard_iron[2], rs_sim_half_axis[0], rs_sim_half_axis[1], rs_sim_half_axis[2]);
    command("$RBCMD,MAGCAL,GROUND"); /* one in progress is ended */
    run(1);
    command(mag);
    reply("MAG", again, sizeof(again));
    TEST_ASSERT_EQUAL_STRING(mag, again);
    TEST_ASSERT_EQUAL_INT(1, saves);
    run(1);
    TEST_ASSERT_TRUE(att_has[16]);
    TEST_ASSERT_FLOAT_WITHIN(3.0f, 45.0f, att[16]);
    now_us = 0;
    boot();
    run(12);
    TEST_ASSERT_TRUE(att_has[16]);

    /* The same axes: the attitude does not stop. The heading offset is taken. */
    att_count = 0;
    command("$RBCMD,AXIS,CALIBRATION=1;2;3;2;1;-3;0.00;-10.00");
    run(2);
    TEST_ASSERT_EQUAL_INT(20, att_count);
    TEST_ASSERT_FLOAT_WITHIN(3.0f, 35.0f, att[16]);

    /* Half a turn, both chips: silence first, then the heading is 180 degrees away */
    command("$RBCMD,AXIS,CALIBRATION=-1;-2;3;-2;-1;-3;0.00;0.00");
    att_count = 0;
    run(2);
    TEST_ASSERT_EQUAL_INT(0, att_count);
    run(12);
    TEST_ASSERT_TRUE(att_count > 0);
    TEST_ASSERT_FLOAT_WITHIN(3.0f, 225.0f, att[16]);
    command("$RBCMD,CALIBRATION");
    reply("AXIS", axis, sizeof(axis));
    TEST_ASSERT_EQUAL_STRING("$RBCMD,AXIS,CALIBRATION=-1;-2;3;-2;-1;-3;0.00;0.00", axis);

    /* Mirrored, or the same axis twice: refused, nothing changes */
    int before = saves;
    command("$RBCMD,AXIS,CALIBRATION=1;-2;3;2;1;-3;0;0");
    command("$RBCMD,AXIS,CALIBRATION=1;1;3;2;1;-3;0;0");
    command("$RBCMD,AXIS,CALIBRATION=1;2;3;2;2;-3;0;0");
    SAID("2,AXIS,refused");
    TEST_ASSERT_EQUAL_INT(before, saves);
    TEST_ASSERT_EQUAL_INT8(-1, node.axes[0]);

    /* RESET brings the template's axes back */
    command("$RBCMD,RESET,ALL,F412FA9C1E20");
    TEST_ASSERT_EQUAL_INT8(1, node.axes[0]);
    TEST_ASSERT_FALSE(stored.cal.valid);

    /* The longest values still fit in one $RBDIA */
    command("$RBCMD,MAG,CALIBRATION=-4911.99;-4911.99;-4911.99;119.99;119.99;119.99;1");
    reply("MAG", again, sizeof(again));
    TEST_ASSERT_EQUAL_STRING("$RBCMD,MAG,CALIBRATION=-4911.99;-4911.99;-4911.99;119.99;119.99;119.99;1", again);
    rs_cmd_t c;
    char line[120];
    snprintf(line, sizeof(line), "%s*%02X", again, rs_nmea_checksum(again));
    TEST_ASSERT_TRUE(rs_cmd_parse(line, "", &c));
}

static void test_every_mounting_has_its_axes(void)
{
    for (uint8_t i = 0; i < RB02_COMPASS_MOUNTINGS; i++)
    {
        int8_t a[3];
        uint8_t back;
        rs_compass_mount_axes(i, a);
        TEST_ASSERT_TRUE(rs_compass_mounting(a, &back));
        TEST_ASSERT_EQUAL_UINT8(i, back);
    }
}

static void test_commands_change_and_store_settings(void)
{
    rs_sim_init(&sim, motion_still);
    boot();
    run(12);
    command("$RBCMD,PANEL,0,5,0");
    command("$RBCMD,PANEL,0,99,0");
    command("$RBCMD,FILT,2,4,5");
    run(3);
    TEST_ASSERT_EQUAL_INT(2, saves);
    TEST_ASSERT_EQUAL_INT8(5, stored.panel[1]);
    TEST_ASSERT_EQUAL_UINT8(4, stored.filter[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 5.0f, fabsf(att[2]));
    command("$RBCMD,RESET,ALL,000000000000");
    TEST_ASSERT_EQUAL_INT(2, saves);
    command("$RBCMD,RESET,ALL,F412FA9C1E20");
    run(3);
    TEST_ASSERT_EQUAL_INT8(0, stored.panel[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 0.0f, att[2]);
    att_count = 0;
    command("$RBCMD,CAGE"); /* the attitude goes on while it calibrates */
    run(6);
    TEST_ASSERT_EQUAL_INT(60, att_count);
    TEST_ASSERT_FALSE(node.ahrs.calibrating);
}

static void test_attitude_rate(void)
{
    static const int want[][3] = {{20, 20, 0}, {10, 10, 0}, {5, 5, 0}, {50, 20, 1}, {15, 10, 1}, {3, 2, 1}, {2, 2, 0}};
    rs_sim_init(&sim, motion_still);
    boot();
    run(12);
    for (unsigned i = 0; i < sizeof(want) / sizeof(want[0]); i++)
    {
        char cmd[32], line[64];
        snprintf(cmd, sizeof(cmd), "$RBCMD,ATTRATE,%d", want[i][0]);
        said[0] = '\0';
        command(cmd);
        snprintf(line, sizeof(line), "%d,ATT,rate %d Hz", want[i][2], want[i][1]);
        SAID(line);
        att_count = air_count = 0;
        run(10);
        TEST_ASSERT_EQUAL_INT(10 * want[i][1], att_count);
        TEST_ASSERT_EQUAL_INT(20, air_count);
    }
    command("$RBCMD,ATTRATE,0"); /* never off, nor anything else */
    command("$RBCMD,ATTRATE,1");
    command("$RBCMD,ATTRATE,101");
    command("$RBCMD,ATTRATE");
    command("$RBCMD,RESET,ALL,F412FA9C1E20");
    att_count = 0;
    run(10);
    TEST_ASSERT_EQUAL_INT(20, att_count);
    boot(); /* not stored */
    run(12);
    att_count = 0;
    run(10);
    TEST_ASSERT_EQUAL_INT(100, att_count);
}

static void motion_snap_roll(double t, rs_sim_truth_t *truth)
{
    motion_still(t, truth);
    if (t > 20 && t < 21) /* 300 deg/s at the most */
        truth->roll = (float)(150.0 * (t - 20 - sin(2 * 3.14159265 * (t - 20)) / (2 * 3.14159265)));
    else if (t >= 21)
        truth->roll = 150.0f;
}

/* The MPU-9250 ends at 250 deg/s: over it the attitude is lost, so it is not sent */
static void test_gyro_over_its_range_is_silence(void)
{
    rs_sim_init(&sim, motion_snap_roll);
    boot();
    run(20);
    said[0] = '\0';
    run(1);
    SAID("2,ATT,gyro over its range, attitude stopped\n");
    att_count = 0;
    run(2.5);
    TEST_ASSERT_EQUAL_INT(0, att_count);
    run(30);
    TEST_ASSERT_TRUE(att_count > 0);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 0, diff(att[1], 150));
}

static void test_random_input_does_nothing(void)
{
    rs_sim_init(&sim, motion_still);
    boot();
    run(12);
    uint32_t r = 7;
    for (int i = 0; i < 200000; i++)
    {
        r = r * 1664525u + 1013904223u;
        char c = (char)(r >> 24);
        rs_node_receive(&node, &c, 1);
    }
    att_count = 0;
    run(2);
    TEST_ASSERT_EQUAL_INT(20, att_count);
    TEST_ASSERT_EQUAL_INT(0, saves);
}

/* ---- In flight, with a GPS ---------------------------------------------------- */

#define FLIGHT_KMH 94.36f /* 25 degrees of bank turn 10 deg/s at this speed */

static bool gps_wired;
/* As run(), with a 1 Hz receiver whose sentence arrives 0.1 s after the fix */
static void fly(double seconds)
{
    for (int i = 0; i < (int)lrint(seconds * 20); i++)
    {
        if (gps_wired && (now_us / 50000) % 20 == 2)
        {
            char s[128];
            int n = rs_sim_gps(&sim, now_us / 1e6 - 0.1, s, sizeof(s));
            if (gnss_from == RS_GNSS_USB)
                rs_node_receive(&node, s, n);
            else
                rs_node_receive_gps(&node, s, n, now_us);
        }
        run(0.05);
    }
}

/* Takeoff at 12 s, then from 40 s a steady turn to the right */
static void motion_long_turn(double t, rs_sim_truth_t *truth)
{
    double k = fmax(0, fmin(1, (t - 40) / 5));
    *truth = (rs_sim_truth_t){.heading = 90, .altitude_ft = 2000};
    truth->speed_kmh = (float)(FLIGHT_KMH * fmax(0, fmin(1, (t - 12) / 20)));
    truth->roll = (float)(25 * k);
    if (t > 40)
        truth->heading = (float)fmod(90 + 10 * (t < 45 ? (t - 40) * (t - 40) / 10 : t - 42.5), 360);
}

static float long_turn_error(bool comp, float *pitch)
{
    rs_sim_init(&sim, motion_long_turn);
    now_us = 0;
    boot();
    gps_wired = true;
    if (!comp)
        command("$RBCMD,GPSCOMP,0");
    fly(60);
    float worst = *pitch = 0;
    for (int i = 0; i < 240; i++) /* 4 minutes */
    {
        fly(1);
        TEST_ASSERT_TRUE_MESSAGE(att_has[1] == comp, "sent only when corrected");
        worst = fmaxf(worst, fabsf(node.ahrs.roll - 25));
        *pitch = fmaxf(*pitch, fabsf(node.ahrs.pitch));
    }
    return worst;
}

static void test_long_turn_needs_the_gps(void)
{
    gnss_from = RS_GNSS_UART;
    float pitch, pitch0;
    float with = long_turn_error(true, &pitch), without = long_turn_error(false, &pitch0);
    if (getenv("RS_TEST_VERBOSE"))
        printf("long turn: roll error %.2f pitch %.2f, without compensation %.2f %.2f\n", with, pitch, without, pitch0);
    TEST_ASSERT_TRUE(with < 2.0f && pitch < 2.0f);
    TEST_ASSERT_TRUE(without > 3 * with);
    TEST_ASSERT_EQUAL_INT(0, saves); /* GPSCOMP is not stored */
}

/* The receiver dies in the turn: its last acceleration must not stay */
static void test_gps_lost_in_a_turn(void)
{
    gnss_from = RS_GNSS_UART;
    /* The fix comes back at every phase of the 1 Hz sentence, after a short and a long gap */
    float worst_lost = 0, worst_back = 0;
    for (int k = 0; k < 40; k++)
    {
        rs_sim_init(&sim, motion_long_turn);
        now_us = 0;
        boot();
        gps_wired = true;
        fly(60 + 0.05 * k);
        TEST_ASSERT_TRUE(node.gps_was_fresh && att_has[1]);
        gps_wired = false;
        for (int i = 0; i < 41; i++) /* 4.1 s: the last one was up to 1 s ago */
        {
            fly(0.1);
            if (att_has[1])
                worst_lost = fmaxf(worst_lost, fabsf(att[1] - 25));
        }
        TEST_ASSERT_FALSE(node.gps_was_fresh);
        TEST_ASSERT_FALSE(att_has[1]);
        att_count = 0;
        fly(k % 2 ? 1 : 40);
        TEST_ASSERT_EQUAL_INT(k % 2 ? 10 : 400, att_count); /* the rest goes on */
        TEST_ASSERT_FALSE(att_has[1]);
        TEST_ASSERT_TRUE(att_has[4] && att_has[18]);
        gps_wired = true;
        int waited = 0;
        while (!att_has[1] && waited++ < 200)
            fly(0.1);
        TEST_ASSERT_TRUE(att_has[1]);
        for (int i = 0; i < 100; i++, fly(0.1))
            worst_back = fmaxf(worst_back, fmaxf(fabsf(att[1] - 25), fabsf(att[2])));
    }
    if (getenv("RS_TEST_VERBOSE"))
        printf("fix lost in a turn: worst roll still sent %.1f off, after it is back %.1f\n", worst_lost, worst_back);
    TEST_ASSERT_TRUE(worst_lost < 3.0f);
    TEST_ASSERT_TRUE(worst_back < 3.0f);
}

/* ---- The limits for a gyroscopic horizon: SAE AS396B, printed in the FAA's TSO-C4c ---- */

/* 4.5: "The bank or pitch indicating error resulting from a coordinated turn of 180 degrees in one
 * (1) minute at a true airspeed of 180 mph (156 knots) shall not exceed 3 degrees." No wind here. */
#define TSO_KMH (156 * 1.852)
#define TSO_LIMIT_DEG 3.0f
#define TSO_TURN_S 80.0 /* where it starts */
#define TSO_ROLL_S 5.0  /* rolling in, and out: 180 degrees take one minute between the middles */
static double tso_side, tso_shift;

static void motion_standard_turn(double t, rs_sim_truth_t *truth)
{
    double speed = TSO_KMH * fmax(0, fmin(1, (t - 12) / 40)), at = t - TSO_TURN_S - tso_shift;
    double in = fmax(0, fmin(TSO_ROLL_S, at)), out = fmax(0, fmin(TSO_ROLL_S, at - 60));
    double rate = 3 * (in - out) / TSO_ROLL_S; /* deg/s */
    double turned = 3 * (in * in / 2 + TSO_ROLL_S * fmax(0, at - TSO_ROLL_S)) / TSO_ROLL_S -
                    3 * (out * out / 2 + TSO_ROLL_S * fmax(0, at - 60 - TSO_ROLL_S)) / TSO_ROLL_S;
    *truth = (rs_sim_truth_t){.altitude_ft = 2000, .speed_kmh = (float)speed};
    truth->heading = (float)fmod(360 + 90 + tso_side * turned, 360);
    truth->roll = (float)(tso_side * atan(speed / 3.6 * rate * M_PI / 180 / 9.81) * 180 / M_PI);
}

static void test_standard_turn_against_as396b(void)
{
    gnss_from = RS_GNSS_UART;
    float steady = 0, after = 0, rolling = 0, late = 0, bank = 0;
    int over = 0, over_most = 0;
    for (int k = 0; k < 20; k++) /* both sides, at ten phases of the 1 Hz fix */
    {
        tso_side = k % 2 ? -1 : 1;
        tso_shift = k / 2 * 0.1;
        rs_sim_init(&sim, motion_standard_turn);
        now_us = 0;
        boot();
        gps_wired = true;
        fly(TSO_TURN_S + tso_shift);
        for (int i = 0; i < 1000; i++) /* 65 s of turn and 35 after it */
        {
            fly(0.1);
            rs_sim_truth_t p;
            motion_standard_turn(now_us / 1e6, &p);
            TEST_ASSERT_TRUE_MESSAGE(att_has[1] && att_has[2], "roll and pitch all the time");
            float e = fmaxf(fabsf(att[1] - p.roll), fabsf(att[2] - p.pitch));
            double at = i * 0.1;
            /* 5 s for the 1 Hz fix and the output filters to follow a change of bank */
            float *worst = at < 10 || (at >= 60 && at < 70) ? &rolling : at < 60 ? &steady : &after;
            *worst = fmaxf(*worst, e);
            over = e > TSO_LIMIT_DEG ? over + 1 : 0;
            over_most = over > over_most ? over : over_most;
            motion_standard_turn(now_us / 1e6 - 0.45, &p); /* without the delay of the output filters */
            late = fmaxf(late, fmaxf(fabsf(att[1] - p.roll), fabsf(att[2] - p.pitch)));
            bank = fmaxf(bank, fabsf(p.roll));
        }
        rs_sim_truth_t end;
        motion_standard_turn(now_us / 1e6, &end);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, diff(end.heading, 270)); /* it was half a turn */
    }
    if (getenv("RS_TEST_VERBOSE"))
        printf("AS396B 4.5, bank %.1f: steady turn %.2f, after it %.2f; while the bank changes and 5 s more %.2f, over 3 for "
               "%.1f s at a time, %.2f without the output delay\n",
               bank, steady, after, rolling, over_most * 0.1, late);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 23.2f, bank);
    TEST_ASSERT_TRUE(steady < TSO_LIMIT_DEG);
    TEST_ASSERT_TRUE(after < TSO_LIMIT_DEG);
}

/* 4.1: "The instrument shall be operable following maneuvers of 360 degrees in bank and 360 degrees in
 * pitch." A slow roll on a straight line, and a loop at constant speed with its real load. */
#define FIGURE_S 60.0
static double figure_rate, figure_sign; /* deg/s */
static bool figure_loop;

static double figure_angle(double t)
{
    return figure_sign * fmax(0, fmin(360, (t - FIGURE_S) * figure_rate));
}
static void motion_figure(double t, rs_sim_truth_t *truth)
{
    *truth = (rs_sim_truth_t){.heading = 90, .altitude_ft = 5000};
    truth->speed_kmh = (float)(180 * fmax(0, fmin(1, (t - 12) / 20)));
    *(figure_loop ? &truth->pitch : &truth->roll) = (float)figure_angle(t);
}
static void up_in_body(double roll, double pitch, double up[3])
{
    roll *= M_PI / 180, pitch *= M_PI / 180;
    up[0] = -cos(pitch) * sin(roll), up[1] = sin(pitch), up[2] = cos(pitch) * cos(roll);
}
/* Between the horizon that is sent and the real one: roll and pitch alone mean little at 90 degrees */
static float horizon_error(void)
{
    double real[3], sent[3], angle = figure_angle(now_us / 1e6);
    up_in_body(figure_loop ? 0 : angle, figure_loop ? angle : 0, real);
    up_in_body(att[1], att[2], sent);
    return (float)(acos(fmin(1, real[0] * sent[0] + real[1] * sent[1] + real[2] * sent[2])) * 180 / M_PI);
}

static void figure_step(void)
{
    double t = now_us / 1e6, fix = figure_angle(t - 0.1) * M_PI / 180;
    if ((now_us / 50000) % 20 == 2)
    {
        rs_sim_truth_t p;
        motion_figure(t - 0.1, &p);
        /* What a receiver sees of a loop: the speed over the ground, and backwards at the top */
        double over_ground = p.speed_kmh * (figure_loop ? cos(fix) : 1);
        char body[100], s[110];
        int cs = (int)lrint((t - 0.1) * 100);
        snprintf(body, sizeof(body), "$GNRMC,00%02d%02d.%02d,A,4530.0,N,00900.0,E,%.3f,%.2f,301226,,,A", cs / 6000, cs / 100 % 60,
                 cs % 100, fabs(over_ground) / 1.852, over_ground < 0 ? 270.0 : 90.0);
        int n = snprintf(s, sizeof(s), "%s*%02X\r\n", body, rs_nmea_checksum(body));
        rs_node_receive_gps(&node, s, n, now_us);
    }
    now_us += 50000;
    rs_sim_set_time(&sim, now_us / 1e6);
    double angle = fabs(figure_angle(now_us / 1e6));
    if (figure_loop && angle > 0 && angle < 360) /* the simulator has no vertical path: add its load */
    {
        double load = 180 / 3.6 * figure_rate * M_PI / 180 / 9.81 * figure_sign;
        double lsb = 32768.0 / (2 << (sim.mpu[0x1C] >> 3 & 3));
        int z = (int16_t)(sim.mpu[0x3F] << 8 | sim.mpu[0x40]) + (int)lrint(load * lsb);
        TEST_ASSERT_INT_WITHIN(32767, 0, z);
        sim.mpu[0x3F] = (uint8_t)((uint16_t)z >> 8);
        sim.mpu[0x40] = (uint8_t)z;
    }
    rs_node_step(&node, now_us);
}

static void test_operable_after_360_in_bank_and_pitch(void)
{
    static const struct { bool loop; double rate, sign; const char *name; } figures[] = {
        {false, 30, 1, "roll, right 30 deg/s"}, {false, 30, -1, "roll, left 30 deg/s"}, {false, 90, 1, "roll, right 90 deg/s"},
        {false, 180, -1, "roll, left 180 deg/s"}, {true, 20, 1, "loop, 20 deg/s"}, {true, 40, 1, "loop, 40 deg/s"},
    };
    gnss_from = RS_GNSS_UART;
    for (size_t k = 0; k < sizeof(figures) / sizeof(figures[0]); k++)
    {
        figure_loop = figures[k].loop, figure_rate = figures[k].rate, figure_sign = figures[k].sign;
        rs_sim_init(&sim, motion_figure);
        now_us = 0;
        boot();
        while (now_us < FIGURE_S * 1e6)
            figure_step();
        TEST_ASSERT_TRUE(att_has[1] && horizon_error() < 1);
        double end = FIGURE_S + 360 / figure_rate, bad = 0;
        float during = 0, after = 0, late = 0;
        int empty = 0;
        while (now_us < (end + 40) * 1e6)
        {
            figure_step();
            double t = now_us / 1e6;
            float e = att_has[1] ? horizon_error() : 0;
            empty += !att_has[1];
            if (t < end)
                during = fmaxf(during, e);
            else
                after = fmaxf(after, e);
            if (e > TSO_LIMIT_DEG || (!att_has[1] && t >= end))
                bad = t - end;
            if (t > end + 30)
                late = fmaxf(late, e);
        }
        if (getenv("RS_TEST_VERBOSE"))
            printf("AS396B 4.1, %-22s worst sent: during %5.1f, after %5.1f; empty %4.1f s; within 3 deg again %4.1f s after the end, then %.2f\n",
                   figures[k].name, during, after, empty * 0.05, fmax(0, bad), late);
        TEST_ASSERT_TRUE_MESSAGE(att_has[1] && att_has[2], figures[k].name);
        TEST_ASSERT_TRUE_MESSAGE(late < TSO_LIMIT_DEG, figures[k].name);
    }
}

static float demo_speed;
static void motion_demo_flight(double t, rs_sim_truth_t *truth)
{
    rs_sim_demo(t, truth);
    truth->speed_kmh = (float)(demo_speed * fmax(0, fmin(1, (t - 6) / 6)));
}

static void test_calibration_in_flight(void)
{
    demo_speed = FLIGHT_KMH;
    rs_sim_init(&sim, motion_demo_flight);
    boot();
    gps_wired = false;
    fly(12);
    command("$RBCMD,MAGCAL,START");
    TEST_ASSERT_EQUAL(RS_COMPASS_IDLE, node.compass.state); /* refused: no GPS */
    gps_wired = true;
    fly(2);
    command("$RBCMD,MAGCAL,START");
    TEST_ASSERT_EQUAL(RS_COMPASS_TURNING, node.compass.state);
    int waited = 0;
    while (!att_has[16] && waited++ < 220)
        fly(1);
    TEST_ASSERT_TRUE(att_has[16]);
    TEST_ASSERT_EQUAL_INT(1, saves);
    for (int k = 0; k < 3; k++)
        TEST_ASSERT_FLOAT_WITHIN(2.0f, rs_sim_hard_iron[k], stored.cal.offset[k]);

    /* Taxiing: started, but it collects nothing */
    have_stored = false;
    demo_speed = 50;
    rs_sim_init(&sim, motion_demo_flight);
    now_us = 0;
    boot();
    fly(14);
    command("$RBCMD,MAGCAL,START");
    fly(60);
    TEST_ASSERT_EQUAL(RS_COMPASS_TURNING, node.compass.state);
    TEST_ASSERT_EQUAL_INT(0, node.compass.collector.count);
}

static float straight_kmh;
static void motion_straight(double t, rs_sim_truth_t *truth)
{
    *truth = (rs_sim_truth_t){.heading = 45, .altitude_ft = 2000};
    truth->speed_kmh = (float)(straight_kmh * fmax(0, fmin(1, (t - 12) / 20)));
}

static void store_compass(float offset)
{
    rs_settings_defaults(&stored);
    for (int k = 0; k < 3; k++)
    {
        stored.cal.offset[k] = rs_sim_hard_iron[k];
        stored.cal.scale[k] = rs_sim_half_axis[k];
    }
    stored.cal.valid = true;
    stored.heading_offset = offset;
    have_stored = true;
}

static void test_align_to_the_track(void)
{
    gnss_from = RS_GNSS_UART;
    store_compass(20);
    straight_kmh = 100;
    rs_sim_init(&sim, motion_straight);
    boot();
    gps_wired = true;
    fly(15);
    command("$RBCMD,MAGALIGN"); /* too slow still */
    TEST_ASSERT_EQUAL_INT(0, saves);
    fly(30);
    TEST_ASSERT_FLOAT_WITHIN(3.0f, 65.0f, att[16]);
    command("$RBCMD,MAGVAR,3");
    fly(0.1); /* a new setting starts the compass again: one sample */
    command("$RBCMD,MAGALIGN");
    fly(3);
    TEST_ASSERT_EQUAL_INT(2, saves);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 42.0f, att[16]); /* track 45 true, 3 east */
    TEST_ASSERT_FLOAT_WITHIN(3.0f, -3.0f, stored.heading_offset);
}

static void test_airspeed(void)
{
    straight_kmh = 150;
    rs_sim_init(&sim, motion_straight);
    sim.pitot = true;
    sim.pitot_zero_pa = 40;
    boot();
    run(11);
    TEST_ASSERT_TRUE(air_has[5]);
    TEST_ASSERT_FLOAT_WITHIN(6.0f, 0.0f, air[5]);
    run(30);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 150.0f, air[5]);
    /* Off the bus: empty within 1 s, the rest goes on. Back: the zero is kept. */
    sim.pitot = false;
    run(2);
    air_count = 0;
    run(1);
    TEST_ASSERT_EQUAL_INT(2, air_count);
    TEST_ASSERT_FALSE(air_has[5]);
    sim.pitot = true;
    run(6);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 150.0f, air[5]);
    command("$RBCMD,IASZERO"); /* refused in moving air */
    run(3);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 150.0f, air[5]);
    command("$RBCMD,IASFILT,0");
    TEST_ASSERT_EQUAL_UINT8(0, stored.pitot_filter);
}

/* A restart in a smooth turn: the turn must not become the gyro offset. With a GPS
 * the node waits for a straight track. */
static double turn_ends;
static void motion_turn_then_straight(double t, rs_sim_truth_t *truth)
{
    double in = fmin(t, turn_ends);
    /* 3 deg/s at 150 km/h: 12.5 degrees of bank */
    *truth = (rs_sim_truth_t){.altitude_ft = 2000, .speed_kmh = 150, .heading = (float)fmod(3 * in, 360)};
    truth->roll = (float)(12.55 * (1 - fmax(0, fmin(1, (t - turn_ends) / 2))));
}

static void test_restart_in_a_turn(void)
{
    gnss_from = RS_GNSS_UART;
    turn_ends = 60;
    rs_sim_init(&sim, motion_turn_then_straight);
    boot();
    gps_wired = true;
    fly(60);
    TEST_ASSERT_EQUAL_INT(0, att_count);
    fly(25);
    TEST_ASSERT_TRUE(att_count > 0 && att_has[1]);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, att[1]);
    for (int k = 0; k < 3; k++)
        TEST_ASSERT_FLOAT_WITHIN(0.3f, 0.0f, node.ahrs.gyro[k]);

    if (getenv("RS_TEST_VERBOSE")) /* the known limit without one */
    {
        gps_wired = false;
        now_us = 0;
        att_count = 0;
        boot();
        fly(59);
        printf("restart in a turn, no GPS: %d sentences, roll %.1f for 12.5\n", att_count, node.ahrs.roll);
    }
}

static void test_gps_rate_setting(void)
{
    command("$RBCMD,GPSBAUD,38400");
    TEST_ASSERT_EQUAL_UINT32(38400, rs_node_gps_baud(&node, now_us));
    TEST_ASSERT_EQUAL_UINT32(38400, stored.gps_baud);
    command("$RBCMD,GPSBAUD,0");
    run(20);
    TEST_ASSERT_EQUAL_UINT32(0, rs_node_gps_baud(&node, now_us));
    command("$RBCMD,RESET,ALL,F412FA9C1E20");
    TEST_ASSERT_EQUAL_UINT32(9600, rs_node_gps_baud(&node, now_us));
}

/* The receiver's own sentences reach the master unchanged, whatever their size of read */
static void test_gnss_passthrough(void)
{
    gnss_from = RS_GNSS_UART;
    boot();
    fixture_lines_t f = fixture_lines_load(RB_TEST_DIR "/fixtures/gps_session.nmea");
    static char want[8192];
    want[0] = '\0';
    int lines = 0;
    for (; lines < f.count && strlen(want) < 4000; lines++)
    {
        strcat(want, f.line[lines]);
        strcat(want, "\r\n");
    }
    fixture_lines_free(&f);
    for (int size = 1; size <= 500; size = size * 7 + 1)
    {
        gnss_count = 0;
        gnss[0] = '\0';
        for (int at = 0, n = (int)strlen(want); at < n; at += size)
            rs_node_receive_gps(&node, want + at, at + size > n ? n - at : size, now_us);
        TEST_ASSERT_EQUAL_INT(lines, gnss_count);
        TEST_ASSERT_EQUAL_STRING(want, gnss);
    }
}

static void gps_line(const char *body)
{
    char s[128];
    int n = snprintf(s, sizeof(s), "%s*%02X\r\n", body, rs_nmea_checksum(body));
    rs_node_receive_gps(&node, s, n, now_us);
}

static void test_what_is_passed_through(void)
{
    gnss_from = RS_GNSS_UART;
    boot();
    gps_line("$GNRMC,,V,,,,,,,,,,N"); /* no fix is what we want to see */
    gps_line("$GPTXT,01,01,02,ANTSTATUS=OPEN");
    gps_line("$GBGSV,1,1,00");
    gps_line("$BDGSV,1,1,00");
    TEST_ASSERT_EQUAL_INT(4, gnss_count);
    gps_line("$RBATT,1,2,3,1,0,0,0,0,0,,,,,,,,,0"); /* an RB-01 output on the wrong pins */
    gps_line("$RBCMD,CAGE");
    gps_line("$PUBX,00");
    gps_line("$G");
    gps_line("$GPR MC,1");
    const char *bad = "$GNRMC,,V,,,,,,,,,,N*00\r\n$GNRMC,,V,,,\r\n";
    rs_node_receive_gps(&node, bad, (int)strlen(bad), now_us);
    command("$GNRMC,,V,,,,,,,,,,N"); /* from the master: never echoed */
    TEST_ASSERT_EQUAL_INT(4, gnss_count);
    TEST_ASSERT_EQUAL_INT(0, att_count + air_count + saves);
}

/* No fix, no roll and pitch; everything else is sent */
static void no_fix_no_tilt(void)
{
    store_compass(0);
    rs_sim_init(&sim, motion_still);
    now_us = 0;
    boot();
    gps_wired = false;
    run(30);
    TEST_ASSERT_FALSE(att_has[1] || att_has[2]);
    for (int k = 3; k <= 9; k++)
        TEST_ASSERT_TRUE(att_has[k]);
    TEST_ASSERT_TRUE(att_has[13] && att_has[16] && att_has[18]);

    gps_wired = true; /* standing still, so without a track */
    fly(9.5);
    TEST_ASSERT_TRUE(node.gps_was_fresh);
    TEST_ASSERT_FALSE(att_has[1]);
    fly(2);
    TEST_ASSERT_TRUE(att_has[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, att[1]);

    command("$RBCMD,GPSCOMP,0"); /* not corrected: the same as no fix */
    fly(0.1);
    TEST_ASSERT_FALSE(att_has[1]);
    command("$RBCMD,GPSCOMP,1");
    fly(9);
    TEST_ASSERT_FALSE(att_has[1]);
    fly(1.5);
    TEST_ASSERT_TRUE(att_has[1]);
}

static void gnss_line(const char *body)
{
    char s[128];
    int n = snprintf(s, sizeof(s), "%s*%02X\r\n", body, rs_nmea_checksum(body));
    if (gnss_from == RS_GNSS_USB)
        rs_node_receive(&node, s, n);
    else
        rs_node_receive_gps(&node, s, n, now_us);
}

/* Knots and track of a u-blox 7 lying still indoors, 10 Hz, 2026-12-20: up to 6 km/h, mostly
 * without a track. Roll and pitch must stay, and stay level. */
static void test_speed_noise_at_rest(void)
{
    static const char *const rest[][2] = {
        {"1.126", ""}, {"1.016", ""}, {"0.890", ""}, {"0.567", ""}, {"0.459", ""},
        {"0.495", ""}, {"0.326", ""}, {"1.129", ""}, {"2.315", ""}, {"2.946", "231.40"},
        {"3.231", "271.70"}, {"3.048", "286.71"}, {"2.227", "296.97"}, {"2.122", "305.00"}, {"1.865", ""},
        {"1.876", ""}, {"1.904", ""}, {"1.746", ""}, {"1.466", ""}, {"1.579", ""},
        {"2.357", "314.03"}, {"2.284", "314.87"}, {"2.428", "322.73"}, {"2.067", "327.33"}, {"2.014", ""},
        {"1.176", ""}, {"0.907", ""}, {"0.735", ""}, {"0.343", ""}, {"0.548", ""},
        {"0.677", ""}, {"1.253", ""}, {"1.440", ""}, {"1.281", ""}, {"0.895", ""},
        {"1.388", ""}, {"1.782", ""}, {"2.264", "325.52"}, {"1.902", ""}, {"1.881", ""},
        {"2.180", ""}, {"2.591", "314.28"}, {"1.817", ""}, {"1.325", ""}, {"1.300", ""},
        {"1.421", ""}, {"1.070", ""}, {"0.886", ""}, {"1.157", ""}, {"1.163", ""},
        {"1.169", ""}, {"1.338", ""}, {"1.333", ""}, {"1.181", ""}, {"1.002", ""},
        {"1.625", ""}, {"2.851", "312.16"}, {"2.871", "311.81"}, {"1.470", ""}, {"0.922", ""},
        {"0.861", ""}, {"1.280", ""}, {"0.948", ""}, {"0.803", ""}, {"0.530", ""},
        {"0.481", ""}, {"0.376", ""}, {"0.882", ""}, {"0.839", ""}, {"0.635", ""},
        {"0.629", ""}, {"0.381", ""}, {"1.076", ""}, {"2.025", "316.72"}, {"1.811", ""},
        {"2.265", ""}, {"2.290", "310.84"}, {"2.450", "311.90"}, {"2.213", "312.90"}, {"1.285", ""},
        {"0.852", ""}, {"0.539", ""}, {"0.735", ""}, {"1.230", ""}, {"0.854", ""},
        {"0.770", ""}, {"0.878", ""}, {"1.488", ""}, {"1.492", ""}, {"1.341", ""},
        {"1.708", ""}, {"1.752", ""}, {"1.635", ""}, {"1.591", ""}, {"1.740", ""},
        {"1.356", ""}, {"1.495", ""}, {"1.047", ""}, {"1.730", ""}, {"1.623", ""},
        {"2.142", "311.12"}, {"1.400", ""}, {"1.082", ""}, {"1.083", ""}, {"0.750", ""},
        {"0.904", ""}, {"0.991", ""}, {"0.633", ""}, {"1.004", ""}, {"1.002", ""},
        {"0.823", ""}, {"0.729", ""}, {"0.863", ""}, {"0.971", ""}, {"0.778", ""},
        {"0.294", ""}, {"0.360", ""}, {"0.776", ""}, {"1.136", ""}, {"1.984", ""},
        {"2.600", "300.80"}, {"1.976", ""}, {"1.476", ""}, {"1.804", ""}, {"1.873", ""},
        {"1.703", ""}, {"2.277", ""}, {"2.944", "302.97"}, {"3.265", "304.37"}, {"3.010", "301.75"},
        {"2.772", "300.28"}, {"2.353", "302.28"}, {"2.854", "308.13"}, {"2.317", "311.33"}, {"1.846", ""},
        {"1.269", ""}, {"0.861", ""}, {"0.415", ""}, {"0.387", ""}, {"0.485", ""},
        {"1.013", ""}, {"1.021", ""}, {"0.881", ""}, {"0.610", ""}, {"0.652", ""},
        {"0.727", ""}, {"0.524", ""}, {"0.528", ""}, {"0.977", ""}, {"0.759", ""},
        {"0.604", ""}, {"1.302", ""}, {"1.024", ""}, {"0.585", ""}, {"1.080", ""},
        {"1.232", ""}, {"0.909", ""}, {"1.073", ""}, {"0.927", ""}, {"1.155", ""},
        {"0.696", ""}, {"0.830", ""}, {"0.739", ""}, {"0.544", ""}, {"0.419", ""},
        {"0.480", ""}, {"0.493", ""}, {"0.806", ""}, {"1.231", ""}, {"1.226", ""},
        {"0.775", ""}, {"0.719", ""}, {"0.702", ""}, {"0.598", ""}, {"0.587", ""},
        {"0.787", ""}, {"0.974", ""}, {"0.405", ""}, {"0.853", ""}, {"1.007", ""},
        {"1.102", ""}, {"0.547", ""}, {"0.894", ""}, {"0.832", ""}, {"0.578", ""},
        {"0.760", ""}, {"0.905", ""}, {"1.144", ""}, {"1.270", ""}, {"1.174", ""},
        {"1.685", ""}, {"1.736", ""}, {"0.740", ""}, {"0.569", ""}, {"0.496", ""},
        {"0.503", ""}, {"0.522", ""}, {"0.846", ""}, {"2.089", ""}, {"1.712", ""},
    };
    gnss_from = RS_GNSS_USB;
    rs_sim_init(&sim, motion_still);
    boot();
    for (int k = 0; k < 600; k++)
    {
        char s[96];
        const char *const *r = rest[k % (int)(sizeof(rest) / sizeof(rest[0]))];
        snprintf(s, sizeof(s), "$GPRMC,12%02d%02d.%d0,A,,,,,%s,%s,201226,,,A", k / 600, k / 10 % 60, k % 10, r[0], r[1]);
        gnss_line(s);
        run(0.1);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, node.gps.right);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, node.gps.along);
        if (k < 200)
            continue;
        TEST_ASSERT_TRUE_MESSAGE(att_has[1] && att_has[2], "roll and pitch must not come and go");
        TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, att[1]);
        TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, att[2]);
    }
}

static void test_no_fix_no_roll_and_pitch(void)
{
    const rs_gnss_t from[] = {RS_GNSS_UART, RS_GNSS_USB};
    for (int b = 0; b < 2; b++)
    {
        gnss_from = from[b];
        no_fix_no_tilt();
        /* The receiver says it lost the fix: at once, not after 3 s */
        gps_wired = false;
        gnss_line("$GNRMC,120000.00,V,,,,,,,191226,,,N");
        run(0.1);
        TEST_ASSERT_FALSE(att_has[1]);
        TEST_ASSERT_TRUE(att_has[3] && att_has[16]);
        /* Moving, but the track is missing: turns cannot be corrected */
        for (int s = 0; s < 20; s++)
        {
            char body[96];
            snprintf(body, sizeof(body), "$GNRMC,1201%02d.00,A,4530.0,N,00900.0,E,60.0,,191226,,,A", s);
            gnss_line(body);
            run(1);
            TEST_ASSERT_FALSE(att_has[1]);
        }
        for (int s = 20; s < 32; s++)
        {
            char body[96];
            snprintf(body, sizeof(body), "$GNRMC,1201%02d.00,A,4530.0,N,00900.0,E,60.0,90.0,191226,,,A", s);
            gnss_line(body);
            run(1);
        }
        TEST_ASSERT_TRUE(att_has[1]);
    }
}

/* ---- The other two GNSS builds ------------------------------------------------------ */

static void test_gnss_from_usb(void)
{
    gnss_from = RS_GNSS_USB;
    float pitch, with = long_turn_error(true, &pitch);
    TEST_ASSERT_TRUE_MESSAGE(with < 2.0f && pitch < 2.0f, "as good as from the port");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, gnss_count, "never sent back to the master");
    TEST_ASSERT_EQUAL_UINT32(0, rs_node_gps_baud(&node, now_us));
    /* Commands between its sentences, and RB-01's own attitude, which is not for us */
    command("$RBATT,40.00,10.00,0.00,1.000,0.000,0.000,0.00,0.00,0.00,,,,,,,,,0.00");
    command("$RBCMD,IASFILT,3");
    TEST_ASSERT_EQUAL_INT(1, saves);
    fly(1);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 25.0f, att[1]);
    /* A bad checksum is not a fix */
    gps_wired = false;
    fly(4);
    TEST_ASSERT_FALSE(att_has[1]);
    const char *bad = "$GPRMC,120000.00,A,4530.0,N,00900.0,E,100.0,90.0,191226,,,A*00\r\n";
    rs_node_receive(&node, bad, (int)strlen(bad));
    TEST_ASSERT_FALSE(rs_gps_fresh(&node.gps, (uint32_t)(now_us / 1000)));
    /* The port is off in this build */
    gps_line("$GPRMC,120000.00,A,4530.0,N,00900.0,E,100.0,90.0,191226,,,A");
    TEST_ASSERT_FALSE(rs_gps_fresh(&node.gps, (uint32_t)(now_us / 1000)));
    TEST_ASSERT_EQUAL_INT(0, gnss_count);
}

/* With a receiver on the port, RB-01's own position on USB must not mix with it */
static void test_usb_gnss_is_ignored_with_a_receiver(void)
{
    gnss_from = RS_GNSS_UART;
    boot();
    command("$GPRMC,120000.00,A,4530.0,N,00900.0,E,100.0,90.0,191226,,,A");
    TEST_ASSERT_FALSE(node.gps.fix);
}

static void test_no_gnss_has_no_roll_and_pitch(void)
{
    gnss_from = RS_GNSS_NONE;
    store_compass(0);
    rs_sim_init(&sim, NULL);
    boot();
    gps_line("$GPRMC,120000.00,A,4530.0,N,00900.0,E,100.0,90.0,191226,,,A");
    command("$GPRMC,120000.00,A,4530.0,N,00900.0,E,100.0,90.0,191226,,,A");
    TEST_ASSERT_FALSE(node.gps.fix);
    run(12);
    att_count = 0;
    for (int i = 0; i < 400; i++)
    {
        run(0.1);
        TEST_ASSERT_FALSE(att_has[1] || att_has[2]);
        for (int k = 3; k <= 9; k++)
            TEST_ASSERT_TRUE(att_has[k]);
        TEST_ASSERT_TRUE(att_has[13] && att_has[16] && att_has[18]);
    }
    TEST_ASSERT_EQUAL_INT(400, att_count);
    TEST_ASSERT_EQUAL_INT(0, gnss_count);
    command("$RBCMD,MAGCAL,START"); /* needs a GPS */
    TEST_ASSERT_EQUAL(RS_COMPASS_IDLE, node.compass.state);
}

/* Who the node is: at once, then every 10 s, with or without sensors */
static void test_hello(void)
{
    static const struct
    {
        rs_gnss_t gnss;
        const char *groups;
    } from[] = {{RS_GNSS_USB, ",1,2AF0,"}, {RS_GNSS_NONE, ",1,2AF0,"}, {RS_GNSS_UART, ",1,2BF0,"}, {RS_GNSS_BENCH, ",1,2BF0,"}};
    for (int i = 0; i < 8; i++)
    {
        gnss_from = from[i / 2].gnss;
        rs_sim_init(&sim, NULL);
        sim.mpu_dead = sim.ak_dead = sim.bmp_dead = i % 2;
        boot();
        now_us = 0;
        hello_count = 0;
        run(0.05);
        TEST_ASSERT_EQUAL_INT(1, hello_count);
        TEST_ASSERT_NOT_NULL_MESSAGE(strstr(hello, from[i / 2].groups), hello);
        run(9.9);
        TEST_ASSERT_EQUAL_INT(1, hello_count);
        run(0.1);
        TEST_ASSERT_EQUAL_INT(2, hello_count);
        run(110);
        TEST_ASSERT_EQUAL_INT(13, hello_count);
        TEST_ASSERT_NOT_NULL_MESSAGE(strstr(hello, ",F412FA9C1E20,,,120,1,"), hello);
    }
}

/* Understood, also when it is then refused. TCCAL is the engine node's: not a word.
 * Covers: RBP-008-28 */
static void test_confirms_what_it_carries_out(void)
{
    static const char *const own[] = {
        "CAGE", "CALIBRATION", "MAGALIGN", "IASZERO", "MAGCAL,START", "MAGCAL,GROUND", "MAGCAL,LEVEL", "MAGCAL,ACCEPT",
        "MAGCAL,CANCEL", "MAGCAL,RESET", "MAGSWING,START", "MAGSWING,MARK", "MAGMOUNT,3", "MAGFILT,7", "MAGOFS,20",
        "MAGVAR,3", "MAGDIP,61", "BAROADJ,100", "IASFILT,5", "GPSCOMP,1", "ATTRATE,10", "GPSBAUD,38400", "PANEL,0,5,0",
        "FILT,2,4,5", "MAG,CALIBRATION=12.00;-8.00;20.00;48.00;46.00;51.00;0", "AXIS,CALIBRATION=1;2;3;2;1;-3;0.00;0.00",
        "RESET,ALL,F412FA9C1E20"};
    run(1);
    for (unsigned i = 0; i < sizeof(own) / sizeof(own[0]); i++)
    {
        char body[80], want[96];
        snprintf(body, sizeof(body), "$RBCMD,%s", own[i]);
        int n = snprintf(want, sizeof(want), "0,SYS,%s*%02X\n", body, rs_nmea_checksum(body));
        said[0] = '\0';
        command(body);
        TEST_ASSERT_EQUAL_INT_MESSAGE(0, strncmp(said, want, (size_t)n), own[i]); /* first, then what it did */
        TEST_ASSERT_NULL_MESSAGE(strstr(said + n, "$RBCMD"), own[i]);             /* once */
    }
    said[0] = '\0';
    saves = 0;
    command("$RBCMD,TCCAL,EGT1,0.93,0");
    TEST_ASSERT_EQUAL_STRING("", said);
    TEST_ASSERT_EQUAL_INT(0, saves);
}

/* The hello of another device, or its own coming back */
static void test_received_hello_does_nothing(void)
{
    run(1);
    said[0] = '\0';
    hello_count = 0;
    command("$RBDSP,11,,1.0,,A1B2C3D4E5F6,,,120,1,,,,,,1,2AF0,esp32c3,RB-11-C3-GY91-GNSS-USB");
    TEST_ASSERT_EQUAL_STRING("", said);
    TEST_ASSERT_EQUAL_INT(0, hello_count + gnss_count + saves);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_silent_until_calibrated_then_follows_the_truth);
    RUN_TEST(test_air_data);
    RUN_TEST(test_compass_fields_appear_when_the_calibration_finishes);
    RUN_TEST(test_field_before_a_calibration);
    RUN_TEST(test_rejected_calibration_leaves_the_fields_empty);
    RUN_TEST(test_level_calibration);
    RUN_TEST(test_swing);
    RUN_TEST(test_dead_imu_is_silence_and_it_comes_back);
    RUN_TEST(test_frozen_sensor_is_silence);
    RUN_TEST(test_chip_that_lost_its_configuration_is_silence);
    RUN_TEST(test_dead_baro_and_mag_leave_the_attitude_alone);
    RUN_TEST(test_no_sensor_at_all_is_silence);
    RUN_TEST(test_scan_says_what_is_on_the_bus);
    RUN_TEST(test_scan_of_a_bad_bus);
    RUN_TEST(test_mounting_axes);
    RUN_TEST(test_commands_change_and_store_settings);
    RUN_TEST(test_calibration_is_read_and_written);
    RUN_TEST(test_every_mounting_has_its_axes);
    RUN_TEST(test_attitude_rate);
    RUN_TEST(test_gyro_over_its_range_is_silence);
    RUN_TEST(test_random_input_does_nothing);
    RUN_TEST(test_long_turn_needs_the_gps);
    RUN_TEST(test_gps_lost_in_a_turn);
    RUN_TEST(test_standard_turn_against_as396b);
    RUN_TEST(test_operable_after_360_in_bank_and_pitch);
    RUN_TEST(test_calibration_in_flight);
    RUN_TEST(test_align_to_the_track);
    RUN_TEST(test_airspeed);
    RUN_TEST(test_restart_in_a_turn);
    RUN_TEST(test_gps_rate_setting);
    RUN_TEST(test_gnss_passthrough);
    RUN_TEST(test_what_is_passed_through);
    RUN_TEST(test_no_fix_no_roll_and_pitch);
    RUN_TEST(test_speed_noise_at_rest);
    RUN_TEST(test_gnss_from_usb);
    RUN_TEST(test_usb_gnss_is_ignored_with_a_receiver);
    RUN_TEST(test_no_gnss_has_no_roll_and_pitch);
    RUN_TEST(test_hello);
    RUN_TEST(test_confirms_what_it_carries_out);
    RUN_TEST(test_received_hello_does_nothing);
    return UNITY_END();
}
