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
 * test_protocol.c - sentences out, $RBCMD in, settings and air data.
 */
#include <math.h>
#include <stdio.h>
#include <stddef.h>
#include <string.h>

#include "rs_airdata.h"
#include "rs_bmp280.h"
#include "rs_cmd.h"
#include "rs_nmea.h"
#include "rs_sentence.h"
#include "rs_settings.h"
#include "unity.h"

void setUp(void) {}
void tearDown(void) {}

static rs_attitude_t level(void)
{
    return (rs_attitude_t){.roll = -12.34f, .pitch = 5.67f, .yaw = -171.5f, .accel = {1.234f, 0.026f, 0},
                           .turn_rate = 3.04f};
}

static int commas(const char *s)
{
    int n = 0;
    for (; *s; s++)
        n += *s == ',';
    return n;
}

static void test_attitude_sentence(void)
{
    char buf[RS_SENTENCE_MAX];
    rs_attitude_t a = level();
    int n = rs_sentence_attitude(buf, sizeof(buf), &a);
    TEST_ASSERT_EQUAL_INT((int)strlen(buf), n);
    TEST_ASSERT_EQUAL_STRING_LEN("$RBATT,-12.34,5.67,-171.50,1.234,0.026,0.000,0.00,0.00,0.00,,,,,,,,,3.04*", buf, n - 4);
    TEST_ASSERT_EQUAL_INT(18, commas(buf));
    TEST_ASSERT_EQUAL_STRING("\r\n", buf + n - 2);
    unsigned cs;
    TEST_ASSERT_EQUAL_INT(1, sscanf(strchr(buf, '*') + 1, "%2X", &cs));
    TEST_ASSERT_EQUAL_HEX8(rs_nmea_checksum(buf), cs);
}

static void test_attitude_sentence_without_tilt(void)
{
    char buf[RS_SENTENCE_MAX];
    rs_attitude_t a = level();
    a.hide_tilt = true;
    TEST_ASSERT_TRUE(rs_sentence_attitude(buf, sizeof(buf), &a) > 0);
    TEST_ASSERT_NOT_NULL(strstr(buf, "$RBATT,,,-171.50,1.234,0.026,0.000,"));
    TEST_ASSERT_EQUAL_INT(18, commas(buf));
}

static void test_attitude_sentence_with_compass(void)
{
    char buf[RS_SENTENCE_MAX];
    rs_attitude_t a = level();
    a.have_compass = true;
    a.mag[0] = 21.5f;
    a.mag[1] = -1.25f;
    a.mag[2] = 40.75f;
    a.compass = 268.4f;
    TEST_ASSERT_TRUE(rs_sentence_attitude(buf, sizeof(buf), &a) > 0);
    TEST_ASSERT_NOT_NULL(strstr(buf, ",0.00,,,,21.50,-1.25,40.75,268.40,,3.04*"));
    TEST_ASSERT_EQUAL_INT(18, commas(buf));
    a.compass = 359.998f; /* never 360.00 */
    rs_sentence_attitude(buf, sizeof(buf), &a);
    TEST_ASSERT_NOT_NULL(strstr(buf, ",40.75,0.00,,"));
    a.compass = NAN; /* not calibrated: the vector alone */
    TEST_ASSERT_TRUE(rs_sentence_attitude(buf, sizeof(buf), &a) > 0);
    TEST_ASSERT_NOT_NULL(strstr(buf, ",0.00,,,,21.50,-1.25,40.75,,,3.04*"));
    TEST_ASSERT_EQUAL_INT(18, commas(buf));
    a.compass = -1.0f; /* a bad heading: nothing */
    TEST_ASSERT_TRUE(rs_sentence_attitude(buf, sizeof(buf), &a) > 0);
    TEST_ASSERT_NOT_NULL(strstr(buf, ",0.00,,,,,,,,,3.04*"));
    a.compass = 10.0f;
    a.mag[1] = NAN; /* a bad compass is empty, the attitude still goes */
    TEST_ASSERT_TRUE(rs_sentence_attitude(buf, sizeof(buf), &a) > 0);
    TEST_ASSERT_NOT_NULL(strstr(buf, ",0.00,,,,,,,,,3.04*"));
}

static void test_bad_attitude_is_silence(void)
{
    char buf[RS_SENTENCE_MAX];
    for (int i = 0; i < 4; i++)
    {
        rs_attitude_t a = level();
        float *f[] = {&a.roll, &a.pitch, &a.accel[0], &a.turn_rate};
        *f[i] = i == 1 ? 91.0f : NAN;
        TEST_ASSERT_EQUAL_INT(0, rs_sentence_attitude(buf, sizeof(buf), &a));
        TEST_ASSERT_EQUAL_STRING("", buf);
    }
    rs_attitude_t a = level();
    char small[40];
    TEST_ASSERT_EQUAL_INT(0, rs_sentence_attitude(small, sizeof(small), &a));
    TEST_ASSERT_EQUAL_STRING("", small);
}

static void test_air_sentence(void)
{
    char buf[RS_SENTENCE_MAX];
    TEST_ASSERT_TRUE(rs_sentence_air(buf, sizeof(buf), 90807.4f, 500.4f, -1.0f) > 0);
    TEST_ASSERT_EQUAL_STRING_LEN("$RBAIR,26.8154,,,500,,,*", buf, 24);
    TEST_ASSERT_EQUAL_INT(0, rs_sentence_air(buf, sizeof(buf), 0.0f, 0.0f, 100.0f));
    TEST_ASSERT_EQUAL_INT(0, rs_sentence_air(buf, sizeof(buf), 90000.0f, NAN, 100.0f));
}

/* ---- $RBCMD ---------------------------------------------------------------- */

static bool parse(const char *body, rs_cmd_t *cmd)
{
    char line[128];
    snprintf(line, sizeof(line), "%s*%02X", body, rs_nmea_checksum(body));
    return rs_cmd_parse(line, "F412FA9C1E20", cmd);
}

static void test_message_sentence(void)
{
    char buf[RS_SENTENCE_MAX], lng[200];
    int n = rs_sentence_message(buf, sizeof(buf), RS_INFO, "I2C", "0x68 MPU-9250");
    TEST_ASSERT_EQUAL_INT((int)strlen(buf), n);
    TEST_ASSERT_EQUAL_INT(0, strncmp(buf, "$RBDIA,0,I2C,0x68 MPU-9250*", 27));
    buf[n - 2] = '\0';
    TEST_ASSERT_TRUE(rs_nmea_valid(buf));

    /* Text can never end the field, the sentence or start another one */
    rs_sentence_message(buf, sizeof(buf), RS_ERROR, "MAG", "a,b$RBATT*00\r\n!\\^~\x80z");
    TEST_ASSERT_EQUAL_INT(0, strncmp(buf, "$RBDIA,2,MAG,a;b RBATT 00       z*", 34));

    memset(lng, 'x', sizeof(lng) - 1);
    lng[sizeof(lng) - 1] = '\0';
    TEST_ASSERT_EQUAL_INT(82, rs_sentence_message(buf, sizeof(buf), RS_WARNING, "PITOT", lng));
    TEST_ASSERT_EQUAL_INT(0, rs_sentence_message(buf, sizeof(buf), RS_INFO, "SYS", ""));
    TEST_ASSERT_EQUAL_INT(0, rs_sentence_message(buf, 20, RS_INFO, "SYS", lng));
    TEST_ASSERT_EQUAL_INT(0, rs_sentence_message(buf, sizeof(buf), (rs_level_t)3, "SYS", "x"));
    TEST_ASSERT_EQUAL_INT(0, rs_sentence_message(buf, sizeof(buf), RS_INFO, "", "x"));
    TEST_ASSERT_EQUAL_INT(0, rs_sentence_message(buf, sizeof(buf), RS_INFO, "A,B", "x"));
    TEST_ASSERT_EQUAL_INT(0, rs_sentence_message(buf, sizeof(buf), RS_INFO, "TOOLONG", "x"));
}

/* The lines of rb-platform docs/rbp-008/interfaces.md, letter by letter */
static void test_hello_sentence(void)
{
    static const char sensor[] =
        "$RBDSP,11,,1.0,,A1B2C3D4E5F6,,,120,1,,,,,,1,2AF0,esp32c3,RB-11-C3-GY91-GNSS-USB*6F\r\n";
    static const char engine[] = "$RBDSP,11,,1.0,,A1B2C3D4E5F7,,,120,1,,,,,,1,3000,esp32c3,RB-11-C3-EMS-K9*37\r\n";
    char buf[RS_SENTENCE_MAX];
    rs_identity_t id = {.version = "1.0", .image = "RB-11-C3-GY91-GNSS-USB", .chip = "esp32c3", .reset_reason = 1};
    int n = rs_sentence_hello(buf, sizeof(buf), &id, "A1B2C3D4E5F6", 120, RS_CMD_GROUPS_SENSOR);
    TEST_ASSERT_EQUAL_STRING(sensor, buf);
    TEST_ASSERT_EQUAL_INT((int)strlen(sensor), n);

    /* Whole or not at all: a cut image name is another firmware */
    for (size_t size = 0; size <= (size_t)n; size++)
    {
        buf[0] = 'x';
        TEST_ASSERT_EQUAL_INT(0, rs_sentence_hello(buf, size, &id, "A1B2C3D4E5F6", 120, RS_CMD_GROUPS_SENSOR));
        TEST_ASSERT_EQUAL_CHAR(size > 0 ? '\0' : 'x', buf[0]);
    }
    TEST_ASSERT_EQUAL_INT(n, rs_sentence_hello(buf, (size_t)n + 1, &id, "A1B2C3D4E5F6", 120, RS_CMD_GROUPS_SENSOR));

    id.image = "RB-11-C3-EMS-K9";
    rs_sentence_hello(buf, sizeof(buf), &id, "A1B2C3D4E5F7", 120, RS_CMD_GROUPS_EMS);
    TEST_ASSERT_EQUAL_STRING(engine, buf);

    /* Unknown, or not a name: empty, and never a field more */
    id = (rs_identity_t){.version = "a,b", .image = "RB-11*00"};
    rs_sentence_hello(buf, sizeof(buf), &id, NULL, 0, 0);
    TEST_ASSERT_EQUAL_STRING_LEN("$RBDSP,11,,,,,,,0,0,,,,,,1,0,,*", buf, 31);
    TEST_ASSERT_EQUAL_INT(18, commas(buf));
}

/* rs_usb_send() restarts the driver, and so loses what waits, only for these */
static void test_only_sensor_data_flushes(void)
{
    TEST_ASSERT_TRUE(rs_sentence_flushes("$RBATT,1"));
    TEST_ASSERT_TRUE(rs_sentence_flushes("$RBAIR,1"));
    TEST_ASSERT_TRUE(rs_sentence_flushes("$RBCYL,1"));
    TEST_ASSERT_TRUE(rs_sentence_flushes("$RBEMS,1"));
    TEST_ASSERT_FALSE(rs_sentence_flushes("$RBDSP,11"));
    TEST_ASSERT_FALSE(rs_sentence_flushes("$RBDIA,0,SYS,x"));
    TEST_ASSERT_FALSE(rs_sentence_flushes("$GPRMC,1"));
}

static void test_commands(void)
{
    rs_cmd_t c;
    TEST_ASSERT_TRUE(rs_cmd_parse("$RBCMD,MAGCAL,GROUND*5A", "", &c)); /* from the specification */
    TEST_ASSERT_EQUAL(RS_CMD_MAGCAL_GROUND, c.id);
    TEST_ASSERT_TRUE(rs_cmd_parse("$RBCMD,MAGCAL,ACCEPT*5F", "", &c));
    TEST_ASSERT_EQUAL(RS_CMD_MAGCAL_ACCEPT, c.id);
    TEST_ASSERT_TRUE(parse("$RBCMD,CAGE", &c));
    TEST_ASSERT_TRUE(parse("$RBCMD,PANEL,-3,12,0", &c));
    TEST_ASSERT_EQUAL_INT(-3, c.i[0]);
    TEST_ASSERT_EQUAL_INT(12, c.i[1]);
    TEST_ASSERT_TRUE(parse("$RBCMD,MAGOFS,-7.5", &c));
    TEST_ASSERT_EQUAL_FLOAT(-7.5f, c.f);
    TEST_ASSERT_TRUE(parse("$RBCMD,RESET,ALL,F412FA9C1E20", &c));
    TEST_ASSERT_EQUAL(RS_CMD_RESET_ALL, c.id);
}

static void test_calibration_commands(void)
{
    rs_cmd_t c;
    TEST_ASSERT_TRUE(parse("$RBCMD,CALIBRATION", &c));
    TEST_ASSERT_EQUAL(RS_CMD_CALIBRATION, c.id);
    TEST_ASSERT_TRUE(parse("$RBCMD,MAG,CALIBRATION=-3.70;24.40;-20.70;33.10;30.80;34.50;0", &c));
    TEST_ASSERT_EQUAL(RS_CMD_MAG_WRITE, c.id);
    TEST_ASSERT_EQUAL_FLOAT(-3.7f, c.v[0]);
    TEST_ASSERT_EQUAL_FLOAT(34.5f, c.v[5]);
    TEST_ASSERT_TRUE(parse("$RBCMD,AXIS,CALIBRATION=1;2;3;2;1;-3;-4.25;180.00", &c));
    TEST_ASSERT_EQUAL(RS_CMD_AXIS_WRITE, c.id);
    TEST_ASSERT_EQUAL_INT8(-3, c.axes[5]);
    TEST_ASSERT_EQUAL_FLOAT(-4.25f, c.v[0]);
    TEST_ASSERT_EQUAL_FLOAT(180.0f, c.v[1]);
    static const char *const bad[] = {
        "$RBCMD,CALIBRATION,1", "$RBCMD,MAG", "$RBCMD,MAG,CALIBRATION=", "$RBCMD,MAG,1;2;3;40;40;40;0",
        "$RBCMD,MAG,CALIBRATION=1;2;3;40;40;40", "$RBCMD,MAG,CALIBRATION=1;2;3;40;40;40;0;",
        "$RBCMD,MAG,CALIBRATION=1;2;3;40;40;40;0;1", "$RBCMD,MAG,CALIBRATION=1;;3;40;40;40;0",
        "$RBCMD,MAG,CALIBRATION=1;2;3;40;9;40;0", "$RBCMD,MAG,CALIBRATION=1;2;3;40;-40;40;0",
        "$RBCMD,MAG,CALIBRATION=1;2;3;40;121;40;0", "$RBCMD,MAG,CALIBRATION=1;2;nan;40;40;40;0",
        "$RBCMD,MAG,CALIBRATION=5000;2;3;40;40;40;0", "$RBCMD,MAG,CALIBRATION=1;2;3;40;40;40;2",
        "$RBCMD,AXIS,CALIBRATION=1;2;3", "$RBCMD,AXIS,CALIBRATION=1;2;4;2;1;-3;0;0",
        "$RBCMD,AXIS,CALIBRATION=1;2;0;2;1;-3;0;0", "$RBCMD,AXIS,CALIBRATION=1;2;2.5;2;1;-3;0;0",
        "$RBCMD,AXIS,CALIBRATION=1;2;3;2;1;-3;51;0", "$RBCMD,AXIS,CALIBRATION=1;2;3;2;1;-3;0;181",
    };
    for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++)
        TEST_ASSERT_FALSE_MESSAGE(parse(bad[i], &c), bad[i]);
}

static void test_anything_else_is_dropped(void)
{
    rs_cmd_t c;
    static const char *const bad[] = {
        "$RBCMD,PANEL,1,2", "$RBCMD,PANEL,1,2,3,4", "$RBCMD,PANEL,65,0,0", "$RBCMD,PANEL,1.5,0,0", "$RBCMD,PANEL,,0,0",
        "$RBCMD,MAGMOUNT,48", "$RBCMD,MAGMOUNT,-1", "$RBCMD,MAGOFS,nan", "$RBCMD,MAGOFS,inf", "$RBCMD,MAGOFS,0x10",
        "$RBCMD,MAGOFS,1e1", "$RBCMD,MAGOFS,181", "$RBCMD,MAGOFS,+-1", "$RBCMD,MAGOFS,", "$RBCMD,MAGDIP,86",
        "$RBCMD,CAGE,1", "$RBCMD,cage", "$RBCMD,", "$RBCMD,SCR,TRK", "$RBCMD,MAGCAL,STOP", "$RBCMD,MAGALIGN,1", "$RBCMD,GPSBAUD,57600",
        "$RBCMD,GPSCOMP,2", "$RBCMD,IASFILT,26", "$RBCMD,RESET,ALL",
        "$RBCMD,RESET,ALL,000000000000", "$RBCMD,FILT,1,2,26", "$RBATT,1,2,3", "$RBCMD,A,B,C,D,E,F",
    };
    for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++)
        TEST_ASSERT_FALSE_MESSAGE(parse(bad[i], &c), bad[i]);
    TEST_ASSERT_FALSE(rs_cmd_parse("$RBCMD,CAGE", "", &c));
    TEST_ASSERT_FALSE(rs_cmd_parse("$RBCMD,CAGE*00", "", &c));
    TEST_ASSERT_FALSE(rs_cmd_parse("$RBCMD,MAGCAL,GROUND*5", "", &c));
    TEST_ASSERT_FALSE(rs_cmd_parse("$RBCMD,MAGCAL,GROUND*5Ax", "", &c));
    TEST_ASSERT_FALSE(rs_cmd_parse("$RBCMD,RESET,ALL,*54", "", &c));
}

static const char *feed(rs_line_t *l, const char *s)
{
    const char *line = NULL;
    for (; *s; s++)
    {
        const char *r = rs_line_push(l, *s);
        if (r)
            line = r;
    }
    return line;
}

static void test_line_assembly(void)
{
    rs_line_t l = {0};
    TEST_ASSERT_NULL(feed(&l, "$RBCMD,CA"));
    TEST_ASSERT_EQUAL_STRING("$RBCMD,CAGE*11", feed(&l, "GE*11\r"));
    TEST_ASSERT_NULL(feed(&l, "\n\r\n"));
    /* Too long: all of it dropped, the next one is fine */
    for (int i = 0; i < 300; i++)
        TEST_ASSERT_NULL(rs_line_push(&l, 'A'));
    TEST_ASSERT_NULL(feed(&l, "\r\n"));
    TEST_ASSERT_EQUAL_STRING("$OK", feed(&l, "$OK\n"));
    /* A sentence cut short by the next */
    TEST_ASSERT_EQUAL_STRING("$B*00", feed(&l, "$RBCMD,MAGC$B*00\n"));
}

/* ---- Settings --------------------------------------------------------------- */

static rs_settings_t stored;
static bool have_stored;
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
    return have_stored = true;
}

static void test_settings(void)
{
    const rs_storage_t st = {mem_load, mem_save, NULL};
    rs_settings_t s, back;
    have_stored = false;
    TEST_ASSERT_FALSE(rs_settings_load(&s, &st));
    TEST_ASSERT_TRUE(rs_settings_sane(&s));
    TEST_ASSERT_FALSE(s.cal.valid);
    s.cal = (RB02_CompassCal){{1, 2, 3}, {40, 41, 42}, true};
    s.panel[1] = -5;
    TEST_ASSERT_TRUE(rs_settings_save(&s, &st));
    TEST_ASSERT_TRUE(rs_settings_load(&back, &st));
    TEST_ASSERT_EQUAL_MEMORY(&s, &back, sizeof(s));
    /* Corrupt or from another version: the defaults, not calibrated */
    stored.cal.scale[2] = NAN;
    TEST_ASSERT_FALSE(rs_settings_load(&back, &st));
    TEST_ASSERT_FALSE(back.cal.valid);
    stored = s;
    stored.version++;
    TEST_ASSERT_FALSE(rs_settings_load(&back, &st));
    s.dip_deg = NAN; /* never stored */
    TEST_ASSERT_FALSE(rs_settings_save(&s, &st));
}

/* A blob of exactly that size, as in NVS */
static size_t stored_size;
static bool sized_load(void *ctx, void *d, size_t n)
{
    (void)ctx;
    if (n == stored_size)
        memcpy(d, &stored, n);
    return n == stored_size;
}

/* The calibration stored by the first firmware (2026-12-20) is not lost with an update */
static void test_settings_of_version_2(void)
{
    const rs_storage_t st = {sized_load, mem_save, NULL};
    rs_settings_t s;
    stored_size = offsetof(rs_settings_t, imu_axes);
    TEST_ASSERT_EQUAL_size_t(76, stored_size); /* what that firmware wrote */
    rs_settings_defaults(&stored);
    stored.version = 2;
    stored.size = (uint16_t)stored_size;
    stored.cal = (RB02_CompassCal){{1, 2, 3}, {40, 41, 42}, true};
    stored.heading_offset = 7;
    memset(stored.imu_axes, 0x55, sizeof(stored.imu_axes)); /* not in the blob */
    TEST_ASSERT_TRUE(rs_settings_load(&s, &st));
    TEST_ASSERT_TRUE(s.cal.valid);
    TEST_ASSERT_EQUAL_FLOAT(42, s.cal.scale[2]);
    TEST_ASSERT_EQUAL_FLOAT(7, s.heading_offset);
    TEST_ASSERT_EQUAL_INT8(0, s.imu_axes[0]);
    TEST_ASSERT_TRUE(rs_settings_save(&s, &st));
    stored_size = sizeof(stored);
    TEST_ASSERT_TRUE(rs_settings_load(&s, &st));
    TEST_ASSERT_EQUAL_FLOAT(42, s.cal.scale[2]);
    s.imu_axes[0] = 1; /* half a mapping */
    TEST_ASSERT_FALSE(rs_settings_sane(&s));
}

/* ---- Air data ----------------------------------------------------------------- */

static void test_bmp280_datasheet_example(void)
{
    const rs_bmp280_cal_t cal = {{27504, 26435, -1000}, {36477, -10685, 3024, 2855, 140, -7, 15500, -14600, 6000}};
    int32_t t;
    uint32_t p = rs_bmp280_compensate(&cal, 519888, 415148, &t);
    TEST_ASSERT_EQUAL_INT32(2508, t);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 100653.27f, p / 256.0f);
}

static void test_pressure_altitude(void)
{
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, rs_pressure_altitude_ft(101325.0f));
    TEST_ASSERT_FLOAT_WITHIN(5.0f, 5000.0f, rs_pressure_altitude_ft(84307.0f));
    TEST_ASSERT_FLOAT_WITHIN(15.0f, 10000.0f, rs_pressure_altitude_ft(69682.0f));
    TEST_ASSERT_TRUE(isnan(rs_pressure_altitude_ft(0)));
}

static float pressure_at(float ft)
{
    return 101325.0f * powf(1.0f - ft / 145366.45f, 1.0f / 0.190284f);
}

static void test_vertical_speed(void)
{
    rs_airdata_t a;
    rs_airdata_reset(&a);
    uint32_t ms = 5000;
    for (int i = 0; i < 40; i++, ms += 500)
    {
        TEST_ASSERT_TRUE(rs_airdata_sample(&a, pressure_at(3000 + i * 0.5f * 10), ms)); /* 600 ft/min */
        TEST_ASSERT_EQUAL(i >= 6, rs_airdata_valid(&a, ms, 1000));
    }
    TEST_ASSERT_FLOAT_WITHIN(10.0f, 600.0f, a.vs_fpm);
    /* Stale: silent. An impossible pressure is not a sample. */
    TEST_ASSERT_FALSE(rs_airdata_valid(&a, ms + 1000, 1000));
    TEST_ASSERT_FALSE(rs_airdata_sample(&a, 0.0f, ms));
    TEST_ASSERT_FALSE(rs_airdata_sample(&a, NAN, ms));
    /* After a gap it settles again, and the altitude step is not a climb */
    ms += 10000;
    rs_airdata_sample(&a, pressure_at(9000), ms);
    TEST_ASSERT_FALSE(rs_airdata_valid(&a, ms, 1000));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, a.vs_fpm);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_attitude_sentence);
    RUN_TEST(test_attitude_sentence_without_tilt);
    RUN_TEST(test_attitude_sentence_with_compass);
    RUN_TEST(test_bad_attitude_is_silence);
    RUN_TEST(test_air_sentence);
    RUN_TEST(test_message_sentence);
    RUN_TEST(test_hello_sentence);
    RUN_TEST(test_only_sensor_data_flushes);
    RUN_TEST(test_commands);
    RUN_TEST(test_calibration_commands);
    RUN_TEST(test_anything_else_is_dropped);
    RUN_TEST(test_line_assembly);
    RUN_TEST(test_settings);
    RUN_TEST(test_settings_of_version_2);
    RUN_TEST(test_bmp280_datasheet_example);
    RUN_TEST(test_pressure_altitude);
    RUN_TEST(test_vertical_speed);
    return UNITY_END();
}
