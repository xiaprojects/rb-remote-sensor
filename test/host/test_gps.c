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
 * test_gps.c - the GPS receiver: RMC, the accelerations, the search for the rate.
 *
 * The acceleration cases are those of rb-esp 2bb67c4 test/host/test_gps.c, and so is
 * the recorded session.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "rs_gps.h"
#include "rs_nmea.h"
#include "unity.h"

static rs_gps_t g;

void setUp(void)
{
    rs_gps_init(&g, 9600, 0);
}
void tearDown(void) {}

static void feed(uint32_t ms, const char *body)
{
    char s[128];
    int n = snprintf(s, sizeof(s), "$%s*%02X\r\n", body, rs_nmea_checksum(body));
    rs_gps_receive(&g, s, n, ms);
}

/* speed and track as text, so that they can be empty */
static void rmc(uint32_t ms, const char *utc, const char *knots, const char *track)
{
    char b[100];
    static unsigned n; /* every fix has its own position */
    snprintf(b, sizeof(b), "GNRMC,%s,A,3427.%05u,S,05835.40000,W,%s,%s,271026,,,A", utc, ++n % 100000, knots, track);
    feed(ms, b);
}

static void test_speed_and_track(void)
{
    feed(1000, "GPRMC,123519.00,A,4807.03800,N,01131.00000,E,022.4,084.4,230394,003.1,W");
    TEST_ASSERT_TRUE(rs_gps_fresh(&g, 1000));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 22.4f * 1.852f, g.speed_kmh);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 84.4f, g.track);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, g.along); /* the first fix: nothing to compare with */
    TEST_ASSERT_EQUAL_FLOAT(0.0f, g.right);
    TEST_ASSERT_TRUE(rs_gps_fresh(&g, 4000));
    TEST_ASSERT_FALSE(rs_gps_fresh(&g, 4001));
}

static void test_what_is_not_a_fix(void)
{
    static const char *const bad[] = {
        "GNRMC,134501.00,V,,,,,,,271026,,,N",
        "GNRMC,134501.00,A,3427.18000,S,05835.40000,W,,52.1,271026,,,A",
        "GNRMC,,A,3427.18000,S,05835.40000,W,40.0,52.1,271026,,,A",
        "GNRMC,254501.00,A,3427.18000,S,05835.40000,W,40.0,52.1,271026,,,A",
        "GNRMC,134501.00,A,3427.18000,S,05835.40000,W,nan,52.1,271026,,,A",
        "GNRMC,134501.00,A",
    };
    for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++)
    {
        setUp();
        rmc(0, "134500.00", "40.0", "52.1");
        TEST_ASSERT_TRUE(rs_gps_fresh(&g, 0));
        feed(1000, bad[i]);
        TEST_ASSERT_FALSE_MESSAGE(rs_gps_fresh(&g, 1000), bad[i]);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, g.along);
    }
    /* A bad checksum changes nothing: the last fix just ages */
    setUp();
    rmc(0, "134500.00", "40.0", "52.1");
    const char *s = "$GNRMC,134501.00,A,3427.18000,S,05835.40000,W,90.0,52.1,271026,,,A*00\r\n";
    rs_gps_receive(&g, s, (int)strlen(s), 1000);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 74.08f, g.speed_kmh);
    TEST_ASSERT_EQUAL_UINT32(0, g.fix_ms);
}

static void test_longitudinal_acceleration(void)
{
    rmc(10000, "134510.00", "40.000", "52.10");
    rmc(11000, "134511.00", "50.000", "52.10");
    TEST_ASSERT_FLOAT_WITHIN(0.005f, 10.0f * 1.852f / 3.6f / 9.81f, g.along);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, g.right);
    rmc(12000, "134512.00", "150.000", "52.10");
    TEST_ASSERT_EQUAL_FLOAT(1.5f, g.along); /* limited */
}

static void test_lateral_acceleration_through_north(void)
{
    rmc(10000, "134510.00", "100.000", "358.00");
    rmc(11000, "134511.00", "100.000", "2.00");
    float expected = (100.0f * 1.852f / 3.6f) * (4.0f * 3.14159265f / 180.0f) / 9.81f;
    TEST_ASSERT_FLOAT_WITHIN(0.005f, expected, g.right);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 4.0f, g.turn_rate); /* not -356 */
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, g.along);
}

/* The step is that of the fixes, not of the moment their bytes were read */
static void test_late_and_back_to_back_fixes(void)
{
    rmc(10000, "134510.00", "100.000", "52.00");
    rmc(10100, "134510.10", "100.100", "52.15");
    rmc(10100, "134510.20", "100.200", "52.30");
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 1.852f / 3.6f / 9.81f, g.along);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, (100.2f * 1.852f / 3.6f) * (1.5f * 3.14159265f / 180.0f) / 9.81f, g.right);
    /* The same fix again is not news, and does not keep it fresh */
    float along = g.along;
    rmc(12000, "134510.20", "100.200", "52.30");
    TEST_ASSERT_EQUAL_FLOAT(along, g.along);
    TEST_ASSERT_EQUAL_UINT32(10100, g.fix_ms);
}

/* A turn of 6 deg/s at 100 kt: the same correction whether the receiver sends new positions or repeats them */
static void test_the_turn_is_the_same_whatever_the_receiver_sends(void)
{
    static const struct
    {
        int period, pos, vel;
        float real;
        const char *why;
    } cases[] = {
        {1000, 1000, 1000, 1, "real 1 Hz"},
        {200, 200, 200, 5, "real 5 Hz"},
        {100, 100, 100, 10, "real 10 Hz"},
        {100, 1000, 1000, 1, "10 Hz, new once per second"},
        {100, 200, 200, 5, "10 Hz, new five times"},
        {100, 100, 1000, 10, "10 Hz, position extrapolated"},
    };
    const float expected = (100.0f * 1.852f / 3.6f) * (6.0f * 3.14159265f / 180.0f) / 9.81f;
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
    {
        setUp();
        for (int t = 0; t <= 12000; t += cases[i].period)
        {
            char b[120];
            int p = t / cases[i].pos * cases[i].pos, v = t / cases[i].vel * cases[i].vel;
            snprintf(b, sizeof(b), "GNRMC,1345%02d.%02d,A,34%08.5f,S,058%08.5f,W,100.000,%.2f,271026,,,A", t / 1000,
                     t % 1000 / 10, 20.0 + p * 0.00001, 30.0 + p * 0.00001, 10.0 + 6.0 * v / 1000);
            feed((uint32_t)(10000 + t), b);
            TEST_ASSERT_TRUE(rs_gps_fresh(&g, (uint32_t)(10000 + t)));
            if (t > 3000)
            {
                TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.01f, expected, g.right, cases[i].why);
                TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.05f, 6.0f, g.turn_rate, cases[i].why);
            }
        }
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.01f, cases[i].real, g.real.realRate, cases[i].why);
    }
    /* From now on only the time goes on: held for 1.5 s, then no correction */
    for (int t = 100; t <= 2000; t += 100)
    {
        char b[120];
        snprintf(b, sizeof(b), "GNRMC,1345%02d.%02d,A,3420.12000,S,05830.12000,W,100.000,82.00,271026,,,A", 12 + t / 1000,
                 t % 1000 / 10);
        feed((uint32_t)(22000 + t), b);
        if (t > 1500)
            TEST_ASSERT_EQUAL_FLOAT(0.0f, g.right);
        else
            TEST_ASSERT_TRUE(g.right > 0.3f);
    }
}

static void test_midnight_and_time_decimals(void)
{
    rmc(0, "235959.5", "40.000", "52.10");
    rmc(1000, "000000.500", "50.000", "52.10");
    TEST_ASSERT_FLOAT_WITHIN(0.005f, 10.0f * 1.852f / 3.6f / 9.81f, g.along);
    rmc(2000, "000001.5004", "60.000", "52.10");
    TEST_ASSERT_FLOAT_WITHIN(0.005f, 10.0f * 1.852f / 3.6f / 9.81f, g.along);
}

static void test_no_acceleration_without_a_usable_step(void)
{
    static const struct
    {
        const char *utc, *knots, *track, *why;
    } cases[] = {
        {"134513.01", "50.000", "60.00", "an outage over 3 s"},
        {"134509.00", "50.000", "60.00", "time going back"},
        {"134511.00", "5.000", "60.00", "under 10 km/h"},
        {"134511.00", "50.000", "", "no track"},
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
    {
        setUp();
        rmc(0, "134510.00", "40.000", "52.10");
        rmc(1000, cases[i].utc, cases[i].knots, cases[i].track);
        TEST_ASSERT_TRUE(g.fix);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0.0f, g.along, cases[i].why);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0.0f, g.right, cases[i].why);
    }
    /* The first track after standing still is not a turn from north */
    setUp();
    rmc(0, "134510.00", "2.000", "");
    rmc(1000, "134511.00", "12.000", "232.00");
    TEST_ASSERT_EQUAL_FLOAT(0.0f, g.right);
    TEST_ASSERT_TRUE(g.along > 0.05f);
    setUp();
    rmc(0, "134510.00", "0.0", "0.0");
    rmc(1000, "134511.00", "12.0", "232.0");
    TEST_ASSERT_EQUAL_FLOAT(0.0f, g.right);
}

/* Takeoff at 5 kt/s, then a left turn at 3 deg/s, in reads of any size */
static void test_recorded_session(void)
{
    static const int sizes[] = {1, 7, 64, 500};
    for (unsigned k = 0; k < 4; k++)
    {
        setUp();
        FILE *f = fopen(RB_TEST_DIR "/fixtures/gps_session.nmea", "r");
        TEST_ASSERT_NOT_NULL(f);
        char buf[500];
        size_t n;
        float most = 0, least = 0;
        uint32_t ms = 0, fixes = 0, last = 0;
        while ((n = fread(buf, 1, (size_t)sizes[k], f)) > 0)
        {
            rs_gps_receive(&g, buf, (int)n, ++ms);
            if (g.fix_ms == last)
                continue;
            last = g.fix_ms;
            fixes++;
            most = fmaxf(most, g.along);
            least = fminf(least, g.turn_rate);
        }
        fclose(f);
        if (sizes[k] <= 64)
            TEST_ASSERT_EQUAL_UINT32(45, fixes);
        TEST_ASSERT_FLOAT_WITHIN(0.02f, 5.0f * 1.852f / 3.6f / 9.81f, most);
        TEST_ASSERT_FLOAT_WITHIN(0.2f, -3.0f, least);
        TEST_ASSERT_TRUE(g.fix);
    }
}

static void test_rate_search(void)
{
    uint32_t ms = 0;
    /* A receiver at 38400: silence or garbage at the other rates */
    while (rs_gps_baud(&g, ms) != 38400 && ms < 60000)
    {
        rs_gps_receive(&g, "\x9f\x03$G\xff\n", 6, ms);
        ms += 50;
    }
    TEST_ASSERT_TRUE(ms < 6000);
    /* Found: it stays, even without a fix */
    for (; ms < 60000; ms += 50)
    {
        if (ms % 1000 == 0)
            feed(ms, "GNRMC,,V,,,,,,,,,,N");
        TEST_ASSERT_EQUAL_UINT32(38400, rs_gps_baud(&g, ms));
    }
    TEST_ASSERT_FALSE(rs_gps_fresh(&g, ms));
    /* Gone: searched again after 10 s, and every rate comes up */
    uint32_t seen = 0, before = 0;
    for (; ms < 100000; ms += 50)
    {
        uint32_t b = rs_gps_baud(&g, ms);
        if (b != before)
            seen++;
        before = b;
    }
    TEST_ASSERT_TRUE(seen > 6);
    rs_gps_init(&g, 0, 0);
    TEST_ASSERT_EQUAL_UINT32(0, rs_gps_baud(&g, 100000)); /* off stays off */
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_speed_and_track);
    RUN_TEST(test_what_is_not_a_fix);
    RUN_TEST(test_longitudinal_acceleration);
    RUN_TEST(test_lateral_acceleration_through_north);
    RUN_TEST(test_late_and_back_to_back_fixes);
    RUN_TEST(test_the_turn_is_the_same_whatever_the_receiver_sends);
    RUN_TEST(test_midnight_and_time_decimals);
    RUN_TEST(test_no_acceleration_without_a_usable_step);
    RUN_TEST(test_recorded_session);
    RUN_TEST(test_rate_search);
    return UNITY_END();
}
