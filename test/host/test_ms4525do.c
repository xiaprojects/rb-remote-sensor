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
 * test_ms4525do.c - the pitot arithmetic, ported from rb-esp 2bb67c4
 * test/host/test_ms4525do.c. The chip on its bus is in test_drivers.c.
 */
#include <math.h>
#include <string.h>
#include "unity.h"
#include "ms4525do_rb.h"

#define PSI_PA 6894.757293168f
#define COUNTS_MAX 16383.0f

/* Type A (10-90 %) counts of a +/-1 PSI sensor for dp Pa, as the datasheet transfer function */
static uint16_t counts_for(float dpPa)
{
    float c = 0.10f * COUNTS_MAX + (dpPa + PSI_PA) / (2 * PSI_PA) * (0.80f * COUNTS_MAX);
    return (uint16_t)lroundf(c);
}

static void make_frame(uint8_t out[4], uint8_t status, uint16_t pressureCounts, uint16_t tempCounts)
{
    out[0] = (uint8_t)((status << 6) | ((pressureCounts >> 8) & 0x3F));
    out[1] = (uint8_t)(pressureCounts & 0xFF);
    out[2] = (uint8_t)(tempCounts >> 3);
    out[3] = (uint8_t)((tempCounts & 0x07) << 5);
}

/* Dynamic pressure of an IAS in km/h at ISA sea level */
static float q_for_kmh(float kmh)
{
    float v = kmh / 3.6f;
    return 0.5f * 1.225f * v * v;
}

static ms4525do_rb_t dev;

static int feed(float dpPa)
{
    uint8_t f[4];
    make_frame(f, 0, counts_for(dpPa), 0x400);
    float pa;
    int r = ms4525do_rb_frame_pa(&dev, f, &pa);
    return r == RB_MAG_OK ? ms4525do_rb_update_pa(&dev, pa, 1.225f) : r;
}

/* The power-on zero, at rest with this offset */
static void zero_at(float offsetPa)
{
    for (int i = 0; i < MS4525_ZERO_SAMPLES - 1; i++)
        TEST_ASSERT_EQUAL_INT(RB_MAG_NO_DATA, feed(offsetPa));
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, feed(offsetPa));
    TEST_ASSERT_TRUE(dev.zeroed);
}

void setUp(void)
{
    ms4525do_rb_init_1psi(&dev, 0x28, 1.0f, false);
}

void tearDown(void) {}

/* ---- frames ------------------------------------------------------------------ */

static void test_a_sensor_frame_is_plausible(void)
{
    uint8_t f[4];
    make_frame(f, 0, counts_for(0), 0x400);
    TEST_ASSERT_TRUE(ms4525do_rb_frame_plausible(&dev, f));
    make_frame(f, 1, counts_for(0), 0x400); /* stale: the previous conversion again */
    TEST_ASSERT_TRUE(ms4525do_rb_frame_plausible(&dev, f));
}

/* What a probe sees from a floating or shorted bus, or a sensor reporting a fault */
static void test_bus_garbage_and_faults_are_not_a_sensor(void)
{
    static const uint8_t ones[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    static const uint8_t zeros[4] = {0, 0, 0, 0};
    TEST_ASSERT_FALSE(ms4525do_rb_frame_plausible(&dev, ones));
    TEST_ASSERT_FALSE(ms4525do_rb_frame_plausible(&dev, zeros));
    uint8_t f[4];
    make_frame(f, 2, counts_for(0), 0x400);
    TEST_ASSERT_FALSE(ms4525do_rb_frame_plausible(&dev, f));
    make_frame(f, 3, counts_for(0), 0x400);
    TEST_ASSERT_FALSE(ms4525do_rb_frame_plausible(&dev, f));
    float pa;
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_BUS, ms4525do_rb_frame_pa(&dev, f, &pa));
    make_frame(f, 1, counts_for(0), 0x400); /* stale: not a new reading */
    TEST_ASSERT_EQUAL_INT(RB_MAG_NO_DATA, ms4525do_rb_frame_pa(&dev, f, &pa));
}

/* ---- zero offset and air speed ----------------------------------------------- */

/* A real sensor reads tens of Pa at rest: 40 Pa unzeroed is 29 km/h on the ground */
static void test_power_on_zero_removes_the_offset(void)
{
    zero_at(40.0f);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 40.0f, dev.zero_offset_pa);
    TEST_ASSERT_FALSE(dev.zero_rejected);
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, feed(40.0f));
    TEST_ASSERT_FLOAT_WITHIN(6.0f, 0.0f, ms4525do_rb_airspeed_kmh(&dev));
}

static void test_airspeed_matches_the_dynamic_pressure(void)
{
    static const float kmh[] = {60, 100, 185.2f, 250, 300};
    zero_at(-25.0f);
    for (unsigned i = 0; i < sizeof(kmh) / sizeof(kmh[0]); i++)
    {
        TEST_ASSERT_EQUAL_INT(RB_MAG_OK, feed(q_for_kmh(kmh[i]) - 25.0f));
        /* 1 count is 1.05 Pa: under 1 km/h from 60 km/h up */
        TEST_ASSERT_FLOAT_WITHIN(1.0f, kmh[i], ms4525do_rb_airspeed_kmh(&dev));
        TEST_ASSERT_INT_WITHIN(10, (int)(kmh[i] * 10), ms4525do_rb_airspeed_kmh10(&dev));
    }
}

/* Pitot and static swapped on the ports: the same speed, not zero */
static void test_reversed_plumbing_reads_the_same_speed(void)
{
    zero_at(0.0f);
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, feed(-q_for_kmh(150)));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 150.0f, ms4525do_rb_airspeed_kmh(&dev));
}

/* The display restarts in flight at 150 km/h: that is not an offset */
static void test_restart_in_flight_keeps_the_factory_zero(void)
{
    zero_at(q_for_kmh(150));
    TEST_ASSERT_TRUE(dev.zero_rejected);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, dev.zero_offset_pa);
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, feed(q_for_kmh(150)));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 150.0f, ms4525do_rb_airspeed_kmh(&dev));
}

/* The filter starts on the first reading after the zero, not on 0 km/h: a
 * restart in flight shows the air speed at once, not a needle climbing from 0 */
static void test_filter_starts_on_the_first_reading(void)
{
    ms4525do_rb_init_1psi(&dev, 0x28, 0.2f, false);
    for (int i = 0; i < MS4525_ZERO_SAMPLES - 1; i++)
        TEST_ASSERT_EQUAL_INT(RB_MAG_NO_DATA, feed(q_for_kmh(120)));
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, feed(q_for_kmh(120)));
    TEST_ASSERT_TRUE(dev.zero_rejected);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 120.0f, ms4525do_rb_airspeed_kmh(&dev));
}

/* The sensor warms up: 6 Pa of drift after the power-on zero reads 6 kt at
 * rest, and a new zero on the ground takes it out */
static void test_rezero_removes_the_warm_up_drift(void)
{
    zero_at(-17.7f);
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, feed(-17.7f + 6.0f));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 11.3f, ms4525do_rb_airspeed_kmh(&dev)); /* 6 kt */

    ms4525do_rb_rezero(&dev);
    TEST_ASSERT_FALSE(dev.zeroed);
    zero_at(-17.7f + 6.0f);
    TEST_ASSERT_FALSE(dev.zero_rejected);
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, feed(-17.7f + 6.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, ms4525do_rb_airspeed_kmh(&dev));
    /* and the air speed is right afterwards */
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, feed(q_for_kmh(150) - 17.7f + 6.0f));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 150.0f, ms4525do_rb_airspeed_kmh(&dev));
}

/* ZERO tapped in flight or in a strong wind: refused, the good offset stays */
static void test_rezero_in_moving_air_keeps_the_offset(void)
{
    zero_at(-17.7f);
    ms4525do_rb_rezero(&dev);
    zero_at(q_for_kmh(120) - 17.7f);
    TEST_ASSERT_TRUE(dev.zero_rejected);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, -17.7f, dev.zero_offset_pa);
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, feed(q_for_kmh(120) - 17.7f));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 120.0f, ms4525do_rb_airspeed_kmh(&dev));
}

/* ---- low cut and filtering level ---------------------------------------------- */

/* 0 around zero, the true pressure from twice the cut, no step in between */
static void test_low_cut_is_continuous_and_leaves_flying_speeds(void)
{
    TEST_ASSERT_EQUAL_FLOAT(0.0f, ms4525do_rb_low_cut_pa(1.05f)); /* one count */
    TEST_ASSERT_EQUAL_FLOAT(0.0f, ms4525do_rb_low_cut_pa(-MS4525_LOW_CUT_PA));
    float prev = 0;
    for (float pa = 0; pa < 4 * MS4525_LOW_CUT_PA; pa += 0.01f)
    {
        float q = ms4525do_rb_low_cut_pa(pa);
        TEST_ASSERT_TRUE(q >= prev && q - prev < 0.03f);
        prev = q;
    }
    TEST_ASSERT_EQUAL_FLOAT(2 * MS4525_LOW_CUT_PA, ms4525do_rb_low_cut_pa(2 * MS4525_LOW_CUT_PA));
    TEST_ASSERT_EQUAL_FLOAT(q_for_kmh(60), ms4525do_rb_low_cut_pa(-q_for_kmh(60)));
}

/* Deterministic noise of about 2 counts rms, sensor at rest */
static float noise_pa(void)
{
    static uint32_t s = 12345;
    float sum = 0;
    for (int i = 0; i < 12; i++)
    {
        s = s * 1664525u + 1013904223u;
        sum += (float)(s >> 8) / 16777216.0f;
    }
    return (sum - 6.0f) * 2.1f;
}

/* At rest after ZERO with a noisy sensor: the needle stays on 0 kt. Without the
 * filter the same noise shows, so the level does something. */
static void test_noise_at_rest_reads_zero_after_a_zero(void)
{
    int shownKt[2] = {0, 0};
    for (int pass = 0; pass < 2; pass++)
    {
        ms4525do_rb_init_1psi(&dev, 0x28, ms4525do_rb_filter_alpha(pass == 0 ? 10 : 0), false);
        for (int i = 0; i < 2000; i++)
        {
            feed(-17.7f + noise_pa());
            /* the first second after the zero settles */
            if (i > MS4525_ZERO_SAMPLES + 40 && lroundf(ms4525do_rb_airspeed_kmh(&dev) / 1.852f) > 0)
                shownKt[pass]++;
        }
    }
    TEST_ASSERT_EQUAL_INT(0, shownKt[0]);
    TEST_ASSERT_GREATER_THAN_INT(200, shownKt[1]);
}

static void test_filter_level_is_the_accelerometer_law_and_clamped(void)
{
    TEST_ASSERT_EQUAL_FLOAT(1.0f, ms4525do_rb_filter_alpha(0));
    TEST_ASSERT_EQUAL_FLOAT(0.2f, ms4525do_rb_filter_alpha(MS4525_FILTER_DEFAULT));
    TEST_ASSERT_EQUAL_FLOAT(ms4525do_rb_filter_alpha(MS4525_FILTER_MAX), ms4525do_rb_filter_alpha(200));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_a_sensor_frame_is_plausible);
    RUN_TEST(test_bus_garbage_and_faults_are_not_a_sensor);
    RUN_TEST(test_power_on_zero_removes_the_offset);
    RUN_TEST(test_airspeed_matches_the_dynamic_pressure);
    RUN_TEST(test_reversed_plumbing_reads_the_same_speed);
    RUN_TEST(test_restart_in_flight_keeps_the_factory_zero);
    RUN_TEST(test_filter_starts_on_the_first_reading);
    RUN_TEST(test_rezero_removes_the_warm_up_drift);
    RUN_TEST(test_rezero_in_moving_air_keeps_the_offset);
    RUN_TEST(test_low_cut_is_continuous_and_leaves_flying_speeds);
    RUN_TEST(test_noise_at_rest_reads_zero_after_a_zero);
    RUN_TEST(test_filter_level_is_the_accelerometer_law_and_clamped);
    return UNITY_END();
}
