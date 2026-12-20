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
 * test_ahrs.c - ported from rb-esp 2bb67c4 test/host/test_attitude.c: the attitude
 * maths, the gyro calibration and the replays of the 2026-12-12 flight, here
 * through rs_ahrs.c instead of QMI8658.c.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fixture_lines.h"
#include "rs_ahrs.h"
#include "unity.h"

#define D2R ((float)M_PI / 180.0f)
#define R2D (180.0f / (float)M_PI)
#define FIXTURE(name) RB_TEST_DIR "/fixtures/" name

static int verbose(void)
{
    const char *v = getenv("RB_TEST_VERBOSE");
    return v != NULL && v[0] == '1';
}

/* ---- Quaternion helpers (the tests' own) ---------------------------------- */
typedef struct { float w, x, y, z; } quat_t;

static quat_t qmul(quat_t a, quat_t b)
{
    return (quat_t){a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
                    a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                    a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                    a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

static quat_t qaxis(float ax, float ay, float az, float deg)
{
    float h = deg * D2R / 2;
    return (quat_t){cosf(h), ax * sinf(h), ay * sinf(h), az * sinf(h)};
}

/* Aviation attitude: heading about up, then pitch about the right wing, then
 * roll about the nose (x right, y nose, z up) */
static quat_t from_aviation(float pitch, float roll, float yaw)
{
    return qmul(qmul(qaxis(0, 0, 1, yaw), qaxis(1, 0, 0, pitch)), qaxis(0, 1, 0, roll));
}

/* The angles as sent until 1.7.3: heading, then roll about the nose, then
 * pitch about the right wing */
static quat_t from_old_order(float pitch, float roll)
{
    return qmul(qaxis(0, 1, 0, roll), qaxis(1, 0, 0, pitch));
}

static void q_to_array(quat_t q, float a[4])
{
    a[0] = q.w; a[1] = q.x; a[2] = q.y; a[3] = q.z;
}

/* Angle between the "up" axes of two attitudes: the attitude-indicator error */
static float tilt_between(float p1, float r1, float p2, float r2)
{
    float a[4], b[4];
    q_to_array(from_aviation(p1, r1, 0), a);
    q_to_array(from_aviation(p2, r2, 0), b);
    /* world z of body z: R[2][2] row; the up vector of the body in the world */
    float u1[3] = {2 * (a[1] * a[3] + a[0] * a[2]), 2 * (a[2] * a[3] - a[0] * a[1]), 1 - 2 * (a[1] * a[1] + a[2] * a[2])};
    float u2[3] = {2 * (b[1] * b[3] + b[0] * b[2]), 2 * (b[2] * b[3] - b[0] * b[1]), 1 - 2 * (b[1] * b[1] + b[2] * b[2])};
    float c = u1[0] * u2[0] + u1[1] * u2[1] + u1[2] * u2[2];
    return acosf(fmaxf(-1, fminf(1, c))) * R2D;
}

static float wrap180(float a)
{
    while (a > 180) a -= 360;
    while (a <= -180) a += 360;
    return a;
}

static rs_ahrs_t ahrs;
static float gpsAlong, gpsRight;
static RB02_GyroCalResult verdict;

/* One loop: accel up, right, nose (g); gyro about up, right, nose (deg/s) */
static void driver_step(float up, float right, float nose, float yawRate, float pitchRate, float rollRate, uint32_t dtMs)
{
    const float accel[3] = {up, right, nose}, gyro[3] = {yawRate, pitchRate, rollRate};
    verdict = rs_ahrs_step(&ahrs, accel, gyro, dtMs / 1000.0f, gpsAlong, gpsRight);
}

/* Deterministic noise in [-a, a] */
static uint32_t noiseState = 1;
static float noise(float a)
{
    noiseState = noiseState * 1664525u + 1013904223u;
    return ((noiseState >> 8) / (float)(1u << 24) * 2.0f - 1.0f) * a;
}

void setUp(void)
{
    rs_ahrs_init(&ahrs);
    ahrs.filter_accel = ahrs.filter_gyro = ahrs.filter_out = 0;
    gpsAlong = gpsRight = 0;
    noiseState = 1;
}

/* The decomposition sent until rb-esp 1.7.3, Madgwick_GetEuler(&pitch, &roll, ...) */
static void old_euler(const float q[4], float *pitch, float *roll)
{
    *pitch = atan2f(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2])) * R2D;
    *roll = asinf(2 * (q[0] * q[2] - q[3] * q[1])) * R2D;
}

void tearDown(void) {}

/* =============================================================================
 * Euler angles
 * ========================================================================== */

void test_euler_round_trips_aviation_attitudes(void)
{
    const float cases[][3] = {
        {0, 0, 0}, {10, 0, 0}, {0, 30, 0}, {20, 60, 45}, {-15, -45, -120}, {45, 45, 170},
        {0, 120, 0}, {23, -155, 0}, {34, -134, 30}, {-10, -59, 0}, {60, 0, 0}, {89, 0, 0},
        {-89, 0, 0}, {30, 180, 0}, {-30, 179, 90}, {5, -179, -90},
    };
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++)
    {
        float q[4], p, r, y;
        q_to_array(from_aviation(cases[i][0], cases[i][1], cases[i][2]), q);
        RB02_Att_EulerAviation(q, &p, &r, &y);
        char msg[64];
        snprintf(msg, sizeof msg, "case %u: %.0f/%.0f/%.0f", i, cases[i][0], cases[i][1], cases[i][2]);
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.05f, cases[i][0], p, msg);
        if (fabsf(cases[i][0]) < 89)
        {
            TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.05f, 0.0f, wrap180(r - cases[i][1]), msg);
            TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.05f, 0.0f, wrap180(y - cases[i][2]), msg);
        }
    }
}

void test_euler_small_angles_keep_the_signs_sent_until_1_7_3(void)
{
    /* RB-01 and the screens must see the same signs in normal flight: the
     * old decomposition, Madgwick_GetEuler(&pitch, &roll, ...), and the new one
     * agree to first order */
    const float cases[][2] = {{5, 0}, {-5, 0}, {0, 8}, {0, -8}, {4, -6}, {-3, 7}};
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++)
    {
        float q[4], p, r, y, oldPitch, oldRoll;
        q_to_array(from_aviation(cases[i][0], cases[i][1], 0), q);
        RB02_Att_EulerAviation(q, &p, &r, &y);
        old_euler(q, &oldPitch, &oldRoll);
        TEST_ASSERT_FLOAT_WITHIN(0.3f, oldPitch, p);
        TEST_ASSERT_FLOAT_WITHIN(0.3f, oldRoll, r);
    }
}

void test_inverted_is_roll_beyond_90_not_pitch_beyond_90(void)
{
    /* 14:04:57Z: the G5 read pitch 23, roll -155. Until 1.7.3 that was sent
     * as pitch 154.9, roll -22.9; the RB-01 rejected it (|pitch| > 90) */
    float q[4], p, r, y, oldPitch, oldRoll;
    q_to_array(from_aviation(23, -155, 0), q);
    old_euler(q, &oldPitch, &oldRoll);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 154.9f, oldPitch);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, -22.9f, oldRoll);

    RB02_Att_EulerAviation(q, &p, &r, &y);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 23.0f, p);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, -155.0f, r);
}

void test_euler_pitch_never_leaves_plus_minus_90(void)
{
    float q[4], p, r, y;
    for (int pitch = -180; pitch <= 180; pitch += 7)
        for (int roll = -180; roll <= 180; roll += 11)
        {
            q_to_array(from_aviation((float)pitch, (float)roll, 33), q);
            RB02_Att_EulerAviation(q, &p, &r, &y);
            TEST_ASSERT_TRUE(p >= -90.0f && p <= 90.0f);
            TEST_ASSERT_TRUE(r > -180.01f && r <= 180.01f);
        }
}

/* =============================================================================
 * Output smoothing
 * ========================================================================== */

void test_smoothing_with_factor_zero_passes_through(void)
{
    float qf[4] = {0}, q[4];
    q_to_array(from_aviation(10, 20, 30), q);
    RB02_Att_SmoothQuaternion(qf, q, 0);
    for (int i = 0; i < 4; i++)
        TEST_ASSERT_EQUAL_FLOAT(q[i], qf[i]);
}

void test_smoothing_takes_the_short_way_through_roll_180(void)
{
    /* Inverted, rolling from 170 through 180 to -170: averaging the angles,
     * as until 1.7.3, swept the horizon through 0, upright */
    float qf[4] = {0}, q[4], p, r, y;
    q_to_array(from_aviation(0, 170, 0), q);
    RB02_Att_SmoothQuaternion(qf, q, 5);
    for (int roll = 170; roll <= 190; roll++)
    {
        q_to_array(from_aviation(0, (float)roll, 0), q);
        RB02_Att_SmoothQuaternion(qf, q, 5);
        RB02_Att_EulerAviation(qf, &p, &r, &y);
        TEST_ASSERT_TRUE_MESSAGE(fabsf(r) > 160.0f, "the smoothed roll stays inverted");
    }
}

void test_smoothing_treats_q_and_minus_q_alike(void)
{
    float qf[4] = {0}, q[4], qn[4], p, r, y;
    q_to_array(from_aviation(10, 40, 0), q);
    for (int i = 0; i < 4; i++)
        qn[i] = -q[i];
    RB02_Att_SmoothQuaternion(qf, q, 5);
    for (int i = 0; i < 20; i++)
        RB02_Att_SmoothQuaternion(qf, (i & 1) ? qn : q, 5);
    RB02_Att_EulerAviation(qf, &p, &r, &y);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.0f, p);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 40.0f, r);
}

/* =============================================================================
 * GPS compensation
 * ========================================================================== */

void test_gps_compensation_level_matches_the_old_axes(void)
{
    /* Wings level the result is what 1.7.3 subtracted: lateral from the right
     * wing axis, along-track from the nose axis */
    float q[4] = {1, 0, 0, 0}, body[3];
    RB02_Att_GpsCompensation(q, 0.2f, -0.5f, body);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.5f, body[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.2f, body[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, body[2]);
}

void test_gps_compensation_restores_gravity_in_a_coordinated_turn(void)
{
    /* 60 deg left bank, coordinated: the accelerometer reads 2 g straight up
     * the body, the GPS track rate gives a -tan(60) g centripetal acceleration.
     * Compensated, the reading must be gravity as seen by a 60 deg banked body */
    for (int bank = -75; bank <= 75; bank += 15)
    {
        float q[4], body[3];
        q_to_array(from_aviation(0, (float)bank, 77), q);
        float lat = tanf(bank * D2R); /* right bank turns right */
        float load = 1.0f / cosf(bank * D2R);
        RB02_Att_GpsCompensation(q, 0, lat, body);
        float f[3] = {0 - body[0], 0 - body[1], load - body[2]};
        /* gravity in the body: R^T (0, 0, 1) = third row of R */
        float expect[3] = {2 * (q[1] * q[3] - q[0] * q[2]), 2 * (q[2] * q[3] + q[0] * q[1]), 1 - 2 * (q[1] * q[1] + q[2] * q[2])};
        for (int i = 0; i < 3; i++)
            TEST_ASSERT_FLOAT_WITHIN(1e-3f, expect[i], f[i]);
    }
}

void test_gps_compensation_is_off_near_the_vertical(void)
{
    float q[4], body[3];
    q_to_array(from_aviation(85, 0, 0), q);
    RB02_Att_GpsCompensation(q, 1.0f, 1.0f, body);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, body[0]);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, body[1]);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, body[2]);
}

/* =============================================================================
 * Accelerometer trust against load factor
 * ========================================================================== */

void test_accelerometer_trust_is_full_at_1g(void)
{
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.96f, RB02_Att_AlphaForLoad(1.0f, 0.96f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.96f, RB02_Att_AlphaForLoad(1.0f + RB02_ATT_LOAD_FULL, 0.96f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.96f, RB02_Att_AlphaForLoad(1.0f - RB02_ATT_LOAD_FULL, 0.96f));
}

void test_accelerometer_is_ignored_at_the_top_of_a_manoeuvre_and_in_a_pull(void)
{
    /* Until 1.7.3 trust grew as the load fell: highest at 0 g */
    TEST_ASSERT_EQUAL_FLOAT(1.0f, RB02_Att_AlphaForLoad(0.4f, 0.96f));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, RB02_Att_AlphaForLoad(0.0f, 0.96f));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, RB02_Att_AlphaForLoad(1.5f, 0.96f));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, RB02_Att_AlphaForLoad(3.0f, 0.96f));
}

void test_accelerometer_trust_fades_monotonically(void)
{
    float last = RB02_Att_AlphaForLoad(1.0f, 0.5f);
    for (float g = 1.0f; g <= 1.6f; g += 0.01f)
    {
        float a = RB02_Att_AlphaForLoad(g, 0.5f);
        TEST_ASSERT_TRUE(a >= last - 1e-6f);
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, a, RB02_Att_AlphaForLoad(2.0f - g, 0.5f));
        last = a;
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.75f, RB02_Att_AlphaForLoad(1.25f, 0.5f));
}

/* =============================================================================
 * Gyro calibration, pure
 * ========================================================================== */

static RB02_GyroCalResult feed_window(RB02_GyroCal *cal, float bx, float by, float bz, float n,
                                     float rateStart, float rateEnd)
{
    RB02_GyroCalResult res = RB02_GYROCAL_COLLECTING;
    for (uint16_t i = 0; i < cal->window && res == RB02_GYROCAL_COLLECTING; i++)
    {
        float rate = rateStart + (rateEnd - rateStart) * i / cal->window;
        res = RB02_GyroCal_Add(cal, bx + rate + noise(n), by + noise(n), bz + noise(n));
    }
    return res;
}

void test_gyrocal_accepts_a_still_aircraft_with_engine_vibration(void)
{
    RB02_GyroCal cal;
    RB02_GyroCal_Start(&cal, 125);
    TEST_ASSERT_EQUAL(RB02_GYROCAL_ACCEPTED, feed_window(&cal, 0.2f, -0.15f, 0.1f, 0.3f, 0, 0));
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.2f, cal.mean[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, -0.15f, cal.mean[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.1f, cal.mean[2]);
}

void test_gyrocal_accepts_a_large_sensor_offset(void)
{
    /* The 2026-12-14 1.75" bench unit: -1.75 deg/s on X at rest, every window
     * was rejected as a turn with the former 1 deg/s limit and CAGE gave up.
     * Units in the field have offsets up to 15 deg/s. */
    RB02_GyroCal cal;
    RB02_GyroCal_Start(&cal, 125);
    TEST_ASSERT_EQUAL(RB02_GYROCAL_ACCEPTED, feed_window(&cal, -1.75f, -0.32f, -0.05f, 0.1f, 0, 0));
    TEST_ASSERT_FLOAT_WITHIN(0.03f, -1.75f, cal.mean[0]);
    TEST_ASSERT_EQUAL(RB02_GYROCAL_ACCEPTED, feed_window(&cal, 14.5f, -14.5f, 0, 0.1f, 0, 0));
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 14.5f, cal.mean[0]);
}

void test_gyrocal_rejects_a_rate_beyond_the_sensor_offset(void)
{
    RB02_GyroCal cal;
    RB02_GyroCal_Start(&cal, 125);
    TEST_ASSERT_EQUAL(RB02_GYROCAL_REJECTED, feed_window(&cal, 0.1f, 0, 0, 0.1f, 16.0f, 16.0f));
    TEST_ASSERT_EQUAL(RB02_GYROCAL_TOO_LARGE, cal.reason);
}

void test_gyrocal_rejects_a_turn_starting_in_the_window(void)
{
    RB02_GyroCal cal;
    RB02_GyroCal_Start(&cal, 125);
    /* 0 to 0.8 deg/s: the mean stays under the bias limit, the halves differ */
    TEST_ASSERT_EQUAL(RB02_GYROCAL_REJECTED, feed_window(&cal, 0, 0, 0, 0.05f, 0, 0.8f));
    TEST_ASSERT_EQUAL(RB02_GYROCAL_DRIFTING, cal.reason);
}

void test_gyrocal_rejects_heavy_vibration_or_manoeuvring(void)
{
    RB02_GyroCal cal;
    RB02_GyroCal_Start(&cal, 125);
    TEST_ASSERT_EQUAL(RB02_GYROCAL_REJECTED, feed_window(&cal, 0, 0, 0, 1.5f, 0, 0));
    TEST_ASSERT_EQUAL(RB02_GYROCAL_NOT_STILL, cal.reason);
}

void test_gyrocal_on_the_ground_with_the_engine_running(void)
{
    /* 30 s of the 2026-12-12 flight on the ground, engine running, as logged at
     * 10 Hz: every 5 s window is accepted and agrees with the 30 s mean. The
     * 3 samples 0.5 s apart of 1.7.3 were off by up to 0.38 deg/s on such data. */
    fixture_lines_t f = fixture_lines_load(FIXTURE("attitude_20261212_engine_ground.nmea"));
    char fields[20][FIXTURE_FIELD_MAX];
    float all[3] = {0};
    int n = 0;
    for (int i = 0; i < f.count; i++)
    {
        TEST_ASSERT_TRUE(fixture_fields(f.line[i], fields, 20) >= 18);
        for (int a = 0; a < 3; a++)
            all[a] += (float)atof(fields[7 + a]);
        n++;
    }
    TEST_ASSERT_EQUAL(300, n);

    RB02_GyroCal cal;
    RB02_GyroCal_Start(&cal, 50);
    int accepted = 0;
    for (int i = 0; i < f.count; i++)
    {
        fixture_fields(f.line[i], fields, 20);
        RB02_GyroCalResult res = RB02_GyroCal_Add(&cal, (float)atof(fields[7]), (float)atof(fields[8]), (float)atof(fields[9]));
        TEST_ASSERT_NOT_EQUAL(RB02_GYROCAL_REJECTED, res);
        if (res == RB02_GYROCAL_ACCEPTED)
        {
            accepted++;
            for (int a = 0; a < 3; a++)
                TEST_ASSERT_FLOAT_WITHIN(0.08f, all[a] / n, cal.mean[a]);
        }
    }
    TEST_ASSERT_EQUAL(6, accepted);
    fixture_lines_free(&f);
}

/* =============================================================================
 * The filter chain
 * ========================================================================== */

void test_boot_calibration_waits_out_a_taxi_turn(void)
{
    const float bias[3] = {0.25f, -0.15f, 0.1f};
    rs_ahrs_calibrate(&ahrs, 125, 0);
    int rejected = 0;
    /* 20 s of taxi turn at 20 deg/s, engine vibration */
    for (int i = 0; i < 500; i++)
    {
        driver_step(1, 0, 0, bias[0] + 20.0f + noise(0.2f), bias[1] + noise(0.2f), bias[2] + noise(0.2f), 40);
        rejected += verdict == RB02_GYROCAL_REJECTED;
        TEST_ASSERT_FALSE_MESSAGE(rs_ahrs_valid(&ahrs), "no attitude without a bias");
    }
    TEST_ASSERT_EQUAL(4, rejected);
    TEST_ASSERT_TRUE(ahrs.calibrating);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, ahrs.bias[0]);

    /* Stopped at the holding point */
    for (int i = 0; i < 250 && ahrs.calibrating; i++)
        driver_step(1, 0, 0, bias[0] + noise(0.2f), bias[1] + noise(0.2f), bias[2] + noise(0.2f), 40);
    TEST_ASSERT_EQUAL(RB02_GYROCAL_ACCEPTED, verdict);
    TEST_ASSERT_TRUE(ahrs.bias_ok);
    for (int k = 0; k < 3; k++)
        TEST_ASSERT_FLOAT_WITHIN(0.04f, -bias[k], ahrs.bias[k]);
}

void test_cage_gives_up_and_keeps_the_bias(void)
{
    ahrs.bias[0] = -0.2f;
    ahrs.bias_ok = true;
    rs_ahrs_calibrate(&ahrs, 125, RS_AHRS_CAGE_WINDOWS);
    int rejected = 0;
    for (int i = 0; i < 1000 && ahrs.calibrating; i++)
    {
        driver_step(1, 0, 0, 20.0f, 0, 0, 40);
        rejected += verdict == RB02_GYROCAL_REJECTED;
    }
    TEST_ASSERT_EQUAL(RS_AHRS_CAGE_WINDOWS, rejected);
    TEST_ASSERT_FALSE(ahrs.calibrating);
    TEST_ASSERT_TRUE(ahrs.bias_ok);
    TEST_ASSERT_EQUAL_FLOAT(-0.2f, ahrs.bias[0]);
}

void test_gyro_low_pass_applies_the_panel_alignment_once(void)
{
    ahrs.panel[1] = 5;
    ahrs.filter_gyro = 4;
    for (int i = 0; i < 300; i++)
        driver_step(1, 0, 0, 0, 0, 100.0f, 40);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 100.0f * cosf(5 * D2R), ahrs.gyro[2]);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 100.0f * sinf(5 * D2R), ahrs.gyro[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, ahrs.gyro[1]);
}

/* The signs of each axis, one at a time, against RB-01's meaning of them */
void test_signs_of_every_axis(void)
{
    ahrs.bias_ok = true;
    for (int i = 0; i < 200; i++) /* right wing down 20: gravity pulls the reading to the left wing */
        driver_step(cosf(20 * D2R), -sinf(20 * D2R), 0.0001f, 0, 0, 0, 50);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 20.0f, ahrs.roll);
    setUp();
    for (int i = 0; i < 200; i++) /* nose up 10 */
        driver_step(cosf(10 * D2R), 0.0001f, sinf(10 * D2R), 0, 0, 0, 50);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 10.0f, ahrs.pitch);

    /* And the gyro agrees, the accelerometer ignored (2 g) */
    setUp();
    ahrs.load = 2;
    for (int i = 0; i < 20; i++)
        driver_step(2, 0.001f, 0, 0, 0, 20, 50);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 20.0f, ahrs.roll);
    setUp();
    ahrs.load = 2;
    for (int i = 0; i < 20; i++)
        driver_step(2, 0.001f, 0, 0, 10, 0, 50);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 10.0f, ahrs.pitch);
    setUp();
    ahrs.load = 2;
    for (int i = 0; i < 600; i++)
        driver_step(2, 0.001f, 0, -3, 0, 0, 50); /* standard rate right */
    TEST_ASSERT_FLOAT_WITHIN(0.1f, -3.0f, ahrs.yaw_rate);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, -90.0f, ahrs.yaw);
}

void test_a_gap_restarts_the_filter_and_withholds_the_attitude(void)
{
    ahrs.bias_ok = true;
    for (int i = 0; i < 80; i++)
        driver_step(1, 0.0001f, 0, 0, 0, 0, 50);
    TEST_ASSERT_TRUE(rs_ahrs_valid(&ahrs));
    driver_step(1, 0.0001f, 0, 0, 0, 0, 10000);
    TEST_ASSERT_FALSE(rs_ahrs_valid(&ahrs));
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(1.0f, 0.0f, ahrs.roll, "the gap is not integrated");
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, ahrs.pitch);
    TEST_ASSERT_TRUE(ahrs.bias_ok);
    for (int i = 0; i < 80; i++)
        driver_step(1, 0.0001f, 0, 0, 0, 0, 50);
    TEST_ASSERT_TRUE(rs_ahrs_valid(&ahrs));
}

void test_not_settled_until_the_filter_agrees_with_gravity(void)
{
    ahrs.bias_ok = true;
    float worst = 0;
    int first = 0;
    for (int i = 1; i < 400; i++) /* powered on banked 60 degrees */
    {
        driver_step(cosf(60 * D2R), -sinf(60 * D2R), 0.0001f, 0, 0, 0, 50);
        if (!rs_ahrs_valid(&ahrs))
            continue;
        first = first ? first : i;
        worst = fmaxf(worst, fabsf(ahrs.roll - 60));
    }
    TEST_ASSERT_TRUE(first > 0);
    TEST_ASSERT_TRUE_MESSAGE(worst < 2.0f, "no half-found attitude is sent");
}

/* An MPU-6500 that reads 1.11 g at rest kept the node silent for ever */
void test_settles_with_an_accelerometer_that_reads_too_much(void)
{
    ahrs.bias_ok = true;
    for (int i = 0; i < 80; i++)
        driver_step(1.11f, 0.0001f, 0, 0, 0, 0, 50);
    TEST_ASSERT_TRUE(rs_ahrs_valid(&ahrs));
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 0, ahrs.roll);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 0, ahrs.pitch);
}

void test_not_settled_while_the_accelerometer_is_not_gravity(void)
{
    ahrs.bias_ok = true;
    for (int i = 0; i < 400; i++) /* over the limit */
        driver_step(2.2f, 0.0001f, 0, 0, 0, 0, 50);
    TEST_ASSERT_FALSE(rs_ahrs_valid(&ahrs));
    /* Within it, but the filter does not follow 1.5 g and never agrees with its direction */
    rs_ahrs_restart(&ahrs);
    for (int i = 0; i < 400; i++)
        driver_step(1.5f * cosf(40 * D2R), -1.5f * sinf(40 * D2R), 0.0001f, 0, 0, 0, 50);
    TEST_ASSERT_FALSE(rs_ahrs_valid(&ahrs));
}

/* =============================================================================
 * Replays of the 2026-12-12 flight through the driver
 * ========================================================================== */

typedef struct
{
    float roll, pitch, accel[3], gyro[3], gpsAlong, gpsRight;
} rbatt_row_t;

static int load_rbatt(const char *path, rbatt_row_t *rows, int max)
{
    fixture_lines_t f = fixture_lines_load(path);
    char fields[20][FIXTURE_FIELD_MAX];
    int n = 0;
    for (int i = 0; i < f.count && n < max; i++)
    {
        if (!fixture_is(f.line[i], "RBATT") || fixture_fields(f.line[i], fields, 20) < 18)
            continue;
        rbatt_row_t *r = &rows[n++];
        r->roll = (float)atof(fields[1]);
        r->pitch = (float)atof(fields[2]);
        for (int a = 0; a < 3; a++)
        {
            r->accel[a] = (float)atof(fields[4 + a]);
            r->gyro[a] = (float)atof(fields[7 + a]);
        }
        r->gpsAlong = (float)atof(fields[10]);
        r->gpsRight = (float)atof(fields[11]);
    }
    fixture_lines_free(&f);
    return n;
}

/* The logged values are already filtered and aligned: the driver filters are
 * off, so GyroFiltered and AccelFiltered are the logged numbers. The pilot's
 * filter setting, alpha 0.98 at 1 g in the old schedule, is 0.96. */
static void replay_start(const rbatt_row_t *first)
{
    ahrs.alpha_base = 0.96f;
    ahrs.filter_out = 5;
    quat_t q = from_old_order(first->pitch, first->roll);
    q_to_array(q, ahrs.filter.q);
}

static void replay_row(const rbatt_row_t *r, float yawGyroOffset)
{
    gpsAlong = r->gpsAlong;
    gpsRight = r->gpsRight;
    driver_step(r->accel[0], r->accel[1], r->accel[2], r->gyro[0] + yawGyroOffset, r->gyro[1], r->gyro[2], 100);
}

void test_replay_slow_roll_goes_inverted_without_pitch_beyond_90(void)
{
    /* 14:04:57Z: a slow roll, -75 deg/s for 4.5 s at 0.4 g. The RB-02 sent
     * roll -47 then pitch 110..145, the RB-01 rejected 22 sentences. */
    static rbatt_row_t rows[400];
    int n = load_rbatt(FIXTURE("attitude_20261212_slow_roll.nmea"), rows, 400);
    TEST_ASSERT_EQUAL(271, n);
    int loggedRejected = 0;
    for (int i = 0; i < n; i++)
        loggedRejected += fabsf(rows[i].pitch) > 90;
    TEST_ASSERT_EQUAL(22, loggedRejected);

    replay_start(&rows[0]);
    float maxAbsRoll = 0, maxAbsPitch = 0;
    for (int i = 0; i < n; i++)
    {
        replay_row(&rows[i], 0);
        maxAbsRoll = fmaxf(maxAbsRoll, fabsf(ahrs.roll));
        maxAbsPitch = fmaxf(maxAbsPitch, fabsf(ahrs.pitch));
        if (verbose() && i % 5 == 0)
            printf("row %3d logged %6.1f/%6.1f  now %6.1f/%7.1f\n", i, rows[i].pitch, rows[i].roll, ahrs.pitch, ahrs.roll);
    }
    TEST_ASSERT_TRUE_MESSAGE(maxAbsRoll > 170.0f, "the roll passes through inverted");
    TEST_ASSERT_TRUE_MESSAGE(maxAbsPitch < 60.0f, "the nose stays below 60 degrees");
    /* Back to level at the end, as the logged attitude */
    TEST_ASSERT_TRUE(tilt_between(ahrs.pitch, ahrs.roll, rows[n - 1].pitch, rows[n - 1].roll) < 8.0f);
}

typedef struct
{
    int row;
    float pitch, roll;
} g5_row_t;

static int load_g5(g5_row_t *rows, int max)
{
    FILE *f = fopen(FIXTURE("attitude_20261212_wingover_g5.csv"), "r");
    TEST_ASSERT_NOT_NULL(f);
    char line[160];
    int n = 0;
    while (fgets(line, sizeof line, f) && n < max)
    {
        float t;
        if (line[0] == '#' || line[0] == 'r')
            continue;
        if (sscanf(line, "%d,%f,%f,%f", &rows[n].row, &t, &rows[n].pitch, &rows[n].roll) == 4)
            n++;
    }
    fclose(f);
    return n;
}

/* The G5 reads about 5 degrees more pitch than this RB-02 in level flight */
#define G5_MOUNT_PITCH 5.0f

static float replay_wingover(float yawGyroOffset, float *errDuring, float *errAfter)
{
    static rbatt_row_t rows[1000];
    static g5_row_t g5[200];
    int n = load_rbatt(FIXTURE("attitude_20261212_wingover.nmea"), rows, 1000);
    int ng = load_g5(g5, 200);
    TEST_ASSERT_EQUAL(961, n);
    TEST_ASSERT_TRUE(ng > 90);

    replay_start(&rows[0]);
    int k = 0;
    float worst = 0;
    *errDuring = *errAfter = 0;
    for (int i = 0; i < n; i++)
    {
        replay_row(&rows[i], yawGyroOffset);
        while (k < ng && g5[k].row < i)
            k++;
        if (k < ng && g5[k].row == i)
        {
            float err = tilt_between(ahrs.pitch + G5_MOUNT_PITCH, ahrs.roll, g5[k].pitch, g5[k].roll);
            /* rows 120..320: the wingover and its roll-out, G5 time 53514..53534 s */
            if (i >= 120 && i <= 320)
                *errDuring = fmaxf(*errDuring, err);
            else if (i > 330)
                *errAfter = fmaxf(*errAfter, err);
            worst = fmaxf(worst, err);
            if (verbose())
                printf("row %3d G5 %6.1f/%6.1f  RB-02 %6.1f/%6.1f  err %5.1f\n", i, g5[k].pitch, g5[k].roll,
                       ahrs.pitch + G5_MOUNT_PITCH, ahrs.roll, err);
        }
    }
    return worst;
}

void test_replay_wingover_follows_the_g5(void)
{
    /* 14:52Z: with the calibration error the RB-02 read pitch 60 against the
     * G5's 2, for 35 s. The logged gyro still carries the -3.7 deg/s yaw offset
     * the 1.7.3 boot calibration wrote into the sensor (stationary after
     * landing, dump row 105688); a 1.7.4 calibration would not have, so it is
     * taken off here. */
    float during, after;
    replay_wingover(3.7f, &during, &after);
    if (verbose())
        printf("worst error: %.1f during, %.1f after\n", during, after);
    /* As flown: 58 degrees in pitch, 36 in roll */
    TEST_ASSERT_TRUE_MESSAGE(during < 15.0f, "within 15 degrees of the G5 through the wingover");
    TEST_ASSERT_TRUE_MESSAGE(after < 10.0f, "within 10 degrees of the G5 after it");
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_euler_round_trips_aviation_attitudes);
    RUN_TEST(test_euler_small_angles_keep_the_signs_sent_until_1_7_3);
    RUN_TEST(test_inverted_is_roll_beyond_90_not_pitch_beyond_90);
    RUN_TEST(test_euler_pitch_never_leaves_plus_minus_90);
    RUN_TEST(test_smoothing_with_factor_zero_passes_through);
    RUN_TEST(test_smoothing_takes_the_short_way_through_roll_180);
    RUN_TEST(test_smoothing_treats_q_and_minus_q_alike);
    RUN_TEST(test_gps_compensation_level_matches_the_old_axes);
    RUN_TEST(test_gps_compensation_restores_gravity_in_a_coordinated_turn);
    RUN_TEST(test_gps_compensation_is_off_near_the_vertical);
    RUN_TEST(test_accelerometer_trust_is_full_at_1g);
    RUN_TEST(test_accelerometer_is_ignored_at_the_top_of_a_manoeuvre_and_in_a_pull);
    RUN_TEST(test_accelerometer_trust_fades_monotonically);
    RUN_TEST(test_gyrocal_accepts_a_still_aircraft_with_engine_vibration);
    RUN_TEST(test_gyrocal_accepts_a_large_sensor_offset);
    RUN_TEST(test_gyrocal_rejects_a_rate_beyond_the_sensor_offset);
    RUN_TEST(test_gyrocal_rejects_a_turn_starting_in_the_window);
    RUN_TEST(test_gyrocal_rejects_heavy_vibration_or_manoeuvring);
    RUN_TEST(test_gyrocal_on_the_ground_with_the_engine_running);
    RUN_TEST(test_boot_calibration_waits_out_a_taxi_turn);
    RUN_TEST(test_cage_gives_up_and_keeps_the_bias);
    RUN_TEST(test_gyro_low_pass_applies_the_panel_alignment_once);
    RUN_TEST(test_signs_of_every_axis);
    RUN_TEST(test_a_gap_restarts_the_filter_and_withholds_the_attitude);
    RUN_TEST(test_not_settled_until_the_filter_agrees_with_gravity);
    RUN_TEST(test_settles_with_an_accelerometer_that_reads_too_much);
    RUN_TEST(test_not_settled_while_the_accelerometer_is_not_gravity);
    RUN_TEST(test_replay_slow_roll_goes_inverted_without_pitch_beyond_90);
    RUN_TEST(test_replay_wingover_follows_the_g5);
    return UNITY_END();
}
