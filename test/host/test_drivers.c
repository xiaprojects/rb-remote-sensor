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
 * test_drivers.c - the chip drivers on a scripted bus. The expected values are those
 * of the Go tests next to the drivers in roastbeef ba56ecbe. No real chip has confirmed them here.
 */
#include <math.h>
#include <string.h>

#include "rs_bmp388.h"
#include "rs_ms5611.h"
#include "rs_sensor.h"
#include "unity.h"

#if RS_AEROBATIC /* this file is built for both ranges */
#define G 2048
#define PICK(normal, aerobatic) (aerobatic)
#else
#define G 4096
#define PICK(normal, aerobatic) (normal)
#endif

/* ---- devices: 256 registers each ------------------------------------------------ */

typedef struct dev
{
    uint8_t addr;
    uint8_t regs[256];
    int writes;
    bool dead;
    void (*before_read)(struct dev *d, uint8_t reg, uint32_t len);
    void (*after_write)(struct dev *d, uint8_t reg);
    void (*receive)(struct dev *d, uint8_t *data, uint32_t len);
} dev_t;
static dev_t devs[3];
static uint32_t waited_ms;

static dev_t *find(uint8_t addr)
{
    for (unsigned i = 0; i < sizeof(devs) / sizeof(devs[0]); i++)
        if (devs[i].addr == addr && addr != 0 && !devs[i].dead)
            return &devs[i];
    return NULL;
}
static int b_read(void *ctx, uint8_t addr, uint8_t reg, uint8_t *data, uint32_t len)
{
    (void)ctx;
    dev_t *d = find(addr);
    if (d == NULL)
        return RB_MAG_ERR_BUS;
    if (d->before_read)
        d->before_read(d, reg, len);
    for (uint32_t i = 0; i < len; i++)
        data[i] = d->regs[(uint8_t)(reg + i)];
    return RB_MAG_OK;
}
static int b_write(void *ctx, uint8_t addr, uint8_t reg, const uint8_t *data, uint32_t len)
{
    (void)ctx;
    dev_t *d = find(addr);
    if (d == NULL)
        return RB_MAG_ERR_BUS;
    d->writes++;
    for (uint32_t i = 0; i < len; i++)
        d->regs[(uint8_t)(reg + i)] = data[i];
    if (d->after_write)
        d->after_write(d, reg);
    return RB_MAG_OK;
}
static void b_delay(void *ctx, uint32_t ms)
{
    (void)ctx;
    waited_ms += ms;
}
static int b_receive(void *ctx, uint8_t addr, uint8_t *data, uint32_t len)
{
    (void)ctx;
    dev_t *d = find(addr);
    if (d == NULL || d->receive == NULL)
        return RB_MAG_ERR_BUS;
    d->receive(d, data, len);
    return RB_MAG_OK;
}
static const rb_mag_bus_t bus = {.read = b_read, .write = b_write, .delay_ms = b_delay, .receive = b_receive};

void setUp(void)
{
    memset(devs, 0, sizeof(devs));
    waited_ms = 0;
}
void tearDown(void) {}

static void be16(uint8_t *p, int v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)v;
}
static void le16(uint8_t *p, int v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static rs_slot_t slot;
static float out[6];
static int poll(uint32_t ms)
{
    for (int k = 0; k < 6; k++)
        out[k] = NAN;
    return rs_slot_poll(&slot, &bus, ms, out);
}
static void imu_is(float a0, float a1, float a2, float g0, float g1, float g2)
{
    const float want[6] = {a0, a1, a2, g0, g1, g2};
    for (int k = 0; k < 6; k++)
        TEST_ASSERT_FLOAT_WITHIN(0.001f, want[k], out[k]);
}

/* ---- ICM-42688-P ----------------------------------------------------------------- */

static void icm_write(dev_t *d, uint8_t reg)
{
    if (reg == 0x11) /* soft reset */
        memset(&d->regs[0x4E], 0, 5);
}

static void test_icm42688(void)
{
    dev_t *d = &devs[0];
    *d = (dev_t){.addr = 0x69, .after_write = icm_write};
    d->regs[0x75] = 0x68; /* another chip: never written */
    rs_slot_init(&slot, rs_imu_drivers);
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_OFFLINE, poll(0));
    TEST_ASSERT_EQUAL_INT(0, d->writes);

    d->regs[0x75] = 0x47;
    static const int raw[6] = {G, -G / 2, 0, PICK(2620, 328), PICK(-5240, -656), PICK(26200, 3280)};
    for (int k = 0; k < 6; k++)
        be16(&d->regs[0x1F + 2 * k], raw[k]);
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, poll(5000));
    TEST_ASSERT_EQUAL_STRING("ICM-42688-P", slot.driver->name);
    TEST_ASSERT_EQUAL_HEX8(0x0F, d->regs[0x4E]);
    TEST_ASSERT_EQUAL_HEX8(PICK(0x89, 0x29), d->regs[0x4F]);
    TEST_ASSERT_EQUAL_HEX8(PICK(0x29, 0x09), d->regs[0x50]);
    TEST_ASSERT_EQUAL_HEX8(0x77, d->regs[0x52]);
    imu_is(1, -0.5f, 0, 10, -20, 100);

    be16(&d->regs[0x1F], -32768); /* not ready */
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_BUS, poll(5050));
    be16(&d->regs[0x1F], 4095);
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, poll(5100));
    d->regs[0x50] = 0x06; /* it reset by itself: 16 g */
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_BUS, poll(5150));
    d->regs[0x50] = PICK(0x29, 0x09);
    int r = RB_MAG_OK;
    for (int i = 0; i < RS_FROZEN_READS; i++) /* the same bytes for a second */
        r = poll(5200);
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_BUS, r);
}

/* ---- QMI8658 ----------------------------------------------------------------------- */

static bool qmi_running;
static int qmi_torn;
static void qmi_read(dev_t *d, uint8_t reg, uint32_t len)
{
    /* A new sample before each data read; qmi_torn of them land in the middle */
    if (reg != 0x30 || !qmi_running)
        return;
    if (len > 3)
        d->regs[0x30]++;
    else if (qmi_torn > 0)
    {
        qmi_torn--;
        d->regs[0x30]++;
        le16(&d->regs[0x35], G);
    }
}

static void test_qmi8658(void)
{
    static const uint8_t strangers[][2] = {{0x6C, 0x7C}, {0x05, 0x00}, {0x05, 0x06}, {0x05, 0xFF}};
    dev_t *d = &devs[0];
    for (int i = 0; i < 4; i++)
    {
        *d = (dev_t){.addr = 0x6B};
        memcpy(d->regs, strangers[i], 2);
        TEST_ASSERT_FALSE(rs_imu_qmi8658.probe(&bus, 0x6B));
    }
    for (int i = 0; i < 2; i++)
    {
        *d = (dev_t){.addr = i ? 0x6A : 0x6B, .before_read = qmi_read};
        d->regs[0] = 0x05;
        d->regs[1] = i ? 0x79 : 0x7C;
        static const int raw[6] = {G, -G / 2, 0, PICK(2560, 320), PICK(-5120, -640), PICK(25600, 3200)};
        for (int k = 0; k < 6; k++)
            le16(&d->regs[0x35 + 2 * k], raw[k]);
        qmi_running = true;
        qmi_torn = 0;
        rs_slot_init(&slot, rs_imu_drivers);
        TEST_ASSERT_EQUAL_INT(RB_MAG_OK, poll(0));
        TEST_ASSERT_EQUAL_STRING("QMI8658", slot.driver->name);
        static const uint8_t want[][2] = {
            {2, 0x40}, {3, PICK(0x25, 0x35)}, {4, PICK(0x35, 0x65)}, {6, 0x11}, {8, 0x03}};
        for (int k = 0; k < 5; k++)
            TEST_ASSERT_EQUAL_HEX8(want[k][1], d->regs[want[k][0]]);
        imu_is(1, -0.5f, 0, 10, -20, 100);
    }
    /* A sample that lands during the read is read again; one every time is an error */
    le16(&d->regs[0x35], G + 255);
    qmi_torn = 1;
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, poll(50));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, out[0]);
    qmi_torn = 100;
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_BUS, poll(100));
    qmi_torn = 0;
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, poll(150));
    /* Stopped: never an old sample, then an error */
    qmi_running = false;
    TEST_ASSERT_EQUAL_INT(RB_MAG_NO_DATA, poll(200));
    TEST_ASSERT_EQUAL_INT(RB_MAG_NO_DATA, poll(250));
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_BUS, poll(300));
    qmi_running = true;
    d->regs[4] = 0; /* the range is gone */
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_BUS, poll(350));
}

/* ---- BMI088 -------------------------------------------------------------------------- */

static void bmi_gyro_write(dev_t *d, uint8_t reg)
{
    if (reg == 0x10)
        d->regs[0x10] |= 0x80; /* as the chip does */
}

static void test_bmi088(void)
{
    dev_t *g = &devs[0], *a = &devs[1];
    *g = (dev_t){.addr = 0x68, .after_write = bmi_gyro_write};
    g->regs[0] = 0x0F;
    *a = (dev_t){.addr = 0x18};
    a->regs[0] = 0x33; /* some other accelerometer */
    rs_slot_init(&slot, rs_imu_drivers);
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_OFFLINE, poll(0));
    TEST_ASSERT_EQUAL_INT(0, g->writes + a->writes);

    a->addr = 0x19;
    a->regs[0] = 0x1E;
    le16(&g->regs[0x02], PICK(26214, 3277)); /* 100 deg/s */
    le16(&a->regs[0x16], PICK(5461, 2731)); /* 1 g */
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, poll(5000));
    TEST_ASSERT_EQUAL_STRING("BMI088", slot.driver->name);
    TEST_ASSERT_EQUAL_HEX8(0x04, a->regs[0x7D]);
    TEST_ASSERT_EQUAL_HEX8(PICK(0x01, 0x02), a->regs[0x41]);
    TEST_ASSERT_EQUAL_HEX8(0x87, a->regs[0x40]);
    TEST_ASSERT_EQUAL_HEX8(PICK(0x04, 0x01), g->regs[0x0F]);
    TEST_ASSERT_EQUAL_STRING("BMI088", slot.driver->chip_at(&bus, 0x19, 0x19));
    TEST_ASSERT_EQUAL_STRING("BMI088 gyro", slot.driver->chip_at(&bus, 0x19, 0x68));
    TEST_ASSERT_NULL(slot.driver->chip_at(&bus, 0x19, 0x76));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 100.0f, out[3]);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, out[2]);
    a->regs[0x7D] = 0; /* the accelerometer alone reset */
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_BUS, poll(5050));
    a->regs[0x7D] = 4;
    g->dead = true;
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_BUS, poll(5100));
}

/* ---- MPU-9250 / MPU-6500 ------------------------------------------------------------- */

static void test_mpu6500(void)
{
    dev_t *d = &devs[0];
    *d = (dev_t){.addr = 0x68};
    d->regs[0x75] = 0x70;
    static const int raw[7] = {G, -G / 2, 0, 0, PICK(1310, 328), PICK(-2620, -656), PICK(13100, 3280)};
    for (int k = 0; k < 7; k++)
        be16(&d->regs[0x3B + 2 * k], raw[k]);
    rs_slot_init(&slot, rs_imu_drivers);
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, poll(0));
    static const uint8_t want[4] = {0x06, PICK(0x00, 0x10), PICK(0x10, 0x18), 0x06};
    TEST_ASSERT_EQUAL_HEX8_ARRAY(want, &d->regs[0x1A], 4);
    imu_is(1, -0.5f, 0, 10, -20, 100);
    TEST_ASSERT_EQUAL_STRING("MPU-6500 (no compass)", slot.driver->chip_at(&bus, 0x68, 0x68));
    memset(&d->regs[0x1A], 0, 4); /* it reset by itself: 250 deg/s too, but no filter */
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_BUS, poll(50));
}

/* ---- GY-85: ITG3205 and ADXL345 -------------------------------------------------------- */

static void test_gy85(void)
{
    dev_t *g = &devs[0], *a = &devs[1];
    *g = (dev_t){.addr = 0x68};
    g->regs[0] = 0x69;
    *a = (dev_t){.addr = 0x53};
    a->regs[0] = 0x00; /* something else, as an ENS160 */
    rs_slot_init(&slot, rs_imu_drivers);
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_OFFLINE, poll(0));
    a->regs[0] = 0xE5;
    g->regs[0] = 0x71; /* not this gyro */
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_OFFLINE, poll(5000));
    TEST_ASSERT_EQUAL_INT(0, g->writes + a->writes);

    for (int alt = 0; alt < 2; alt++)
    {
        g->addr = alt ? 0x69 : 0x68;
        a->addr = alt ? 0x1D : 0x53;
        g->regs[0] = alt ? 0x68 : 0x69; /* bit 0 is not defined */
        le16(&a->regs[0x32], 256); /* counts of 3.9 mg */
        le16(&a->regs[0x34], -128);
        le16(&a->regs[0x36], 0);
        be16(&g->regs[0x1D], 144); /* counts of 1/14.375 deg/s */
        be16(&g->regs[0x1F], -288);
        be16(&g->regs[0x21], 1438);
        be16(&g->regs[0x1B], -13200); /* the temperature is before the axes */
        rs_slot_init(&slot, rs_imu_drivers);
        TEST_ASSERT_EQUAL_INT(RB_MAG_OK, poll(0));
        TEST_ASSERT_EQUAL_STRING("ITG3205+ADXL345", slot.driver->name);
        TEST_ASSERT_EQUAL_HEX8(0x1E, g->regs[0x16]);
        TEST_ASSERT_EQUAL_HEX8(0x04, g->regs[0x15]);
        TEST_ASSERT_EQUAL_HEX8(0x01, g->regs[0x3E]);
        TEST_ASSERT_EQUAL_HEX8(PICK(0x0A, 0x0B), a->regs[0x31]);
        TEST_ASSERT_EQUAL_HEX8(0x08, a->regs[0x2C]);
        TEST_ASSERT_EQUAL_HEX8(0x08, a->regs[0x2D]);
        imu_is(0.9984f, -0.4992f, 0, 10.017f, -20.035f, 100.035f);
        TEST_ASSERT_EQUAL_STRING("ADXL345", slot.driver->chip_at(&bus, g->addr, a->addr));
        TEST_ASSERT_EQUAL_STRING("ITG3205 gyro", slot.driver->chip_at(&bus, g->addr, g->addr));
        TEST_ASSERT_NULL(slot.driver->chip_at(&bus, g->addr, 0x1E));
    }
    a->regs[0x31] = 0; /* the accelerometer alone reset: 2 g, asleep */
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_BUS, poll(50));
    a->regs[0x31] = PICK(0x0A, 0x0B);
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, poll(100));
    g->regs[0x16] = 0;
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_BUS, poll(150));
    g->regs[0x16] = 0x1E;
    a->dead = true;
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_BUS, poll(200));
    a->dead = false;
    int x = RB_MAG_OK;
    for (int i = 0; i < RS_FROZEN_READS + 1; i++)
        x = poll(250);
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_BUS, x);
}

/* ---- BMP388 / BMP390 ------------------------------------------------------------------- */

/* The floating-point compensation of the datasheet, as an independent check */
static double bmp388_reference(const rs_bmp388_cal_t *c, double ut, double up, double *temp)
{
    double t1 = c->t1 * 256.0, t2 = c->t2 / 1073741824.0, t3 = c->t3 / 281474976710656.0;
    double d = ut - t1, t = d * t2 + d * d * t3;
    *temp = t;
    double p1 = (c->p1 - 16384.0) / 1048576.0, p2 = (c->p2 - 16384.0) / 536870912.0, p3 = c->p3 / 4294967296.0,
           p4 = c->p4 / 137438953472.0, p5 = c->p5 * 8.0, p6 = c->p6 / 64.0, p7 = c->p7 / 256.0, p8 = c->p8 / 32768.0,
           p9 = c->p9 / 281474976710656.0, p10 = c->p10 / 281474976710656.0, p11 = c->p11 / 36893488147419103232.0;
    double o1 = p5 + p6 * t + p7 * t * t + p8 * t * t * t;
    double o2 = up * (p1 + p2 * t + p3 * t * t + p4 * t * t * t);
    return o1 + o2 + up * up * (p9 + p10 * t) + up * up * up * p11;
}

static const uint8_t bmp388_cal[21] = {0x23, 0x6B, 0x3F, 0x4A, 0xF6, 0x2A, 0x01, 0x27, 0xF0, 0x23, 0x00,
                                       0x1B, 0x61, 0x39, 0x78, 0xF3, 0xF6, 0x6A, 0x43, 0x16, 0xC4};

static void test_bmp388_compensation(void)
{
    rs_bmp388_cal_t c;
    rs_bmp388_parse_cal(bmp388_cal, &c);
    TEST_ASSERT_EQUAL_UINT16(0x6B23, c.t1);
    TEST_ASSERT_EQUAL_INT8(-10, c.t3);
    TEST_ASSERT_EQUAL_INT8(-60, c.p11);
    int usable = 0;
    for (uint32_t ut = 7400000; ut <= 9000000; ut += 200000)
        for (uint32_t up = 4000000; up <= 9000000; up += 250000)
        {
            double t;
            double want = bmp388_reference(&c, ut, up, &t);
            if (want < 30000 || want > 125000 || t < -40 || t > 85)
                continue;
            int32_t t100;
            double got = (double)rs_bmp388_compensate(&c, ut, up, &t100) / 100.0;
            TEST_ASSERT_TRUE(fabs(got - want) < 1.0);
            TEST_ASSERT_TRUE(fabs(t100 / 100.0 - t) < 0.02);
            usable++;
        }
    TEST_ASSERT_TRUE(usable > 20);
}

static bool bmp_measuring;
static void bmp_read(dev_t *d, uint8_t reg, uint32_t len)
{
    (void)len;
    if (reg == 0x03)
        d->regs[0x03] = bmp_measuring ? 0x70 : 0x10;
}

static void test_bmp390(void)
{
    dev_t *d = &devs[0];
    *d = (dev_t){.addr = 0x77, .before_read = bmp_read};
    d->regs[0] = 0x58;
    rs_slot_init(&slot, rs_baro_drivers);
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_OFFLINE, poll(0));

    d->regs[0] = 0x60;
    memcpy(&d->regs[0x31], bmp388_cal, 21);
    rs_bmp388_cal_t c;
    rs_bmp388_parse_cal(bmp388_cal, &c);
    const uint32_t ut = 8200000, up = 6500000;
    double t, want = bmp388_reference(&c, ut, up, &t);
    for (int i = 0; i < 3; i++)
    {
        d->regs[0x04 + i] = (uint8_t)(up >> 8 * i);
        d->regs[0x07 + i] = (uint8_t)(ut >> 8 * i);
    }
    bmp_measuring = true;
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, poll(5000));
    TEST_ASSERT_EQUAL_STRING("BMP388/390", slot.driver->name);
    TEST_ASSERT_EQUAL_HEX8(0x33, d->regs[0x1B]);
    TEST_ASSERT_EQUAL_HEX8(0x0A, d->regs[0x1F]);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, (float)want, out[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, (float)t, out[1]);
    bmp_measuring = false; /* no new measurement: not the old one again */
    TEST_ASSERT_EQUAL_INT(RB_MAG_NO_DATA, poll(5500));
    bmp_measuring = true;
    d->regs[0x1B] = 0x00; /* asleep after a reset */
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_BUS, poll(6000));

    /* Blank calibration: not used */
    d->regs[0x31] = d->regs[0x32] = 0;
    rs_slot_init(&slot, rs_baro_drivers);
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_OFFLINE, poll(0));
}

/* ---- MS5611 ------------------------------------------------------------------------------- */

static uint16_t ms_prom[8] = {0, 40127, 36924, 23317, 23282, 33464, 28312, 0}; /* datasheet example */
static uint8_t ms_last, ms_conv;
static bool ms_bad_crc;
static bool ms_reset_or_converted;
static void ms_write(dev_t *d, uint8_t cmd)
{
    (void)d;
    ms_last = cmd;
    if (cmd < 0xA0)
        ms_reset_or_converted = true;
    if (cmd == 0x48 || cmd == 0x58)
        ms_conv = cmd;
}
static void ms_receive(dev_t *d, uint8_t *data, uint32_t len)
{
    (void)d;
    memset(data, 0, len);
    if (ms_last >= 0xA0)
        be16(data, ms_prom[(ms_last - 0xA0) / 2] + (ms_bad_crc && ms_last == 0xAE));
    else if (ms_last == 0x00 && ms_conv != 0)
    {
        uint32_t v = ms_conv == 0x48 ? 9085466 : 8569150;
        data[0] = (uint8_t)(v >> 16);
        data[1] = (uint8_t)(v >> 8);
        data[2] = (uint8_t)v;
        ms_conv = 0; /* a second read without a conversion gives 0 */
    }
}

static void test_ms5611(void)
{
    static const uint16_t an520[8] = {0x3132, 0x3334, 0x3536, 0x3738, 0x3940, 0x4142, 0x4344, 0x4500};
    TEST_ASSERT_EQUAL_HEX8(0xB, rs_ms5611_crc4(an520));
    int32_t t;
    TEST_ASSERT_EQUAL_INT32(100009, rs_ms5611_compensate(ms_prom, 9085466, 8569150, &t));
    TEST_ASSERT_EQUAL_INT32(2007, t);
    /* Below 20 deg C, dT = -200000: 2000 - 676 and then the second order, 18 */
    rs_ms5611_compensate(ms_prom, 9085466, 33464 * 256 - 200000, &t);
    TEST_ASSERT_EQUAL_INT32(2000 - 676 - 18, t);
    static const uint16_t blank[8] = {0};
    TEST_ASSERT_FALSE(rs_ms5611_prom_ok(blank));

    devs[0] = (dev_t){.addr = 0x76, .after_write = ms_write, .receive = ms_receive};
    ms_bad_crc = true;
    ms_reset_or_converted = false;
    rs_slot_init(&slot, rs_baro_drivers);
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_OFFLINE, poll(0));
    TEST_ASSERT_FALSE_MESSAGE(ms_reset_or_converted, "only PROM reads before it is identified");
    ms_bad_crc = false;
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, poll(5000));
    TEST_ASSERT_EQUAL_STRING("MS5611", slot.driver->name);
    TEST_ASSERT_EQUAL_FLOAT(100009.0f, out[0]);
    TEST_ASSERT_EQUAL_FLOAT(20.07f, out[1]);
    waited_ms = 0;
    poll(5500);
    TEST_ASSERT_TRUE(waited_ms <= 20); /* of the 50 ms loop */
}

/* ---- MS4525DO --------------------------------------------------------------------------------- */

static uint8_t pitot_frame[4];
static void pitot_receive(dev_t *d, uint8_t *data, uint32_t len)
{
    (void)d;
    memcpy(data, pitot_frame, len);
}
static void frame(uint8_t status, uint16_t counts)
{
    pitot_frame[0] = (uint8_t)(status << 6 | counts >> 8);
    pitot_frame[1] = (uint8_t)counts;
    pitot_frame[2] = 0x80;
    pitot_frame[3] = 0;
}

static void test_pitot(void)
{
    devs[0] = (dev_t){.addr = 0x28, .receive = pitot_receive};
    rs_slot_init(&slot, rs_pitot_drivers);
    memset(pitot_frame, 0xFF, 4); /* another chip, or a floating bus */
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_OFFLINE, poll(0));
    frame(0, 8191 + 100); /* 100 counts of 1.05 Pa */
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, poll(5000));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 104.7f, out[0]);
    frame(1, 8191 + 100); /* stale: the same conversion again */
    TEST_ASSERT_EQUAL_INT(RB_MAG_NO_DATA, poll(5050));
    frame(2, 8191 + 100); /* a fault */
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_BUS, poll(5100));
    TEST_ASSERT_EQUAL_INT(0, devs[0].writes);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_icm42688);
    RUN_TEST(test_qmi8658);
    RUN_TEST(test_bmi088);
    RUN_TEST(test_mpu6500);
    RUN_TEST(test_gy85);
    RUN_TEST(test_bmp388_compensation);
    RUN_TEST(test_bmp390);
    RUN_TEST(test_ms5611);
    RUN_TEST(test_pitot);
    return UNITY_END();
}
