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
 * test_ems.c - the thermocouple chips and the EMS model against simulated chips.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rs_nmea.h"
#include "rs_sentence.h"
#include "rs_sim_tc.h"
#include "unity.h"

static rs_sim_tc_t sim;
static rs_ems_t ems;
static int64_t now_us;
static char cyl[100], oat[100];
static int cyl_count, oat_count;
static char hello[RS_SENTENCE_MAX];
static int hello_count;
static char said[4096]; /* what the node logged, a line each */

static rs_ems_settings_t stored;
static bool have_stored;
static int saves;

static bool load(void *ctx, void *d, size_t n)
{
    (void)ctx;
    if (have_stored)
        memcpy(d, &stored, n);
    return have_stored;
}
static bool save(void *ctx, const void *d, size_t n)
{
    (void)ctx;
    memcpy(&stored, d, n);
    saves++;
    return have_stored = true;
}

static void on_send(void *ctx, const char *s, int len)
{
    (void)ctx;
    TEST_ASSERT_EQUAL_INT((int)strlen(s), len);
    TEST_ASSERT_EQUAL_STRING("\r\n", s + len - 2);
    char line[RS_SENTENCE_MAX];
    snprintf(line, sizeof(line), "%.*s", len - 2, s);
    TEST_ASSERT_TRUE(rs_nmea_valid(line));
    if (strncmp(line, "$RBDSP,", 7) == 0)
    {
        hello_count++;
        strcpy(hello, line);
        return;
    }
    *strchr(line, '*') = '\0';
    bool is_cyl = strncmp(line, "$RBCYL,", 7) == 0;
    TEST_ASSERT_TRUE(is_cyl || strncmp(line, "$RBEMS,", 7) == 0);
    strcpy(is_cyl ? cyl : oat, line);
    *(is_cyl ? &cyl_count : &oat_count) += 1;
}

static void on_log(void *ctx, rs_level_t level, const char *component, const char *line)
{
    (void)ctx;
    size_t used = strlen(said);
    snprintf(said + used, sizeof(said) - used, "%d,%s,%s\n", (int)level, component, line);
}

static void boot(uint16_t fitted)
{
    const rs_ems_config_t cfg = {.spi = sim.bus, .fitted = fitted, .send = on_send, .log = on_log, .storage = {load, save, NULL}, .serial = "F412FA9C1E20",
                                 .id = {.version = "1.0", .image = "RB-11-C3-EMS-K9", .chip = "esp32c3", .reset_reason = 1}};
    rs_ems_init(&ems, &cfg);
    cyl[0] = oat[0] = said[0] = '\0';
    cyl_count = oat_count = hello_count = 0;
}

static void run(int seconds)
{
    for (int i = 0; i < seconds * 20; i++)
        rs_ems_step(&ems, now_us += 50000);
}

void setUp(void)
{
    now_us = 0;
    have_stored = false;
    saves = 0;
    rs_sim_tc_init(&sim);
    static const float v[RS_EMS_PROBES] = {701, 712.25f, 723, 734, 181, 182.25f, 183, 184, -12.6f};
    memcpy(sim.celsius, v, sizeof(v));
    boot(0x1FF);
}
void tearDown(void) {}

/* MAX31855 and MAX31856 datasheet tables, as in rb-ems-esp32 test_max3185x.c */
static void test_decode(void)
{
    static const struct
    {
        uint32_t tc;
        float c;
    } a[] = {{0x1900, 1600}, {0x0FA0, 1000}, {0x0193, 100.75f}, {0x0064, 25}, {0x3FFF, -0.25f}, {0x3FFC, -1}, {0x3C18, -250}};
    float c;
    bool fault;
    for (unsigned i = 0; i < sizeof(a) / sizeof(a[0]); i++)
    {
        TEST_ASSERT_TRUE(rs_max31855_decode(a[i].tc << 18 | 0x1900, &c, &fault));
        TEST_ASSERT_FALSE(fault);
        TEST_ASSERT_EQUAL_FLOAT(a[i].c, c);
    }
    TEST_ASSERT_TRUE(rs_max31855_decode(0x1900, &c, &fault)); /* 0 C, chip at 25 C */
    TEST_ASSERT_EQUAL_FLOAT(0, c);
    for (uint32_t bits = 1; bits <= 4; bits <<= 1) /* open, short to GND, short to VCC */
        TEST_ASSERT_TRUE(rs_max31855_decode(0x00651900 | bits, &c, &fault) && fault);
    TEST_ASSERT_FALSE(rs_max31855_decode(0, &c, &fault));
    TEST_ASSERT_FALSE(rs_max31855_decode(0xFFFFFFFF, &c, &fault));
    TEST_ASSERT_FALSE(rs_max31855_decode(0x00641908, &c, &fault)); /* D3 */

    static const struct
    {
        uint32_t raw;
        float c;
    } b[] = {{0x640000, 1600}, {0x3E8000, 1000}, {0x064F00, 100.9375f}, {0x019000, 25}, {0x000100, 0.0625f},
             {0x000020, 0.0078125f}, {0xFFFFE0, -0.0078125f}, {0xFFFC00, -0.25f}, {0xFFF000, -1}, {0xF06000, -250}};
    for (unsigned i = 0; i < sizeof(b) / sizeof(b[0]); i++)
    {
        const uint8_t d[3] = {(uint8_t)(b[i].raw >> 16), (uint8_t)(b[i].raw >> 8), (uint8_t)b[i].raw};
        TEST_ASSERT_EQUAL_FLOAT(b[i].c, rs_max31856_decode(d));
    }
}

static void test_all_nine(void)
{
    run(1);
    TEST_ASSERT_EQUAL_STRING("$RBCYL,,,,,701,712,723,734", cyl); /* the MAX31856 settle first */
    TEST_ASSERT_EQUAL_INT(0, oat_count);
    run(5);
    TEST_ASSERT_EQUAL_STRING("$RBCYL,181,182,183,184,701,712,723,734", cyl);
    TEST_ASSERT_EQUAL_STRING("$RBEMS,,,,,,-13,,,,", oat);
    cyl_count = oat_count = 0;
    run(10);
    TEST_ASSERT_EQUAL_INT(10, cyl_count);
    TEST_ASSERT_EQUAL_INT(10, oat_count);
    for (int k = 0; k < RS_EMS_PROBES; k++)
    {
        TEST_ASSERT_EQUAL(sim.is_31856[k] ? RS_TC_MAX31856 : RS_TC_MAX31855, ems.tc[k].chip);
        TEST_ASSERT_EQUAL_INT(sim.is_31856[k] ? 1 : 0, sim.writes[k]);
    }
    TEST_ASSERT_EQUAL_HEX8(0x90, sim.reg[RS_EMS_OAT][0]);
}

/* Any mix of the two chips, on any probe */
static void test_the_other_chip(void)
{
    for (int k = 0; k < RS_EMS_PROBES; k++)
        sim.is_31856[k] = !sim.is_31856[k];
    run(6);
    TEST_ASSERT_EQUAL_STRING("$RBCYL,181,182,183,184,701,712,723,734", cyl);
    TEST_ASSERT_EQUAL_STRING("$RBEMS,,,,,,-13,,,,", oat);
}

static void test_one_lost_probe_empties_only_its_field(void)
{
    run(6);
    sim.dead[RS_EMS_EGT2] = sim.open[RS_EMS_EGT4] = sim.open[RS_EMS_CHT1] = sim.dead[RS_EMS_CHT3] = true;
    sim.open[RS_EMS_OAT] = true;
    oat_count = 0;
    run(1); /* at once, never the last value */
    TEST_ASSERT_EQUAL_STRING("$RBCYL,,182,,184,701,,723,", cyl);
    TEST_ASSERT_EQUAL_INT(0, oat_count);
    run(20);
    TEST_ASSERT_EQUAL_STRING("$RBCYL,,182,,184,701,,723,", cyl);
    memset(sim.dead, 0, sizeof(sim.dead));
    memset(sim.open, 0, sizeof(sim.open));
    run(6);
    TEST_ASSERT_EQUAL_STRING("$RBCYL,181,182,183,184,701,712,723,734", cyl);
    TEST_ASSERT_TRUE(oat_count > 0);
}

static void test_nothing_connected_is_silence(void)
{
    memset(sim.dead, 1, sizeof(sim.dead));
    run(30);
    TEST_ASSERT_EQUAL_INT(0, cyl_count + oat_count);
    memset(sim.dead, 0, sizeof(sim.dead));
    boot(0); /* nothing fitted */
    run(10);
    TEST_ASSERT_EQUAL_INT(0, cyl_count + oat_count);
    boot(1 << RS_EMS_OAT);
    run(6);
    TEST_ASSERT_EQUAL_INT(0, cyl_count);
    TEST_ASSERT_EQUAL_STRING("$RBEMS,,,,,,-13,,,,", oat);
}

/* A MAX31856 that resets by itself: set up again, and silent until it has settled */
static void test_chip_that_lost_its_settings(void)
{
    run(6);
    sim.reg[RS_EMS_CHT1][0] = 0;
    run(1);
    TEST_ASSERT_EQUAL_STRING("$RBCYL,,182,183,184,701,712,723,734", cyl);
    run(5);
    TEST_ASSERT_EQUAL_STRING("$RBCYL,181,182,183,184,701,712,723,734", cyl);
    TEST_ASSERT_EQUAL_INT(2, sim.writes[RS_EMS_CHT1]);
    /* One wrong bit in the registers read with the value: the value is not used */
    sim.reg[RS_EMS_CHT2][5] ^= 0x10;
    run(1);
    TEST_ASSERT_EQUAL_STRING("$RBCYL,181,,183,184,701,712,723,734", cyl);
}

static void test_implausible_values(void)
{
    run(6);
    static const float glitch[] = {187.4f, 192, 384, 768}; /* seen on the OAT of the test aircraft */
    for (int i = 0; i < 4; i++)
    {
        sim.celsius[RS_EMS_OAT] = glitch[i];
        oat_count = 0;
        run(2);
        TEST_ASSERT_EQUAL_INT(0, oat_count);
    }
    sim.celsius[RS_EMS_OAT] = -0.3f;
    run(1);
    TEST_ASSERT_EQUAL_STRING("$RBEMS,,,,,,0,,,,", oat);
}

static void command(const char *body)
{
    char line[100];
    rs_ems_receive(&ems, line, snprintf(line, sizeof(line), "%s*%02X\r\n", body, rs_nmea_checksum(body)));
}

/* The correction of one installation: per probe, stored, and only within limits */
static void test_calibration(void)
{
    run(6);
    command("$RBCMD,TCCAL,EGT1,0.93,0");
    command("$RBCMD,TCCAL,CHT2,1.02,-3.5");
    command("$RBCMD,TCCAL,OAT,0.93,0");
    TEST_ASSERT_EQUAL_INT(3, saves);
    run(1);
    /* 701 * 0.93 = 651.9, 182.25 * 1.02 - 3.5 = 182.4, -12.6 * 0.93 = -11.7 */
    TEST_ASSERT_EQUAL_STRING("$RBCYL,181,182,183,184,652,712,723,734", cyl);
    TEST_ASSERT_EQUAL_STRING("$RBEMS,,,,,,-12,,,,", oat);
    command("$RBCMD,TCCAL,EGT1,0.93,0"); /* absolute: a repeat changes nothing */
    run(1);
    TEST_ASSERT_EQUAL_STRING("$RBCYL,181,182,183,184,652,712,723,734", cyl);

    boot(0x1FF); /* it survives a power cycle */
    run(6);
    TEST_ASSERT_EQUAL_STRING("$RBCYL,181,182,183,184,652,712,723,734", cyl);

    /* A fault stays a fault, whatever the offset */
    sim.open[RS_EMS_EGT1] = true;
    command("$RBCMD,TCCAL,EGT1,1,100");
    run(1);
    TEST_ASSERT_EQUAL_STRING("$RBCYL,181,182,183,184,,712,723,734", cyl);
    sim.open[RS_EMS_EGT1] = false;

    saves = 0;
    static const char *const bad[] = {"$RBCMD,TCCAL,EGT5,1,0", "$RBCMD,TCCAL,egt1,1,0", "$RBCMD,TCCAL,EGT1,0.49,0",
                                      "$RBCMD,TCCAL,EGT1,1.51,0", "$RBCMD,TCCAL,EGT1,1,101", "$RBCMD,TCCAL,EGT1,nan,0",
                                      "$RBCMD,TCCAL,EGT1,,0", "$RBCMD,TCCAL,EGT1,1", "$RBCMD,CAGE",
                                      "$RBCMD,RESET,ALL,000000000000"};
    for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++)
        command(bad[i]);
    TEST_ASSERT_EQUAL_INT(0, saves);
    command("$RBCMD,RESET,ALL,F412FA9C1E20");
    TEST_ASSERT_EQUAL_INT(1, saves);
    run(1);
    TEST_ASSERT_EQUAL_STRING("$RBCYL,181,182,183,184,701,712,723,734", cyl);

    stored.scale[RS_EMS_CHT1] = NAN; /* damaged: not used at all */
    boot(0x1FF);
    run(6);
    TEST_ASSERT_EQUAL_STRING("$RBCYL,181,182,183,184,701,712,723,734", cyl);
}

/* Only what this model carries out: the other commands are the sensor node's.
 * Covers: RBP-008-28 */
static void test_confirms_what_it_carries_out(void)
{
    said[0] = '\0';
    command("$RBCMD,TCCAL,EGT1,0.93,0");
    TEST_ASSERT_EQUAL_STRING("0,SYS,$RBCMD,TCCAL,EGT1,0.93,0*40\n0,EGT1,scale 0.9300 offset 0.00\n", said);
    said[0] = '\0';
    command("$RBCMD,RESET,ALL,F412FA9C1E20");
    TEST_ASSERT_EQUAL_INT(0, strncmp(said, "0,SYS,$RBCMD,RESET,ALL,F412FA9C1E20*", 36));
    TEST_ASSERT_EQUAL_PTR(strchr(said, '\n'), strrchr(said, '\n')); /* once */

    said[0] = '\0';
    static const char *const others[] = {"$RBCMD,CAGE", "$RBCMD,CALIBRATION", "$RBCMD,MAGCAL,GROUND", "$RBCMD,PANEL,0,5,0",
                                         "$RBCMD,TCCAL,EGT5,1,0", "$RBCMD,RESET,ALL,000000000000"};
    for (unsigned i = 0; i < sizeof(others) / sizeof(others[0]); i++)
        command(others[i]);
    TEST_ASSERT_EQUAL_STRING("", said);
}

/* Whatever comes back on the line, no value without a chip behind it */
static bool garbage(void *ctx, int probe, int mode, const uint8_t *tx, uint8_t *rx, int len)
{
    (void)ctx, (void)probe, (void)mode, (void)tx;
    if (rx != NULL)
        memset(rx, *(const int *)ctx, (size_t)len);
    return true;
}
static bool broken(void *ctx, int probe, int mode, const uint8_t *tx, uint8_t *rx, int len)
{
    (void)ctx, (void)probe, (void)mode, (void)tx, (void)rx, (void)len;
    return false;
}
static void test_stuck_line(void)
{
    static const int stuck[] = {0x00, 0xFF};
    for (int i = 0; i < 2; i++)
    {
        sim.bus = (rs_spi_bus_t){garbage, (void *)(uintptr_t)&stuck[i]};
        boot(0x1FF);
        run(10);
        TEST_ASSERT_EQUAL_INT(0, cyl_count + oat_count);
    }
    sim.bus.xfer = broken;
    boot(0x1FF);
    run(10);
    TEST_ASSERT_EQUAL_INT(0, cyl_count + oat_count);
}

/* Who the node is: at once, then every 10 s, with or without probes */
static void test_hello(void)
{
    for (int fitted = 0; fitted <= 0x1FF; fitted += 0x1FF)
    {
        now_us = 0;
        boot((uint16_t)fitted);
        rs_ems_step(&ems, now_us += 50000);
        TEST_ASSERT_EQUAL_INT(1, hello_count);
        for (int i = 0; i < 199; i++)
            rs_ems_step(&ems, now_us += 50000);
        TEST_ASSERT_EQUAL_INT(1, hello_count);
        rs_ems_step(&ems, now_us += 50000);
        TEST_ASSERT_EQUAL_INT(2, hello_count);
        run(110);
        TEST_ASSERT_EQUAL_INT(13, hello_count);
        TEST_ASSERT_EQUAL_STRING_LEN("$RBDSP,11,,1.0,,F412FA9C1E20,,,120,1,,,,,,1,3000,esp32c3,RB-11-C3-EMS-K9*", hello,
                                     strlen(hello) - 2);
        saves = hello_count = 0;
        said[0] = '\0';
        command("$RBDSP,11,,1.0,,A1B2C3D4E5F7,,,120,1,,,,,,1,3000,esp32c3,RB-11-C3-EMS-K9");
        TEST_ASSERT_EQUAL_INT(0, saves + hello_count);
        TEST_ASSERT_EQUAL_STRING("", said);
    }
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_decode);
    RUN_TEST(test_all_nine);
    RUN_TEST(test_the_other_chip);
    RUN_TEST(test_one_lost_probe_empties_only_its_field);
    RUN_TEST(test_nothing_connected_is_silence);
    RUN_TEST(test_chip_that_lost_its_settings);
    RUN_TEST(test_implausible_values);
    RUN_TEST(test_calibration);
    RUN_TEST(test_confirms_what_it_carries_out);
    RUN_TEST(test_stuck_line);
    RUN_TEST(test_hello);
    return UNITY_END();
}
