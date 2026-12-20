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
 * test_nmea.c - vectors from roastbeef slave-nmea-display-format.md section 4 and rb-esp rbcmd-display-settings.md.
 */
#include "rs_nmea.h"
#include "unity.h"

#include <stddef.h>

void setUp(void) {}
void tearDown(void) {}

static void test_checksum_of_documented_sentences(void)
{
    TEST_ASSERT_EQUAL_HEX8(0x57, rs_nmea_checksum("$RBATT,-12.34,5.67,-271.50,1.234,0.026,0.000,0.00,0.00,0.00,,,,,,,,,3.04*57"));
    TEST_ASSERT_EQUAL_HEX8(0x74, rs_nmea_checksum("$RBATT,-12.34,5.67,-271.50,1.234,0.026,0.000,0.00,0.00,0.00,,,,21.50,-1.25,40.75,268.40,,3.04*74"));
    TEST_ASSERT_EQUAL_HEX8(0x48, rs_nmea_checksum("$RBAIR,26.8154,29.92124,,500,185.2,,*48"));
    TEST_ASSERT_EQUAL_HEX8(0x5A, rs_nmea_checksum("$RBCMD,MAGCAL,GROUND*5A"));
}

static void test_checksum_stops_at_star_and_line_end(void)
{
    uint8_t want = rs_nmea_checksum("RBAIR,1");
    TEST_ASSERT_EQUAL_HEX8(want, rs_nmea_checksum("$RBAIR,1"));
    TEST_ASSERT_EQUAL_HEX8(want, rs_nmea_checksum("$RBAIR,1*00"));
    TEST_ASSERT_EQUAL_HEX8(want, rs_nmea_checksum("$RBAIR,1\r\nrest"));
    TEST_ASSERT_EQUAL_HEX8(want, rs_nmea_checksum("$RBAIR,1\nrest"));
}

static void test_checksum_of_nothing_is_zero(void)
{
    TEST_ASSERT_EQUAL_HEX8(0, rs_nmea_checksum(NULL));
    TEST_ASSERT_EQUAL_HEX8(0, rs_nmea_checksum(""));
    TEST_ASSERT_EQUAL_HEX8(0, rs_nmea_checksum("$"));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_checksum_of_documented_sentences);
    RUN_TEST(test_checksum_stops_at_star_and_line_end);
    RUN_TEST(test_checksum_of_nothing_is_zero);
    return UNITY_END();
}
