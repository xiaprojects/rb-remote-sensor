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
 * test_config.c - a build with the drivers of a GY-85 only: the others are not in it.
 */
#include <string.h>

#include "rs_node.h"
#include "unity.h"

void setUp(void) {}
void tearDown(void) {}

static int no_chip(void *ctx, uint8_t addr, uint8_t reg, uint8_t *data, uint32_t len)
{
    (void)ctx, (void)addr, (void)reg, (void)data, (void)len;
    return RB_MAG_ERR_BUS;
}
static void no_wait(void *ctx, uint32_t ms)
{
    (void)ctx, (void)ms;
}
static bool no_load(void *ctx, void *d, size_t n)
{
    (void)ctx, (void)d, (void)n;
    return false;
}
static void only_hello(void *ctx, const char *s, int len)
{
    (void)ctx, (void)len;
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, strncmp(s, "$RBDSP,", 7), "no sensor data to send");
}

static void test_only_what_was_asked_for(void)
{
    uint8_t n;
    TEST_ASSERT_EQUAL_PTR(&rs_imu_gy85, rs_imu_drivers[0]);
    TEST_ASSERT_NULL(rs_imu_drivers[1]);
    TEST_ASSERT_NULL(rs_baro_drivers[0]);
    TEST_ASSERT_NULL(rs_pitot_drivers[0]);
    TEST_ASSERT_EQUAL_PTR(&rb_mag_hmc5883l, RB_MagRegistry_Drivers(&n)[0]);
    TEST_ASSERT_EQUAL_UINT8(1, n);

    static rs_node_t node;
    static const rb_mag_bus_t bus = {.read = no_chip, .delay_ms = no_wait};
    const rs_node_config_t cfg = {.bus = &bus, .storage = {no_load, NULL, NULL}, .send = only_hello, .imu_axes = {1, 2, 3}};
    rs_node_init(&node, &cfg);
    for (int64_t us = 0; us < 20000000; us += 50000)
        rs_node_step(&node, us);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_only_what_was_asked_for);
    return UNITY_END();
}
