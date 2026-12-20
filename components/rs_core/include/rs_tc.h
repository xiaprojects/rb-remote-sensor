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
 * rs_tc.h - a type K thermocouple on a MAX31855K or a MAX31856, over SPI.
 *
 * Decoding from rb-ems-esp32 ee67c75, components/ems_core/src/ems_decode.c and
 * ems_max3185x.c, itself a port of rb-ems-go main/egt.go, which flies. Different on
 * purpose:
 * - the chip is recognised, not configured. Recognising only reads;
 * - the MAX31856 looks for an open thermocouple (CR0 OCFAULT) and its status register is
 *   read. In the original this is off, and an open probe reads as some temperature;
 * - all its registers are read in one transfer with the value, and must be as expected.
 */
#ifndef RS_TC_H
#define RS_TC_H

#include <stdbool.h>
#include <stdint.h>

#define RS_SPI_MAX 17 /* bytes of the longest transfer */

typedef struct
{
    /* One transfer with only the select of `probe` low. mode: 0 or 1. tx NULL sends
     * zeros, rx NULL drops the answer. False: it failed. */
    bool (*xfer)(void *ctx, int probe, int mode, const uint8_t *tx, uint8_t *rx, int len);
    void *ctx;
} rs_spi_bus_t;

typedef enum
{
    RS_TC_OK,
    RS_TC_WAIT,    /* just set up: no conversion to trust yet */
    RS_TC_NO_CHIP, /* nothing that answers as one of the two chips */
    RS_TC_FAULT,   /* the chip says open, shorted or out of range */
} rs_tc_result_t;

typedef enum
{
    RS_TC_UNKNOWN,
    RS_TC_MAX31855,
    RS_TC_MAX31856,
} rs_tc_chip_t;

/* It tests for an open thermocouple every 16 conversions of about 0.1 s */
#define RS_TC_SETTLE_MS 3000
#define RS_TC_MAX_FAILURES 5 /* then it is recognised again */

typedef struct
{
    rs_tc_chip_t chip;
    uint8_t failures;
    bool settling;
    uint32_t setup_ms;
} rs_tc_t;

/* Once a second or so. *celsius is written only with RS_TC_OK. */
rs_tc_result_t rs_tc_read(rs_tc_t *tc, const rs_spi_bus_t *bus, int probe, uint32_t now_ms, float *celsius);

/* For the tests. False: not a frame of a MAX31855. */
bool rs_max31855_decode(uint32_t raw, float *celsius, bool *fault);
float rs_max31856_decode(const uint8_t ltc[3]);

#endif
