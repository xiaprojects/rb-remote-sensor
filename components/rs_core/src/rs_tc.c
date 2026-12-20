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
 * rs_tc.c - see rs_tc.h.
 */
#include "rs_tc.h"

#include "rs_config.h"

#include <string.h>

/* MAX31856 registers */
#define CR0 0x00
#define CR1 0x01
#define LTCBH 0x0C
#define SR 0x0F
#define CR0_VALUE 0x90 /* continuous conversion, open circuit detection for under 5 kohm */
#define CR1_TYPE_K 0x03
#define SR_BAD 0xC3 /* cold junction or thermocouple out of range, over/undervoltage, open */

/* MASK to CJTO, 0x02-0x09: nothing writes them, so they keep their power-on values */
static const uint8_t signature[8] = {0xFF, 0x7F, 0xC0, 0x7F, 0xFF, 0x80, 0x00, 0x00};

bool rs_max31855_decode(uint32_t raw, float *celsius, bool *fault)
{
    if (raw == 0 || raw == 0xFFFFFFFFu || (raw & 0x00020008u) != 0) /* D17 and D3 are always 0 */
        return false;
    *fault = (raw & 0x00010007u) != 0;
    int32_t tc = (int32_t)(raw >> 18);
    if (tc & 0x2000)
        tc -= 0x4000;
    *celsius = (float)tc * 0.25f;
    return true;
}

float rs_max31856_decode(const uint8_t ltc[3])
{
    int32_t code = (int32_t)((uint32_t)ltc[0] << 16 | (uint32_t)ltc[1] << 8 | ltc[2]) >> 5;
    if (code & (1 << 18))
        code -= 1 << 19;
    return (float)code * 0.0078125f;
}

/* rx[1 + reg]: every register. False: it is not a MAX31856. */
static bool read_31856(const rs_spi_bus_t *bus, int probe, uint8_t rx[RS_SPI_MAX])
{
    const uint8_t tx[RS_SPI_MAX] = {CR0};
    return bus->xfer(bus->ctx, probe, 1, tx, rx, RS_SPI_MAX) && memcmp(&rx[1 + 0x02], signature, sizeof(signature)) == 0;
}

static bool read_31855(const rs_spi_bus_t *bus, int probe, float *celsius, bool *fault)
{
    uint8_t d[4];
    if (!bus->xfer(bus->ctx, probe, 0, NULL, d, sizeof(d)))
        return false;
    return rs_max31855_decode((uint32_t)d[0] << 24 | (uint32_t)d[1] << 16 | (uint32_t)d[2] << 8 | d[3], celsius, fault);
}

static rs_tc_result_t no_answer(rs_tc_t *tc)
{
    if (++tc->failures >= RS_TC_MAX_FAILURES)
        memset(tc, 0, sizeof(*tc));
    return RS_TC_NO_CHIP;
}

static rs_tc_result_t value_31856(rs_tc_t *tc, const rs_spi_bus_t *bus, int probe, uint32_t now_ms,
                                  const uint8_t *reg, float *celsius)
{
    if (reg[CR0] != CR0_VALUE || (reg[CR1] & 0x0F) != CR1_TYPE_K)
    {
        /* New, or it lost its settings: set it up */
        const uint8_t tx[3] = {0x80 | CR0, CR0_VALUE, (uint8_t)((reg[CR1] & 0xF0) | CR1_TYPE_K)};
        tc->settling = true;
        tc->setup_ms = now_ms;
        return bus->xfer(bus->ctx, probe, 1, tx, NULL, sizeof(tx)) ? RS_TC_WAIT : no_answer(tc);
    }
    if (tc->settling && (uint32_t)(now_ms - tc->setup_ms) < RS_TC_SETTLE_MS)
        return RS_TC_WAIT;
    tc->settling = false;
    if (reg[SR] & SR_BAD)
        return RS_TC_FAULT;
    const uint8_t *ltc = &reg[LTCBH];
    if ((ltc[0] | ltc[1] | ltc[2]) == 0 || (ltc[0] == 0x7F && ltc[1] == 0xFF && ltc[2] == 0xFF))
        return RS_TC_FAULT;
    *celsius = rs_max31856_decode(ltc);
    return RS_TC_OK;
}

rs_tc_result_t rs_tc_read(rs_tc_t *tc, const rs_spi_bus_t *bus, int probe, uint32_t now_ms, float *celsius)
{
    uint8_t rx[RS_SPI_MAX];
    if (RS_DRIVER_MAX31856 && tc->chip != RS_TC_MAX31855 && read_31856(bus, probe, rx))
    {
        if (tc->chip == RS_TC_UNKNOWN)
        {
            /* Its settings may be from before a restart of the node: wait all the same */
            tc->settling = true;
            tc->setup_ms = now_ms;
        }
        tc->chip = RS_TC_MAX31856;
        tc->failures = 0;
        return value_31856(tc, bus, probe, now_ms, &rx[1], celsius);
    }
    if (tc->chip == RS_TC_MAX31856)
        return no_answer(tc);

    float c;
    bool fault;
    if (!RS_DRIVER_MAX31855 || !read_31855(bus, probe, &c, &fault))
        return no_answer(tc);
    tc->chip = RS_TC_MAX31855;
    tc->failures = 0;
    if (fault)
        return RS_TC_FAULT;
    *celsius = c;
    return RS_TC_OK;
}
