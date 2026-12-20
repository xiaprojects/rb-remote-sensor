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
 * rs_sim_tc.c - see rs_sim_tc.h.
 */
#include "rs_sim_tc.h"

#include <math.h>
#include <string.h>

static void reset(uint8_t reg[16])
{
    static const uint8_t power_on[16] = {0x00, 0x03, 0xFF, 0x7F, 0xC0, 0x7F, 0xFF, 0x80};
    memcpy(reg, power_on, 16);
}

static void convert(rs_sim_tc_t *s, int k)
{
    uint8_t *r = s->reg[k];
    if ((r[0] & 0x80) == 0)
        return;
    float c = s->open[k] ? 384.0f : s->celsius[k];
    uint32_t code = (uint32_t)lroundf(c / 0.0078125f) << 5;
    r[0x0C] = (uint8_t)(code >> 16);
    r[0x0D] = (uint8_t)(code >> 8);
    r[0x0E] = (uint8_t)code;
    r[0x0F] = s->open[k] && (r[0] & 0x30) != 0 ? 0x01 : 0x00;
}

static bool xfer(void *ctx, int probe, int mode, const uint8_t *tx, uint8_t *rx, int len)
{
    rs_sim_tc_t *s = ctx;
    uint8_t out[RS_SPI_MAX] = {0};
    if (s->dead[probe])
        memset(out, 0xFF, sizeof(out));
    else if (!s->is_31856[probe])
    {
        uint32_t raw = ((uint32_t)lroundf(s->celsius[probe] * 4.0f) & 0x3FFF) << 18 | 25 * 16 << 4;
        if (s->open[probe])
            raw |= 0x00010001;
        for (int i = 0; i < 4; i++)
            out[i] = (uint8_t)(raw >> (24 - 8 * i));
    }
    else if (tx != NULL && (tx[0] & 0x80) != 0)
    {
        if (mode == 1)
            for (int i = 1; i < len; i++)
                s->reg[probe][(tx[0] + i - 1) & 0x0F] = tx[i];
        s->writes[probe]++;
    }
    else
    {
        convert(s, probe);
        uint8_t from = tx != NULL ? tx[0] : 0;
        for (int i = 1; i < len; i++)
            out[i] = s->reg[probe][(from + i - 1) & 0x0F];
    }
    /* The wrong mode reads one bit off */
    if (!s->dead[probe] && mode != (s->is_31856[probe] ? 1 : 0))
        for (int i = len - 1; i >= 0; i--)
            out[i] = (uint8_t)(out[i] >> 1 | (i > 0 ? out[i - 1] << 7 : 0));
    if (rx != NULL)
        memcpy(rx, out, (size_t)len);
    return true;
}

void rs_sim_tc_init(rs_sim_tc_t *s)
{
    memset(s, 0, sizeof(*s));
    for (int k = 0; k < RS_EMS_PROBES; k++)
    {
        s->is_31856[k] = k >= RS_EMS_CHT1;
        reset(s->reg[k]);
    }
    s->bus = (rs_spi_bus_t){xfer, s};
    rs_sim_tc_set_time(s, 0);
}

void rs_sim_tc_set_time(rs_sim_tc_t *s, double t_s)
{
    float run = t_s > 10 ? (float)(t_s - 10) : 0.0f;
    for (int k = 0; k < 4; k++)
    {
        s->celsius[RS_EMS_EGT1 + k] = 15 + (690.0f + 15 * (float)k + 5 * sinf(run * 0.3f + (float)k)) * (1 - expf(-run / 8));
        s->celsius[RS_EMS_CHT1 + k] = 15 + (160.0f + 8 * (float)k) * (1 - expf(-run / 90));
    }
    s->celsius[RS_EMS_OAT] = 15;
}
