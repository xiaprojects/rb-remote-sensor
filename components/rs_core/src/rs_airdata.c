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
 * rs_airdata.c - see rs_airdata.h.
 */
#include "rs_airdata.h"

#include <math.h>

#define ISA_FEET 145366.45f
#define ISA_EXPONENT 0.190284f
#define STANDARD_PA 101325.0f

float rs_pressure_altitude_ft(float pressure_pa)
{
    if (!(pressure_pa > 0.0f))
        return NAN;
    return ISA_FEET * (1.0f - powf(pressure_pa / STANDARD_PA, ISA_EXPONENT));
}

void rs_airdata_reset(rs_airdata_t *a)
{
    *a = (rs_airdata_t){0};
}

bool rs_airdata_sample(rs_airdata_t *a, float pressure_pa, uint32_t now_ms)
{
    if (!(pressure_pa >= RS_BARO_MIN_PA && pressure_pa <= RS_BARO_MAX_PA))
        return false;
    if (a->started && now_ms - a->sample_ms > RS_VARIO_MAX_GAP_MS)
        rs_airdata_reset(a);
    float alt = rs_pressure_altitude_ft(pressure_pa);
    a->pressure_pa = pressure_pa;
    a->sample_ms = now_ms;
    if (!a->started)
    {
        a->started = true;
        a->step_ms = now_ms;
        a->step_alt_ft = alt;
        return true;
    }
    uint32_t dt = now_ms - a->step_ms;
    if (dt >= RS_VARIO_STEP_MS)
    {
        float climb = (alt - a->step_alt_ft) * 60000.0f / (float)dt;
        a->vs_fpm = (a->vs_fpm + climb) / 2.0f;
        a->step_ms = now_ms;
        a->step_alt_ft = alt;
        if (a->steps < RS_VARIO_SETTLE_STEPS)
            a->steps++;
    }
    return true;
}

bool rs_airdata_valid(const rs_airdata_t *a, uint32_t now_ms, uint32_t max_age_ms)
{
    return a->started && a->steps >= RS_VARIO_SETTLE_STEPS && now_ms - a->sample_ms <= max_age_ms &&
           isfinite(a->vs_fpm);
}
