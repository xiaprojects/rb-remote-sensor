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
 * rs_airdata.h - vertical speed from static pressure.
 *
 * From rb-esp 2bb67c4: RB02_PressureAltitude() and the limits of RB02_GUIHelpers.c,
 * and the variometer filter of BMP280.c, V = (V + climb in the last second) / 2,
 * here with the measured time instead of an assumed second.
 */
#ifndef RS_AIRDATA_H
#define RS_AIRDATA_H

#include <stdbool.h>
#include <stdint.h>

#define RS_BARO_MIN_PA 30000.0f
#define RS_BARO_MAX_PA 110000.0f
#define RS_VARIO_STEP_MS 1000
#define RS_VARIO_SETTLE_STEPS 3
#define RS_VARIO_MAX_GAP_MS 3000

typedef struct
{
    float pressure_pa;
    float vs_fpm;
    uint32_t sample_ms; /* when pressure_pa was measured */
    uint32_t step_ms;
    float step_alt_ft;
    uint8_t steps;
    bool started;
} rs_airdata_t;

/* ISA, feet. NAN if the pressure is not positive. */
float rs_pressure_altitude_ft(float pressure_pa);
void rs_airdata_reset(rs_airdata_t *a);
/* false: out of the sensor's range, ignored */
bool rs_airdata_sample(rs_airdata_t *a, float pressure_pa, uint32_t now_ms);
/* Fresh, and the vertical speed has settled */
bool rs_airdata_valid(const rs_airdata_t *a, uint32_t now_ms, uint32_t max_age_ms);

#endif
