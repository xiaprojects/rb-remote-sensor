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
 * rs_bmp280.h - the BMP280 compensation, apart from the driver so that tests and the
 * simulator can use it.
 */
#ifndef RS_BMP280_H
#define RS_BMP280_H

#include <stdint.h>

/* dig_T1..T3, dig_P1..P9. T1 and P1 are unsigned 16 bit, the others signed. */
typedef struct
{
    int32_t t[3];
    int32_t p[9];
} rs_bmp280_cal_t;

void rs_bmp280_parse_cal(const uint8_t reg[24], rs_bmp280_cal_t *cal);
/* Raw 20-bit readings to Pa * 256 and deg C * 100. Pressure 0: not computable. */
uint32_t rs_bmp280_compensate(const rs_bmp280_cal_t *cal, int32_t adc_t, int32_t adc_p, int32_t *temp_c100);

#endif
