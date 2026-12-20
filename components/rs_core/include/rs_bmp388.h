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
 * rs_bmp388.h - the compensation of the BMP388 and BMP390, for the tests.
 */
#ifndef RS_BMP388_H
#define RS_BMP388_H

#include <stdint.h>

typedef struct
{
    uint16_t t1, t2, p5, p6;
    int16_t p1, p2, p9;
    int8_t t3, p3, p4, p7, p8, p10, p11;
} rs_bmp388_cal_t;

void rs_bmp388_parse_cal(const uint8_t reg[21], rs_bmp388_cal_t *cal);
/* Pa * 100, 0 if impossible. temp_c100: deg C * 100, may be NULL. */
int64_t rs_bmp388_compensate(const rs_bmp388_cal_t *cal, uint32_t raw_t, uint32_t raw_p, int32_t *temp_c100);

#endif
