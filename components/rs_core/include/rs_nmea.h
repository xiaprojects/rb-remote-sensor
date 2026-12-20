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
 * rs_nmea.h - sentence helpers.
 */
#ifndef RS_NMEA_H
#define RS_NMEA_H

#include <stdbool.h>
#include <stdint.h>

/* XOR of the characters between an optional leading '$' and '*', CR, LF or the
 * end of the string. NULL gives 0. */
uint8_t rs_nmea_checksum(const char *s);

/* "$...*hh" and nothing after it, with the right checksum */
bool rs_nmea_valid(const char *line);

/* A whole field that is a plain decimal number in range. strtof() alone would also
 * take "nan", "inf", "0x1F" and "1e9". */
bool rs_nmea_number(const char *s, float min, float max, float *out);

#endif
