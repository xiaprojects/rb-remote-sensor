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
 * rs_ms5611.h - the arithmetic of the MS5611, for the tests.
 */
#ifndef RS_MS5611_H
#define RS_MS5611_H

#include <stdbool.h>
#include <stdint.h>

/* The CRC-4 matches and no coefficient is blank */
bool rs_ms5611_prom_ok(const uint16_t prom[8]);
uint8_t rs_ms5611_crc4(const uint16_t prom[8]);
/* Pa; deg C * 100 in *temp_c100 */
int32_t rs_ms5611_compensate(const uint16_t prom[8], uint32_t d1, uint32_t d2, int32_t *temp_c100);

#endif
