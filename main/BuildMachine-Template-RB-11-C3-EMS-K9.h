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
 * RB-11 EMS on an ESP32-C3: up to nine type K thermocouples on MAX31855K or MAX31856.
 * See docs/hardware.md before wiring: three selects are on boot pins.
 */
#define RS_BENCH 0 /* 1 only in BENCH templates: simulated data allowed */

#define RS_SPI_SCK 6
#define RS_SPI_MOSI 7 /* for the MAX31856 only */
#define RS_SPI_MISO 5
#define RS_SPI_HZ 1000000

/* Chip select of EGT 1-4, CHT 1-4, OAT. -1: not fitted. Each needs 10 kohm to 3.3 V. */
#define RS_EMS_SELECT {0, 1, 3, 4, 10, 20, 8, 9, 2}
