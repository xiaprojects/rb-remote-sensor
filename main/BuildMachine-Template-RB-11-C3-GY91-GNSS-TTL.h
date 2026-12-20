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
 * RB-11 on an ESP32-C3 with a GY-91 (MPU-9250 + BMP280) and a GNSS receiver on its serial
 * port. The receiver's sentences are passed on to USB.
 */
#define RS_BENCH 0 /* 1 only in BENCH templates: simulated data allowed */

#define RS_I2C_SDA 4
#define RS_I2C_SCL 5
#define RS_I2C_HZ 400000

#define RS_GNSS RS_GNSS_UART
#define RS_GPS_RX 7 /* from the TX of the receiver, 3.3 V */

/* Which IMU axis (1 X, 2 Y, 3 Z, negative if reversed) points to the right
 * wing, the nose and up: board flat, components up, the Y arrow to the nose. */
#define RS_IMU_AXES {1, 2, 3}
