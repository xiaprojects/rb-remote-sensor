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
 * rs_config.h - what is compiled in.
 *
 * Everything is on by default. To leave a chip out, or for the aerobatic ranges, put the
 * #define in the template (main/BuildMachine-Template-*.h): it is read before this file.
 */
#ifndef RS_CONFIG_H
#define RS_CONFIG_H

/* 0: accelerometer 8 g (BMI088 6 g), gyro the chip's range next above 125 deg/s.
 * 1: 16 g (BMI088 12 g) and 1000 deg/s. The ITG3205 has 2000 deg/s only. */
#ifndef RS_AEROBATIC
#define RS_AEROBATIC 0
#endif

/* 1: before the compass is calibrated, fields 13-15 of $RBATT carry the magnetic field centred
 * and normalised with the range seen on each axis, once all three are wide enough; field 16 stays empty.
 * 0: they stay empty. On by the owner, 2026-12-20. RB-01 still makes a heading from fields 13-15
 * when field 16 is empty: it has to change before such a node is used with it (docs/PLAN.md Q15). */
#ifndef RS_MAG_BEFORE_CAL
#define RS_MAG_BEFORE_CAL 1
#endif

#ifndef RS_DRIVER_MPU9250
#define RS_DRIVER_MPU9250 1 /* also MPU-9255 and MPU-6500 */
#endif
#ifndef RS_DRIVER_ICM42688
#define RS_DRIVER_ICM42688 1
#endif
#ifndef RS_DRIVER_QMI8658
#define RS_DRIVER_QMI8658 1
#endif
#ifndef RS_DRIVER_BMI088
#define RS_DRIVER_BMI088 1
#endif
#ifndef RS_DRIVER_GY85
#define RS_DRIVER_GY85 1 /* ITG3205 gyro with ADXL345 accelerometer */
#endif
#ifndef RS_DRIVER_BMP280
#define RS_DRIVER_BMP280 1
#endif
#ifndef RS_DRIVER_BMP388
#define RS_DRIVER_BMP388 1 /* also BMP390 */
#endif
#ifndef RS_DRIVER_MS5611
#define RS_DRIVER_MS5611 1
#endif
#ifndef RS_DRIVER_MS4525DO
#define RS_DRIVER_MS4525DO 1
#endif
#ifndef RS_DRIVER_MMC5883MA
#define RS_DRIVER_MMC5883MA 1
#endif
#ifndef RS_DRIVER_QMC5883P
#define RS_DRIVER_QMC5883P 1
#endif
#ifndef RS_DRIVER_QMC5883L
#define RS_DRIVER_QMC5883L 1
#endif
#ifndef RS_DRIVER_HMC5883L
#define RS_DRIVER_HMC5883L 1
#endif
#ifndef RS_DRIVER_AK8963
#define RS_DRIVER_AK8963 1 /* inside the MPU-9250: needs its driver */
#endif
#ifndef RS_DRIVER_MAX31855
#define RS_DRIVER_MAX31855 1 /* EMS model */
#endif
#ifndef RS_DRIVER_MAX31856
#define RS_DRIVER_MAX31856 1 /* EMS model */
#endif

#endif
