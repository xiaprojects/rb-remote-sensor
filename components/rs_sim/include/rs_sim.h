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
 * rs_sim.h - a simulated GY-91, at register level.
 *
 * An I2C bus with an MPU-9250, its AK8963 and a BMP280 that move as rs_sim_truth_t
 * says, so the real drivers and everything above them run unchanged. For the host
 * tests and the BENCH templates only: it never goes into a flight image
 * (BuildMachine.sh checks the ELF).
 */
#ifndef RS_SIM_H
#define RS_SIM_H

#include <stdbool.h>
#include <stdint.h>

#include "RB_Mag.h"

typedef struct
{
    float roll, pitch, heading; /* degrees, aviation signs */
    float altitude_ft;          /* pressure altitude */
    float speed_kmh;            /* along the heading, no wind. 0: the aircraft only tilts */
} rs_sim_truth_t;

typedef void (*rs_sim_motion_t)(double t_s, rs_sim_truth_t *truth);

typedef struct
{
    rs_sim_motion_t motion;
    double t;
    uint32_t noise;
    uint8_t mpu[256], ak[256], bmp[256];
    bool mpu_dead, ak_dead, bmp_dead; /* no answer on the bus */
    bool pitot;                       /* an MS4525DO is fitted */
    float pitot_zero_pa;              /* and reads this at rest */
    bool frozen;                      /* the sensors stop, the bus answers */
    uint8_t pitot_frame[4];
    rb_mag_bus_t bus;
} rs_sim_t;

/* The hard iron, half-axes and gyro offsets the simulated chips have */
extern const float rs_sim_hard_iron[3];
extern const float rs_sim_half_axis[3];
extern const float rs_sim_gyro_offset[3];

/* motion NULL: rs_sim_demo */
void rs_sim_init(rs_sim_t *sim, rs_sim_motion_t motion);
/* New sensor data for this time. Call it before each rs_node_step(). */
void rs_sim_set_time(rs_sim_t *sim, double t_s);
/* The $GNRMC of a receiver at this time, with CR LF. Returns its length. */
int rs_sim_gps(const rs_sim_t *sim, double t_s, char *buf, int size);
/* 12 s still, then 100 s cycles: a turn banked 25 degrees right, one left,
 * with the nose and the altitude moving. Enough to calibrate the compass. */
void rs_sim_demo(double t_s, rs_sim_truth_t *truth);

#endif
