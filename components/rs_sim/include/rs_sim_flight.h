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
 * rs_sim_flight.h - a whole simulated RB-11 that flies a circuit, to test what reads one.
 *
 * The real sensor node and the real engine node run side by side on one line, over
 * simulated chips and a simulated GNSS receiver, all moved by the same flight. So every
 * $RBCMD of both models is obeyed by the code that obeys it in an aircraft. A knob node presses
 * its keys by itself, once a minute. For the
 * RB-11-C3-SIM-BENCH image, rb11_sim --flight and the host tests: never for a flight image.
 */
#ifndef RS_SIM_FLIGHT_H
#define RS_SIM_FLIGHT_H

#include "rs_ems.h"
#include "rs_knob.h"
#include "rs_node.h"
#include "rs_sim.h"
#include "rs_sim_tc.h"

#define RS_SIM_GPS_BAUD 9600    /* the rate of the simulated receiver: GPSBAUD and the search see it */
#define RS_SIM_GPS_START_S 5.0  /* no fix before */
/* The keys: UP, DOWN, PUSH, A, B, C, D, in every minute */
#define RS_SIM_KEYS_EVERY_MS 60000
#define RS_SIM_KEYS_FROM_MS 30000
#define RS_SIM_KEY_MS 2000 /* from one to the next */

typedef struct
{
    void (*send)(void *ctx, const char *sentence, int len);
    rs_log_fn log;
    /* The port, for the keys: as in rs_knob_node_config_t. NULL: read at once */
    bool (*all_read)(void *ctx);
    void (*discard)(void *ctx);
    void *ctx;
    rs_storage_t storage;     /* of the sensor node. Nothing stored: a calibrated compass */
    rs_storage_t ems_storage; /* of the engine node */
    const char *serial;
    rs_identity_t id;
} rs_sim_flight_config_t;

typedef struct
{
    rs_sim_flight_config_t cfg;
    rs_node_t node;
    rs_ems_t ems;
    rs_knob_t knob;
    rs_knob_node_t keys;
    int64_t contacts_ms; /* the last sample of the contacts */
    rs_sim_t sensors;
    rs_sim_tc_t probes;
    double last_s;
    double north_m, east_m; /* from the parking place */
    float egt, cht;         /* deg C, of the first cylinder */
    int64_t now_us;
    uint32_t loops;
    struct
    {
        double t;
        rs_sim_truth_t truth;
        double north_m, east_m;
    } fix; /* measured, not sent yet */
} rs_sim_flight_t;

/* The flight, repeated without a jump: an rs_sim_motion_t. Pure: the time is all it needs. */
void rs_sim_circuit(double t_s, rs_sim_truth_t *truth);
double rs_sim_circuit_seconds(void);
/* Engine power at that time, 0 stopped to 1 */
float rs_sim_circuit_power(double t_s);

/* The contacts of the simulated knob and buttons at that time, with 4 ms of bounce */
uint8_t rs_sim_contacts(int64_t ms);

void rs_sim_flight_init(rs_sim_flight_t *f, const rs_sim_flight_config_t *cfg);
/* Every RS_LOOP_MS */
void rs_sim_flight_step(rs_sim_flight_t *f, int64_t now_us);
/* What the master sends */
void rs_sim_flight_receive(rs_sim_flight_t *f, const char *data, int len);

#endif
