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
 * rs_sim_tc.h - simulated thermocouple chips, at register level, for the EMS model.
 *
 * For the host tests and the BENCH templates only, like rs_sim.h.
 */
#ifndef RS_SIM_TC_H
#define RS_SIM_TC_H

#include "rs_ems.h"

typedef struct
{
    float celsius[RS_EMS_PROBES]; /* set by rs_sim_tc_set_time(), or by a test */
    bool is_31856[RS_EMS_PROBES]; /* else a MAX31855 */
    bool dead[RS_EMS_PROBES];     /* no answer: the line is pulled high */
    bool open[RS_EMS_PROBES];     /* the thermocouple is broken */
    uint8_t reg[RS_EMS_PROBES][16];
    int writes[RS_EMS_PROBES];
    rs_spi_bus_t bus;
} rs_sim_tc_t;

/* EGT on MAX31855, the others on MAX31856, as on the test aircraft */
void rs_sim_tc_init(rs_sim_tc_t *s);
/* An engine that starts and warms up */
void rs_sim_tc_set_time(rs_sim_tc_t *s, double t_s);

#endif
