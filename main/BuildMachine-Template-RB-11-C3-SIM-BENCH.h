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
 * RB-11 flight simulator on a bare ESP32-C3, to test what reads an RB-11: a simulated
 * circuit with attitude, air data, GNSS and engine, every $RBCMD of both models, and the keys
 * of a knob once a minute. No pin is used. Never fit in an aircraft.
 */
#define RS_BENCH 1 /* 1 only in BENCH templates: simulated data allowed */

#define RS_SIM_FLIGHT 1 /* app_sim.c */
