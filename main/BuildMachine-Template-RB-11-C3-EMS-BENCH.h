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
 * RB-11 EMS on an ESP32-C3 for bench and PC testing: a simulated engine, no pin used.
 * Never fit in an aircraft.
 */
#define RS_BENCH 1 /* 1 only in BENCH templates: simulated data allowed */

#define RS_EMS_SELECT {0, 0, 0, 0, 0, 0, 0, 0, 0} /* all fitted */
