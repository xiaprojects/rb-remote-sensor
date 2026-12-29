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
 * RB-11 on an ESP32-C3 with one rotary knob with push and four buttons: $RBCMD,NAV on USB and
 * on a serial output. No sensors. See docs/hardware.md before wiring.
 */
#define RS_BENCH 0 /* 1 only in BENCH templates: simulated data allowed */

/* Knob A, knob B, knob push, button A, B, C, D. Each closes to ground. Not 2, 8 and 9: a finger
 * on them at power-on stops the start. */
#define RS_KNOB_PINS {0, 1, 3, 4, 5, 6, 7}
#define RS_KNOB_REVERSE false /* true if a turn to the left sends DOWN */
#define RS_KNOB_SERIAL_TX 10  /* 9600 baud, 8N1, 3.3 V */
