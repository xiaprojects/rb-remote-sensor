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
 * madgwick.h - the 6-axis Madgwick filter, from rb-esp 2bb67c4 main/RB/madgwick.[ch].
 * The globals became a struct; the maths is unchanged, but for a gradient of exactly zero (#2;
 * rb-esp #159 asks for the same there). x right wing, y nose, z up.
 */
#ifndef MADGWICK_H
#define MADGWICK_H

typedef struct
{
    float q[4];  /* body to world */
    float dt;    /* seconds */
    float alpha; /* gain beta = 1 - alpha: 1 ignores the accelerometer */
} madgwick_t;

void madgwick_init(madgwick_t *m);
/* rad/s; the accelerometer in any unit */
void madgwick_update(madgwick_t *m, float gx, float gy, float gz, float ax, float ay, float az);

#endif
