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
 * rs_pitot_ms4525do.c - reads the MS4525DO. ms4525do_rb.c, from rb-esp, does the rest.
 *
 * The zero offset is not in this driver's state: a sensor that drops off the bus in
 * flight and comes back must keep the one taken on the ground.
 */
#include "rs_config.h"

#if RS_DRIVER_MS4525DO
#include <stddef.h>

#include "ms4525do_rb.h"
#include "rs_sensor.h"

static int frame_pa(const rb_mag_bus_t *bus, uint8_t addr, float *pa)
{
    ms4525do_rb_t dev;
    uint8_t frame[4];
    if (bus->receive == NULL || bus->receive(bus->ctx, addr, frame, sizeof(frame)) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    ms4525do_rb_init_1psi(&dev, addr, 1.0f, false);
    return ms4525do_rb_frame_pa(&dev, frame, pa);
}

/* It has no ID: only a frame it can send is accepted */
static bool probe(const rb_mag_bus_t *bus, uint8_t addr)
{
    float pa;
    return frame_pa(bus, addr, &pa) >= RB_MAG_OK;
}

static int init(const rb_mag_bus_t *bus, uint8_t addr, void *state)
{
    (void)bus;
    (void)addr;
    (void)state;
    return RB_MAG_OK;
}

static int read(const rb_mag_bus_t *bus, uint8_t addr, void *state, float *out)
{
    (void)state;
    return frame_pa(bus, addr, out);
}

const rs_driver_t rs_pitot_ms4525do = {
    .name = "MS4525DO",
    .addrs = {0x28, 0},
    .probe = probe,
    .init = init,
    .read = read,
};
#endif
