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
 * rs_registry.c - the list of sensor plugins, and one sensor of a kind. See rs_sensor.h.
 */
#include "rs_sensor.h"

#include <stddef.h>
#include <string.h>

const rs_driver_t *const rs_imu_drivers[] = {
#if RS_DRIVER_MPU9250
    &rs_imu_mpu9250,
#endif
#if RS_DRIVER_ICM42688
    &rs_imu_icm42688,
#endif
#if RS_DRIVER_QMI8658
    &rs_imu_qmi8658,
#endif
#if RS_DRIVER_BMI088
    &rs_imu_bmi088,
#endif
#if RS_DRIVER_GY85
    &rs_imu_gy85,
#endif
    NULL};
const rs_driver_t *const rs_baro_drivers[] = {
#if RS_DRIVER_BMP280
    &rs_baro_bmp280,
#endif
#if RS_DRIVER_BMP388
    &rs_baro_bmp388,
#endif
#if RS_DRIVER_MS5611
    &rs_baro_ms5611,
#endif
    NULL};
const rs_driver_t *const rs_pitot_drivers[] = {
#if RS_DRIVER_MS4525DO
    &rs_pitot_ms4525do,
#endif
    NULL};

bool rs_frozen(rs_frozen_t *f, const uint8_t d[12])
{
    if (memcmp(f->last, d, sizeof(f->last)) != 0)
    {
        memcpy(f->last, d, sizeof(f->last));
        f->same = 0;
    }
    else if (f->same < RS_FROZEN_READS)
        f->same++;
    return f->same >= RS_FROZEN_READS;
}

void rs_slot_init(rs_slot_t *slot, const rs_driver_t *const *drivers)
{
    memset(slot, 0, sizeof(*slot));
    slot->drivers = drivers;
}

static bool find(rs_slot_t *slot, const rb_mag_bus_t *bus)
{
    for (const rs_driver_t *const *d = slot->drivers; *d != NULL; d++)
        for (unsigned i = 0; i < sizeof((*d)->addrs); i++)
        {
            uint8_t addr = (*d)->addrs[i];
            memset(slot->state, 0, sizeof(slot->state));
            if (addr == 0 || !(*d)->probe(bus, addr) || (*d)->init(bus, addr, slot->state) != RB_MAG_OK)
                continue;
            slot->driver = *d;
            slot->addr = addr;
            return true;
        }
    return false;
}

int rs_slot_poll(rs_slot_t *slot, const rb_mag_bus_t *bus, uint32_t now_ms, float *out)
{
    if (!slot->online)
    {
        if (slot->probed && (uint32_t)(now_ms - slot->last_probe_ms) < RB_MAG_REPROBE_MS)
            return RB_MAG_ERR_OFFLINE;
        slot->probed = true;
        slot->last_probe_ms = now_ms;
        slot->failures = 0;
        slot->online = find(slot, bus);
        if (!slot->online)
            return RB_MAG_ERR_OFFLINE;
    }
    int r = slot->driver->read(bus, slot->addr, slot->state, out);
    if (r == RB_MAG_OK)
        slot->failures = 0;
    else if (r != RB_MAG_NO_DATA)
    {
        slot->read_errors++;
        if (++slot->failures >= RB_MAG_MAX_FAILURES)
        {
            slot->online = false;
            slot->last_probe_ms = now_ms;
        }
    }
    return r;
}
