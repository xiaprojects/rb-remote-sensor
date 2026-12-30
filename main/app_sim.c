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
 * app_sim.c - boot and the one loop of the flight simulator. USB carries sentences only:
 * messages go out as $RBDIA.
 */
#include "BuildMachine.h"
#ifdef RS_SIM_FLIGHT
#include <stdio.h>

#include "esp_mac.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rs_platform.h"
#include "rs_sim_flight.h"
#include "sdkconfig.h"

_Static_assert(RS_BENCH, "simulated data is for BENCH templates only");

void app_main(void)
{
    static rs_sim_flight_t flight;
    static char serial[13];
    uint8_t mac[6] = {0};
    esp_efuse_mac_get_default(mac);
    snprintf(serial, sizeof(serial), "%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    rs_sim_flight_config_t cfg = {
        .send = rs_usb_send,
        .log = rs_usb_log,
        .all_read = rs_usb_all_read,
        .discard = rs_usb_discard,
        .serial = serial,
        .id = {.version = RS_VERSION, .image = RS_TEMPLATE_NAME, .chip = CONFIG_IDF_TARGET, .reset_reason = (int)esp_reset_reason()},
    };
    /* Keys of its own: a board that was a real node keeps that calibration */
    static char key[] = "sim", ems_key[] = "simems";
    rs_nvs_init(&cfg.storage);
    cfg.ems_storage = cfg.storage;
    cfg.storage.ctx = key;
    cfg.ems_storage.ctx = ems_key;
    rs_usb_init();
    char line[96];
    rs_usb_log_start(RS_TEMPLATE_NAME, RS_VERSION, serial);
    rs_sim_flight_init(&flight, &cfg);

    esp_task_wdt_add(NULL);
    TickType_t wake = xTaskGetTickCount();
    int64_t longest_us = 0;
    for (uint32_t loop = 1;; loop++)
    {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(RS_LOOP_MS));
        esp_task_wdt_reset();
        int64_t start = esp_timer_get_time();
        char rx[64];
        int n;
        while ((n = rs_usb_receive(rx, sizeof(rx))) > 0 && esp_timer_get_time() - start < 10000)
            rs_sim_flight_receive(&flight, rx, n);
        rs_sim_flight_step(&flight, start);
        int64_t took = esp_timer_get_time() - start;
        if (took > longest_us)
            longest_us = took;
        if (loop % (60000 / RS_LOOP_MS) == 0)
        {
            snprintf(line, sizeof(line), "loop max %lld us, unread %lu, stack left %u", longest_us,
                     (unsigned long)rs_usb_dropped(), (unsigned)uxTaskGetStackHighWaterMark(NULL));
            rs_usb_log(NULL, RS_INFO, "SYS", line);
            longest_us = 0;
        }
    }
}
#endif
