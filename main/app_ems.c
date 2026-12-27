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
 * app_ems.c - boot and the one loop of the EMS model: the templates with RS_EMS_SELECT.
 * USB carries sentences only: messages go out as $RBDIA.
 */
#include "BuildMachine.h"
#ifdef RS_EMS_SELECT
#include <stdio.h>

#include "esp_mac.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rs_ems.h"
#include "rs_platform.h"
#include "sdkconfig.h"
#if RS_BENCH
#include "rs_sim_tc.h"
#endif

#define LOOP_MS 50

void app_main(void)
{
    static rs_ems_t ems;
    static const int8_t select[RS_EMS_PROBES] = RS_EMS_SELECT;
    static char serial[13];
    uint8_t mac[6] = {0};
    esp_efuse_mac_get_default(mac);
    snprintf(serial, sizeof(serial), "%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    rs_ems_config_t cfg = {.send = rs_usb_send, .log = rs_usb_log, .serial = serial,
                           .id = {.version = RS_VERSION, .image = RS_TEMPLATE_NAME, .chip = CONFIG_IDF_TARGET, .reset_reason = (int)esp_reset_reason()}};
    for (int k = 0; k < RS_EMS_PROBES; k++)
        if (select[k] >= 0)
            cfg.fitted |= (uint16_t)(1u << k);
    static char key[] = "ems";
    rs_nvs_init(&cfg.storage);
    cfg.storage.ctx = key;
    rs_usb_init();
    char line[96];
    rs_usb_log_start(RS_TEMPLATE_NAME, RS_VERSION, serial);
#if RS_BENCH
    static rs_sim_tc_t sim;
    rs_usb_log(NULL, RS_WARNING, "SYS", "SIMULATED SENSORS, NOT FOR FLIGHT");
    rs_sim_tc_init(&sim);
    cfg.spi = sim.bus;
#else
    if (!rs_spi_init(RS_SPI_SCK, RS_SPI_MOSI, RS_SPI_MISO, select, RS_SPI_HZ, &cfg.spi))
        esp_restart();
    vTaskDelay(pdMS_TO_TICKS(300)); /* the chips start up and convert once */
#endif
    rs_ems_init(&ems, &cfg);

    esp_task_wdt_add(NULL);
    TickType_t wake = xTaskGetTickCount();
    for (uint32_t loop = 1;; loop++)
    {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(LOOP_MS));
        esp_task_wdt_reset();
        char rx[64];
        int n;
        for (int i = 0; i < 16 && (n = rs_usb_receive(rx, sizeof(rx))) > 0; i++)
            rs_ems_receive(&ems, rx, n);
        int64_t now = esp_timer_get_time();
#if RS_BENCH
        rs_sim_tc_set_time(&sim, (double)now / 1e6);
#endif
        rs_ems_step(&ems, now);
        if (loop % (60000 / LOOP_MS) == 0)
        {
            snprintf(line, sizeof(line), "unread %lu, stack left %u", (unsigned long)rs_usb_dropped(),
                     (unsigned)uxTaskGetStackHighWaterMark(NULL));
            rs_usb_log(NULL, RS_INFO, "SYS", line);
        }
    }
}
#endif
