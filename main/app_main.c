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
 * app_main.c - boot and the one loop. USB carries sentences only: messages go out as
 * $RBDIA, and ESP_LOGx is compiled out (sdkconfig.defaults).
 */
#include "BuildMachine.h"
#if !defined(RS_EMS_SELECT) && !defined(RS_SIM_FLIGHT) && !defined(RS_KNOB_PINS) /* app_ems.c, app_sim.c, app_knob.c */
#include <stdio.h>

#include "esp_mac.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rs_node.h"
#include "rs_platform.h"
#include "sdkconfig.h"
#if RS_BENCH
#include "rs_sim.h"
#endif

_Static_assert(RS_BENCH || RS_GNSS != RS_GNSS_BENCH, "RS_GNSS_BENCH sends roll and pitch without a GNSS fix");

void app_main(void)
{
    static rs_node_t node;
    static char serial[13];
    uint8_t mac[6] = {0};
    esp_efuse_mac_get_default(mac);
    snprintf(serial, sizeof(serial), "%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    rs_node_config_t cfg = {
        .gnss = RS_GNSS,
        .send = rs_usb_send,
        .log = rs_usb_log,
        .imu_axes = RS_IMU_AXES,
        .serial = serial,
        .id = {.version = RS_VERSION, .image = RS_TEMPLATE_NAME, .chip = CONFIG_IDF_TARGET, .reset_reason = (int)esp_reset_reason()},
    };
    rs_nvs_init(&cfg.storage);
    rs_usb_init();
    char line[96];
    rs_usb_log_start(RS_TEMPLATE_NAME, RS_VERSION, serial);
#if RS_BENCH
    static rs_sim_t sim;
    rs_usb_log(NULL, RS_WARNING, "SYS", "SIMULATED SENSORS, NOT FOR FLIGHT");
    rs_sim_init(&sim, NULL);
    cfg.bus = &sim.bus;
#else
    vTaskDelay(pdMS_TO_TICKS(100)); /* the chips start up */
    cfg.bus = rs_i2c_init(RS_I2C_SDA, RS_I2C_SCL, RS_I2C_HZ);
    if (cfg.bus == NULL)
        esp_restart();
#endif
    rs_node_init(&node, &cfg);
#if RS_GPS_RX
    bool gps = rs_gps_port_init(RS_GPS_RX);
#endif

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
            rs_node_receive(&node, rx, n);
#if RS_GPS_RX
        while (gps && (n = rs_gps_port_read(rx, sizeof(rx), rs_node_gps_baud(&node, start))) > 0 &&
               esp_timer_get_time() - start < 20000)
            rs_node_receive_gps(&node, rx, n, start);
#endif
#if RS_BENCH
        rs_sim_set_time(&sim, start / 1e6);
#endif
        rs_node_step(&node, start);
        int64_t took = esp_timer_get_time() - start;
        if (took > longest_us)
            longest_us = took;
        if (loop % (60000 / RS_LOOP_MS) == 0)
        {
            snprintf(line, sizeof(line), "loop max %lld us, unread %lu, imu errors %lu, stack left %u", longest_us,
                     (unsigned long)rs_usb_dropped(), (unsigned long)node.imu.read_errors,
                     (unsigned)uxTaskGetStackHighWaterMark(NULL));
            rs_usb_log(NULL, RS_INFO, "SYS", line);
            longest_us = 0;
        }
    }
}
#endif
