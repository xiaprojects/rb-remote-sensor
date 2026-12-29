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
 * app_knob.c - boot, the timer and the one loop of the knob model: the templates with
 * RS_KNOB_PINS. It obeys nothing, so it does not read USB.
 */
#include "BuildMachine.h"
#ifdef RS_KNOB_PINS
#include <stdio.h>

#include "esp_mac.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "rs_knob.h"
#include "rs_platform.h"
#include "sdkconfig.h"

typedef struct
{
    rs_key_t key;
    int64_t pressed_us;
} pressed_t;

static rs_knob_t knob; /* the timer's alone once it runs */
static QueueHandle_t queue;

static void sample(void *arg)
{
    (void)arg;
    pressed_t p = {.pressed_us = esp_timer_get_time()};
    rs_key_t keys[RS_KNOB_KEYS_MAX];
    int n = rs_knob_sample(&knob, rs_contacts_read(), (uint32_t)(p.pressed_us / 1000), keys);
    for (int k = 0; k < n; k++)
    {
        p.key = keys[k];
        xQueueSend(queue, &p, 0); /* full: the key is lost, not late */
    }
}

void app_main(void)
{
    static rs_knob_node_t node;
    static const int8_t pins[RS_CONTACTS] = RS_KNOB_PINS;
    static char serial[13];
    uint8_t mac[6] = {0};
    esp_efuse_mac_get_default(mac);
    snprintf(serial, sizeof(serial), "%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    rs_knob_node_config_t cfg = {
        .send = rs_usb_send,
        .all_read = rs_usb_all_read,
        .discard = rs_usb_discard,
        .serial_number = serial,
        .id = {.version = RS_VERSION, .image = RS_TEMPLATE_NAME, .chip = CONFIG_IDF_TARGET, .reset_reason = (int)esp_reset_reason()},
    };
    rs_usb_init();
    rs_usb_log_start(RS_TEMPLATE_NAME, RS_VERSION, serial);
    if (rs_serial_out_init(RS_KNOB_SERIAL_TX, RS_KNOB_BAUD))
        cfg.serial = rs_serial_out;
    else
        rs_usb_log(NULL, RS_ERROR, "SYS", "no serial output");
    rs_knob_node_init(&node, &cfg);
    rs_knob_init(&knob, RS_KNOB_REVERSE);

    const esp_timer_create_args_t args = {.callback = sample, .name = "knob", .skip_unhandled_events = true};
    esp_timer_handle_t timer;
    queue = xQueueCreate(16, sizeof(pressed_t));
    if (queue == NULL || !rs_contacts_init(pins) || esp_timer_create(&args, &timer) != ESP_OK ||
        esp_timer_start_periodic(timer, 1000) != ESP_OK)
        esp_restart();

    esp_task_wdt_add(NULL);
    TickType_t wake = xTaskGetTickCount();
    for (uint32_t loop = 1;; loop++)
    {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(RS_KNOB_LOOP_MS));
        esp_task_wdt_reset();
        rs_knob_node_step(&node, esp_timer_get_time());
        pressed_t p;
        while (xQueueReceive(queue, &p, 0) == pdTRUE)
            rs_knob_node_key(&node, p.key, p.pressed_us, esp_timer_get_time());
        if (loop % (60000 / RS_KNOB_LOOP_MS) == 0)
        {
            char line[64];
            snprintf(line, sizeof(line), "unread %lu, stack left %u", (unsigned long)rs_usb_dropped(),
                     (unsigned)uxTaskGetStackHighWaterMark(NULL));
            rs_usb_log(NULL, RS_INFO, "SYS", line);
        }
    }
}
#endif
