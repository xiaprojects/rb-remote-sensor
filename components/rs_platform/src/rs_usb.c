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
 * rs_usb.c - the sentences on USB-Serial-JTAG.
 *
 * With the cable in and no program reading, the driver's buffer fills and stays
 * full, and the program that opens the port later would first read sentences of
 * long ago. So a full buffer is thrown away, at most once a second, by
 * installing the driver again: what is waiting is never older than about that.
 */
#include <stdio.h>

#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "rs_platform.h"
#include "rs_sentence.h"

#define TX_BUFFER 1024 /* one loop of a GPS at 115200 baud, 576 bytes, and our own sentences */
#define RX_BUFFER 1024 /* RB-01 can send all its NMEA here */
#define FLUSH_EVERY_US 1000000

static const char *TAG = "rs_usb";
static uint32_t dropped;
static int64_t flushed_us;

static bool install(void)
{
    usb_serial_jtag_driver_config_t cfg = {.tx_buffer_size = TX_BUFFER, .rx_buffer_size = RX_BUFFER};
    esp_err_t err = usb_serial_jtag_driver_install(&cfg);
    if (err != ESP_OK)
        ESP_LOGE(TAG, "install: %s", esp_err_to_name(err));
    return err == ESP_OK;
}

bool rs_usb_init(void)
{
    return install();
}

void rs_usb_send(void *ctx, const char *sentence, int len)
{
    (void)ctx;
    /* All of it or nothing, and no waiting */
    if (usb_serial_jtag_is_driver_installed() && usb_serial_jtag_write_bytes(sentence, (size_t)len, 0) == len)
        return;
    dropped++;
    if (!rs_sentence_flushes(sentence))
        return;
    int64_t now = esp_timer_get_time();
    if (now - flushed_us < FLUSH_EVERY_US)
        return;
    flushed_us = now;
    if (usb_serial_jtag_is_driver_installed())
        usb_serial_jtag_driver_uninstall();
    if (install())
        usb_serial_jtag_write_bytes(sentence, (size_t)len, 0);
}

void rs_usb_log(void *ctx, rs_level_t level, const char *component, const char *text)
{
    char buf[RS_SENTENCE_MAX];
    int len = rs_sentence_message(buf, sizeof(buf), level, component, text);
    if (len > 0)
        rs_usb_send(ctx, buf, len);
}

void rs_usb_log_start(const char *image, const char *version, const char *serial)
{
    esp_reset_reason_t why = esp_reset_reason();
    bool bad = why == ESP_RST_PANIC || why == ESP_RST_INT_WDT || why == ESP_RST_TASK_WDT || why == ESP_RST_WDT ||
               why == ESP_RST_BROWNOUT;
    char line[96];
    snprintf(line, sizeof(line), "%s %s", image, version);
    rs_usb_log(NULL, RS_INFO, "SYS", line);
    snprintf(line, sizeof(line), "serial %s, reset reason %d%s", serial, (int)why,
             why == ESP_RST_BROWNOUT ? ", low voltage" : bad ? ", crash" : "");
    rs_usb_log(NULL, bad ? RS_ERROR : RS_INFO, "SYS", line);
}

int rs_usb_receive(char *buf, int size)
{
    return usb_serial_jtag_is_driver_installed() ? usb_serial_jtag_read_bytes(buf, (uint32_t)size, 0) : 0;
}

uint32_t rs_usb_dropped(void)
{
    return dropped;
}

bool rs_usb_all_read(void *ctx)
{
    (void)ctx;
    return usb_serial_jtag_is_driver_installed() && usb_serial_jtag_wait_tx_done(0) == ESP_OK;
}

void rs_usb_discard(void *ctx)
{
    (void)ctx;
    if (usb_serial_jtag_is_driver_installed())
        usb_serial_jtag_driver_uninstall();
    install();
}
