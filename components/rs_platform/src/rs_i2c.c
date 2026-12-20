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
 * rs_i2c.c - rb_mag_bus_t over the ESP-IDF I2C master driver.
 */
#include <string.h>

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rs_platform.h"

#define TIMEOUT_MS 20 /* 24 bytes at 100 kHz are 3 ms */
#define MAX_DEVICES 24 /* every address a driver probes */
#define MAX_WRITE 8

static const char *TAG = "rs_i2c";
static i2c_master_bus_handle_t bus;
static uint32_t bus_hz;
static struct
{
    uint8_t addr;
    i2c_master_dev_handle_t handle;
} devices[MAX_DEVICES];

static i2c_master_dev_handle_t device(uint8_t addr)
{
    for (int i = 0; i < MAX_DEVICES; i++)
    {
        if (devices[i].handle != NULL && devices[i].addr == addr)
            return devices[i].handle;
        if (devices[i].handle != NULL)
            continue;
        const i2c_device_config_t cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = addr, .scl_speed_hz = bus_hz};
        if (i2c_master_bus_add_device(bus, &cfg, &devices[i].handle) != ESP_OK)
        {
            devices[i].handle = NULL;
            return NULL;
        }
        devices[i].addr = addr;
        return devices[i].handle;
    }
    return NULL;
}

static int result(esp_err_t err)
{
    if (err == ESP_OK)
        return RB_MAG_OK;
    /* Not a plain NACK: a chip may be holding SDA. Nine clocks let it go. */
    if (err == ESP_ERR_TIMEOUT)
        i2c_master_bus_reset(bus);
    return RB_MAG_ERR_BUS;
}

static int bus_read(void *ctx, uint8_t addr, uint8_t reg, uint8_t *data, uint32_t len)
{
    (void)ctx;
    i2c_master_dev_handle_t d = device(addr);
    return d ? result(i2c_master_transmit_receive(d, &reg, 1, data, len, TIMEOUT_MS)) : RB_MAG_ERR_BUS;
}

static int bus_write(void *ctx, uint8_t addr, uint8_t reg, const uint8_t *data, uint32_t len)
{
    (void)ctx;
    uint8_t buf[1 + MAX_WRITE];
    i2c_master_dev_handle_t d = device(addr);
    if (d == NULL || len > MAX_WRITE)
        return RB_MAG_ERR_BUS;
    buf[0] = reg;
    if (len > 0)
        memcpy(&buf[1], data, len);
    return result(i2c_master_transmit(d, buf, len + 1, TIMEOUT_MS));
}

static int bus_receive(void *ctx, uint8_t addr, uint8_t *data, uint32_t len)
{
    (void)ctx;
    i2c_master_dev_handle_t d = device(addr);
    return d ? result(i2c_master_receive(d, data, len, TIMEOUT_MS)) : RB_MAG_ERR_BUS;
}

static int bus_ping(void *ctx, uint8_t addr)
{
    (void)ctx;
    esp_err_t err = i2c_master_probe(bus, addr, TIMEOUT_MS);
    return err == ESP_ERR_NOT_FOUND ? RB_MAG_NO_DATA : result(err);
}

static void bus_delay(void *ctx, uint32_t ms)
{
    (void)ctx;
    vTaskDelay(pdMS_TO_TICKS(ms) + 1);
}

const rb_mag_bus_t *rs_i2c_init(int sda, int scl, uint32_t hz)
{
    static const rb_mag_bus_t api = {.read = bus_read, .write = bus_write, .delay_ms = bus_delay, .receive = bus_receive,
                                     .ping = bus_ping};
    const i2c_master_bus_config_t cfg = {
        .i2c_port = -1,
        .sda_io_num = sda,
        .scl_io_num = scl,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true, /* weak: the breakout has the real ones */
    };
    esp_err_t err = i2c_new_master_bus(&cfg, &bus);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "bus: %s", esp_err_to_name(err));
        return NULL;
    }
    bus_hz = hz;
    /* Probing for absent chips is normal: no error line for each NACK */
    esp_log_level_set("i2c.master", ESP_LOG_NONE);
    return &api;
}
