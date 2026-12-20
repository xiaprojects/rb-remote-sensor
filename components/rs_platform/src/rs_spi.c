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
 * rs_spi.c - rs_spi_bus_t over the ESP-IDF SPI master, with the selects driven by hand:
 * the chip has six of its own, and the two modes share them.
 */
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "rs_platform.h"

static const char *TAG = "rs_spi";
static spi_device_handle_t device[2]; /* by mode */
static int8_t select_pin[RS_EMS_PROBES];

static bool transfer(void *ctx, int probe, int mode, const uint8_t *tx, uint8_t *rx, int len)
{
    (void)ctx;
    static const uint8_t zeros[RS_SPI_MAX];
    static uint8_t dropped[RS_SPI_MAX];
    if (len > RS_SPI_MAX || select_pin[probe] < 0)
        return false;
    spi_transaction_t t = {
        .length = (size_t)len * 8, .tx_buffer = tx ? tx : zeros, .rx_buffer = rx ? rx : dropped};
    gpio_set_level(select_pin[probe], 0);
    esp_err_t err = spi_device_polling_transmit(device[mode], &t);
    gpio_set_level(select_pin[probe], 1);
    return err == ESP_OK;
}

bool rs_spi_init(int sck, int mosi, int miso, const int8_t select[RS_EMS_PROBES], uint32_t hz, rs_spi_bus_t *bus)
{
    /* Every chip released before the clock moves */
    for (int k = 0; k < RS_EMS_PROBES; k++)
    {
        select_pin[k] = select[k];
        if (select[k] < 0)
            continue;
        const gpio_config_t io = {.pin_bit_mask = 1ULL << select[k], .mode = GPIO_MODE_OUTPUT};
        gpio_set_level(select[k], 1);
        if (gpio_config(&io) != ESP_OK)
            return false;
        gpio_set_level(select[k], 1);
    }
    const spi_bus_config_t pins = {.sclk_io_num = sck,
                                   .mosi_io_num = mosi,
                                   .miso_io_num = miso,
                                   .quadwp_io_num = -1,
                                   .quadhd_io_num = -1,
                                   .max_transfer_sz = RS_SPI_MAX};
    esp_err_t err = spi_bus_initialize(SPI2_HOST, &pins, SPI_DMA_DISABLED);
    for (int mode = 0; mode < 2 && err == ESP_OK; mode++)
    {
        const spi_device_interface_config_t dev = {
            .clock_speed_hz = (int)hz, .mode = (uint8_t)mode, .spics_io_num = -1, .queue_size = 1};
        err = spi_bus_add_device(SPI2_HOST, &dev, &device[mode]);
    }
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "init: %s", esp_err_to_name(err));
        return false;
    }
    gpio_set_pull_mode(miso, GPIO_PULLUP_ONLY); /* a missing chip reads as all ones */
    *bus = (rs_spi_bus_t){transfer, NULL};
    return true;
}
