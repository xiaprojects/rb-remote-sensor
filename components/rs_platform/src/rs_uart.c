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
 * rs_uart.c - the GPS port, or the serial output of the knob node: UART1, one way
 * only. UART0 is not used.
 */
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "rs_platform.h"

#define PORT UART_NUM_1
#define RX_BUFFER 1024 /* 90 ms at 115200 baud; the loop reads every 50 */
#define TX_BUFFER 512  /* over 0.2 s at 9600 baud, with what each item costs */

static const char *TAG = "rs_uart";
static uint32_t current;

static uart_config_t format(uint32_t baud)
{
    return (uart_config_t){.baud_rate = (int)baud,
                           .data_bits = UART_DATA_8_BITS,
                           .parity = UART_PARITY_DISABLE,
                           .stop_bits = UART_STOP_BITS_1,
                           .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
                           .source_clk = UART_SCLK_DEFAULT};
}

bool rs_gps_port_init(int rx)
{
    const uart_config_t cfg = format(9600);
    esp_err_t err = uart_driver_install(PORT, RX_BUFFER, 0, 0, NULL, 0);
    if (err == ESP_OK)
        err = uart_param_config(PORT, &cfg);
    if (err == ESP_OK)
        err = uart_set_pin(PORT, UART_PIN_NO_CHANGE, rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "GPS port: %s", esp_err_to_name(err));
        return false;
    }
    gpio_pullup_en(rx); /* nothing connected: idle, not noise */
    current = 9600;
    return true;
}

int rs_gps_port_read(char *buf, int size, uint32_t baud)
{
    if (baud != current)
    {
        current = baud;
        if (baud != 0)
            uart_set_baudrate(PORT, baud);
        uart_flush_input(PORT); /* read at the old rate */
    }
    return baud == 0 ? 0 : uart_read_bytes(PORT, buf, (uint32_t)size, 0);
}

bool rs_serial_out_init(int tx, uint32_t baud)
{
    const uart_config_t cfg = format(baud);
    /* The driver wants a receive buffer too, larger than the 128 bytes of the chip's */
    esp_err_t err = uart_driver_install(PORT, TX_BUFFER, TX_BUFFER, 0, NULL, 0);
    if (err == ESP_OK)
        err = uart_param_config(PORT, &cfg);
    if (err == ESP_OK)
        err = uart_set_pin(PORT, tx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK)
        ESP_LOGE(TAG, "serial output: %s", esp_err_to_name(err));
    return err == ESP_OK;
}

void rs_serial_out(void *ctx, const char *sentence, int len)
{
    (void)ctx;
    uart_write_bytes(PORT, sentence, (size_t)len);
}
