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
 * rs_platform.h - the hardware under rs_node: I2C, USB, flash. Kept thin: it decides
 * nothing.
 */
#ifndef RS_PLATFORM_H
#define RS_PLATFORM_H

#include "RB_Mag.h"
#include "rs_ems.h"
#include "rs_settings.h"

/* NULL if the bus cannot be created. Every transfer has a timeout, and a stuck
 * bus is clocked free. */
const rb_mag_bus_t *rs_i2c_init(int sda, int scl, uint32_t hz);

/* The thermocouple chips on SPI2. select: one pin per probe, -1 for none. */
bool rs_spi_init(int sck, int mosi, int miso, const int8_t select[RS_EMS_PROBES], uint32_t hz, rs_spi_bus_t *bus);

/* The settings in NVS. storage->ctx: the name of another key than the sensor node's, so
 * that the two models on one board keep their own. */
bool rs_nvs_init(rs_storage_t *storage);

/* UART1, receive only. rs_gps_port_read() first sets the rate if it changed; 0: nothing. */
bool rs_gps_port_init(int rx);
int rs_gps_port_read(char *buf, int size, uint32_t baud);

/* USB-Serial-JTAG. Writing never waits: a sentence nobody reads is dropped. */
bool rs_usb_init(void);
void rs_usb_send(void *ctx, const char *sentence, int len);
int rs_usb_receive(char *buf, int size);
uint32_t rs_usb_dropped(void);
/* An rs_log_fn: $RBDIA. Dropped when nobody reads. */
void rs_usb_log(void *ctx, rs_level_t level, const char *component, const char *text);
/* The image, the board and why it started */
void rs_usb_log_start(const char *image, const char *version, const char *serial);

#endif
