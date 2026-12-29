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
 * rs_gpio.c - the contacts of a knob node: each closes to ground, with the pull-up of the chip.
 */
#include "driver/gpio.h"
#include "rs_platform.h"

static int8_t contact_pin[RS_CONTACTS];

bool rs_contacts_init(const int8_t pins[RS_CONTACTS])
{
    gpio_config_t cfg = {.mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE, .intr_type = GPIO_INTR_DISABLE};
    for (int c = 0; c < RS_CONTACTS; c++)
    {
        contact_pin[c] = pins[c];
        cfg.pin_bit_mask |= 1ull << pins[c];
    }
    return gpio_config(&cfg) == ESP_OK;
}

uint8_t rs_contacts_read(void)
{
    uint8_t closed = 0;
    for (int c = 0; c < RS_CONTACTS; c++)
        if (gpio_get_level(contact_pin[c]) == 0)
            closed |= (uint8_t)(1u << c);
    return closed;
}
