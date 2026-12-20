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
 * rs_nvs.c - the settings blob in NVS.
 *
 * The partition is never erased to repair it: the node then runs on the defaults,
 * without a compass.
 */
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "rs_platform.h"

#define NAMESPACE "rb11"
#define KEY(ctx) ((ctx) != NULL ? (const char *)(ctx) : "settings")

static const char *TAG = "rs_nvs";

static bool load(void *ctx, void *data, size_t size)
{
    nvs_handle_t h;
    if (nvs_open(NAMESPACE, NVS_READONLY, &h) != ESP_OK)
        return false;
    size_t stored = 0;
    bool ok = nvs_get_blob(h, KEY(ctx), NULL, &stored) == ESP_OK && stored == size &&
              nvs_get_blob(h, KEY(ctx), data, &stored) == ESP_OK;
    nvs_close(h);
    return ok;
}

static bool save(void *ctx, const void *data, size_t size)
{
    nvs_handle_t h;
    if (nvs_open(NAMESPACE, NVS_READWRITE, &h) != ESP_OK)
        return false;
    bool ok = nvs_set_blob(h, KEY(ctx), data, size) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    return ok;
}

bool rs_nvs_init(rs_storage_t *storage)
{
    *storage = (rs_storage_t){.load = load, .save = save};
    esp_err_t err = nvs_flash_init();
    if (err != ESP_OK)
        ESP_LOGE(TAG, "settings not available: %s", esp_err_to_name(err));
    return err == ESP_OK;
}
