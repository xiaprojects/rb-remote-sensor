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
 * rs_ems.h - the EMS model: up to nine type K probes, sent as $RBCYL and $RBEMS.
 *
 * Like rs_node, but with none of its sensors. The platform calls rs_ems_step() every
 * RS_LOOP_MS. Each step reads one probe, so every probe is read once a second.
 */
#ifndef RS_EMS_H
#define RS_EMS_H

#include "rs_cmd.h"
#include "rs_sentence.h"
#include "rs_settings.h"
#include "rs_tc.h"

/* What $RBCYL and the OAT of $RBEMS can carry */
enum
{
    RS_EMS_EGT1,
    RS_EMS_EGT2,
    RS_EMS_EGT3,
    RS_EMS_EGT4,
    RS_EMS_CHT1,
    RS_EMS_CHT2,
    RS_EMS_CHT3,
    RS_EMS_CHT4,
    RS_EMS_OAT,
    RS_EMS_PROBES
};

#define RS_EMS_CYCLE 20 /* steps: 1 Hz */

/* value = celsius * scale + offset, as r0 and r0Offset of rb-ems-go. They correct the
 * probe, its connectors and its wiring against a certified instrument, so they belong to
 * one installation: stored in the node, 1 and 0 until set with TCCAL. */
#define RS_EMS_SCALE_MIN 0.5f
#define RS_EMS_SCALE_MAX 1.5f
#define RS_EMS_OFFSET_MAX 100.0f
#define RS_EMS_SETTINGS_VERSION 1

typedef struct
{
    uint16_t version;
    uint16_t size;
    float scale[RS_EMS_PROBES];
    float offset[RS_EMS_PROBES];
} rs_ems_settings_t;

/* "EGT1".."EGT4", "CHT1".."CHT4", "OAT", else -1 */
int rs_ems_probe(const char *name);

typedef struct
{
    rs_spi_bus_t spi;
    uint16_t fitted; /* bit per probe */
    /* One whole sentence; must not block. */
    void (*send)(void *ctx, const char *sentence, int len);
    rs_log_fn log; /* never to the port that carries the sentences */
    void *ctx;
    rs_storage_t storage;
    const char *serial; /* RESET,ALL must name it */
    rs_identity_t id;   /* for the hello */
} rs_ems_config_t;

typedef struct
{
    rs_ems_config_t cfg;
    rs_ems_settings_t settings;
    rs_line_t line;
    rs_tc_t tc[RS_EMS_PROBES];
    float celsius[RS_EMS_PROBES]; /* NAN: no value */
    int said[RS_EMS_PROBES];      /* the last result in the log, -1: none */
    uint32_t loops;
} rs_ems_t;

void rs_ems_init(rs_ems_t *e, const rs_ems_config_t *cfg);
void rs_ems_step(rs_ems_t *e, int64_t now_us);
/* What the master sends: TCCAL and RESET,ALL of $RBCMD, the rest is dropped */
void rs_ems_receive(rs_ems_t *e, const char *data, int len);

#endif
