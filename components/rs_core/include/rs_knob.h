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
 * rs_knob.h - one rotary knob with push and four buttons, sent as $RBCMD,NAV
 * (rb-platform docs/display-control/interfaces.md, RBP-015).
 *
 * Two halves, because they run at two rates: rs_knob_t turns contacts into keys, every
 * millisecond; rs_knob_node_t turns keys into sentences, every loop. An old key is thrown
 * away and never sent late: it would move a page when nobody expects it.
 */
#ifndef RS_KNOB_H
#define RS_KNOB_H

#include <stdbool.h>
#include <stdint.h>

#include "rs_sentence.h"

/* The contacts, one bit each, 1: closed */
enum
{
    RS_CONTACT_KNOB_A,
    RS_CONTACT_KNOB_B,
    RS_CONTACT_PUSH,
    RS_CONTACT_BUTTON_A,
    RS_CONTACT_BUTTON_B,
    RS_CONTACT_BUTTON_C,
    RS_CONTACT_BUTTON_D,
    RS_CONTACTS
};

#define RS_KNOB_BOUNCE_MS 5  /* a push or button counts when it has not changed for longer than this */
#define RS_KNOB_KEYS_MAX 6   /* from one sample: a step, the push and four buttons */

typedef struct
{
    bool reverse;      /* the knob counts the other way round */
    uint8_t phase;     /* the two knob contacts at the last sample */
    int8_t quarters;   /* legal quarter steps since the rest position */
    uint8_t raw;       /* push and buttons: as read, and as accepted */
    uint8_t closed;
    uint32_t since_ms[RS_CONTACTS]; /* the last change of raw */
    bool started;
} rs_knob_t;

void rs_knob_init(rs_knob_t *k, bool reverse);
/* Every millisecond. The keys of this sample, in keys; returns how many.
 * The knob must rest with both contacts open and make one whole cycle for each click. */
int rs_knob_sample(rs_knob_t *k, uint8_t contacts, uint32_t now_ms, rs_key_t keys[RS_KNOB_KEYS_MAX]);

#define RS_KNOB_LOOP_MS 10
#define RS_KNOB_BAUD 9600
/* The limit is 250 ms (RBP-015-14). USB is looked at once a loop, so it gets less. */
#define RS_KNOB_KEEP_US 200000
#define RS_KNOB_SERIAL_KEEP_US 150000
#define RS_KNOB_HELLO_US 10000000

typedef struct
{
    void (*send)(void *ctx, const char *sentence, int len); /* USB */
    bool (*all_read)(void *ctx);                            /* USB: nothing waits for the master */
    void (*discard)(void *ctx);                             /* USB: throw away what waits */
    void (*serial)(void *ctx, const char *sentence, int len); /* RS_KNOB_BAUD, 8N1. NULL: none */
    void *ctx;
    const char *serial_number;
    rs_identity_t id;
} rs_knob_node_config_t;

typedef struct
{
    rs_knob_node_config_t cfg;
    bool waiting; /* for the master to read USB */
    int64_t waiting_since_us;
    int64_t serial_busy_until_us;
    int64_t hello_us;
    bool said_hello;
} rs_knob_node_t;

void rs_knob_node_init(rs_knob_node_t *n, const rs_knob_node_config_t *cfg);
/* Every loop, before the keys */
void rs_knob_node_step(rs_knob_node_t *n, int64_t now_us);
/* A key and when it was pressed. One that waited too long is not sent. */
void rs_knob_node_key(rs_knob_node_t *n, rs_key_t key, int64_t pressed_us, int64_t now_us);

#endif
