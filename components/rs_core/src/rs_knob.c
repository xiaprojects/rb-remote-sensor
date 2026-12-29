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
 * rs_knob.c - see rs_knob.h.
 */
#include "rs_knob.h"

#include <string.h>

#define KNOB_CONTACTS (1u << RS_CONTACT_KNOB_A | 1u << RS_CONTACT_KNOB_B)
#define ALL_CONTACTS ((1u << RS_CONTACTS) - 1)

void rs_knob_init(rs_knob_t *k, bool reverse)
{
    /* All closed: what is closed at power-on must open first */
    *k = (rs_knob_t){.reverse = reverse, .raw = ALL_CONTACTS, .closed = ALL_CONTACTS};
}

/* A bounce goes one quarter forward and the same one back, so it adds nothing. Both contacts
 * at once is not a legal step: it leaves the count two short, and the click is lost, not guessed. */
static int step_of(rs_knob_t *k, uint8_t phase)
{
    /* [before][now], bit 0 contact A, bit 1 contact B. A closes first: to the right, positive */
    static const int8_t quarter[4][4] = {{0, 1, -1, 0}, {-1, 0, 0, 1}, {1, 0, 0, -1}, {0, -1, 1, 0}};
    k->quarters += quarter[k->phase][phase];
    k->phase = phase;
    if (phase != 0)
        return 0;
    int step = k->quarters / 4;
    k->quarters = 0;
    return k->reverse ? -step : step;
}

int rs_knob_sample(rs_knob_t *k, uint8_t contacts, uint32_t now_ms, rs_key_t keys[RS_KNOB_KEYS_MAX])
{
    static const rs_key_t key[RS_CONTACTS] = {[RS_CONTACT_PUSH] = RS_KEY_PUSH,
                                              [RS_CONTACT_BUTTON_A] = RS_KEY_A,
                                              [RS_CONTACT_BUTTON_B] = RS_KEY_B,
                                              [RS_CONTACT_BUTTON_C] = RS_KEY_C,
                                              [RS_CONTACT_BUTTON_D] = RS_KEY_D};
    int n = 0;
    uint8_t phase = contacts & KNOB_CONTACTS;
    if (!k->started)
    {
        k->started = true;
        k->phase = phase;
        for (int c = 0; c < RS_CONTACTS; c++)
            k->since_ms[c] = now_ms;
    }
    int step = step_of(k, phase);
    if (step != 0)
        keys[n++] = step > 0 ? RS_KEY_DOWN : RS_KEY_UP;

    for (int c = RS_CONTACT_PUSH; c < RS_CONTACTS; c++)
    {
        uint8_t bit = (uint8_t)(1u << c);
        if ((contacts ^ k->raw) & bit)
        {
            k->raw ^= bit;
            k->since_ms[c] = now_ms;
        }
        if (((k->raw ^ k->closed) & bit) == 0 || now_ms - k->since_ms[c] <= RS_KNOB_BOUNCE_MS)
            continue;
        k->closed ^= bit;
        if (k->closed & bit)
            keys[n++] = key[c];
    }
    return n;
}

void rs_knob_node_init(rs_knob_node_t *n, const rs_knob_node_config_t *cfg)
{
    memset(n, 0, sizeof(*n));
    n->cfg = *cfg;
}

void rs_knob_node_step(rs_knob_node_t *n, int64_t now_us)
{
    if (n->cfg.all_read(n->cfg.ctx))
        n->waiting = false;
    else if (!n->waiting)
    {
        n->waiting = true;
        n->waiting_since_us = now_us;
    }
    else if (now_us - n->waiting_since_us >= RS_KNOB_KEEP_US)
    {
        n->cfg.discard(n->cfg.ctx);
        n->waiting = false;
    }

    if (n->said_hello && now_us - n->hello_us < RS_KNOB_HELLO_US)
        return;
    n->said_hello = true;
    n->hello_us = now_us;
    char buf[RS_SENTENCE_MAX];
    int len = rs_sentence_hello(buf, sizeof(buf), &n->cfg.id, n->cfg.serial_number, (uint32_t)(now_us / 1000000),
                                RS_CMD_GROUPS_KNOB);
    if (len > 0)
        n->cfg.send(n->cfg.ctx, buf, len);
}

void rs_knob_node_key(rs_knob_node_t *n, rs_key_t key, int64_t pressed_us, int64_t now_us)
{
    char buf[RS_SENTENCE_MAX];
    int len = rs_sentence_nav(buf, sizeof(buf), key);
    if (len == 0 || now_us - pressed_us > RS_KNOB_KEEP_US)
        return;
    n->cfg.send(n->cfg.ctx, buf, len);

    /* The serial output is slow: a line that would have to wait for others is not sent */
    if (n->cfg.serial == NULL || n->serial_busy_until_us - now_us > RS_KNOB_SERIAL_KEEP_US)
        return;
    if (n->serial_busy_until_us < now_us)
        n->serial_busy_until_us = now_us;
    n->serial_busy_until_us += (int64_t)len * 10 * 1000000 / RS_KNOB_BAUD;
    n->cfg.serial(n->cfg.ctx, buf, len);
}
