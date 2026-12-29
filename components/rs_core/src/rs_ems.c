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
 * rs_ems.c - see rs_ems.h.
 */
#include "rs_ems.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "rs_sentence.h"

static const char *const names[RS_EMS_PROBES] = {"EGT1", "EGT2", "EGT3", "EGT4", "CHT1", "CHT2", "CHT3", "CHT4", "OAT"};

int rs_ems_probe(const char *name)
{
    for (int k = 0; k < RS_EMS_PROBES; k++)
        if (strcmp(name, names[k]) == 0)
            return k;
    return -1;
}

static void defaults(rs_ems_settings_t *s)
{
    memset(s, 0, sizeof(*s));
    s->version = RS_EMS_SETTINGS_VERSION;
    s->size = sizeof(*s);
    for (int k = 0; k < RS_EMS_PROBES; k++)
        s->scale[k] = 1.0f;
}

static bool sane(const rs_ems_settings_t *s)
{
    if (s->version != RS_EMS_SETTINGS_VERSION || s->size != sizeof(*s))
        return false;
    for (int k = 0; k < RS_EMS_PROBES; k++)
        if (!(s->scale[k] >= RS_EMS_SCALE_MIN && s->scale[k] <= RS_EMS_SCALE_MAX) ||
            !(fabsf(s->offset[k]) <= RS_EMS_OFFSET_MAX))
            return false;
    return true;
}

static void say_line(rs_ems_t *e, rs_level_t level, const char *component, const char *line)
{
    if (e->cfg.log != NULL)
        e->cfg.log(e->cfg.ctx, level, component, line);
}

static void say_calibration(rs_ems_t *e, int k)
{
    char line[80];
    snprintf(line, sizeof(line), "scale %.4f offset %.2f", e->settings.scale[k], e->settings.offset[k]);
    say_line(e, RS_INFO, names[k], line);
}

void rs_ems_init(rs_ems_t *e, const rs_ems_config_t *cfg)
{
    memset(e, 0, sizeof(*e));
    e->cfg = *cfg;
    if (!cfg->storage.load(cfg->storage.ctx, &e->settings, sizeof(e->settings)) || !sane(&e->settings))
    {
        defaults(&e->settings);
        say_line(e, RS_INFO, "SYS", "calibration: none stored, the probes are not corrected");
    }
    for (int k = 0; k < RS_EMS_PROBES; k++)
    {
        e->celsius[k] = NAN;
        e->said[k] = -1;
        if (e->settings.scale[k] != 1.0f || e->settings.offset[k] != 0.0f)
            say_calibration(e, k);
    }
}

static void say(rs_ems_t *e, int k, rs_tc_result_t r, float c)
{
    static const char *const chips[] = {"no chip", "MAX31855", "MAX31856"};
    static const char *const results[] = {"ok", "settling", "no answer", "open, shorted or out of range"};
    if (e->said[k] == (int)r || e->cfg.log == NULL)
        return;
    e->said[k] = (int)r;
    char line[80];
    int n = snprintf(line, sizeof(line), "%s, %s", chips[e->tc[k].chip], results[r]);
    if (r == RS_TC_OK)
        snprintf(line + n, sizeof(line) - (size_t)n, ", %.1f C", c);
    say_line(e, r == RS_TC_OK || r == RS_TC_WAIT ? RS_INFO : RS_ERROR, names[k], line);
}

/* Type K ends at 1372 C. An outside air probe beyond 70 C is broken. */
static bool plausible(int k, float c)
{
    return k == RS_EMS_OAT ? c >= -70.0f && c <= 70.0f : c >= -70.0f && c <= 1372.0f;
}

static void send(rs_ems_t *e, const char *buf, int len)
{
    if (len > 0)
        e->cfg.send(e->cfg.ctx, buf, len);
}

void rs_ems_step(rs_ems_t *e, int64_t now_us)
{
    if (e->loops % RS_HELLO_EVERY == 0)
    {
        char buf[RS_SENTENCE_MAX];
        send(e, buf, rs_sentence_hello(buf, sizeof(buf), &e->cfg.id, e->cfg.serial, (uint32_t)(now_us / 1000000),
                                       RS_CMD_GROUPS_EMS));
    }
    int k = (int)(e->loops++ % RS_EMS_CYCLE);
    if (k < RS_EMS_PROBES)
    {
        e->celsius[k] = NAN; /* never the last value again */
        if ((e->cfg.fitted >> k & 1) == 0)
            return;
        float c = NAN;
        rs_tc_result_t r = rs_tc_read(&e->tc[k], &e->cfg.spi, k, (uint32_t)(now_us / 1000), &c);
        c = c * e->settings.scale[k] + e->settings.offset[k];
        if (r == RS_TC_OK && !plausible(k, c))
            r = RS_TC_FAULT;
        if (r == RS_TC_OK)
            e->celsius[k] = c;
        say(e, k, r, c);
    }
    else if (k == RS_EMS_PROBES)
    {
        char buf[RS_SENTENCE_MAX];
        send(e, buf, rs_sentence_cylinders(buf, sizeof(buf), &e->celsius[RS_EMS_CHT1], &e->celsius[RS_EMS_EGT1]));
        send(e, buf, rs_sentence_oat(buf, sizeof(buf), e->celsius[RS_EMS_OAT]));
    }
}

/* The other commands are the sensor node's: not confirmed, not carried out */
static bool is_ours(const rs_cmd_t *cmd)
{
    return cmd->id == RS_CMD_TCCAL || cmd->id == RS_CMD_RESET_ALL;
}

static void execute(rs_ems_t *e, const rs_cmd_t *cmd)
{
    if (cmd->id == RS_CMD_TCCAL)
    {
        e->settings.scale[cmd->i[0]] = cmd->f;
        e->settings.offset[cmd->i[0]] = cmd->offset;
        say_calibration(e, cmd->i[0]);
    }
    else
        defaults(&e->settings);
    if (!e->cfg.storage.save(e->cfg.storage.ctx, &e->settings, sizeof(e->settings)))
        say_line(e, RS_ERROR, "SYS", "calibration: NOT saved");
}

void rs_ems_receive(rs_ems_t *e, const char *data, int len)
{
    for (int i = 0; i < len; i++)
    {
        const char *line = rs_line_push(&e->line, data[i]);
        rs_cmd_t cmd;
        if (line == NULL || !rs_cmd_parse(line, e->cfg.serial, &cmd) || !is_ours(&cmd))
            continue;
        say_line(e, RS_INFO, "SYS", line);
        execute(e, &cmd);
    }
}
