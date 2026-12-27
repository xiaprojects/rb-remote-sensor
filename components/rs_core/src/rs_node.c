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
 * rs_node.c - see rs_node.h.
 */
#include "rs_node.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rs_nmea.h"
#include "rs_sentence.h"

static void say(rs_node_t *n, rs_level_t level, const char *component, const char *line)
{
    if (n->cfg.log)
        n->cfg.log(n->cfg.ctx, level, component, line);
}

static void apply_settings(rs_node_t *n)
{
    for (int k = 0; k < 3; k++)
        n->ahrs.panel[k] = n->settings.panel[k];
    n->ahrs.filter_accel = n->settings.filter[0];
    n->ahrs.filter_gyro = n->settings.filter[1];
    n->ahrs.filter_out = n->settings.filter[2];
    n->ias.filter_alpha = ms4525do_rb_filter_alpha(n->settings.pitot_filter);
    rs_compass_apply(&n->compass);
}

static void save(rs_node_t *n)
{
    if (!rs_settings_save(&n->settings, &n->cfg.storage))
        say(n, RS_ERROR, "SYS", "settings: NOT saved");
}

/* The stored axes, else the template's. true: they changed. */
static bool apply_axes(rs_node_t *n)
{
    const int8_t *axes = n->settings.imu_axes[0] != 0 ? n->settings.imu_axes : n->cfg.imu_axes;
    bool changed = memcmp(n->axes, axes, sizeof(n->axes)) != 0;
    memcpy(n->axes, axes, sizeof(n->axes));
    n->axes_ok = rs_settings_axes_ok(n->axes);
    if (!n->axes_ok)
        say(n, RS_ERROR, "ACC", "imu_axes is not a right-handed mounting, no attitude");
    return changed;
}

/* From nothing: silence until the gyro offset is found and the attitude has settled */
static void start_attitude(rs_node_t *n)
{
    rs_ahrs_init(&n->ahrs);
    rs_ahrs_calibrate(&n->ahrs, RB02_GYROCAL_WINDOW_MS / RS_LOOP_MS, 0);
}

void rs_node_init(rs_node_t *n, const rs_node_config_t *cfg)
{
    memset(n, 0, sizeof(*n));
    n->cfg = *cfg;
    say(n, RS_INFO, "SYS", rs_settings_load(&n->settings, &cfg->storage) ? "settings: loaded" : "settings: none stored, defaults");
    if (RS_AEROBATIC)
        say(n, RS_INFO, "ACC", "aerobatic ranges");
    apply_axes(n);
    rs_slot_init(&n->imu, rs_imu_drivers);
    rs_slot_init(&n->baro, rs_baro_drivers);
    rs_slot_init(&n->pitot, rs_pitot_drivers);
    ms4525do_rb_init_1psi(&n->ias, 0, 1.0f, false);
    rs_gps_init(&n->gps, n->settings.gps_baud, 0);
    n->gps_comp = true;
    n->attitude_every = RS_ATTITUDE_EVERY;
    start_attitude(n);
    rs_airdata_reset(&n->air);
    rs_compass_init(&n->compass, &n->settings, cfg->log, cfg->ctx);
    apply_settings(n);
}

/* The chip this node uses at that address, or NULL */
static const char *chip_at(const rs_node_t *n, uint8_t addr)
{
    const rs_slot_t *const slots[] = {&n->imu, &n->baro, &n->pitot};
    for (int i = 0; i < 3; i++)
    {
        const rs_slot_t *s = slots[i];
        if (!s->online)
            continue;
        const char *name = s->driver->chip_at ? s->driver->chip_at(n->cfg.bus, s->addr, addr)
                           : s->addr == addr  ? s->driver->name
                                              : NULL;
        if (name != NULL)
            return name;
    }
    if (n->compass.mag.online && n->compass.mag.driver->addr == addr)
        return n->compass.mag.driver->name;
    return NULL;
}

/* A missing IMU or barometer costs a sentence, a missing compass only fields. Few nodes have a pitot. */
static void say_sensor(rs_node_t *n, const char *component, bool online, uint8_t addr)
{
    char line[64];
    const char *name = online ? chip_at(n, addr) : NULL;
    if (name != NULL)
        snprintf(line, sizeof(line), "%s at 0x%02X", name, addr);
    else
        snprintf(line, sizeof(line), "not found");
    say(n, online || component[0] == 'P' ? RS_INFO : component[0] == 'M' ? RS_WARNING : RS_ERROR, component, line);
}

static void report(rs_node_t *n, const char *component, bool online, bool *was, uint8_t addr)
{
    if (online == *was && n->loops != 0)
        return;
    *was = online;
    say_sensor(n, component, online, addr);
}

/* Chip axes to the filter's order {up, right, nose} */
static void to_body(const int8_t axes[3], const float chip[3], float out[3])
{
    static const uint8_t slot[3] = {1, 2, 0}; /* right, nose, up */
    for (int r = 0; r < 3; r++)
    {
        float v = chip[abs(axes[r]) - 1];
        out[slot[r]] = axes[r] > 0 ? v : -v;
    }
}

/* At the end of its range the gyro turns less than the aircraft, and the attitude is lost:
 * silence until it has agreed with gravity again. */
static void check_range(rs_node_t *n, const float dps[3])
{
    const float limit = 0.98f * n->imu.driver->gyro_max_dps;
    bool clipped = fabsf(dps[0]) >= limit || fabsf(dps[1]) >= limit || fabsf(dps[2]) >= limit;
    if (clipped)
        rs_ahrs_unsettle(&n->ahrs);
    if (clipped && !n->clipped)
        say(n, RS_ERROR, "ATT", "gyro over its range, attitude stopped");
    n->clipped = clipped;
}

static void step_attitude(rs_node_t *n, int64_t now_us)
{
    float s[6], accel[3], gyro[3];
    if (rs_slot_poll(&n->imu, n->cfg.bus, (uint32_t)(now_us / 1000), s) != RB_MAG_OK)
        return;
    to_body(n->axes, &s[0], accel);
    to_body(n->axes, &s[3], gyro);
    float dt = n->have_imu ? (float)(now_us - n->imu_us) / 1e6f : RS_LOOP_MS / 1000.0f;
    n->have_imu = true;
    n->imu_us = now_us;
    const rs_gps_t *g = &n->gps;
    bool gps = rs_gps_fresh(g, (uint32_t)(now_us / 1000));
    if (n->ahrs.calibrating && gps && g->speed_kmh > RS_GYROCAL_GPS_SPEED_KMH &&
        fabsf(g->turn_rate) > RS_GYROCAL_GPS_TURN_DPS)
        RB02_GyroCal_Start(&n->ahrs.cal, n->ahrs.cal.window);
    gps = gps && n->gps_comp;
    RB02_GyroCalResult r =
        rs_ahrs_step(&n->ahrs, accel, gyro, dt, gps ? g->along : 0.0f, gps ? g->right : 0.0f);
    check_range(n, &s[3]);
    if (r != RB02_GYROCAL_COLLECTING)
    {
        char line[96];
        snprintf(line, sizeof(line), "gyro offset %s, %.2f %.2f %.2f deg/s",
                 r == RB02_GYROCAL_ACCEPTED ? "accepted" : RB02_GyroCal_ReasonText(n->ahrs.cal.reason),
                 n->ahrs.cal.mean[0], n->ahrs.cal.mean[1], n->ahrs.cal.mean[2]);
        say(n, r == RB02_GYROCAL_ACCEPTED ? RS_INFO : RS_WARNING, "ACC", line);
    }
}

static bool attitude_valid(const rs_node_t *n, int64_t now_us)
{
    return n->have_imu && now_us - n->imu_us <= RS_ATTITUDE_MAX_AGE_MS * 1000 && rs_ahrs_valid(&n->ahrs);
}

/* Whether the GPS corrects the attitude now. Moving without a track it cannot: the
 * turn is not measured. Standing still there is nothing to correct. */
static bool gps_corrects(const rs_node_t *n)
{
    const rs_gps_t *g = &n->gps;
    return n->gps_comp && rs_gps_fresh(g, (uint32_t)(n->now_us / 1000)) &&
           (g->have_track || g->speed_kmh <= RS_GPS_MIN_SPEED_KMH);
}

static bool tilt_valid(const rs_node_t *n)
{
    switch (n->cfg.gnss)
    {
    case RS_GNSS_BENCH:
        return true;
    case RS_GNSS_UART:
    case RS_GNSS_USB:
        return n->now_us - n->uncorrected_us >= RS_TILT_SETTLE_MS * 1000;
    default:
        return false;
    }
}

static void send_attitude(rs_node_t *n)
{
    const rs_ahrs_t *a = &n->ahrs;
    rs_attitude_t att = {.roll = a->roll, .pitch = a->pitch, .yaw = a->yaw, .turn_rate = a->yaw_rate,
                         .hide_tilt = !tilt_valid(n)};
    memcpy(att.accel, a->accel, sizeof(att.accel));
    memcpy(att.gyro, a->gyro, sizeof(att.gyro));
    att.have_compass = rs_compass_field(&n->compass, att.mag, &att.compass);
    char buf[RS_SENTENCE_MAX];
    int len = rs_sentence_attitude(buf, sizeof(buf), &att);
    if (len > 0)
        n->cfg.send(n->cfg.ctx, buf, len);
}

static void step_pitot(rs_node_t *n, int64_t now_us)
{
    float pa;
    /* 1.225 kg/m3: indicated airspeed */
    if (rs_slot_poll(&n->pitot, n->cfg.bus, (uint32_t)(now_us / 1000), &pa) != RB_MAG_OK ||
        ms4525do_rb_update_pa(&n->ias, pa, 1.225f) != RB_MAG_OK)
        return;
    n->have_ias = true;
    n->ias_us = now_us;
}

static void step_air(rs_node_t *n, uint32_t now_ms)
{
    float s[2];
    if (rs_slot_poll(&n->baro, n->cfg.bus, now_ms, s) == RB_MAG_OK)
        rs_airdata_sample(&n->air, s[0] + n->settings.baro_adj_pa, now_ms);
    if (!rs_airdata_valid(&n->air, now_ms, RS_AIR_MAX_AGE_MS))
        return;
    bool have_ias = n->have_ias && n->now_us - n->ias_us <= RS_AIR_MAX_AGE_MS * 1000;
    float ias = have_ias ? ms4525do_rb_airspeed_kmh(&n->ias) : -1.0f;
    char buf[RS_SENTENCE_MAX];
    int len = rs_sentence_air(buf, sizeof(buf), n->air.pressure_pa, n->air.vs_fpm, ias);
    if (len > 0)
        n->cfg.send(n->cfg.ctx, buf, len);
}

static rs_compass_attitude_t compass_attitude(const rs_node_t *n, bool valid)
{
    bool gps = rs_gps_fresh(&n->gps, (uint32_t)(n->now_us / 1000)) && n->gps.have_track;
    return (rs_compass_attitude_t){n->ahrs.pitch, n->ahrs.roll, n->ahrs.yaw, valid,
                                   gps ? n->gps.speed_kmh : -1.0f, n->gps.track};
}

static void report_gps(rs_node_t *n, uint32_t now_ms)
{
    bool fresh = rs_gps_fresh(&n->gps, now_ms);
    if (fresh == n->gps_was_fresh)
        return;
    n->gps_was_fresh = fresh;
    say(n, fresh ? RS_INFO : RS_WARNING, "GNSS", fresh ? "fix" : "no fix");
}

/* Whether an IMU or a barometer could be there: then its ID bytes are worth reading */
static bool candidate(uint8_t addr)
{
    const rs_driver_t *const *const kinds[] = {rs_imu_drivers, rs_baro_drivers};
    for (int k = 0; k < 2; k++)
        for (const rs_driver_t *const *d = kinds[k]; *d != NULL; d++)
            if ((*d)->addrs[0] == addr || (*d)->addrs[1] == addr)
                return true;
    return false;
}

static void say_chip(rs_node_t *n, uint8_t addr)
{
    char line[96];
    const char *name = chip_at(n, addr);
    const rb_mag_bus_t *bus = n->cfg.bus;
    uint8_t id[3];
    if (name != NULL)
        snprintf(line, sizeof(line), "0x%02X %s", addr, name);
    else if (candidate(addr) && bus->read(bus->ctx, addr, 0x00, &id[0], 1) == RB_MAG_OK &&
             bus->read(bus->ctx, addr, 0x75, &id[1], 1) == RB_MAG_OK &&
             bus->read(bus->ctx, addr, 0xD0, &id[2], 1) == RB_MAG_OK)
        snprintf(line, sizeof(line), "0x%02X not recognised, ID 00=%02X 75=%02X D0=%02X", addr, id[0], id[1], id[2]);
    else
        snprintf(line, sizeof(line), "0x%02X not recognised", addr);
    say(n, name != NULL ? RS_INFO : RS_WARNING, "I2C", line);
}

/* k-th line after the scan: what is missing. The chips in use are in the scan. */
static void say_missing(rs_node_t *n, uint32_t k)
{
    if (k == 0 && !n->imu.online)
        say_sensor(n, "ACC", false, 0);
    else if (k == 1 && !n->baro.online)
        say_sensor(n, "BARO", false, 0);
    else if (k == 2 && !n->compass.mag.online)
        say_sensor(n, "MAG", false, 0);
    else if (k == 3 && n->cfg.gnss != RS_GNSS_NONE && !n->gps_was_fresh)
        say(n, RS_WARNING, "GNSS", "no fix");
}

static void say_attitude(rs_node_t *n, bool valid)
{
    const rs_ahrs_t *a = &n->ahrs;
    char line[64];
    if (valid && tilt_valid(n))
        say(n, RS_INFO, "ATT", "ok");
    else if (valid)
        say(n, n->cfg.gnss == RS_GNSS_NONE ? RS_INFO : RS_WARNING, "ATT", "no roll and pitch without GNSS");
    else if (!n->axes_ok)
        say(n, RS_ERROR, "ATT", "none, wrong imu_axes");
    else if (!n->imu.online)
        say(n, RS_ERROR, "ATT", "none, no accelerometer and gyro");
    else if (!a->bias_ok)
        say(n, RS_WARNING, "ATT", "none, gyro calibration, keep it still");
    else
    {
        snprintf(line, sizeof(line), "none, settling, accelerometer %.2f g", a->load);
        say(n, RS_WARNING, "ATT", line);
    }
}

/* Every RS_DIAG_EVERY loops: scan the bus, then say what is there. One address or one
 * line each time, so that no loop gets longer. */
static void step_diag(rs_node_t *n, bool valid)
{
    const rb_mag_bus_t *bus = n->cfg.bus;
    if (n->cfg.log == NULL)
        return;
    uint32_t k = n->loops % RS_DIAG_EVERY;
    if (k == 0)
    {
        n->found_count = 0;
        n->scan_failed = false;
    }
    if (k <= RS_SCAN_LAST - RS_SCAN_FIRST)
    {
        uint8_t addr = (uint8_t)(RS_SCAN_FIRST + k);
        if (bus->ping == NULL || n->scan_failed)
            return;
        int r = bus->ping(bus->ctx, addr);
        if (r == RB_MAG_OK && n->found_count++ < RS_SCAN_MAX)
            n->found[n->found_count - 1] = addr;
        n->scan_failed = r == RB_MAG_ERR_BUS; /* the others would each wait for the timeout too */
        return;
    }
    k -= RS_SCAN_LAST - RS_SCAN_FIRST + 1;
    bool stuck = n->scan_failed || n->found_count > RS_SCAN_MAX;
    if (k < RS_SCAN_MAX)
    {
        if (k == 0 && bus->ping != NULL && (stuck || n->found_count == 0))
            say(n, RS_ERROR, "I2C", stuck ? "bus fault, check SDA and SCL" : "no chip answers");
        else if (!stuck && k < n->found_count)
            say_chip(n, n->found[k]);
    }
    else if (k < RS_SCAN_MAX + 4)
        say_missing(n, k - RS_SCAN_MAX);
    else if (k == RS_SCAN_MAX + 4)
        say_attitude(n, valid);
}

static bool has_gps_port(const rs_node_t *n)
{
    return n->cfg.gnss == RS_GNSS_UART || n->cfg.gnss == RS_GNSS_BENCH;
}

static void send_hello(rs_node_t *n)
{
    uint16_t groups = RS_CMD_GROUPS_SENSOR | (has_gps_port(n) ? RS_CMD_GROUP_GPSPORT : 0);
    char buf[RS_SENTENCE_MAX];
    int len = rs_sentence_hello(buf, sizeof(buf), &n->cfg.id, n->cfg.serial, (uint32_t)(n->now_us / 1000000), groups);
    if (len > 0)
        n->cfg.send(n->cfg.ctx, buf, len);
}

void rs_node_step(rs_node_t *n, int64_t now_us)
{
    uint32_t now_ms = (uint32_t)(now_us / 1000);
    n->now_us = now_us;
    if (!gps_corrects(n))
        n->uncorrected_us = now_us;
    if (n->axes_ok)
        step_attitude(n, now_us); /* first: the MPU driver opens the way to the AK8963 */
    bool valid = attitude_valid(n, now_us);
    rs_compass_attitude_t att = compass_attitude(n, valid);
    if (rs_compass_step(&n->compass, n->cfg.bus, now_ms, &att))
        save(n);
    if (valid && n->loops % n->attitude_every == 0)
        send_attitude(n);
    step_pitot(n, now_us);
    if (n->loops % RS_AIR_EVERY == 0)
        step_air(n, now_ms);
    if (n->loops % RS_HELLO_EVERY == 0)
        send_hello(n); /* after the sensor data */

    report(n, "ACC", n->imu.online, &n->imu_was_online, n->imu.addr);
    report(n, "BARO", n->baro.online, &n->baro_was_online, n->baro.addr);
    const rb_mag_driver_t *mag = n->compass.mag.driver;
    report(n, "MAG", n->compass.mag.online, &n->mag_was_online, mag ? mag->addr : 0);
    report(n, "PITOT", n->pitot.online, &n->pitot_was_online, n->pitot.addr);
    report_gps(n, now_ms);
    step_diag(n, valid);
    n->loops++;
}

/* The highest rate the loop can give that is not over the one asked for */
static void set_attitude_rate(rs_node_t *n, int hz)
{
    static const uint8_t rates[] = {20, 10, 5, 4, 2}; /* whole numbers of loops; RB-01 wants one a second */
    int i = 0;
    while (i < (int)sizeof(rates) - 1 && rates[i] > hz)
        i++;
    n->attitude_every = (uint8_t)(1000 / RS_LOOP_MS / rates[i]);
    char line[64];
    snprintf(line, sizeof(line), "rate %d Hz", rates[i]);
    if (rates[i] != hz)
        snprintf(line, sizeof(line), "rate %d Hz, %d is not possible", rates[i], hz);
    say(n, rates[i] == hz ? RS_INFO : RS_WARNING, "ATT", line);
}

/* Two lines that can be sent back as they are: $RBCMD, for $RBDIA,0, */
static void say_calibration(rs_node_t *n)
{
    const rs_settings_t *s = &n->settings;
    const RB02_CompassCal *c = &s->cal;
    char line[128] = "CALIBRATION=";
    if (c->valid)
        snprintf(line, sizeof(line), "CALIBRATION=%.2f;%.2f;%.2f;%.2f;%.2f;%.2f;%d", c->offset[0], c->offset[1],
                 c->offset[2], c->scale[0], c->scale[1], c->scale[2], s->cal_level);
    say(n, RS_INFO, "MAG", line);
    int8_t mag[3];
    rs_compass_mount_axes(s->mounting, mag);
    snprintf(line, sizeof(line), "CALIBRATION=%d;%d;%d;%d;%d;%d;%.2f;%.2f", n->axes[0], n->axes[1], n->axes[2], mag[0],
             mag[1], mag[2], s->mount_skew_deg, RB02_Compass_DiffDeg(s->heading_offset, 0.0f));
    say(n, RS_INFO, "AXIS", line);
}

static void write_mag(rs_node_t *n, const rs_cmd_t *cmd)
{
    rs_settings_t *s = &n->settings;
    rs_compass_stop(&n->compass);
    for (int k = 0; k < 3; k++)
    {
        s->cal.offset[k] = cmd->v[k];
        s->cal.scale[k] = cmd->v[3 + k];
    }
    s->cal.valid = true;
    s->cal_level = cmd->v[6] != 0.0f;
    s->cal_residual_pct = 0.0f; /* not measured here */
    s->cal_samples = 0;
}

static bool write_axes(rs_node_t *n, const rs_cmd_t *cmd)
{
    rs_settings_t *s = &n->settings;
    uint8_t mounting;
    if (!rs_settings_axes_ok(cmd->axes) || !rs_compass_mounting(&cmd->axes[3], &mounting))
    {
        say(n, RS_ERROR, "AXIS", "refused, not three different axes, or IMU mirrored");
        return false;
    }
    rs_compass_stop(&n->compass);
    memcpy(s->imu_axes, cmd->axes, sizeof(s->imu_axes));
    s->mounting = mounting;
    s->mount_skew_deg = cmd->v[0];
    s->heading_offset = cmd->v[1];
    return true;
}

static void execute(rs_node_t *n, const rs_cmd_t *cmd)
{
    rs_settings_t *s = &n->settings;
    switch (cmd->id)
    {
    case RS_CMD_CAGE:
        rs_ahrs_calibrate(&n->ahrs, RB02_GYROCAL_WINDOW_MS / RS_LOOP_MS,
                          n->ahrs.bias_ok ? RS_AHRS_CAGE_WINDOWS : 0);
        return;
    case RS_CMD_PANEL:
        for (int k = 0; k < 3; k++)
            s->panel[k] = (int8_t)cmd->i[k];
        break;
    case RS_CMD_FILT:
        for (int k = 0; k < 3; k++)
            s->filter[k] = (uint8_t)cmd->i[k];
        break;
    case RS_CMD_BAROADJ:
        s->baro_adj_pa = (int16_t)cmd->i[0];
        rs_airdata_reset(&n->air); /* the step is not a climb */
        break;
    case RS_CMD_IASZERO:
        ms4525do_rb_rezero(&n->ias); /* refused above 150 Pa, in moving air */
        return;
    case RS_CMD_IASFILT:
        s->pitot_filter = (uint8_t)cmd->i[0];
        break;
    case RS_CMD_GPSCOMP:
        n->gps_comp = cmd->i[0] != 0; /* on again at the next power-on, as on the RB-02 */
        return;
    case RS_CMD_ATTRATE: /* 10 Hz again at the next power-on */
        set_attitude_rate(n, cmd->i[0]);
        return;
    case RS_CMD_GPSBAUD:
        s->gps_baud = (uint32_t)cmd->i[0];
        rs_gps_init(&n->gps, s->gps_baud, (uint32_t)(n->now_us / 1000));
        break;
    case RS_CMD_MAGMOUNT:
        s->mounting = (uint8_t)cmd->i[0];
        s->mount_skew_deg = 0.0f; /* it belonged to the other mounting */
        break;
    case RS_CMD_MAGOFS:
        s->heading_offset = cmd->f;
        break;
    case RS_CMD_MAGVAR:
        s->variation_east = cmd->f;
        break;
    case RS_CMD_MAGDIP:
        s->dip_deg = cmd->f;
        break;
    case RS_CMD_MAGFILT:
        s->compass_filter = (uint8_t)cmd->i[0];
        break;
    case RS_CMD_RESET_ALL:
        rs_settings_defaults(s);
        rs_gps_init(&n->gps, s->gps_baud, (uint32_t)(n->now_us / 1000));
        break;
    case RS_CMD_CALIBRATION:
        say_calibration(n);
        return;
    case RS_CMD_MAG_WRITE:
        write_mag(n, cmd);
        break;
    case RS_CMD_AXIS_WRITE:
        if (!write_axes(n, cmd))
            return;
        break;
    case RS_CMD_TCCAL: /* the EMS model's */
        return;
    default:
    {
        rs_compass_attitude_t att = compass_attitude(n, rs_ahrs_valid(&n->ahrs));
        if (rs_compass_command(&n->compass, cmd->id, &att))
            save(n);
        return;
    }
    }
    if (apply_axes(n))
        start_attitude(n); /* the gyro offset was of the other axes */
    apply_settings(n);
    save(n);
    if (cmd->id == RS_CMD_MAG_WRITE || cmd->id == RS_CMD_AXIS_WRITE)
        say_calibration(n); /* what it has now */
}

/* $ttsss, with the talker of a satellite system: GP, GN, GL, GA, GB, GQ, GI, BD, QZ.
 * Nothing else goes to the master: an $RBATT from a wrongly wired port would be taken
 * for this node's. */
static bool is_gnss(const char *line)
{
    for (int k = 1; k <= 5; k++)
        if (line[k] < 'A' || line[k] > 'Z')
            return false;
    return line[6] == ',' && (line[1] == 'G' || strncmp(line + 1, "BD", 2) == 0 || strncmp(line + 1, "QZ", 2) == 0);
}

void rs_node_receive(rs_node_t *n, const char *data, int len)
{
    for (int i = 0; i < len; i++)
    {
        const char *line = rs_line_push(&n->line, data[i]);
        rs_cmd_t cmd;
        if (line != NULL && n->cfg.gnss == RS_GNSS_USB && rs_nmea_valid(line) && is_gnss(line))
            rs_gps_line(&n->gps, line, (uint32_t)(n->now_us / 1000));
        if (line == NULL || !rs_cmd_parse(line, n->cfg.serial, &cmd))
            continue;
        say(n, RS_INFO, "SYS", line);
        execute(n, &cmd);
    }
}

void rs_node_receive_gps(rs_node_t *n, const char *data, int len, int64_t now_us)
{
    if (!has_gps_port(n))
        return;
    for (int i = 0; i < len; i++)
    {
        const char *line = rs_gps_push(&n->gps, data[i], (uint32_t)(now_us / 1000));
        char buf[RS_CMD_LINE_MAX + 3];
        if (line != NULL && is_gnss(line))
            n->cfg.send(n->cfg.ctx, buf, snprintf(buf, sizeof(buf), "%s\r\n", line));
    }
}

uint32_t rs_node_gps_baud(rs_node_t *n, int64_t now_us)
{
    if (!has_gps_port(n))
        return 0;
    return rs_gps_baud(&n->gps, (uint32_t)(now_us / 1000));
}
