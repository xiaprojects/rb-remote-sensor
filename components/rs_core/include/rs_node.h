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
 * rs_node.h - the whole node, above the hardware.
 *
 * Everything the firmware decides happens here, on one thread: the platform calls
 * rs_node_step() every RS_LOOP_MS and hands over received bytes. The host tests run
 * this same code against the simulated GY-91.
 */
#ifndef RS_NODE_H
#define RS_NODE_H

#include "rs_ahrs.h"
#include "rs_airdata.h"
#include "rs_cmd.h"
#include "rs_compass.h"
#include "rs_gps.h"
#include "rs_sensor.h"
#include "rs_sentence.h"
#include "rs_settings.h"

/* 20 Hz: the rate every ported filter constant assumes */
#define RS_LOOP_MS 50
#define RS_ATTITUDE_EVERY 2 /* loops: 10 Hz, until $RBCMD,ATTRATE */
#define RS_AIR_EVERY 10     /* loops: 2 Hz */
/* The I2C scan and what it found, through cfg.log: one address or one line in a loop */
#define RS_DIAG_EVERY 200 /* loops: 10 s */
#define RS_SCAN_FIRST 0x08
#define RS_SCAN_LAST 0x77
#define RS_SCAN_MAX 16 /* more chips than this: not chips but a stuck bus */
#define RS_ATTITUDE_MAX_AGE_MS 100
#define RS_AIR_MAX_AGE_MS 1000
/* The gyro calibration takes up to 15 deg/s for the offset of the sensor, so a node
 * that restarts in a smooth turn would learn the turn. With a GPS it waits for a
 * straight track. */
#define RS_GYROCAL_GPS_SPEED_KMH 55.0f
#define RS_GYROCAL_GPS_TURN_DPS 1.0f

/* Without the GPS the horizon shows level in a steady turn, so roll and pitch are sent
 * only once the GPS has corrected them for this long without a break: when a fix comes
 * back in a turn, the filter needs seconds to find the bank again. */
#define RS_TILT_SETTLE_MS 10000

/* Where the GNSS sentences come from */
typedef enum
{
    RS_GNSS_NONE = 0, /* nowhere: $RBATT never has roll and pitch */
    RS_GNSS_UART,     /* a receiver on the GPS port: rs_node_receive_gps() */
    RS_GNSS_USB,      /* the master, on the line that carries $RBCMD: rs_node_receive() */
    RS_GNSS_BENCH,    /* as UART, but roll and pitch are sent without a fix. Simulated sensors only. */
} rs_gnss_t;

typedef struct
{
    rs_gnss_t gnss;
    const rb_mag_bus_t *bus;
    rs_storage_t storage;
    /* One whole sentence; must not block. */
    void (*send)(void *ctx, const char *sentence, int len);
    rs_log_fn log; /* text for a person: the firmware sends it as $RBDIA */
    void *ctx;     /* of send and log */
    /* How the IMU is fitted: which chip axis (1 X, 2 Y, 3 Z, negative if
     * reversed) points to the right wing, the nose and up. $RBCMD,AXIS overrides it. */
    int8_t imu_axes[3];
    const char *serial;
    rs_identity_t id; /* for the hello */
} rs_node_config_t;

typedef struct
{
    rs_node_config_t cfg;
    rs_settings_t settings;
    rs_slot_t imu, baro, pitot;
    rs_ahrs_t ahrs;
    rs_airdata_t air;
    ms4525do_rb_t ias;
    bool have_ias;
    int64_t ias_us; /* the last good reading */
    rs_gps_t gps;
    bool gps_comp; /* GPS accelerations taken off the accelerometer */
    int64_t uncorrected_us; /* the last step in which the GPS did not correct roll and pitch */
    rs_compass_t compass;
    rs_line_t line;
    int8_t axes[3]; /* in use: stored, or cfg.imu_axes */
    bool axes_ok;
    uint8_t attitude_every; /* loops */
    bool clipped;           /* the gyro is at the end of its range */
    bool imu_was_online, baro_was_online, mag_was_online, pitot_was_online, gps_was_fresh;
    bool have_imu;
    int64_t imu_us; /* the last good IMU sample */
    int64_t now_us; /* of the last step */
    uint32_t loops;
    uint8_t found[RS_SCAN_MAX]; /* addresses that answered the scan */
    uint8_t found_count;        /* may be more than RS_SCAN_MAX */
    bool scan_failed;
} rs_node_t;

void rs_node_init(rs_node_t *n, const rs_node_config_t *cfg);
void rs_node_step(rs_node_t *n, int64_t now_us);
/* What the master sends: $RBCMD, and with RS_GNSS_USB its GNSS sentences. Nothing of
 * it is ever sent back. */
void rs_node_receive(rs_node_t *n, const char *data, int len);
/* The GPS port: the bytes that arrived, and the rate it should have now (0: off).
 * For RS_GNSS_UART and RS_GNSS_BENCH only.
 * Every GNSS sentence with a good checksum is also sent on, unchanged, with or without
 * a fix: the master sees the state of the receiver. */
void rs_node_receive_gps(rs_node_t *n, const char *data, int len, int64_t now_us);
uint32_t rs_node_gps_baud(rs_node_t *n, int64_t now_us);

#endif
