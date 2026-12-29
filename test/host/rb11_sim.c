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
 * rb11_sim.c - an RB-11 on the PC: the real node with the simulated GY-91, on a
 * pseudo terminal that behaves like its USB port. For RB-01 and the monitor, with no
 * hardware. Simulated data: never connect it to a flying RB-01.
 *
 * rb11_sim [FILE.nmea] also plays a recorded GPS, one $..RMC burst a second, to look
 * at the passthrough. Its track is not that of the simulated motion, so the attitude
 * does not use it.
 *
 * rb11_sim --ems is the EMS model: nine simulated thermocouples.
 *
 * rb11_sim --flight is the RB-11-C3-SIM-BENCH image: a simulated flight with attitude, air
 * data, GNSS and engine, and the commands of both models.
 */
#define _GNU_SOURCE
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "rs_node.h"
#include "rs_sentence.h"
#include "rs_sim.h"
#include "rs_sim_flight.h"
#include "rs_sim_tc.h"

static int fd;
static rs_settings_t stored;
static bool have;

static void on_send(void *ctx, const char *s, int len)
{
    (void)ctx;
    if (write(fd, s, (size_t)len) != len)
        return; /* nobody reads: dropped, as on the node */
}
static void on_log(void *ctx, rs_level_t level, const char *component, const char *text)
{
    char buf[RS_SENTENCE_MAX];
    int len = rs_sentence_message(buf, sizeof(buf), level, component, text);
    if (len > 0)
        on_send(ctx, buf, len);
    fprintf(stderr, "%d %s: %s\n", (int)level, component, text);
}
static bool load(void *ctx, void *d, size_t n)
{
    (void)ctx;
    if (have)
        memcpy(d, &stored, n);
    return have;
}
static bool save(void *ctx, const void *d, size_t n)
{
    (void)ctx;
    memcpy(&stored, d, n);
    return have = true;
}

/* The sentences up to the next RMC */
static void play(rs_node_t *node, FILE *f, int64_t us)
{
    static char line[256];
    if (line[0] == '\0' && fgets(line, sizeof(line), f) == NULL)
        return;
    do
    {
        if (line[0] == '$')
        {
            line[strcspn(line, "\r\n")] = '\0';
            rs_node_receive_gps(node, line, (int)strlen(line), us);
            rs_node_receive_gps(node, "\r\n", 2, us);
        }
        if (fgets(line, sizeof(line), f) == NULL)
            line[0] = '\0';
    } while (line[0] != '\0' && strncmp(line + 3, "RMC,", 4) != 0);
}

static bool load_none(void *ctx, void *d, size_t n)
{
    (void)ctx, (void)d, (void)n;
    return false;
}
static bool save_none(void *ctx, const void *d, size_t n)
{
    (void)ctx, (void)d, (void)n;
    return true; /* until it stops */
}

static void run_ems(void)
{
    static rs_ems_t ems;
    static rs_sim_tc_t sim;
    rs_sim_tc_init(&sim);
    const rs_ems_config_t cfg = {.spi = sim.bus, .fitted = 0x1FF, .send = on_send, .log = on_log,
                                 .storage = {load_none, save_none, NULL}, .serial = "000000000000",
                                 .id = {.version = "sim"}};
    rs_ems_init(&ems, &cfg);
    for (int64_t us = 50000;; us += 50000)
    {
        nanosleep(&(struct timespec){.tv_nsec = 50000000}, NULL);
        char rx[64];
        ssize_t n;
        while ((n = read(fd, rx, sizeof(rx))) > 0)
            rs_ems_receive(&ems, rx, (int)n);
        rs_sim_tc_set_time(&sim, (double)us / 1e6);
        rs_ems_step(&ems, us);
    }
}

static void run_flight(void)
{
    static rs_sim_flight_t flight;
    const rs_sim_flight_config_t cfg = {.send = on_send, .log = on_log, .storage = {load, save, NULL},
                                        .ems_storage = {load_none, save_none, NULL}, .serial = "000000000000",
                                        .id = {.version = "sim"}};
    rs_sim_flight_init(&flight, &cfg);
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    for (int64_t us = 50000;; us += 50000)
    {
        next.tv_nsec += 50000000;
        if (next.tv_nsec >= 1000000000)
        {
            next.tv_nsec -= 1000000000;
            next.tv_sec++;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        char rx[64];
        ssize_t n;
        while ((n = read(fd, rx, sizeof(rx))) > 0)
            rs_sim_flight_receive(&flight, rx, (int)n);
        rs_sim_flight_step(&flight, us);
    }
}

int main(int argc, char **argv)
{
    static rs_node_t node;
    static rs_sim_t sim;
    fd = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0 || grantpt(fd) != 0 || unlockpt(fd) != 0)
    {
        perror("pty");
        return 1;
    }
    /* Keep the other end open, raw, so that readers can come and go */
    int other = open(ptsname(fd), O_RDWR | O_NOCTTY);
    struct termios t;
    if (other < 0 || tcgetattr(other, &t) != 0)
        return 1;
    cfmakeraw(&t);
    tcsetattr(other, TCSANOW, &t);
    printf("%s\n", ptsname(fd));
    fflush(stdout);
    if (argc > 1 && strcmp(argv[1], "--ems") == 0)
        run_ems();
    if (argc > 1 && strcmp(argv[1], "--flight") == 0)
        run_flight();

    rs_sim_init(&sim, NULL);
    const rs_node_config_t cfg = {.gnss = RS_GNSS_BENCH, .bus = &sim.bus, .storage = {load, save, NULL}, .send = on_send, .log = on_log,
                                  .imu_axes = {1, 2, 3}, .serial = "000000000000",
                                  .id = {.version = "sim"}};
    rs_node_init(&node, &cfg);
    FILE *nmea = argc > 1 ? fopen(argv[1], "r") : NULL;
    if (argc > 1 && nmea == NULL)
    {
        perror(argv[1]);
        return 1;
    }
    node.gps_comp = nmea == NULL;
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    for (int64_t us = RS_LOOP_MS * 1000;; us += RS_LOOP_MS * 1000)
    {
        next.tv_nsec += RS_LOOP_MS * 1000000;
        if (next.tv_nsec >= 1000000000)
        {
            next.tv_nsec -= 1000000000;
            next.tv_sec++;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        char rx[64];
        ssize_t n = read(fd, rx, sizeof(rx));
        if (n > 0)
            rs_node_receive(&node, rx, (int)n);
        if (nmea != NULL && us % 1000000 == 0)
            play(&node, nmea, us);
        rs_sim_set_time(&sim, us / 1e6);
        rs_node_step(&node, us);
    }
}
