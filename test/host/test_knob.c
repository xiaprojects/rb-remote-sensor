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
 * test_knob.c - contacts to $RBCMD,NAV, with a pretend USB port that stops reading.
 */
#include <stdio.h>
#include <string.h>

#include "rs_cmd.h"
#include "rs_knob.h"
#include "rs_nmea.h"
#include "unity.h"

#define BIT(c) (1u << (c))

static rs_knob_t knob;
static rs_knob_node_t node;
static int64_t now_us;
static uint8_t contacts;

/* What the master got, and what still waits in the port */
typedef struct
{
    char text[40];
    int64_t sent_us;
} line_t;
static line_t got[1000], held[100];
static int got_n, held_n, discards;
static int64_t oldest_us; /* the greatest age of a line when it was read */
static bool reading;
static char serial[8192], hello[RS_SENTENCE_MAX];
static int hello_n;

static void deliver(const line_t *l)
{
    if (now_us - l->sent_us > oldest_us)
        oldest_us = now_us - l->sent_us;
    TEST_ASSERT_TRUE(got_n < (int)(sizeof(got) / sizeof(got[0])));
    got[got_n++] = *l;
}
static void on_send(void *ctx, const char *s, int len)
{
    (void)ctx;
    TEST_ASSERT_EQUAL_INT((int)strlen(s), len);
    if (strncmp(s, "$RBDSP,", 7) == 0)
    {
        hello_n++;
        strcpy(hello, s);
        if (!reading)
            held[held_n++] = (line_t){"hello", now_us};
        return;
    }
    line_t l = {.sent_us = now_us};
    TEST_ASSERT_TRUE(len < (int)sizeof(l.text));
    strcpy(l.text, s);
    if (reading)
        deliver(&l);
    else
        held[held_n++] = l;
}
static bool on_all_read(void *ctx)
{
    (void)ctx;
    return held_n == 0;
}
static void on_discard(void *ctx)
{
    (void)ctx;
    discards++;
    held_n = 0;
}
static void on_serial(void *ctx, const char *s, int len)
{
    (void)ctx, (void)len;
    TEST_ASSERT_TRUE(strlen(serial) + strlen(s) < sizeof(serial));
    strcat(serial, s);
}
static void port_opens(void)
{
    reading = true;
    for (int i = 0; i < held_n; i++)
        if (strcmp(held[i].text, "hello") != 0)
            deliver(&held[i]);
    held_n = 0;
}

static rs_key_t queue[100];
static int64_t queue_us[100];
static int queue_n;

/* The timer every millisecond, the loop every ten: as app_knob.c */
static void run(int ms)
{
    for (int i = 0; i < ms; i++)
    {
        now_us += 1000;
        rs_key_t keys[RS_KNOB_KEYS_MAX];
        int n = rs_knob_sample(&knob, contacts, (uint32_t)(now_us / 1000), keys);
        for (int k = 0; k < n; k++)
        {
            queue[queue_n] = keys[k];
            queue_us[queue_n++] = now_us;
        }
        if (now_us / 1000 % RS_KNOB_LOOP_MS != 0)
            continue;
        rs_knob_node_step(&node, now_us);
        for (int k = 0; k < queue_n; k++)
            rs_knob_node_key(&node, queue[k], queue_us[k], now_us);
        queue_n = 0;
    }
}

static void boot(bool reverse, bool with_serial)
{
    const rs_knob_node_config_t cfg = {
        .send = on_send,
        .all_read = on_all_read,
        .discard = on_discard,
        .serial = with_serial ? on_serial : NULL,
        .serial_number = "A1B2C3D4E5F8",
        .id = {.version = "1.2", .image = "RB-11-C3-KNOB", .chip = "esp32c3", .reset_reason = 1},
    };
    rs_knob_init(&knob, reverse);
    rs_knob_node_init(&node, &cfg);
    got_n = held_n = discards = hello_n = queue_n = 0;
    oldest_us = 0;
    serial[0] = hello[0] = '\0';
    reading = true;
}

void setUp(void)
{
    now_us = 0;
    contacts = 0;
    boot(false, true);
    run(50);
}
void tearDown(void) {}

/* One click: a whole cycle, rest to rest. Right: contact A closes first. */
static void turn(bool right, int quarter_ms)
{
    const uint8_t a = BIT(RS_CONTACT_KNOB_A), b = BIT(RS_CONTACT_KNOB_B), others = contacts & ~(a | b);
    const uint8_t phase[] = {right ? a : b, a | b, right ? b : a, 0};
    for (int i = 0; i < 4; i++)
    {
        contacts = others | phase[i];
        run(quarter_ms);
    }
}

static void press(int contact, int ms)
{
    contacts |= BIT(contact);
    run(ms);
    contacts &= ~BIT(contact);
    run(50);
}

#define ONE(line) TEST_ASSERT_EQUAL_INT_MESSAGE(1, got_n, line); TEST_ASSERT_EQUAL_STRING(line "\r\n", got[0].text)

/* The seven lines of the interfaces, part F, on USB and on the serial output.
 * Covers: RBP-015-10 */
static void test_each_key_is_one_line(void)
{
    static const struct
    {
        int contact;
        const char *line;
    } button[] = {{RS_CONTACT_PUSH, "$RBCMD,NAV,,PUSH*31\r\n"},
                  {RS_CONTACT_BUTTON_A, "$RBCMD,NAV,,A*6E\r\n"},
                  {RS_CONTACT_BUTTON_B, "$RBCMD,NAV,,B*6D\r\n"},
                  {RS_CONTACT_BUTTON_C, "$RBCMD,NAV,,C*6C\r\n"},
                  {RS_CONTACT_BUTTON_D, "$RBCMD,NAV,,D*6B\r\n"}};
    turn(false, 5);
    ONE("$RBCMD,NAV,,UP*2A");
    boot(false, true);
    run(50);
    turn(true, 5);
    ONE("$RBCMD,NAV,,DOWN*3D");
    for (unsigned i = 0; i < sizeof(button) / sizeof(button[0]); i++)
    {
        boot(false, true);
        run(50);
        contacts = BIT(button[i].contact);
        run(20); /* when it closes, not when it opens */
        TEST_ASSERT_EQUAL_INT(1, got_n);
        run(5000); /* no repeat while it is held */
        contacts = 0;
        run(100);
        TEST_ASSERT_EQUAL_INT(1, got_n);
        TEST_ASSERT_EQUAL_STRING(button[i].line, got[0].text);
        TEST_ASSERT_EQUAL_STRING(button[i].line, serial);
    }
}

/* Covers: RBP-015-10 */
static void test_reversed_knob(void)
{
    boot(true, false);
    run(50);
    turn(true, 5);
    ONE("$RBCMD,NAV,,UP*2A");
    TEST_ASSERT_EQUAL_STRING("", serial); /* no serial output fitted */
}

/* 200 steps in 10 s, both ways: all of them, in order, on both outputs.
 * Covers: RBP-015-10 */
static void test_fast_turning_loses_nothing(void)
{
    for (int i = 0; i < 200; i++)
    {
        turn(i % 7 < 4, i % 2 ? 12 : 13);
        contacts = 0;
    }
    run(20);
    TEST_ASSERT_EQUAL_INT(200, got_n);
    const char *p = serial;
    for (int i = 0; i < 200; i++)
    {
        const char *want = i % 7 < 4 ? "$RBCMD,NAV,,DOWN*3D\r\n" : "$RBCMD,NAV,,UP*2A\r\n";
        TEST_ASSERT_EQUAL_STRING(want, got[i].text);
        TEST_ASSERT_EQUAL_INT(0, strncmp(p, want, strlen(want)));
        p += strlen(want);
    }
    TEST_ASSERT_EQUAL_STRING("", p);
}

/* From the contact to the port, with the bounce and the loop. Covers: RBP-015-10 */
static void test_within_50_ms(void)
{
    for (int offset = 0; offset < RS_KNOB_LOOP_MS; offset++)
    {
        run(100 + offset);
        got_n = 0;
        int64_t closed = now_us;
        contacts = BIT(RS_CONTACT_BUTTON_A);
        while (got_n == 0 && now_us - closed < 1000000)
            run(1);
        TEST_ASSERT_TRUE(now_us - closed <= 50000);
        contacts = 0;
        run(100);
    }
}

/* The contact chatters for 5 ms each time it changes. Covers: RBP-015-12 */
static void bounce_to(uint8_t after)
{
    const uint8_t before = contacts;
    for (int i = 0; i < RS_KNOB_BOUNCE_MS; i++)
    {
        contacts = i % 2 == 0 ? after : before;
        run(1);
    }
    contacts = after;
    run(15);
}
static void test_bounce_is_one_line(void)
{
    for (int c = RS_CONTACT_PUSH; c < RS_CONTACTS; c++)
    {
        got_n = 0;
        bounce_to(BIT(c));
        run(100);
        bounce_to(0);
        run(100);
        TEST_ASSERT_EQUAL_INT(1, got_n);
    }
    const uint8_t a = BIT(RS_CONTACT_KNOB_A), b = BIT(RS_CONTACT_KNOB_B);
    got_n = 0;
    bounce_to(a);
    bounce_to(a | b);
    bounce_to(b);
    bounce_to(0);
    ONE("$RBCMD,NAV,,DOWN*3D");
}

/* A chatter that never holds is not a press, and neither is a knob that goes back.
 * Covers: RBP-015-12 */
static void test_not_a_press(void)
{
    const uint8_t a = BIT(RS_CONTACT_KNOB_A), b = BIT(RS_CONTACT_KNOB_B);
    for (int ms = 1; ms <= RS_KNOB_BOUNCE_MS + 1; ms++) /* n samples are n - 1 ms apart */
        press(RS_CONTACT_BUTTON_B, ms);
    const uint8_t half_way[] = {a, a | b, b, a | b, a, 0, a, 0, b, 0};
    for (unsigned i = 0; i < sizeof(half_way); i++)
    {
        contacts = half_way[i];
        run(5);
    }
    const uint8_t jumps[] = {a | b, 0, a, b, 0, b, a, 0}; /* both at once: not legal */
    for (unsigned i = 0; i < sizeof(jumps); i++)
    {
        contacts = jumps[i];
        run(5);
    }
    TEST_ASSERT_EQUAL_INT(0, got_n);
    turn(true, 5); /* and the next click counts */
    run(RS_KNOB_LOOP_MS);
    ONE("$RBCMD,NAV,,DOWN*3D");
}

/* Covers: RBP-015-12 */
static void test_closed_at_power_on(void)
{
    for (int c = 0; c < RS_CONTACTS; c++)
    {
        contacts = BIT(c);
        boot(false, true);
        run(3000);
        contacts = 0;
        run(100);
        TEST_ASSERT_EQUAL_INT_MESSAGE(0, got_n, "silence until it was open");
        if (c >= RS_CONTACT_PUSH)
        {
            press(c, 50);
            TEST_ASSERT_EQUAL_INT(1, got_n);
        }
    }
}

/* Nobody reads for a second while the pilot goes on pressing. Covers: RBP-015-14 */
static void test_unread_port_sends_nothing_old(void)
{
    for (int extra = 0; extra < 250; extra += 7)
    {
        boot(false, true);
        run(50);
        reading = false;
        for (int i = 0; i < 20; i++)
            turn(true, 12);
        run(extra);
        port_opens();
        TEST_ASSERT_TRUE(discards > 0);
        TEST_ASSERT_TRUE_MESSAGE(oldest_us <= 250000, "an old press arrived");
        int before = got_n;
        press(RS_CONTACT_BUTTON_C, 50); /* and it works again at once */
        TEST_ASSERT_EQUAL_INT(before + 1, got_n);
        TEST_ASSERT_EQUAL_STRING("$RBCMD,NAV,,C*6C\r\n", got[before].text);
    }
    boot(false, true);
    run(60000); /* read all the time: never thrown away */
    TEST_ASSERT_EQUAL_INT(0, discards);
}

/* A loop that was held up, and more steps than 9600 baud carries. Covers: RBP-015-14 */
static void test_late_key_is_not_sent(void)
{
    rs_knob_node_key(&node, RS_KEY_A, now_us - RS_KNOB_KEEP_US - 1, now_us);
    TEST_ASSERT_EQUAL_INT(0, got_n);
    rs_knob_node_key(&node, RS_KEY_A, now_us - RS_KNOB_KEEP_US, now_us);
    TEST_ASSERT_EQUAL_INT(1, got_n);

    serial[0] = '\0';
    run(1000);
    for (int i = 0; i < 100; i++)
        rs_knob_node_key(&node, RS_KEY_UP, now_us, now_us);
    /* the last one starts within the limit: 10 bits a character */
    TEST_ASSERT_TRUE(strlen(serial) > 0 && strlen(serial) * 10 * 1000 / RS_KNOB_BAUD <= 250);
    TEST_ASSERT_EQUAL_INT(101, got_n); /* USB carries them all */
}

/* Covers: RBP-008-12 */
static void test_hello(void)
{
    boot(false, true);
    now_us = 0;
    run(RS_KNOB_LOOP_MS);
    TEST_ASSERT_EQUAL_INT(1, hello_n);
    run(9990);
    TEST_ASSERT_EQUAL_INT(1, hello_n);
    run(10);
    TEST_ASSERT_EQUAL_INT(2, hello_n);
    run(110000);
    TEST_ASSERT_EQUAL_INT(13, hello_n);
    TEST_ASSERT_EQUAL_STRING("$RBDSP,11,,1.2,,A1B2C3D4E5F8,,,120,1,,,,,,1,0,esp32c3,RB-11-C3-KNOB*05\r\n", hello);
    TEST_ASSERT_EQUAL_STRING("", serial); /* only NAV there */
    TEST_ASSERT_EQUAL_INT(0, got_n);
}

static void test_nav_sentence(void)
{
    char buf[RS_SENTENCE_MAX];
    TEST_ASSERT_EQUAL_INT(0, rs_sentence_nav(buf, sizeof(buf), (rs_key_t)RS_KEYS));
    TEST_ASSERT_EQUAL_INT(0, rs_sentence_nav(buf, sizeof(buf), (rs_key_t)-1));
    TEST_ASSERT_EQUAL_INT(0, rs_sentence_nav(buf, 21, RS_KEY_DOWN));
    TEST_ASSERT_EQUAL_INT(21, rs_sentence_nav(buf, 22, RS_KEY_DOWN));
    /* The other models do not take it for a command of theirs */
    rs_cmd_t cmd;
    TEST_ASSERT_FALSE(rs_cmd_parse("$RBCMD,NAV,,UP*2A", "A1B2C3D4E5F8", &cmd));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_nav_sentence);
    RUN_TEST(test_each_key_is_one_line);
    RUN_TEST(test_reversed_knob);
    RUN_TEST(test_fast_turning_loses_nothing);
    RUN_TEST(test_within_50_ms);
    RUN_TEST(test_bounce_is_one_line);
    RUN_TEST(test_not_a_press);
    RUN_TEST(test_closed_at_power_on);
    RUN_TEST(test_unread_port_sends_nothing_old);
    RUN_TEST(test_late_key_is_not_sent);
    RUN_TEST(test_hello);
    return UNITY_END();
}
