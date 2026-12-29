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
 * rs_sentence.c - see rs_sentence.h.
 */
#include "rs_sentence.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "rs_nmea.h"

static bool within(float v, float limit)
{
    return fabsf(v) <= limit; /* false for NAN */
}

/* n: what snprintf() returned for the body */
static int finish(char *buf, size_t size, int n)
{
    if (n > 0 && (size_t)n + 6 <= size) /* *hh CR LF NUL */
        return n + snprintf(buf + n, size - (size_t)n, "*%02X\r\n", rs_nmea_checksum(buf));
    if (size > 0)
        buf[0] = '\0';
    return 0;
}

int rs_sentence_attitude(char *buf, size_t size, const rs_attitude_t *att)
{
    bool ok = within(att->roll, 180.01f) && within(att->pitch, 90.0f) && within(att->yaw, 360.0f) &&
              within(att->turn_rate, 1000.0f);
    for (int k = 0; k < 3; k++)
        ok = ok && within(att->accel[k], 20.0f) && within(att->gyro[k], 2000.0f);
    if (!ok)
        return finish(buf, size, -1);
    char tilt[32] = ",";
    if (!att->hide_tilt)
        snprintf(tilt, sizeof(tilt), "%.2f,%.2f", att->roll, att->pitch);
    char compass[64] = ",,,";
    if (att->have_compass && within(att->mag[0], 200.0f) && within(att->mag[1], 200.0f) &&
        within(att->mag[2], 200.0f) &&
        (isnan(att->compass) || (att->compass >= 0.0f && att->compass < 360.0f)))
    {
        char field16[16] = "";
        /* [0, 360) once rounded to the 2 decimals too */
        float heading = att->compass >= 359.995f ? 0.0f : att->compass;
        if (!isnan(heading))
            snprintf(field16, sizeof(field16), "%.2f", heading);
        snprintf(compass, sizeof(compass), "%.2f,%.2f,%.2f,%s", att->mag[0], att->mag[1], att->mag[2], field16);
    }
    return finish(buf, size,
                  snprintf(buf, size, "$RBATT,%s,%.2f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,,,,%s,,%.2f", tilt,
                           att->yaw, att->accel[0], att->accel[1], att->accel[2], att->gyro[0],
                           att->gyro[1], att->gyro[2], compass, att->turn_rate));
}

int rs_sentence_air(char *buf, size_t size, float pressure_pa, float vs_fpm, float ias_kmh)
{
    if (!(pressure_pa >= 30000.0f && pressure_pa <= 110000.0f) || !within(vs_fpm, 20000.0f))
        return finish(buf, size, -1);
    char ias[16] = "";
    if (ias_kmh >= 0.0f && ias_kmh <= 1000.0f)
        snprintf(ias, sizeof(ias), "%.1f", ias_kmh);
    return finish(buf, size, snprintf(buf, size, "$RBAIR,%.4f,,,%.0f,%s,,", pressure_pa / 3386.39, vs_fpm, ias));
}

int rs_sentence_cylinders(char *buf, size_t size, const float cht[4], const float egt[4])
{
    char field[8][12];
    bool any = false;
    for (int k = 0; k < 8; k++)
    {
        float v = k < 4 ? cht[k] : egt[k - 4];
        bool ok = within(v, 2000.0f);
        any = any || ok;
        field[k][0] = '\0';
        if (ok)
            snprintf(field[k], sizeof(field[k]), "%d", (int)lroundf(v));
    }
    if (!any)
        return finish(buf, size, -1);
    return finish(buf, size,
                  snprintf(buf, size, "$RBCYL,%s,%s,%s,%s,%s,%s,%s,%s", field[0], field[1], field[2], field[3],
                           field[4], field[5], field[6], field[7]));
}

int rs_sentence_oat(char *buf, size_t size, float celsius)
{
    if (!within(celsius, 200.0f))
        return finish(buf, size, -1);
    return finish(buf, size, snprintf(buf, size, "$RBEMS,,,,,,%d,,,,", (int)lroundf(celsius)));
}

int rs_sentence_message(char *buf, size_t size, rs_level_t level, const char *component, const char *text)
{
    size_t c_len = strspn(component, "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789");
    if (level < RS_INFO || level > RS_ERROR || c_len == 0 || c_len > RS_COMPONENT_MAX || component[c_len] != '\0')
        return finish(buf, size, -1);
    char clean[RS_TEXT_MAX + 1];
    size_t n = 0;
    for (; text[n] != '\0' && n < RS_TEXT_MAX; n++)
    {
        char c = text[n];
        clean[n] = c == ',' ? ';' : c < ' ' || c > '~' || strchr("$*!\\^~", c) != NULL ? ' ' : c;
    }
    clean[n] = '\0';
    if (n == 0)
        return finish(buf, size, -1);
    return finish(buf, size, snprintf(buf, size, "$RBDIA,%d,%s,%s", (int)level, component, clean));
}

/* A text field of the hello, "" if it is unknown or could break the sentence */
static const char *hello_text(const char *s)
{
    static const char allowed[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789.-_";
    return s != NULL && s[strspn(s, allowed)] == '\0' ? s : "";
}

int rs_sentence_hello(char *buf, size_t size, const rs_identity_t *id, const char *serial, uint32_t uptime_s,
                      uint16_t groups)
{
    return finish(buf, size,
                  snprintf(buf, size, "$RBDSP,%d,,%s,,%s,,,%lu,%d,,,,,,%d,%X,%s,%s", RS_PRODUCT, hello_text(id->version),
                           hello_text(serial), (unsigned long)uptime_s, id->reset_reason, RS_CMD_PROTOCOL,
                           (unsigned)groups, hello_text(id->chip), hello_text(id->image)));
}

int rs_sentence_nav(char *buf, size_t size, rs_key_t key)
{
    static const char *const name[RS_KEYS] = {"UP", "DOWN", "PUSH", "A", "B", "C", "D"};
    if ((int)key < 0 || key >= RS_KEYS)
        return finish(buf, size, -1);
    return finish(buf, size, snprintf(buf, size, "$RBCMD,NAV,,%s", name[key]));
}

bool rs_sentence_flushes(const char *sentence)
{
    return strncmp(sentence, "$RB", 3) == 0 && strncmp(sentence, "$RBDIA,", 7) != 0 &&
           strncmp(sentence, "$RBDSP,", 7) != 0;
}
