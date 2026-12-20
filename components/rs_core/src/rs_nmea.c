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
 * rs_nmea.c - ported from rb-esp 2bb67c4, main/RB/RB02_GUIHelpers.c nmeaChecksum().
 */
#include "rs_nmea.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

uint8_t rs_nmea_checksum(const char *s)
{
    if (s == NULL)
        return 0;
    if (*s == '$')
        s++;
    uint8_t cs = 0;
    while (*s != '\0' && *s != '*' && *s != '\n' && *s != '\r')
        cs ^= (uint8_t)*s++;
    return cs;
}

static int hex(char c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    return -1;
}

bool rs_nmea_valid(const char *line)
{
    const char *star = strchr(line, '*');
    return line[0] == '$' && star != NULL && strlen(star) == 3 && hex(star[1]) >= 0 && hex(star[2]) >= 0 &&
           (hex(star[1]) << 4 | hex(star[2])) == rs_nmea_checksum(line);
}

bool rs_nmea_number(const char *s, float min, float max, float *out)
{
    if (*s == '\0' || strlen(s) > 12 || strspn(s, "+-.0123456789") != strlen(s))
        return false;
    char *end;
    *out = strtof(s, &end);
    return *end == '\0' && *out >= min && *out <= max;
}
