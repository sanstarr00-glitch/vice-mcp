/*
 * ultimate_uci_dos.c - Ultimate Command Interface: Ultimate DOS targets $01/$02 (IDENTIFY and GET_TIME only).
 *
 * Written by
 *  David Carlin <dcarlin@apache.org>
 *
 * This file is part of VICE, the Versatile Commodore Emulator.
 * See README for copyright notice.
 *
 *  This program is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation; either version 2 of the License, or
 *  (at your option) any later version.
 */

/*
 * Facts from ultimate_dos_target.rst (1541u-documentation). Only the clock and identification are emulated; the
 * other commands answer "21,UNKNOWN COMMAND", as the C64 Ultimate 1.2.1 does for a command it does not know
 * (test/probe.c). The file system commands would map naturally onto VICE's file system device code.
 */

#include "vice.h"

#include <stdio.h>
#include <time.h>

#include "ultimate_uci_target.h"

static void dos_command(const uint8_t *c, unsigned int n)
{
    if (n >= 2 && c[1] == 0x01) {
        /* DOS_CMD_IDENTIFY: "an identification string, such as ULTIMATE-II DOS V1.0"; 1.2 is the version that
           has GET_TIME */
        uci_reply_string("ULTIMATE-II DOS V1.2");
        uci_reply_done("00,OK");
    } else if (n >= 2 && c[1] == 0x26) {
        /* DOS_CMD_GET_TIME: $01 $26 [fmt]; fmt 0 or absent "yyyy/mm/dd hh:mm:ss", fmt 1 with the weekday first,
           "www yyyy/mm/dd hh:mm:ss". The host's local time. */
        static const char *days[7] = { "SUN", "MON", "TUE", "WED", "THU", "FRI", "SAT" };
        char buf[80];                           /* (room for any int the compiler thinks a field could be) */
        time_t t = time(NULL);
        struct tm *tm = localtime(&t);
        int fmt = n >= 3 ? c[2] : 0;

        uci_reply_min_time_us(330);             /* measured on a C64 Ultimate 1.2.1 (test/latency.c) */
        if (fmt == 1) {
            snprintf(buf, sizeof(buf), "%s %04d/%02d/%02d %02d:%02d:%02d", days[tm->tm_wday],
                     tm->tm_year + 1900, tm->tm_mon + 1, tm->tm_mday, tm->tm_hour, tm->tm_min, tm->tm_sec);
        } else {
            snprintf(buf, sizeof(buf), "%04d/%02d/%02d %02d:%02d:%02d",
                     tm->tm_year + 1900, tm->tm_mon + 1, tm->tm_mday, tm->tm_hour, tm->tm_min, tm->tm_sec);
        }
        uci_reply_string(buf);
        uci_reply_done("00,OK");
    } else {
        uci_reply_done("21,UNKNOWN COMMAND");
    }
}

/* "Two instances of this DOS are located at targets 1 and 2" (core_uci_architecture, "Queues") */
const uci_target_t uci_target_dos1 = { 0x01, "DOS 1", dos_command, NULL, NULL, NULL, NULL, NULL };
const uci_target_t uci_target_dos2 = { 0x02, "DOS 2", dos_command, NULL, NULL, NULL, NULL, NULL };
