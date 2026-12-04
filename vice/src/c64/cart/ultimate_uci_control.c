/*
 * ultimate_uci_control.c - Ultimate Command Interface: control target $04 (identification, hardware info, palette).
 *
 * Written by
 *  retro-modern.net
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
 * From the firmware source (software/io/command_interface/control_target.cc, palette_command.h,
 * github.com/GideonZ/1541ultimate): an Ultimate 64 sets its 16 VIC-II colours from a program -
 * SET_PALETTE $04 $52 + 48 bytes RGB, SET_PALETTE_COLOR $04 $53 index r g b, RESET_PALETTE $04 $54, GET_PALETTE
 * $04 $51. A wrong length answers "81,INVALID PARAMS". In VICE the colours replace the VIC-II's palette until
 * RESET_PALETTE (the machine keeps them over a C64 reset, as the Ultimate does: they live in its configuration).
 *
 * Programs that use it: FABULA U64 (fades by rewriting the palette each frame).
 */

#include "vice.h"

#include <string.h>

#include "palette.h"
#include "ultimate_uci_target.h"
#include "vicii.h"
#include "video.h"
#include "videoarch.h"

#define CTRL_CMD_IDENTIFY          0x01
#define CTRL_CMD_GET_HWINFO        0x28
#define CTRL_CMD_GET_PALETTE       0x51
#define CTRL_CMD_SET_PALETTE       0x52
#define CTRL_CMD_SET_PALETTE_COLOR 0x53
#define CTRL_CMD_RESET_PALETTE     0x54

#define COLORS 16

static uint8_t rgb[COLORS][3];
static int have_palette = 0;        /* SET_PALETTE was given: rgb[] is shown */

/* the colours VICE shows now (for GET_PALETTE and SET_PALETTE_COLOR before any SET_PALETTE) */
static void current_palette(uint8_t out[COLORS][3])
{
    struct video_canvas_s *canvas = vicii_get_canvas();
    int i;

    if (have_palette) {
        memcpy(out, rgb, sizeof(rgb));
        return;
    }
    memset(out, 0, COLORS * 3);
    if (canvas && canvas->palette) {
        for (i = 0; i < COLORS && i < (int)canvas->palette->num_entries; i++) {
            out[i][0] = canvas->palette->entries[i].red;
            out[i][1] = canvas->palette->entries[i].green;
            out[i][2] = canvas->palette->entries[i].blue;
        }
    }
}

static void show(void)
{
    struct video_canvas_s *canvas = vicii_get_canvas();
    if (canvas) {
        video_color_set_override(canvas, have_palette ? &rgb[0][0] : NULL, COLORS);
    }
}

static void control_command(const uint8_t *c, unsigned int n)
{
    switch (n >= 2 ? c[1] : 0) {
        case CTRL_CMD_IDENTIFY:
            uci_reply_string("CONTROL TARGET V1.1");
            uci_reply_done("00,OK");
            break;
        case CTRL_CMD_GET_HWINFO:
            /* device 0 (or none): the product string (product.cc); an Ultimate 64-II, like the one at hand */
            if (n < 3 || c[2] == 0) {
                uci_reply_string("Ultimate 64-II");
                uci_reply_done("00,OK");
            } else {
                uci_reply_done("81,INVALID PARAMS");
            }
            break;
        case CTRL_CMD_GET_PALETTE:
            if (n != 2) {
                uci_reply_done("81,INVALID PARAMS");
            } else {
                uint8_t cur[COLORS][3];
                current_palette(cur);
                uci_reply_bytes(&cur[0][0], COLORS * 3);
                uci_reply_done("00,OK");
            }
            break;
        case CTRL_CMD_SET_PALETTE:
            if (n != COLORS * 3 + 2) {
                uci_reply_done("81,INVALID PARAMS");
            } else {
                memcpy(rgb, c + 2, COLORS * 3);
                have_palette = 1;
                show();
                uci_reply_done("00,OK");
            }
            break;
        case CTRL_CMD_SET_PALETTE_COLOR:
            if (n != 6 || c[2] >= COLORS) {
                uci_reply_done("81,INVALID PARAMS");
            } else {
                uint8_t cur[COLORS][3];
                current_palette(cur);
                memcpy(rgb, cur, sizeof(rgb));
                memcpy(rgb[c[2]], c + 3, 3);
                have_palette = 1;
                show();
                uci_reply_done("00,OK");
            }
            break;
        case CTRL_CMD_RESET_PALETTE:
            if (n != 2) {
                uci_reply_done("81,INVALID PARAMS");
            } else {
                have_palette = 0;
                show();
                uci_reply_done("00,OK");
            }
            break;
        default:
            uci_reply_done("21,UNKNOWN COMMAND");
            break;
    }
}

static void control_shutdown(void)
{
    have_palette = 0;
}

const uci_target_t uci_target_control = { 0x04, "control", control_command, NULL, NULL, NULL, control_shutdown, NULL };
