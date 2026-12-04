/*
 * ultimate_uci.c - Ultimate Command Interface emulation: registers, queues, state machine, target dispatch.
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
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 */

/*
 * The "Ultimate Command Interface" (UCI) of the 1541 Ultimate-II(+), Ultimate 64 and C64 Ultimate: a small register
 * block in I/O 2 through which a C64/C128 program sends commands to the Ultimate's firmware ("targets") and reads
 * back data and status. This file is the transport layer; the targets are in ultimate_uci_*.c, behind the interface
 * in ultimate_uci_target.h.
 *
 * All behaviour is taken from Gideon Zweijtzer's documentation (github.com/GideonZ/1541u-documentation, the uci
 * folder); the section is named next to each fact. What the documentation does not say is marked "ASSUMPTION".
 *
 * Registers (core_uci_architecture, "Register Overview"):
 *   $DF1C  write: control  (bit0 PUSH_CMD, bit1 DATA_ACC, bit2 ABORT, bit3 CLR_ERR, bit5 IRQ, bit6/7 DMA)
 *          read:  status   (bit7 DATA_AV, bit6 STAT_AV, bits5-4 STATE, bit3 ERROR, bit2 ABORT_P,
 *                           bit1 DATA_ACC, bit0 CMD_BUSY)
 *   $DF1D  write: command data byte     read: identification, $C9 ($49 while an interrupt is pending)
 *   $DF1E  read:  response data queue
 *   $DF1F  read:  status data queue ("00,OK")
 *
 * States (core_uci_architecture, "Status register"): 00 idle, 01 command busy, 10 data last, 11 data more.
 *
 * Not emulated: DMA/TRIGGER (control bits 6-7), the SoftIEC bus ID ($DF1B).
 * Snapshots: only that the UCI is there (and its interrupt line, for the CPU's bookkeeping). Host connections cannot
 * be saved, so after loading a snapshot the UCI is idle with no connections, as after a reset of the Ultimate's
 * side; programs recover as from a lost connection.
 */

#include "vice.h"

#include <stdio.h>
#include <string.h>

#include "alarm.h"
#include "cartio.h"
#include "interrupt.h"
#include "cartridge.h"
#include "cmdline.h"
#include "export.h"
#include "lib.h"
#include "log.h"
#include "machine.h"
#include "maincpu.h"
#include "monitor.h"
#include "resources.h"
#include "snapshot.h"
#include "util.h"

#include "ultimate_uci.h"
#include "ultimate_uci_target.h"

/* the targets, by command byte 0 */
static const uci_target_t * const targets[] = {
    &uci_target_dos1,       /* $01 Ultimate DOS */
    &uci_target_dos2,       /* $02 Ultimate DOS, second instance */
    &uci_target_control,    /* $04 control: palette, hardware info */
#ifdef HAVE_NETWORK
    &uci_target_net,        /* $03 network */
    &uci_target_http,       /* $06 HTTP */
#endif
    NULL
};

/* control register bits (write $DF1C) */
#define CTRL_PUSH_CMD    0x01
#define CTRL_DATA_ACC    0x02
#define CTRL_ABORT       0x04
#define CTRL_CLR_ERR     0x08

/* status register bits (read $DF1C) */
#define STAT_DATA_AV     0x80
#define STAT_STAT_AV     0x40
#define STAT_ERROR       0x08
#define STAT_CMD_BUSY    0x01

enum {
    UCI_IDLE = 0,       /* 00 */
    UCI_BUSY = 1,       /* 01 command busy */
    UCI_LAST = 2,       /* 10 data last */
    UCI_MORE = 3        /* 11 data more */
};

/* identification register: $C9, or $49 while an interrupt is pending (core_uci_architecture, "IRQ") */
#define UCI_ID           0xc9

/* The least time a command stays "command busy", unless the target asks for more (uci_reply_min_time_us). Measured
   on a C64 Ultimate 1.2.1 with CIA timers (test/latency.c, proof/latency/): the quick commands (IDENTIFY,
   GET_IPADDR, FREE_ALL) answer in ~0.12 ms after the push, the next block after DATA_ACC in ~0.12 ms. */
#define UCI_LATENCY      120

static int uci_enabled = 0;
log_t uci_log = LOG_DEFAULT;

/* ------------------------------------------------------------------------- */
/* host-side settings for the targets (ultimate_uci_target.h) */

/* UltimateUCIAllow: where programs may connect. Empty = anywhere; else a comma-separated list of IPv4 addresses
   and networks ("127.0.0.1,192.168.1.0/24"). Keeps third-party programs (terminals with BBS lists, IRC clients
   with public defaults) on local test servers. */
#define ALLOW_MAX 16                    /* (uci_allow_t has room for as many) */
static char *allow_string = NULL;
static uint32_t allow_net[ALLOW_MAX];
static uint32_t allow_mask[ALLOW_MAX];
static int allow_count = 0;             /* 0: anywhere */

/* UltimateUCIInterfaces: the network interfaces the network target reports (UCI_IF_*) */
static int if_layout = UCI_IF_ONE;

/* UltimateUCIFirmware: which firmware to behave like where they differ (UCI_FW_*, ultimate_uci_target.h): the
   released firmware (C64 Ultimate 1.2.1, Ultimate II+ 3.15a, checked on the machines) or the newer source */
static int firmware = UCI_FW_RELEASED;

/* UltimateUCIRealTiming: commands stay "command busy" at least as long as on a C64 Ultimate (measured), and an idle
   network READ waits its 40 ms; off: every command answers after UCI_LATENCY, an idle READ at once */
static int real_timing = 1;

/* UltimateUCIDosRoot: the host folder the DOS targets show as "/" (empty: the file commands are unknown, as before) */
static char *dos_root = NULL;

static int set_dos_root(const char *val, void *param)
{
    util_string_set(&dos_root, val ? val : "");
    return 0;
}

const char *uci_dos_root(void)
{
    return dos_root ? dos_root : "";
}

static int set_real_timing(int val, void *param)
{
    real_timing = val ? 1 : 0;
    return 0;
}

int uci_real_timing(void)
{
    return real_timing;
}

static int set_firmware(int val, void *param)
{
    if (val != UCI_FW_RELEASED && val != UCI_FW_SOURCE) {
        return -1;
    }
    firmware = val;
    return 0;
}

int uci_released_firmware(void)
{
    return firmware == UCI_FW_RELEASED;
}

/* read an UltimateUCIAllow list into net[], mask[] (ALLOW_MAX entries): the number of entries, -1 if it cannot be
   read, -2 if it has more than ALLOW_MAX */
static int parse_allow(const char *s, uint32_t *net, uint32_t *mask)
{
    int n = 0;
    while (s && *s) {
        unsigned int a;
        unsigned int b;
        unsigned int c;
        unsigned int d;
        unsigned int bits = 32;
        int used = 0;
        while (*s == ' ' || *s == ',') {
            s++;
        }
        if (!*s) {
            break;
        }
        if (n == ALLOW_MAX) {
            return -2;
        }
        if (sscanf(s, "%u.%u.%u.%u%n", &a, &b, &c, &d, &used) != 4 || a > 255 || b > 255 || c > 255 || d > 255) {
            return -1;
        }
        s += used;
        if (*s == '/') {
            if (sscanf(s + 1, "%u%n", &bits, &used) != 1 || bits > 32) {
                return -1;
            }
            s += 1 + used;
        }
        mask[n] = bits ? 0xffffffffu << (32 - bits) : 0;
        net[n] = ((a << 24) | (b << 16) | (c << 8) | d) & mask[n];
        n++;
        if (*s && *s != ',' && *s != ' ') {
            return -1;
        }
    }
    return n;
}

static int set_allow(const char *val, void *param)
{
    uint32_t net[ALLOW_MAX];  /* the list in use stays as it is if the new one is refused */
    uint32_t mask[ALLOW_MAX];
    int n = parse_allow(val, net, mask);
    if (n == -2) {
        log_error(uci_log, "UltimateUCIAllow: more than %d entries", ALLOW_MAX);
        return -1;
    }
    if (n < 0) {
        log_error(uci_log, "UltimateUCIAllow: cannot read '%s' (want e.g. 127.0.0.1,192.168.1.0/24)", val);
        return -1;
    }
    memcpy(allow_net, net, sizeof(net));
    memcpy(allow_mask, mask, sizeof(mask));
    util_string_set(&allow_string, val);
    allow_count = n;
    return 0;
}

void uci_allow_get(uci_allow_t *a)
{
    int i;
    a->count = allow_count;
    for (i = 0; i < allow_count && i < ALLOW_MAX; i++) {
        a->net[i] = allow_net[i];
        a->mask[i] = allow_mask[i];
    }
}

int uci_allow_match(const uci_allow_t *a, uint32_t ipv4)
{
    int i;
    if (a->count == 0) {
        return 1;
    }
    for (i = 0; i < a->count; i++) {
        if ((ipv4 & a->mask[i]) == a->net[i]) {
            return 1;
        }
    }
    return 0;
}

int uci_host_allowed(uint32_t ipv4)
{
    int i;
    if (allow_count == 0) {
        return 1;
    }
    for (i = 0; i < allow_count; i++) {
        if ((ipv4 & allow_mask[i]) == allow_net[i]) {
            return 1;
        }
    }
    return 0;
}

static int set_if_layout(int val, void *param)
{
    if (val < UCI_IF_ONE || val > UCI_IF_WIFI_ONLY) {
        return -1;
    }
    if_layout = val;
    return 0;
}

int uci_interfaces(void)
{
    return if_layout;
}

static int state = UCI_IDLE;
static int error_flag = 0;

static uint8_t cmd_queue[UCI_CMD_QUEUE_SIZE];
static unsigned int cmd_len = 0;

static const uci_target_t *busy_target = NULL;  /* whose command is running */

/* the whole reply of the current command; it is handed out in blocks of block_size bytes */
static uint8_t *reply = NULL;
static unsigned int reply_size = 0;     /* allocated */
static unsigned int reply_len = 0;      /* bytes in the reply */
static unsigned int reply_sent = 0;     /* bytes moved into the data queue so far */
static char reply_status[UCI_STAT_QUEUE_SIZE];
static int reply_ready = 0;             /* uci_reply_done() was called */
static char later_status[UCI_STAT_QUEUE_SIZE];  /* uci_reply_later_status() */
static int have_later = 0;
static int streamed = 0;                /* uci_reply_streamed() */
static unsigned int block_size = UCI_DATA_QUEUE_SIZE;   /* uci_reply_block_size() */
static int data_stuck = 0;              /* the gateware's response pointer stopped at the buffer's end */
static unsigned int *bounds = NULL;     /* uci_reply_block_end(): reply offsets where a block ends */
static unsigned int bounds_n = 0;
static unsigned int bounds_size = 0;
static int stat_stuck = 0;              /* the same for the status buffer */

/* the queues the C64 reads */
static uint8_t data_queue[UCI_DATA_QUEUE_SIZE];
static unsigned int data_len = 0;
static unsigned int data_pos = 0;
static uint8_t stat_queue[UCI_STAT_QUEUE_SIZE];
static unsigned int stat_len = 0;
static unsigned int stat_pos = 0;

static CLOCK ready_clk = 0;             /* not before this cycle does the busy state end */
static CLOCK push_clk = 0;              /* when the command was pushed */

/* ------------------------------------------------------------------------- */
/* reply construction (ultimate_uci_target.h) */

static void reply_reset(void)
{
    reply_len = 0;
    reply_sent = 0;
    reply_status[0] = 0;
    reply_ready = 0;
    have_later = 0;
    streamed = 0;
    block_size = UCI_DATA_QUEUE_SIZE;
    bounds_n = 0;
    data_stuck = 0;
    stat_stuck = 0;
}

void uci_reply_block_end(void)
{
    if (reply_ready || reply_len == 0 || (bounds_n && bounds[bounds_n - 1] == reply_len)) {
        return;
    }
    if (bounds_n == bounds_size) {
        bounds_size = bounds_size ? bounds_size * 2 : 64;
        bounds = lib_realloc(bounds, bounds_size * sizeof(*bounds));
    }
    bounds[bounds_n++] = reply_len;
}

void uci_reply_min_time_us(unsigned long us)
{
    CLOCK c;
    if (!real_timing) {
        return;
    }
    c = push_clk + (CLOCK)((double)us * machine_get_cycles_per_second() / 1000000.0);
    if (c > ready_clk) {
        ready_clk = c;
    }
}

void uci_reply_streamed(void)
{
    streamed = 1;
}

void uci_reply_block_size(unsigned int n)
{
    if (n >= 1 && n <= UCI_DATA_QUEUE_SIZE) {
        block_size = n;
    }
}

void uci_reply_later_status(const char *status)
{
    strncpy(later_status, status, sizeof(later_status) - 1);
    later_status[sizeof(later_status) - 1] = 0;
    have_later = 1;
}

static void put_status(const char *st)
{
    stat_len = (unsigned int)strlen(st);
    if (stat_len > UCI_STAT_QUEUE_SIZE) {
        stat_len = UCI_STAT_QUEUE_SIZE;
    }
    memcpy(stat_queue, st, stat_len);
    /* the gateware (command_protocol.vhd) stops the status pointer at the buffer's last byte, so a status of
       exactly 256 bytes keeps STAT_AV set, as a full data block keeps DATA_AV (deliver_block) */
    stat_stuck = stat_len == UCI_STAT_QUEUE_SIZE;
}

void uci_reply_bytes(const uint8_t *p, unsigned int n)
{
    if (reply_ready) {
        return;
    }
    if (reply_len + n > reply_size) {
        reply_size = (reply_len + n + 0x3ff) & ~0x3ffu;
        reply = lib_realloc(reply, reply_size);
    }
    memcpy(reply + reply_len, p, n);
    reply_len += n;
}

void uci_reply_byte(uint8_t b)
{
    uci_reply_bytes(&b, 1);
}

void uci_reply_string(const char *s)
{
    uci_reply_bytes((const uint8_t *)s, (unsigned int)strlen(s));
}

void uci_reply_done(const char *status)
{
    if (reply_ready) {
        return;
    }
    strncpy(reply_status, status, sizeof(reply_status) - 1);
    reply_status[sizeof(reply_status) - 1] = 0;
    reply_ready = 1;
}

/* ------------------------------------------------------------------------- */
/* the handshake, as the gateware does it (1541ultimate fpga/io/command_interface/vhdl_source/command_protocol.vhd)
   and the firmware drives it (software/io/command_interface/command_intf.cc, command_intf.h HANDSHAKE_*):

   status bit 0 CMD_BUSY  set by PUSH, cleared when the firmware accepts the command (with its reply)
          bit 1 DATA_ACC  set by DATA_ACC in "data more" until the firmware sends the next block
          bit 2 ABORT_P   set by ABORT until the firmware has handled it (HANDSHAKE_RESET: everything back to idle)
   command bytes are taken in every state; the pointer stops at the buffer's last byte (at most 895 bytes count)
   and is reset when the firmware accepts a command, or on an abort;
   IRQ: "slot_resp.irq <= state(1) and cmd_irq_en"; cmd_irq_en is control bit 5 at a PUSH, cleared by DATA_ACC
   or by reading the response or status register; the identification reads $49 instead of $C9 while it is on. */

static int hs_busy = 0;
static int hs_acc = 0;
static int hs_abort = 0;
static int irq_en = 0;
static int irq_line = 0;
static CLOCK abort_clk = 0;
static unsigned int uci_int_num = 0;
static alarm_t *uci_alarm = NULL;

#define CMD_MAX (UCI_CMD_QUEUE_SIZE - 1)        /* the command pointer stops at the last byte */

static int uci_initialized = 0;              /* ultimate_uci_init() ran: interrupts and alarms exist */

static void update_irq(void)
{
    int line = (state & UCI_LAST) && irq_en;    /* state bit 1: a data state */
    if (!uci_initialized) {
        irq_line = 0;                           /* (resources can be set before the machine is set up) */
        return;
    }
    if (line != irq_line) {
        irq_line = line;
        maincpu_set_irq(uci_int_num, line ? 1 : 0);
    }
}

static void clear_queues(void)
{
    data_len = data_pos = stat_len = stat_pos = 0;
    data_stuck = 0;
    stat_stuck = 0;
}

/* move the next block of the reply into the queues and enter "data last" or "data more" */
static void deliver_block(void)
{
    unsigned int n = reply_len - reply_sent;
    int first = reply_sent == 0;
    int more;

    if (first) {
        /* the firmware accepts the command with its first reply block (HANDSHAKE_ACCEPT_COMMAND): CMD_BUSY clears
           and the command pointer goes back to the start */
        hs_busy = 0;
        cmd_len = 0;
    }
    hs_acc = 0;                                 /* HANDSHAKE_ACCEPT_NEXTDATA */
    if (n > block_size) {
        n = block_size;
    }
    {
        unsigned int i;
        for (i = 0; i < bounds_n; i++) {        /* uci_reply_block_end() */
            if (bounds[i] > reply_sent) {
                if (bounds[i] - reply_sent < n) {
                    n = bounds[i] - reply_sent;
                }
                break;
            }
        }
    }
    if (n) {
        memcpy(data_queue, reply + reply_sent, n);
    }
    data_len = n;
    data_pos = 0;
    reply_sent += n;
    if (streamed) {
        /* the firmware's streamed answers (HTTP RAW, BODY_QUERY) end with the first block shorter than the maximum
           (http_target.cc: last_part = length != HTTP_MAX_REPLY_BYTES): a full block is always followed by another,
           empty when nothing is left. C64 Ultimate 1.2.1: 896 bytes = 896 + 0, 1792 = 896 + 896 + 0 (test/probe.c) */
        more = n == block_size;
    } else {
        more = reply_sent < reply_len;
    }
    /* The gateware: "if response_pointer /= c_cmd_if_response_buffer_end then response_pointer <= response_pointer
       + 1" and DATA_AV = "(response_pointer - start) < response_length". In a block of exactly 896 bytes the pointer
       stops at the last byte, so DATA_AV never clears and the data register repeats the last byte until DATA_ACC.
       Seen on the C64 Ultimate 1.2.1's HTTP RAW answers; newer firmware sends at most 895 bytes per block
       (command_target.h: "a reply block must leave one byte unused"), as its network READ already does. */
    data_stuck = n == UCI_DATA_QUEUE_SIZE;

    if (have_later) {
        /* the status given to uci_reply_done() with the first block, the "later" one with each following block
           (the HTTP target's RAW exchange on the C64 Ultimate 1.2.1) */
        put_status(first ? reply_status : later_status);
    } else if (more) {
        /* otherwise the status comes with the last block (network_target.cc start_read_reply) */
        stat_len = 0;
    } else {
        put_status(reply_status);
    }
    stat_pos = 0;
    if (more) {
        state = UCI_MORE;
    } else {
        state = UCI_LAST;
        busy_target = NULL;
    }
}

/* ------------------------------------------------------------------------- */
/* command processing */

/* PUSH_CMD in idle state: hand the command to its target */
static void push_command(void)
{
    int i;

    reply_reset();
    clear_queues();
    state = UCI_BUSY;
    hs_busy = 1;
    push_clk = maincpu_clk;
    ready_clk = maincpu_clk + UCI_LATENCY;
    busy_target = NULL;

    if (cmd_len > 0) {
        for (i = 0; targets[i]; i++) {
            if (targets[i]->id == cmd_queue[0]) {
                busy_target = targets[i];
                break;
            }
        }
    }
    if (busy_target) {
        busy_target->command(cmd_queue, cmd_len);
    } else if (cmd_len == 0) {
        /* an empty command: no data, no status (C64 Ultimate 1.2.1, test/probe.c; command_intf.cc "Null command") */
        uci_reply_done("");
    } else {
        /* an unknown target: data "NO TARGET", status "00,OK" (C64 Ultimate 1.2.1, test/probe.c; command_intf.cc) */
        uci_reply_string("NO TARGET");
        uci_reply_done("00,OK");
    }
}

/* everything back to idle, as the firmware's HANDSHAKE_RESET; the target's command (if any) is abandoned */
static void reset_now(void)
{
    if (busy_target && !reply_ready && busy_target->abort) {
        busy_target->abort();
    }
    busy_target = NULL;
    reply_reset();
    clear_queues();
    cmd_len = 0;
    hs_busy = hs_acc = hs_abort = 0;
    irq_en = 0;
    state = UCI_IDLE;
    update_irq();
}

/* the firmware's side, at the emulated time it would act */
static void update_state(void)
{
    if (hs_abort) {
        if (maincpu_clk >= abort_clk && real_timing && busy_target && !reply_ready && busy_target->abort_us) {
            unsigned long us = busy_target->abort_us();     /* the firmware may still be busy with it */
            if (us) {
                abort_clk = maincpu_clk + (CLOCK)((double)us * machine_get_cycles_per_second() / 1000000.0);
                return;
            }
        }
        if (maincpu_clk >= abort_clk) {
            /* "the current communication is aborted, and the state machine is forced back to the idle state"
               (core_uci_architecture, "Control register"); the firmware does it ~0.12 ms after the write */
            reset_now();
        }
        return;
    }
    if (state == UCI_BUSY) {
        if (!reply_ready && busy_target && busy_target->poll) {
            busy_target->poll();
        }
        if (reply_ready && maincpu_clk >= ready_clk) {
            deliver_block();
            update_irq();
        }
    }
}

static void schedule(void);

static void uci_alarm_handler(CLOCK offset, void *data)
{
    alarm_unset(uci_alarm);
    update_state();
    schedule();
}

/* wake up when the firmware would next act, so state changes (and an IRQ) happen without the program polling */
static void schedule(void)
{
    CLOCK when;

    if (!uci_alarm) {
        return;
    }
    if (hs_abort) {
        when = abort_clk;
    } else if (state == UCI_BUSY) {
        /* a reply that is there: at its time; one that is still being worked on (host I/O): look again in ~1 ms */
        when = reply_ready ? ready_clk : maincpu_clk + 1000;
    } else {
        alarm_unset(uci_alarm);
        return;
    }
    if (when <= maincpu_clk) {
        when = maincpu_clk + 1;
    }
    alarm_set(uci_alarm, when);
}

/* ------------------------------------------------------------------------- */
/* registers */

static uint8_t status_value(void)
{
    uint8_t v = (uint8_t)(state << 4);
    int data_state = (state & UCI_LAST) && !hs_abort;     /* "Only in data state when abort is not set" */
    if (data_state && (data_pos < data_len || data_stuck)) {
        v |= STAT_DATA_AV;
    }
    if (data_state && (stat_pos < stat_len || stat_stuck)) {
        v |= STAT_STAT_AV;
    }
    if (error_flag) {
        v |= STAT_ERROR;
    }
    if (hs_abort) {
        v |= 0x04;
    }
    if (hs_acc) {
        v |= 0x02;
    }
    if (hs_busy) {
        v |= STAT_CMD_BUSY;
    }
    return v;
}

static void uci_store(uint16_t addr, uint8_t value)
{
    switch (addr & 0x1f) {
        case 0x1c:  /* control: the bits act as in command_protocol.vhd */
            if (value & CTRL_CLR_ERR) {
                error_flag = 0;
            }
            if (value & CTRL_PUSH_CMD) {
                /* "Pushing a command to the Ultimate when the communication layer is not in idle mode, causes a
                   state error flag to be set" (core_uci_architecture); bit 5 arms the IRQ either way */
                irq_en = (value & 0x20) ? 1 : 0;
                if (state != UCI_IDLE) {
                    error_flag = 1;
                } else if (!hs_abort) {
                    push_command();
                }
            }
            if ((value & CTRL_DATA_ACC) && (state & UCI_LAST)) {
                /* in a data state only: "data more" goes back to busy (DATA_ACC shows until the next block),
                   "data last" to idle; the IRQ goes off; the queues are dropped */
                hs_acc = state & 1;
                irq_en = 0;
                clear_queues();
                if (state == UCI_MORE) {
                    state = UCI_BUSY;
                    ready_clk = maincpu_clk + UCI_LATENCY;
                } else {
                    state = UCI_IDLE;
                }
            }
            if ((value & CTRL_ABORT) && !hs_abort) {
                hs_abort = 1;
                abort_clk = maincpu_clk + UCI_LATENCY;
                if (real_timing && state == UCI_BUSY && busy_target && !reply_ready) {
                    unsigned long us = busy_target->abort_us ? busy_target->abort_us() : 0;
                    if (us == 0 && (busy_target->id == 0x03 || busy_target->id == 0x06)) {
                        /* aborting a command the network worker is busy with: ABORT_P showed for ~20 ms on a C64
                           Ultimate 1.2.1 (test/uci-irq.c, READ waiting for data: $15, then $24 at 17 ms, idle at
                           20 ms) */
                        us = 20000;
                    }
                    if (us) {
                        abort_clk = maincpu_clk + (CLOCK)((double)us * machine_get_cycles_per_second() / 1000000.0);
                    }
                } else if (real_timing && state == UCI_BUSY && busy_target && reply_ready && ready_clk > abort_clk) {
                    /* the reply is built but not due yet: the firmware is still working on the command (e.g. a
                       connect that fails after its 31 s timeout); the abort takes effect when it is done */
                    if (busy_target->id == 0x03 || busy_target->id == 0x06) {
                        CLOCK min = maincpu_clk + (CLOCK)(machine_get_cycles_per_second() / 50);
                        abort_clk = ready_clk > min ? ready_clk : min;
                    }
                }
            }
            update_state();
            update_irq();
            schedule();
            break;
        case 0x1d:  /* command data: in every state; the pointer stops at the last byte */
            if (cmd_len < CMD_MAX) {
                cmd_queue[cmd_len++] = value;
            } else {
                cmd_queue[CMD_MAX] = value;             /* written, but not counted */
            }
            break;
        default:
            break;
    }
}

static uint8_t uci_peek(uint16_t addr)
{
    switch (addr & 0x1f) {
        case 0x1c:
            return status_value();
        case 0x1d:
            return irq_line ? (UCI_ID & 0x7f) : UCI_ID;
        case 0x1e:
            return data_pos < data_len ? data_queue[data_pos] : 0;
        case 0x1f:
            return stat_pos < stat_len ? stat_queue[stat_pos] : 0;
    }
    return 0;
}

static uint8_t uci_read(uint16_t addr);

static int uci_dump(void)
{
    static const char *names[4] = { "idle", "command busy", "data last", "data more" };
    mon_out("State: %s%s%s, command queue %u bytes, data %u/%u, status %u/%u, reply %u/%u bytes, IRQ %s%s %s\n",
            names[state], error_flag ? " (error)" : "", hs_abort ? " (abort pending)" : "", cmd_len, data_pos,
            data_len, stat_pos, stat_len, reply_sent, reply_len, irq_en ? "armed" : "off", irq_line ? ", active" : "",
            busy_target ? busy_target->name : "");
    return 0;
}

static io_source_t uci_device = {
    CARTRIDGE_NAME_ULTIMATE_UCI,  /* name of the device */
    IO_DETACH_RESOURCE,           /* use resource to detach the device when involved in a read-collision */
    "UltimateUCI",                /* resource to set to '0' */
    0xdf1c, 0xdf1f, 0xff,         /* range of the device, regs: $df1c-$df1f */
    0,                            /* read validity is set by the read function */
    uci_store,                    /* store function */
    NULL,                         /* NO poke function */
    uci_read,                     /* read function */
    uci_peek,                     /* peek function */
    uci_dump,                     /* device state information dump function */
    CARTRIDGE_ULTIMATE_UCI,       /* cartridge ID */
    IO_PRIO_HIGH,                 /* the registers are mapped "masking the last five registers of the REU"
                                     (core_uci_architecture, "Overview"): with an REU on, the UCI answers $DF1C-$DF1F.
                                     The REU's registers $0B-$1F are unused (it reads $FF there and ignores writes),
                                     so it loses nothing; with normal priority VICE saw a read collision there and
                                     detached a device. The C64 Ultimate runs both at once. */
    0,                            /* insertion order, gets filled in by the registration function */
    IO_MIRROR_NONE                /* NO mirroring */
};

static uint8_t uci_read(uint16_t addr)
{
    uint8_t v = 0;
    int data_state;

    uci_device.io_source_valid = 1;
    switch (addr & 0x1f) {
        case 0x1c:
            update_state();
            update_irq();
            schedule();
            v = status_value();
            break;
        case 0x1d:
            v = irq_line ? (UCI_ID & 0x7f) : UCI_ID;    /* "C9, and 49 when IRQ is active" */
            break;
        case 0x1e:
            /* any read turns the IRQ off; the data is there only in a data state without a pending abort */
            irq_en = 0;
            data_state = (state & UCI_LAST) && !hs_abort;
            if (data_state && data_pos < data_len) {
                v = data_queue[data_pos++];
            } else if (data_state && data_stuck && data_len) {
                v = data_queue[data_len - 1];
            }
            update_irq();
            break;
        case 0x1f:
            irq_en = 0;
            data_state = (state & UCI_LAST) && !hs_abort;
            if (data_state && stat_pos < stat_len) {
                v = stat_queue[stat_pos++];
            } else if (data_state && stat_stuck) {
                v = stat_queue[stat_len - 1];
            }
            update_irq();
            break;
    }
    return v;
}

static io_source_list_t *uci_list_item = NULL;

static const export_resource_t export_res = {
    CARTRIDGE_NAME_ULTIMATE_UCI, 0, 0, &uci_device, NULL, CARTRIDGE_ULTIMATE_UCI
};

/* ------------------------------------------------------------------------- */

void ultimate_uci_init(void)
{
    uci_int_num = interrupt_cpu_status_int_new(maincpu_int_status, "UltimateUCI");
    uci_alarm = alarm_new(maincpu_alarm_context, "UltimateUCI", uci_alarm_handler, NULL);
    uci_initialized = 1;
}

void ultimate_uci_reset(void)
{
    int i;
    reset_now();
    error_flag = 0;
    for (i = 0; targets[i]; i++) {
        if (targets[i]->reset) {
            targets[i]->reset();
        }
    }
}

static void targets_shutdown(void)
{
    int i;
    reset_now();
    for (i = 0; targets[i]; i++) {
        if (targets[i]->shutdown) {
            targets[i]->shutdown();
        }
    }
}

int ultimate_uci_cart_enabled(void)
{
    return uci_enabled;
}

/* ------------------------------------------------------------------------- */
/* snapshot */

/* ULTIMATEUCI module, 0.0:
   BYTE | irq | the interrupt line when the snapshot was saved (the CPU's snapshot counts it as active) */
#define SNAP_MAJOR 0
#define SNAP_MINOR 0
#define SNAP_MODULE_NAME "ULTIMATEUCI"

static int set_uci_enabled(int value, void *param);

int ultimate_uci_snapshot_write_module(snapshot_t *s)
{
    snapshot_module_t *m = snapshot_module_create(s, SNAP_MODULE_NAME, SNAP_MAJOR, SNAP_MINOR);

    if (m == NULL) {
        return -1;
    }
    if (SMW_B(m, (uint8_t)irq_line) < 0) {
        snapshot_module_close(m);
        return -1;
    }
    return snapshot_module_close(m);
}

int ultimate_uci_snapshot_read_module(snapshot_t *s)
{
    uint8_t vmajor;
    uint8_t vminor;
    uint8_t irq;
    snapshot_module_t *m = snapshot_module_open(s, SNAP_MODULE_NAME, &vmajor, &vminor);

    if (m == NULL) {
        return -1;
    }
    if (snapshot_version_is_bigger(vmajor, vminor, SNAP_MAJOR, SNAP_MINOR)) {
        snapshot_set_error(SNAPSHOT_MODULE_HIGHER_VERSION);
        snapshot_module_close(m);
        return -1;
    }
    if (SMR_B(m, &irq) < 0) {
        snapshot_module_close(m);
        return -1;
    }
    snapshot_module_close(m);

    /* loading detached every cartridge first (which closed the host connections); attach again, idle */
    if (set_uci_enabled(1, NULL) < 0) {
        return -1;
    }
    ultimate_uci_reset();
    /* the CPU's snapshot counted the line if it was on: give it to this source, then let it go (it is off now) */
    if (irq && uci_initialized) {
        interrupt_restore_irq(maincpu_int_status, uci_int_num, 1);
        maincpu_set_irq(uci_int_num, 0);
    }
    irq_line = 0;
    return 0;
}

static int set_uci_enabled(int value, void *param)
{
    int val = value ? 1 : 0;

    if (val && !uci_enabled) {
        if (uci_log == LOG_DEFAULT) {
            uci_log = log_open("UltimateUCI");
        }
        if (export_add(&export_res) < 0) {
            return -1;
        }
        uci_list_item = io_source_register(&uci_device);
        ultimate_uci_reset();
        uci_enabled = 1;
        log_message(uci_log, "Ultimate Command Interface at $DF1C-$DF1F enabled (DOS GET_TIME, network, HTTP)");
    } else if (!val && uci_enabled) {
        targets_shutdown();
        if (uci_alarm) {
            alarm_unset(uci_alarm);             /* (not at exit: the alarm context is gone by then) */
        }
        export_remove(&export_res);
        io_source_unregister(uci_list_item);
        uci_list_item = NULL;
        uci_enabled = 0;
    }
    return 0;
}

void ultimate_uci_detach(void)
{
    set_uci_enabled(0, NULL);
}

static const resource_int_t resources_i[] = {
    { "UltimateUCI", 0, RES_EVENT_STRICT, (resource_value_t)0,
      &uci_enabled, set_uci_enabled, NULL },
    { "UltimateUCIInterfaces", UCI_IF_ONE, RES_EVENT_NO, NULL,
      &if_layout, set_if_layout, NULL },
    { "UltimateUCIFirmware", UCI_FW_RELEASED, RES_EVENT_NO, NULL,
      &firmware, set_firmware, NULL },
    { "UltimateUCIRealTiming", 1, RES_EVENT_NO, NULL,
      &real_timing, set_real_timing, NULL },
    RESOURCE_INT_LIST_END
};

static const resource_string_t resources_s[] = {
    { "UltimateUCIAllow", "", RES_EVENT_NO, NULL,
      &allow_string, set_allow, NULL },
    { "UltimateUCIDosRoot", "", RES_EVENT_NO, NULL,
      &dos_root, set_dos_root, NULL },
    RESOURCE_STRING_LIST_END
};

int ultimate_uci_resources_init(void)
{
    if (resources_register_string(resources_s) < 0) {
        return -1;
    }
    return resources_register_int(resources_i);
}

void ultimate_uci_resources_shutdown(void)
{
    targets_shutdown();
    lib_free(allow_string);
    allow_string = NULL;
    lib_free(dos_root);
    dos_root = NULL;
    lib_free(bounds);
    bounds = NULL;
    bounds_n = bounds_size = 0;
    lib_free(reply);
    reply = NULL;
    reply_size = 0;
}

static const cmdline_option_t cmdline_options[] =
{
    { "-ultimateuci", SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, "UltimateUCI", (resource_value_t)1,
      NULL, "Enable the Ultimate Command Interface at $DF1C (network, HTTP, clock;"
       " uses the host's network)" },
    { "+ultimateuci", SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, "UltimateUCI", (resource_value_t)0,
      NULL, "Disable the Ultimate Command Interface" },
    { "-ultimateucifirmware", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "UltimateUCIFirmware", NULL,
      "<0-1>", "Firmware the Ultimate Command Interface behaves like: 0 released firmware, C64 Ultimate 1.2.1 /"
       " Ultimate II+ 3.15a (default), 1 the development source (git 40188c7, 2026-11-22)" },
    { "-ultimateucirealtiming", SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, "UltimateUCIRealTiming", (resource_value_t)1,
      NULL, "Ultimate Command Interface: match real hardware timing (measured on an Ultimate; default)" },
    { "+ultimateucirealtiming", SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, "UltimateUCIRealTiming", (resource_value_t)0,
      NULL, "Ultimate Command Interface: no added delays" },
    { "-ultimateuciallow", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "UltimateUCIAllow", NULL,
      "<list>", "Hosts Ultimate network programs may connect to (outgoing only): comma-separated IPv4 addresses"
       " or CIDR ranges, e.g. 127.0.0.1,192.168.1.0/24 (empty: any host)" },
    { "-ultimateuciif", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "UltimateUCIInterfaces", NULL,
      "<0-2>", "Network interfaces the Ultimate reports: 0 Ethernet (default), 1 Ethernet + Wi-Fi,"
       " 2 Wi-Fi (an Ethernet interface without an address, as on a C64 Ultimate)" },
    { "-ultimateucidosroot", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "UltimateUCIDosRoot", NULL,
      "<folder>", "Ultimate DOS: host folder shown as \"/\" (files, directories, LOAD_REU/SAVE_REU; empty: none)" },
    CMDLINE_LIST_END
};

int ultimate_uci_cmdline_options_init(void)
{
    return cmdline_register_options(cmdline_options);
}
