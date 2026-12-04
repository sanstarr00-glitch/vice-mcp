/*
 * ultimate_uci_target.h - interface between the Ultimate Command Interface transport and its targets.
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
 * The transport (ultimate_uci.c) emulates the registers, the queues and the state machine. A command's first byte
 * names its "target" (core_uci_architecture, "Queues"); each target is one uci_target_t in its own file, listed in
 * the table in ultimate_uci.c. To add a target (SoftIEC $05, control $04, the DOS file commands, ...): write a file
 * with a uci_target_t, add it to that table and to Makefile.am. The transport never needs to change.
 *
 * Life of a command:
 *   1. the program pushes it; the transport calls target->command(cmd, len) (cmd[0] is the target id).
 *   2. the target builds the reply with uci_reply_*() and ends it with uci_reply_done("status text").
 *      It may do that at once, or later: while the program waits in "command busy" the transport calls
 *      target->poll() on each status read until uci_reply_done() has been called (use this for anything that
 *      takes host time: connects, HTTP exchanges; never block the emulator for long).
 *   3. the transport hands the reply to the program in blocks of 896 bytes ("data more" / "data last"), the
 *      status text with the last block.
 * target->abort() is called when the program sets ABORT while a command of this target is busy (when the abort
 * takes effect; target->abort_us() is asked at the write how long that takes);
 * target->reset() on a machine reset; target->shutdown() when the device is switched off or VICE exits.
 * Any of the hooks except command may be NULL.
 */

#ifndef VICE_ULTIMATE_UCI_TARGET_H
#define VICE_ULTIMATE_UCI_TARGET_H

#include "log.h"
#include "types.h"

/** \brief  One target: the commands whose first byte is \a id (see the life of a command above) */
typedef struct uci_target_s {
    uint8_t id;                                             /**< first command byte */
    const char *name;                                       /**< for the log */
    void (*command)(const uint8_t *cmd, unsigned int len);  /**< a pushed command (cmd[0] is the id) */
    void (*poll)(void);                                     /**< "command busy": go on with it (may be NULL) */
    void (*abort)(void);                                    /**< the program aborted a busy command (may be NULL) */
    void (*reset)(void);                                    /**< machine reset (may be NULL) */
    void (*shutdown)(void);                                 /**< device off or VICE exits (may be NULL) */
    /** ABORT written while a command of this target is busy: how much longer the firmware keeps ABORT_P on, in
        microseconds from now. Asked at the write (0: the transport's default) and again each time that time is
        up (0: the abort takes effect now). Only with UltimateUCIRealTiming (may be NULL) */
    unsigned long (*abort_us)(void);
} uci_target_t;

/* building the reply of the current command */

/** \brief  Add \a n bytes to the reply */
void uci_reply_bytes(const uint8_t *p, unsigned int n);

/** \brief  Add one byte to the reply */
void uci_reply_byte(uint8_t b);

/** \brief  Add a string to the reply (without its terminating 0) */
void uci_reply_string(const char *s);

/** \brief  End the command
 *
 * \param[in]  status  the status text, e.g. "00,OK" (at most 255 characters)
 */
void uci_reply_done(const char *status);

/** \brief  End the current block here (optional)

 * The bytes added after this call go into the next block, as the firmware's DOS sends one directory entry per
 * block (READ_DIR). Blocks are still cut at the block size.
 */
void uci_reply_block_end(void);

/** \brief  Status of the later blocks (optional, before uci_reply_done())
 *
 * A reply longer than one block then carries uci_reply_done()'s status in its first block and this one in every
 * later block (without it, the status comes once, with the last block).
 */
void uci_reply_later_status(const char *status);

/** \brief  Make the reply behave like the firmware's streamed answers (HTTP RAW, BODY_QUERY) (optional)
 *
 * The reply ends with the first block shorter than the block size, so a full block is always followed by another,
 * maybe empty one.
 */
void uci_reply_streamed(void);

/** \brief  The most bytes per block (optional)
 *
 * Default 896, the queue size; the network target's READ uses 895. Whatever the target does, a block of exactly 896
 * bytes keeps DATA_AV set after its last byte, as the gateware does.
 */
void uci_reply_block_size(unsigned int n);

/** \brief  Keep the command "command busy" at least \a us microseconds of emulated time after the push (optional)
 *
 * As the real firmware does (test/latency.c measures it); work that takes longer on the host still takes longer.
 * Ignored when UltimateUCIRealTiming is off.
 */
void uci_reply_min_time_us(unsigned long us);

/* size limits of the transport (core_uci_architecture, "Queues") */
#define UCI_CMD_QUEUE_SIZE   0x380
#define UCI_DATA_QUEUE_SIZE  0x380
#define UCI_STAT_QUEUE_SIZE  0x100

/* host-side settings */

/** \brief  May programs connect to this address? (UltimateUCIAllow)
 *
 * \param[in]  ipv4  the address in host byte order (192.168.1.1 = $C0A80101)
 *
 * \return  1 allowed, 0 not
 */
int uci_host_allowed(uint32_t ipv4);

/** \brief  A copy of the UltimateUCIAllow list, for a host thread (the setting may change while it runs) */
typedef struct uci_allow_s {
    int count;                  /**< 0: anywhere */
    uint32_t net[16];           /**< network addresses, host byte order */
    uint32_t mask[16];          /**< their netmasks */
} uci_allow_t;

/** \brief  Copy the current UltimateUCIAllow list (on the emulator thread) */
void uci_allow_get(uci_allow_t *a);

/** \brief  uci_host_allowed() on a copy: safe in a host thread */
int uci_allow_match(const uci_allow_t *a, uint32_t ipv4);

#define UCI_IF_ONE        0     /**< one interface, the host's address */
#define UCI_IF_BOTH       1     /**< two (Ethernet, Wi-Fi), both with the host's address: a C64 Ultimate */
#define UCI_IF_WIFI_ONLY  2     /**< two; interface 0 (Ethernet) has no address: a Wi-Fi-only Ultimate */

/** \brief  The network interfaces to report (UltimateUCIInterfaces): UCI_IF_* */
int uci_interfaces(void);

#define UCI_FW_RELEASED   0     /**< released firmware: C64 Ultimate 1.2.1, Ultimate II+ 3.15a (default) */
#define UCI_FW_SOURCE     1     /**< the newer firmware development source */

/** \brief  Behave like released firmware? (UltimateUCIFirmware is UCI_FW_RELEASED, the default)
 *
 * Where released firmware - the C64 Ultimate's 1.2.1 and the Ultimate II+'s 3.15a, both checked on the machines and
 * alike - and the newer firmware source (github.com/GideonZ/1541ultimate) differ. The differences known:
 * - HTTP RAW and BODY_QUERY blocks: 1.2.1 896 bytes (DATA_AV stays set after a full block), current 895
 * - a C64 reset: 1.2.1 keeps the HTTP header/body handles (as documented), current frees them all
 * - percent-encoding in URL-encoded bodies: 1.2.1 upper-case hex (%7B), current lower case (%7b)
 *
 * \return  1 released firmware, 0 the source
 */
int uci_released_firmware(void);

/** \brief  Take as long as a real Ultimate to answer? (UltimateUCIRealTiming, default on)
 *
 * Measured answer times (uci_reply_min_time_us()) and the idle READ's 40 ms wait.
 */
int uci_real_timing(void);

/** \brief  The log of the device, for targets */
extern log_t uci_log;

/* targets */
extern const uci_target_t uci_target_dos1;
extern const uci_target_t uci_target_dos2;
extern const uci_target_t uci_target_net;
extern const uci_target_t uci_target_http;
extern const uci_target_t uci_target_control;

/** \brief  Host folder the DOS targets show as "/" (UltimateUCIDosRoot; empty: no file commands) */
const char *uci_dos_root(void);

#endif  /* VICE_ULTIMATE_UCI_TARGET_H */
