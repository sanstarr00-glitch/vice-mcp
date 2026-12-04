/*
 * ultimate_uci_net.c - Ultimate Command Interface: network target $03, on the host's TCP sockets.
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
 * Facts from network_target.rst (1541u-documentation), checked against a C64 Ultimate (firmware 1.2.1, test/probe.c),
 * and, where the probe did not reach, the firmware source (github.com/GideonZ/1541ultimate,
 * software/io/network/network_target.cc, Nov 2026, newer than 1.2.1). What neither settles is marked ASSUMPTION.
 * Every command of the target: $01 IDENTIFY, $02 GET_INTERFACE_COUNT, $04 GET_NETADDR, $05 GET_IPADDR,
 * $06 SET_IPADDR, $07 OPEN_TCP, $08 OPEN_UDP, $09 CLOSE_SOCKET, $10 READ_SOCKET, $11 WRITE_SOCKET.
 * Host sockets through ultimate_uci_sock.h (POSIX or Winsock).
 */

#include "vice.h"

/* (the whole target needs host sockets: VICE built with network support) */
#ifdef HAVE_NETWORK

#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "ultimate_uci_sock.h"

#include "log.h"
#include "machine.h"
#include "maincpu.h"
#include "ultimate_uci_target.h"

/* lwIP has 16 sockets (lwipopts.h MEMP_NUM_NETCONN); the firmware's own services hold the first ones, and the
   C64 got 2, 3, 4... (probe). So handles 2..15; when they are gone, socket() fails: "85,ERROR OPENING SOCKET" */
#define HANDLE_BASE      2
#define NET_MAX_SOCKETS  14

/* a connect to a host that does not answer: the C64 Ultimate 1.2.1 answers "11,ERROR ON CONNECT: 113" after 31.0 s
   (test/probe2.c, a LAN address with nothing on it, twice); 113 is ECONNABORTED in the firmware's newlib errno
   numbering (the observed 9, 11, 22, 104 match it). The host may give up sooner (an unreachable host, a cached
   failed ARP entry): the answer still comes no earlier than this after the push (with UltimateUCIRealTiming). */
#define NET_CONNECT_TIMEOUT_MS 31000
#define NET_US_CONNECT_UNREACHABLE 31000000UL

/* how long WRITE_SOCKET may wait for the host to take all the data (host milliseconds) */
#define NET_WRITE_TIMEOUT 2000

/* "A complete unfragmented IPv4 UDP datagram is the most this command can ever return" (network_target.h
   NET_MAX_SOCKET_READ): a longer READ answers "82,PARAMETER(S) OUT OF RANGE" */
#define NET_MAX_READ 1472

/* a READ waits up to 40 ms for data (SO_RCVTIMEO, network_target.cc open_socket) before "02,NO DATA: 11"; here in
   emulated time, so a program sees "command busy" for as long as on the real machine */
#define NET_READ_WAIT_MS 40

/* least answer times measured on a C64 Ultimate 1.2.1 to a server on the LAN (test/latency.c, proof/latency/;
   the minimum of 8, less the measurement's own ~0.16 ms). The quick commands need nothing extra. */
#define NET_US_OPEN      14500          /* OPEN_TCP: 14.6-36.9 ms */
#define NET_US_CLOSE       740          /* CLOSE: 0.9-1.3 ms */
#define NET_US_WRITE       580          /* WRITE of 2 bytes: 0.7-1.2 ms */
#define NET_US_READ        330          /* READ with data waiting: 0.5-1.2 ms */
#define NET_US_OPEN_UDP    580          /* OPEN_UDP: 0.74-1.32 ms (no packet is sent) */
#define NET_US_CLOSE_UDP   330          /* CLOSE of a UDP socket: 0.49-1.15 ms */

/* blocks of a READ answer: at most 895 bytes (CMD_MAX_REPLY_BLOCK: "a reply block must leave one byte unused") */
#define NET_BLOCK 895

static uci_sock_t sockets[NET_MAX_SOCKETS];  /* UCI_NO_SOCK when free (table_init) */
static int is_udp[NET_MAX_SOCKETS];          /* TCP and UDP sockets share the handles (C64 Ultimate: 2 and 3) */
static int table_ready = 0;

static void table_init(void)
{
    int i;
    if (!table_ready) {
        for (i = 0; i < NET_MAX_SOCKETS; i++) {
            sockets[i] = UCI_NO_SOCK;
        }
        uci_sock_init();
        table_ready = 1;
    }
}
/* a connection the peer reset: bit 0 = dead, bit 1 = a READ was told (104 once, then 128), bit 2 = a WRITE was told;
   reads and writes are told separately (C64 Ultimate 1.2.1, test/reset-test.c) */
static int was_reset[NET_MAX_SOCKETS];
static int connecting_slot = -1;        /* slot of a pending non-blocking connect */
static struct timespec connect_started;
static CLOCK connect_clk = 0;           /* when that OPEN was pushed (emulated time) */
static struct sockaddr_in connect_addr; /* its address, for connect_again() */
static int connect_resend = 0;          /* 1: the host does not resend the SYN itself (Windows) */
static int reading_slot = -1;           /* slot of a READ waiting for data */
static int writing_slot = -1;           /* slot of a WRITE whose data the host socket has not all taken yet */
static uint8_t writing_buf[UCI_CMD_QUEUE_SIZE];
static unsigned int writing_len = 0;
static unsigned int writing_sent = 0;
static struct timespec writing_started;
static unsigned int reading_want;
static CLOCK reading_until;

static void close_slot(int i)
{
    if (UCI_SOCK_OK(sockets[i])) {
        uci_sock_close(sockets[i]);
        sockets[i] = UCI_NO_SOCK;
    }
    was_reset[i] = 0;
    is_udp[i] = 0;
    if (connecting_slot == i) {
        connecting_slot = -1;
    }
    if (writing_slot == i) {
        writing_slot = -1;
    }
    if (reading_slot == i) {
        reading_slot = -1;
    }
}

static int ms_since(const struct timespec *t0)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int)((t.tv_sec - t0->tv_sec) * 1000 + (t.tv_nsec - t0->tv_nsec) / 1000000);
}

/* a connect failed with host error err: a refused one answers at once with 104 (ECONNRESET, as lwIP reports a
   refusal), anything else (unreachable, timed out) as the C64 Ultimate's timeout: 113, not before 31 s */
static void connect_failed(int err)
{
    if (err == ECONNREFUSED || err == ECONNRESET) {
        uci_reply_done("11,ERROR ON CONNECT: 104");
        return;
    }
    uci_reply_min_time_us(NET_US_CONNECT_UNREACHABLE);
    uci_reply_done("11,ERROR ON CONNECT: 113");
}

static void close_all(void)
{
    int i;

    table_init();
    for (i = 0; i < NET_MAX_SOCKETS; i++) {
        close_slot(i);
    }
}

/* socket handles given to the C64: slot + 2. The C64 Ultimate (firmware 1.2.1) gave 2, 3, 4 for three sockets
   opened at once and 2 again after closing them: the lowest free lwIP descriptor (test/probe.c, Nov 2026) */
static int handle_to_slot(uint8_t h)
{
    int i = (int)h - HANDLE_BASE;
    if (i < 0 || i >= NET_MAX_SOCKETS || !UCI_SOCK_OK(sockets[i]) || connecting_slot == i) {
        return -1;
    }
    return i;
}

/* the host's IPv4 address, netmask, gateway: ultimate_uci_sock.h */
#define host_ipv4(out) uci_local_ipv4(out)

static int read_now(int slot, unsigned int want);
typedef struct lookup_s lookup_t;
static lookup_t *lookup;
static void lookup_poll(void);

/* while the program waits in "command busy": a pending connect, or a READ waiting for data */
static void write_more(void);

/* Windows: the pending connect's SYN went unanswered and Winsock's own resends are off (uci_sock_no_syn_resend):
   start it again on a new socket, as lwIP resends its SYN until the 31 s timeout */
static void connect_again(void)
{
    int slot = connecting_slot;
    int err = 0;
    uci_sock_t fd = socket(AF_INET, SOCK_STREAM, 0);

    uci_sock_close(sockets[slot]);
    sockets[slot] = fd;
    if (!UCI_SOCK_OK(fd)) {
        close_slot(slot);
        connect_failed(ETIMEDOUT);
        return;
    }
    uci_sock_setup(fd, 1);
    connect_resend = uci_sock_no_syn_resend(fd);
    if (uci_connect_nb(fd, (const struct sockaddr *)&connect_addr, sizeof(connect_addr), &err) < 0) {
        log_message(uci_log, "UCI: connect failed: %s", strerror(err));
        close_slot(slot);
        connect_failed(err);
    }
}

static void net_poll(void)
{
    struct pollfd pfd;
    uci_sock_t fd;
    int err = 0;

    if (lookup) {
        lookup_poll();
        return;
    }
    if (writing_slot >= 0) {
        write_more();
        return;
    }
    if (reading_slot >= 0) {
        int slot = reading_slot;
        if (read_now(slot, reading_want)) {
            reading_slot = -1;
        } else if (maincpu_clk >= reading_until) {
            /* nothing came: lwIP's read timed out (EAGAIN) */
            reading_slot = -1;
            uci_reply_byte(0xff);
            uci_reply_byte(0xff);
            uci_reply_done("02,NO DATA: 11");
        }
        return;
    }
    if (connecting_slot < 0) {
        return;
    }
    fd = sockets[connecting_slot];
    pfd.fd = fd;
    pfd.events = POLLOUT;
    pfd.revents = 0;
    if (uci_poll(&pfd, 1, 0) > 0) {
        err = uci_sock_pending_error(fd);
        if (err == 0) {
            int slot = connecting_slot;
            connecting_slot = -1;
            log_message(uci_log, "UCI: socket %d connected", slot + HANDLE_BASE);
            uci_reply_byte((uint8_t)(slot + HANDLE_BASE));
            uci_reply_done("00,OK");
        } else if (connect_resend && err == ETIMEDOUT && ms_since(&connect_started) < NET_CONNECT_TIMEOUT_MS) {
            connect_again();                    /* (an unanswered SYN, Windows) */
        } else {
            log_message(uci_log, "UCI: connect failed: %s", strerror(err));
            close_slot(connecting_slot);
            connect_failed(err);
        }
    } else if (ms_since(&connect_started) > NET_CONNECT_TIMEOUT_MS
               || (uci_real_timing()
                   && maincpu_clk >= connect_clk
                                     + (CLOCK)machine_get_cycles_per_second() * (NET_CONNECT_TIMEOUT_MS / 1000))) {
        /* the firmware gives up after 31 s of the C64's time (and the host after 31 s of its own) */
        log_message(uci_log, "UCI: connect timed out");
        close_slot(connecting_slot);
        connect_failed(ETIMEDOUT);
    }
}

/* ------------------------------------------------------------------------- */
/* OPEN_TCP, OPEN_UDP: the name lookup runs in a thread (getaddrinfo can take seconds on a slow DNS, and must not
   stop the emulator); a literal IPv4 address needs none. The job is on the heap: when the program aborts (or resets)
   during a lookup that cannot be interrupted, the thread is left to finish and frees the job itself. */

struct lookup_s {
    pthread_t thread;
    pthread_mutex_t lock;
    int done;
    int abandoned;
    int ok;
    int type;                           /* SOCK_STREAM (OPEN_TCP) or SOCK_DGRAM (OPEN_UDP) */
    char host[256];
    char port[8];
    struct sockaddr_in addr;
};

static lookup_t *lookup = NULL;         /* the lookup of the OPEN_TCP or OPEN_UDP in progress */

static void *lookup_thread(void *arg)
{
    lookup_t *l = arg;
    struct addrinfo hints;
    struct addrinfo *res = NULL;
    int ok;
    int abandoned;

    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_INET;          /* the Ultimate has an IPv4 stack */
    hints.ai_socktype = l->type;
    ok = getaddrinfo(l->host, l->port, &hints, &res) == 0 && res != NULL;
    pthread_mutex_lock(&l->lock);
    l->ok = ok;
    if (ok) {
        memcpy(&l->addr, res->ai_addr, sizeof(l->addr));
    }
    l->done = 1;
    abandoned = l->abandoned;
    pthread_mutex_unlock(&l->lock);
    if (res) {
        freeaddrinfo(res);
    }
    if (abandoned) {
        pthread_mutex_destroy(&l->lock);
        free(l);
    }
    return NULL;
}

static void lookup_drop(void)
{
    int done;
    if (!lookup) {
        return;
    }
    pthread_mutex_lock(&lookup->lock);
    done = lookup->done;
    lookup->abandoned = !done;
    pthread_mutex_unlock(&lookup->lock);
    if (done) {
        pthread_join(lookup->thread, NULL);
        pthread_mutex_destroy(&lookup->lock);
        free(lookup);
    } else {
        pthread_detach(lookup->thread);     /* it frees the job when getaddrinfo returns */
    }
    lookup = NULL;
}

/* a UDP socket "connected" to addr (lwIP's connect only sets the peer: no packet, no wait). On a C64 Ultimate 1.2.1
   (test/probe4.c): OPEN_UDP answers the handle at once, also for a LAN address where nothing answers and for the
   broadcast addresses (255.255.255.255 and the LAN's); a WRITE there is sent, the answers never reach the socket
   (it takes datagrams from its peer only, as here) */
static void open_udp(const char *host, uci_sock_t fd, int slot, const struct sockaddr_in *addr)
{
    int err = 0;

    uci_sock_setup(fd, 0);
    uci_sock_broadcast(fd);
    if (uci_connect_nb(fd, (const struct sockaddr *)addr, sizeof(*addr), &err) != 0) {
        /* ASSUMPTION: lwIP's connect of a UDP socket does not fail; the host's can (no route): an error at once */
        log_message(uci_log, "UCI: UDP socket to %s failed: %s", host, strerror(err));
        uci_sock_close(fd);
        uci_reply_done("11,ERROR ON CONNECT: 113");
        return;
    }
    sockets[slot] = fd;
    is_udp[slot] = 1;
    log_message(uci_log, "UCI: UDP socket %d to %s port %u", slot + HANDLE_BASE, host, ntohs(addr->sin_port));
    uci_reply_byte((uint8_t)(slot + HANDLE_BASE));
    uci_reply_done("00,OK");
}

/* the address is known: check the allowlist, take a socket, start the non-blocking connect (TCP) or set the
   peer (UDP) */
static void open_connect(const char *host, const struct sockaddr_in *addr, int type)
{
    int slot;
    int rc;
    int err = 0;
    uci_sock_t fd;
    unsigned int port = ntohs(addr->sin_port);

    if (!uci_host_allowed(ntohl(addr->sin_addr.s_addr))) {
        log_message(uci_log, "UCI: connect to %s port %u refused: not in UltimateUCIAllow", host, port);
        uci_reply_done("11,ERROR ON CONNECT: 104");     /* as if the host refused (UDP too) */
        return;
    }
    for (slot = 0; slot < NET_MAX_SOCKETS && UCI_SOCK_OK(sockets[slot]); slot++) {
    }
    if (slot == NET_MAX_SOCKETS) {
        uci_reply_done("85,ERROR OPENING SOCKET");
        return;
    }
    fd = socket(AF_INET, type, 0);
    if (!UCI_SOCK_OK(fd)) {
        uci_reply_done("85,ERROR OPENING SOCKET");
        return;
    }
    if (type == SOCK_DGRAM) {
        open_udp(host, fd, slot, addr);
        return;
    }
    uci_sock_setup(fd, 1);
    connect_resend = uci_sock_no_syn_resend(fd);
    connect_addr = *addr;
    log_message(uci_log, "UCI: connecting to %s port %u", host, port);
    rc = uci_connect_nb(fd, (const struct sockaddr *)addr, sizeof(*addr), &err);
    sockets[slot] = fd;
    if (rc < 0) {
        log_message(uci_log, "UCI: connect failed: %s", strerror(err));
        close_slot(slot);
        connect_failed(err);
        return;
    }
    /* finished (or not) by net_poll() while the program waits in "command busy" */
    connecting_slot = slot;
    clock_gettime(CLOCK_MONOTONIC, &connect_started);
    connect_clk = maincpu_clk;
    net_poll();
}

/* a lookup in progress: when it is done, go on with the connect */
static void lookup_poll(void)
{
    lookup_t *l = lookup;
    int done;
    int type;
    char host[256];
    struct sockaddr_in addr;

    pthread_mutex_lock(&l->lock);
    done = l->done;
    pthread_mutex_unlock(&l->lock);
    if (!done) {
        return;
    }
    pthread_join(l->thread, NULL);
    lookup = NULL;
    strcpy(host, l->host);
    addr = l->addr;
    type = l->type;
    if (!l->ok) {
        pthread_mutex_destroy(&l->lock);
        free(l);
        log_message(uci_log, "UCI: cannot resolve '%s'", host);
        uci_reply_done("84,UNRESOLVED HOST");
        return;
    }
    pthread_mutex_destroy(&l->lock);
    free(l);
    open_connect(host, &addr, type);
}

static void net_open(const uint8_t *c, unsigned int n, int type)
{
    /* NET_CMD_OPEN_TCP / NET_CMD_OPEN_UDP: $03 $07 / $08 <PORT_LSB> <PORT_MSB> <HOSTNAME/IP_STRING>, the name
       null-terminated; reply one byte, the socket handle; "84,UNRESOLVED HOST" if the lookup fails; under 5 bytes
       "81,INVALID PARAMS" (C64 Ultimate 1.2.1, both) */
    char host[256];
    unsigned int i;
    unsigned int hl = 0;
    unsigned int port;
    struct sockaddr_in addr;
    lookup_t *l;

    if (n < 5) {
        uci_reply_done("81,INVALID PARAMS");
        return;
    }
    for (i = 4; i < n && c[i] != 0 && hl < sizeof(host) - 1; i++) {
        host[hl++] = (char)c[i];
    }
    host[hl] = 0;
    port = (unsigned int)(c[2] | (c[3] << 8));
    uci_reply_min_time_us(type == SOCK_DGRAM ? NET_US_OPEN_UDP : NET_US_OPEN);

    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons((uint16_t)port);
    if (inet_pton(AF_INET, host, &addr.sin_addr) == 1) {
        open_connect(host, &addr, type);        /* a literal address: no lookup */
        return;
    }
    l = calloc(1, sizeof(*l));
    if (!l) {
        uci_reply_done("84,UNRESOLVED HOST");
        return;
    }
    pthread_mutex_init(&l->lock, NULL);
    strcpy(l->host, host);
    l->type = type;
    snprintf(l->port, sizeof(l->port), "%u", port);
    if (pthread_create(&l->thread, NULL, lookup_thread, l) != 0) {
        pthread_mutex_destroy(&l->lock);
        free(l);
        uci_reply_done("84,UNRESOLVED HOST");
        return;
    }
    lookup = l;                                 /* net_poll() takes it from here */
}

/* a READ on a UDP socket: one datagram. C64 Ultimate 1.2.1 and Ultimate II+ 3.15a (test/probe4.c):
   - the count is what was copied; a datagram longer than asked for answers "04,DATAGRAM TRUNCATED: <its length>",
     and the rest of it is gone (the next READ gets the next datagram)
   - a datagram of more than 1472 bytes (fragmented) never arrives: lwIP does not reassemble (IP_REASSEMBLY 0)
   - an empty datagram: count 0, "01,CONNECTION CLOSED BY HOST", and the socket is gone (later commands: EBADF);
     the newer source keeps it open and answers count 0, "00,OK" (UltimateUCIFirmware 1)
   - ICMP errors (a closed port) are not reported: the READ just finds nothing */
static int read_udp(int slot, unsigned int want)
{
    static uint8_t buf[65536];
    int got;
    int err;

    for (;;) {
        got = uci_recv(sockets[slot], buf, sizeof(buf));
        err = got < 0 ? uci_sock_errno() : 0;
        if (got > NET_MAX_READ) {
            continue;                           /* as a fragmented datagram on the Ultimate: dropped */
        }
        if (got < 0 && (err == ECONNREFUSED || err == ECONNRESET)) {
            continue;                           /* an ICMP error the host reports: lwIP does not */
        }
        break;
    }
    if (got < 0) {
        return 0;                               /* nothing waiting (EAGAIN), or an error lwIP would not see */
    }
    if (got == 0 && uci_released_firmware()) {
        log_message(uci_log, "UCI: socket %d: empty datagram, closed (as firmware 1.2.1)", slot + HANDLE_BASE);
        uci_reply_byte(0);
        uci_reply_byte(0);
        uci_reply_done("01,CONNECTION CLOSED BY HOST");
        close_slot(slot);
        return 1;
    }
    uci_reply_min_time_us(NET_US_READ);
    uci_reply_block_size(NET_BLOCK);
    if ((unsigned int)got > want) {
        char st[40];
        snprintf(st, sizeof(st), "04,DATAGRAM TRUNCATED: %d", got);
        uci_reply_byte((uint8_t)(want & 0xff));
        uci_reply_byte((uint8_t)(want >> 8));
        uci_reply_bytes(buf, want);
        uci_reply_done(st);
        return 1;
    }
    uci_reply_byte((uint8_t)(got & 0xff));
    uci_reply_byte((uint8_t)(got >> 8));
    uci_reply_bytes(buf, (unsigned int)got);
    uci_reply_done("00,OK");
    return 1;
}

/* try to answer a READ now: 1 when the reply is done (data, or the connection closed), 0 when nothing is waiting */
static int read_now(int slot, unsigned int want)
{
    static uint8_t buf[NET_MAX_READ];
    int got;
    int err;

    if (is_udp[slot]) {
        return read_udp(slot, want);
    }
    got = (was_reset[slot] & 1) ? -1 : uci_recv(sockets[slot], buf, want);
    err = got < 0 ? uci_sock_errno() : 0;
    if (got > 0) {
        uci_reply_min_time_us(NET_US_READ);
        /* the count is the whole answer's; blocks of at most 895 bytes, the status with the last one
           (network_target.cc start_read_reply) */
        uci_reply_block_size(NET_BLOCK);
        uci_reply_byte((uint8_t)(got & 0xff));
        uci_reply_byte((uint8_t)(got >> 8));
        uci_reply_bytes(buf, (unsigned int)got);
        uci_reply_done("00,OK");
        return 1;
    }
    if (got < 0 && (err == EAGAIN || err == EWOULDBLOCK || err == EINTR) && !(was_reset[slot] & 1)) {
        return 0;
    }
    if (got < 0 || (was_reset[slot] & 1)) {
        /* a connection the peer reset: the firmware keeps the socket and reports lwIP's errno, 104 (ECONNRESET)
           once, then 128 (ENOTCONN, newlib numbering), until the program closes it (C64 Ultimate 1.2.1,
           test/reset-test.c) */
        log_message(uci_log, "UCI: socket %d: connection reset", slot + HANDLE_BASE);
        uci_reply_byte(0xff);
        uci_reply_byte(0xff);
        uci_reply_done((was_reset[slot] & 2) ? "02,NO DATA: 128" : "02,NO DATA: 104");
        was_reset[slot] |= 3;
        return 1;
    }
    log_message(uci_log, "UCI: socket %d closed by host (%s)", slot + HANDLE_BASE, "EOF");
    uci_reply_byte(0);
    uci_reply_byte(0);
    uci_reply_done("01,CONNECTION CLOSED BY HOST");
    /* the firmware then frees the socket: later reads say "02,NO DATA: 9", a CLOSE "12,ERROR ON CLOSE: 9" */
    close_slot(slot);
    return 1;
}

static void net_read(const uint8_t *c, unsigned int n)
{
    /* NET_CMD_READ_SOCKET: $03 $10 <SOCKET> <LEN_LSB> <LEN_MSB>; the data starts with a 2-byte count, LSB first,
       then the bytes; "01,CONNECTION CLOSED BY HOST" when the remote side closed */
    unsigned int want;
    int slot;

    if (n != 5) {
        uci_reply_done("81,INVALID PARAMS");
        return;
    }
    want = c[3] | (c[4] << 8);
    if (want > NET_MAX_READ) {
        uci_reply_done("82,PARAMETER(S) OUT OF RANGE");
        return;
    }
    /* C64 Ultimate 1.2.1 (test/probe.c): the number after "NO DATA" is the errno of lwIP's read (11 EAGAIN,
       22 EINVAL, 9 EBADF), with a count of $FFFF */
    slot = handle_to_slot(c[2]);
    if (slot < 0 || want == 0) {
        uci_reply_byte(0xff);
        uci_reply_byte(0xff);
        uci_reply_done(slot < 0 ? "02,NO DATA: 9" : "02,NO DATA: 22");
        return;
    }
    if (was_reset[slot] & 1) {
        read_now(slot, want);                   /* (answers 128 without touching the host socket) */
        return;
    }
    if (!read_now(slot, want)) {
        if (!uci_real_timing()) {
            uci_reply_byte(0xff);               /* fast mode: no 40 ms wait */
            uci_reply_byte(0xff);
            uci_reply_done("02,NO DATA: 11");
            return;
        }
        /* wait up to 40 ms of emulated time for data (net_poll) */
        reading_slot = slot;
        reading_want = want;
        reading_until = maincpu_clk + (CLOCK)machine_get_cycles_per_second() * NET_READ_WAIT_MS / 1000;
    }
}

/* go on with a WRITE: send what the host socket takes now; answer when all is sent, the socket failed, or
   NET_WRITE_TIMEOUT has passed */
static void write_more(void)
{
    int slot = writing_slot;
    int failed = 0;

    while (writing_sent < writing_len) {
        int r = uci_send(sockets[slot], writing_buf + writing_sent, writing_len - writing_sent);
        int err = r < 0 ? uci_sock_errno() : 0;
        if (r > 0) {
            writing_sent += (unsigned int)r;
        } else if (r < 0 && (err == EAGAIN || err == EWOULDBLOCK || err == EINTR)) {
            if (ms_since(&writing_started) < NET_WRITE_TIMEOUT) {
                return;                         /* more when net_poll() comes again */
            }
            failed = 1;
            break;
        } else {
            failed = 1;
            break;
        }
    }
    writing_slot = -1;
    if (failed) {
        /* "A partial send that ends in an error is an error": count -1 and the errno (network_target.cc
           write_socket); 104 (ECONNRESET) for a connection the peer reset, as the C64 Ultimate 1.2.1 answered */
        log_message(uci_log, "UCI: write on socket %d failed after %u of %u bytes", slot + HANDLE_BASE,
                    writing_sent, writing_len);
        uci_reply_byte(0xff);
        uci_reply_byte(0xff);
        uci_reply_done("12,SEND ERROR: 104");   /* ECONNRESET, once; then 128 (C64 Ultimate 1.2.1) */
        was_reset[slot] |= 5;
    } else {
        uci_reply_byte((uint8_t)(writing_sent & 0xff));
        uci_reply_byte((uint8_t)(writing_sent >> 8));
        uci_reply_done("00,OK");
    }
}

static void net_write(const uint8_t *c, unsigned int n)
{
    /* NET_CMD_WRITE_SOCKET: $03 $11 <SOCKET> <DATA...>, the command length gives the payload size; reply a
       2-byte count of bytes sent, LSB first */
    unsigned int len;
    int slot;

    if (n < 3) {
        uci_reply_done("81,INVALID PARAMS");
        return;
    }
    slot = handle_to_slot(c[2]);
    if (slot < 0) {
        uci_reply_byte(0xff);                           /* C64 Ultimate 1.2.1: count -1, errno EBADF */
        uci_reply_byte(0xff);
        uci_reply_done("12,SEND ERROR: 9");
        return;
    }
    len = n - 3;
    uci_reply_min_time_us(NET_US_WRITE);
    if (is_udp[slot]) {
        /* one datagram, also an empty one (C64 Ultimate 1.2.1 sends it: test/probe4.c). lwIP reports no delivery
           errors: a WRITE to a dead host or a closed port answers the count and "00,OK"; so does this one, whatever
           the host's send says (a datagram it could not send is lost, as on a network) */
        int r = uci_send(sockets[slot], c + 3, len);
        if (r < 0 && (uci_sock_errno() == ECONNREFUSED || uci_sock_errno() == ECONNRESET)) {
            r = uci_send(sockets[slot], c + 3, len);    /* (that was an earlier datagram's ICMP error) */
        }
        if (r < 0) {
            log_message(uci_log, "UCI: UDP socket %d: datagram of %u bytes not sent (%s)", slot + HANDLE_BASE, len,
                        strerror(uci_sock_errno()));
        }
        uci_reply_byte((uint8_t)(len & 0xff));
        uci_reply_byte((uint8_t)(len >> 8));
        uci_reply_done("00,OK");
        return;
    }
    if (was_reset[slot] & 1) {
        uci_reply_byte(0xff);                   /* reset before: 104 for the first WRITE told, then ENOTCONN */
        uci_reply_byte(0xff);
        uci_reply_done((was_reset[slot] & 4) ? "12,SEND ERROR: 128" : "12,SEND ERROR: 104");
        was_reset[slot] |= 5;
        return;
    }
    /* ASSUMPTION: the firmware sends the whole block before answering (programs such as geoChat 128 do not
       check the count). What the host socket does not take at once is sent from net_poll() while the program
       waits in "command busy" (up to NET_WRITE_TIMEOUT), so the emulator never waits for the host */
    memcpy(writing_buf, c + 3, len);
    writing_len = len;
    writing_sent = 0;
    writing_slot = slot;
    clock_gettime(CLOCK_MONOTONIC, &writing_started);
    write_more();
}

/* SET_IPADDR: the address an interface reports from then on. The firmware sets it on its own network interface (lwIP
   netif_set_addr, not saved, until a restart); here the host's network is not touched: GET_IPADDR answers the set
   address, connections still go out from the host's own */
static uint8_t set_addr[2][12];
static int set_addr_valid[2];

static void net_command(const uint8_t *c, unsigned int n)
{
    uint8_t ip[12];

    table_init();
    if (n < 2) {
        uci_reply_done("81,INVALID PARAMS");
        return;
    }
    switch (c[1]) {
        case 0x01:  /* NET_CMD_IDENTIFY */
            uci_reply_string("ULTIMATE-II NETWORK INTERFACE V1.0");
            uci_reply_done("00,OK");
            break;
        /* interfaces: one, or two like the C64 Ultimate (Ethernet = 0, Wi-Fi = 1; GET_INTERFACE_COUNT 2 there), or
           a Wi-Fi-only Ultimate whose interface 0 reports 0.0.0.0 (ultimateii-dos-lib PR #63); UltimateUCIInterfaces.
           Out of range: "82,PARAMETER(S) OUT OF RANGE" for both commands (C64 Ultimate 1.2.1) */
        case 0x02:  /* NET_CMD_GET_INTERFACE_COUNT: one byte */
            uci_reply_byte(uci_interfaces() == UCI_IF_ONE ? 1 : 2);
            uci_reply_done("00,OK");
            break;
        case 0x04:  /* NET_CMD_GET_NETADDR: $03 $04 <IF>, 6 bytes MAC */
            if (n != 3) {
                uci_reply_done("81,INVALID PARAMS");
            } else if (c[2] >= (uci_interfaces() == UCI_IF_ONE ? 1 : 2)) {
                uci_reply_done("82,PARAMETER(S) OUT OF RANGE");
            } else {
                uint8_t mac[6] = { 0x02, 0x00, 0x00, 0x00, 0x15, 0x41 };   /* locally administered */
                mac[3] = c[2];
                uci_reply_bytes(mac, 6);
                uci_reply_done("00,OK");
            }
            break;
        case 0x05:  /* NET_CMD_GET_IPADDR: $03 $05 <IF>, 12 bytes address, netmask, gateway */
            if (n != 3) {
                uci_reply_done("81,INVALID PARAMS");
            } else if (c[2] >= (uci_interfaces() == UCI_IF_ONE ? 1 : 2)) {
                uci_reply_done("82,PARAMETER(S) OUT OF RANGE");
            } else {
                if (set_addr_valid[c[2]]) {
                    memcpy(ip, set_addr[c[2]], sizeof(ip));
                } else if (uci_interfaces() == UCI_IF_WIFI_ONLY && c[2] == 0) {
                    memset(ip, 0, sizeof(ip));          /* no cable: no address */
                } else {
                    host_ipv4(ip);
                }
                uci_reply_bytes(ip, 12);
                uci_reply_done("00,OK");
            }
            break;
        case 0x06:  /* NET_CMD_SET_IPADDR: $03 $06 <IF> <12 bytes address, netmask, gateway>; no data, "00,OK".
                       Not 15 bytes: "81,INVALID PARAMS"; an interface out of range: "82,PARAMETER(S) OUT OF RANGE"
                       (C64 Ultimate 1.2.1, test/probe4.c) */
            if (n != 15) {
                uci_reply_done("81,INVALID PARAMS");
            } else if (c[2] >= (uci_interfaces() == UCI_IF_ONE ? 1 : 2)) {
                uci_reply_done("82,PARAMETER(S) OUT OF RANGE");
            } else {
                memcpy(set_addr[c[2]], c + 3, 12);
                set_addr_valid[c[2]] = 1;
                log_message(uci_log, "UCI: interface %u now reports %u.%u.%u.%u (the host's network is unchanged)",
                            c[2], c[3], c[4], c[5], c[6]);
                uci_reply_done("00,OK");
            }
            break;
        case 0x07:
            net_open(c, n, SOCK_STREAM);
            break;
        case 0x08:
            net_open(c, n, SOCK_DGRAM);
            break;
        case 0x09:  /* NET_CMD_CLOSE_SOCKET: $03 $09 <SOCKET>, "00,OK"; a closed or unknown handle:
                       "12,ERROR ON CLOSE: 9" (C64 Ultimate 1.2.1) */
            if (n != 3) {
                uci_reply_done("81,INVALID PARAMS");
                break;
            }
            {
                int i = (int)c[2] - HANDLE_BASE;
                if (i >= 0 && i < NET_MAX_SOCKETS && UCI_SOCK_OK(sockets[i])) {
                    uci_reply_min_time_us(is_udp[i] ? NET_US_CLOSE_UDP : NET_US_CLOSE);
                    log_message(uci_log, "UCI: socket %d closed", i + HANDLE_BASE);
                    close_slot(i);
                    uci_reply_done("00,OK");
                } else {
                    uci_reply_done("12,ERROR ON CLOSE: 9");
                }
            }
            break;
        case 0x10:
            net_read(c, n);
            break;
        case 0x11:
            net_write(c, n);
            break;
        default:
            uci_reply_done("21,UNKNOWN COMMAND");      /* also SET_INTERFACE ($03), commented out in the firmware */
            break;
    }
}

/* is the pending connect done? 1 connected, -1 failed, 0 still waiting */
static int connect_state(void)
{
    struct pollfd pfd;
    pfd.fd = sockets[connecting_slot];
    pfd.events = POLLOUT;
    pfd.revents = 0;
    if (uci_poll(&pfd, 1, 0) <= 0) {
        return 0;
    }
    return uci_sock_pending_error(sockets[connecting_slot]) == 0 ? 1 : -1;
}

/* ABORT of a connect, on a C64 Ultimate 1.2.1 (test/probe3.c): ABORT_P stays on until the firmware's connect is
   over, at least 53 ms (a connect to a host that answers), at most its timeout (~31 s after the OPEN, where nothing
   answers). Asked at the ABORT (53 ms), then each time that is up: 1 ms more while the connect still waits. */
static int abort_asked = 0;

static unsigned long net_abort_us(void)
{
    if (connecting_slot < 0) {
        return 0;
    }
    if (!abort_asked) {
        abort_asked = 1;
        return 53000;
    }
    if (connect_state() == 0
        && maincpu_clk < connect_clk + (CLOCK)machine_get_cycles_per_second() * (NET_CONNECT_TIMEOUT_MS / 1000)) {
        return 1000;
    }
    return 0;
}

/* a connect in progress: dropped (network_target.cc cancel_job closes its socket); but on a C64 Ultimate 1.2.1 a
   connect that completed stays open, unknown to the program: the next OPEN gets the next handle (test/probe3.c).
   A waiting READ ends. */
static void net_abort(void)
{
    abort_asked = 0;
    lookup_drop();
    if (connecting_slot >= 0) {
        if (uci_released_firmware() && connect_state() == 1) {
            log_message(uci_log, "UCI: aborted connect left open as socket %d (as firmware 1.2.1)",
                        connecting_slot + HANDLE_BASE);
            connecting_slot = -1;
        } else {
            close_slot(connecting_slot);
        }
    }
    reading_slot = -1;
    writing_slot = -1;
}

/* a C64 reset closes the program's sockets: after one, the next OPEN gets handle 2 again and the old handle answers
   EBADF (C64 Ultimate 1.2.1, test/sockreset.c, 2026-11-23) */
static void net_reset(void)
{
    lookup_drop();
    close_all();
}

const uci_target_t uci_target_net = {
    0x03, "network", net_command, net_poll, net_abort, net_reset, net_reset, net_abort_us
};

#endif  /* HAVE_NETWORK */
