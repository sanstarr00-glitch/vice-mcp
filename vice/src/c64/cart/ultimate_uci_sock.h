/*
 * ultimate_uci_sock.h - the host sockets the Ultimate Command Interface's network and HTTP targets use:
 * POSIX sockets, or Winsock on Windows.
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
 * Only what the targets need: non-blocking TCP and UDP sockets, poll, the last error as a POSIX errno value, and the
 * host's own IPv4 address. Errors are always returned as POSIX values (EWOULDBLOCK, EINPROGRESS, ECONNRESET, ...),
 * so the targets test one set of names on every host.
 */

#ifndef VICE_ULTIMATE_UCI_SOCK_H
#define VICE_ULTIMATE_UCI_SOCK_H

#include <errno.h>
#include <string.h>

/* The platform test is needed here: Winsock differs from POSIX sockets in its types, its close and poll calls, and
   its error codes. VICE's own socket layer (src/socket.h, arch/shared/socketdrv) has no non-blocking connect, no
   poll over many sockets with a timeout, and does not give the error codes the Ultimate reports (104, 111, 113, ...),
   so the targets use these few functions instead. (Include this after vice.h.) */
#ifdef WINDOWS_COMPILE

/* WSAPoll and inet_pton need Vista or later (VICE's GTK3 port needs Windows 7 anyway) */
#ifndef _WIN32_WINNT
#define _WIN32_WINNT 0x0600
#elif _WIN32_WINNT < 0x0600
#error "the Ultimate Command Interface's sockets need _WIN32_WINNT 0x0600 (Vista) or later"
#endif

#include <winsock2.h>
#include <ws2tcpip.h>
#include <mstcpip.h>

typedef SOCKET uci_sock_t;
#define UCI_NO_SOCK INVALID_SOCKET

static inline void uci_sock_init(void)
{
    static int done = 0;
    WSADATA wsa;
    if (!done && WSAStartup(MAKEWORD(2, 2), &wsa) == 0) {
        done = 1;
    }
}

/* the last socket error as a POSIX errno value */
static inline int uci_sock_errno(void)
{
    switch (WSAGetLastError()) {
        case WSAEWOULDBLOCK:   return EWOULDBLOCK;
        case WSAEINPROGRESS:   return EINPROGRESS;
        case WSAEINTR:         return EINTR;
        case WSAECONNRESET:    return ECONNRESET;
        case WSAECONNABORTED:  return ECONNABORTED;
        case WSAECONNREFUSED:  return ECONNREFUSED;
        case WSAETIMEDOUT:     return ETIMEDOUT;
        case WSAEHOSTUNREACH:  return EHOSTUNREACH;
        case WSAEHOSTDOWN:     return EHOSTUNREACH;
        case WSAENETUNREACH:   return ENETUNREACH;
        case WSAENOTCONN:      return ENOTCONN;
        case WSAESHUTDOWN:     return EPIPE;
        default:               return EIO;
    }
}

static inline void uci_sock_close(uci_sock_t s)
{
    closesocket(s);
}

static inline int uci_poll(struct pollfd *p, unsigned int n, int ms)
{
    return WSAPoll(p, (ULONG)n, ms);
}

static inline void uci_sock_setup(uci_sock_t s, int nodelay)
{
    u_long nb = 1;
    BOOL one = TRUE;
    ioctlsocket(s, FIONBIO, &nb);
    if (nodelay) {
        setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (const char *)&one, sizeof(one));
    }
}

/* Winsock sends a connect's SYN again even when the host answered it with a reset (a refusal), so a refused connect
   takes about 2 s on Windows, where the Ultimate (lwIP) and other hosts report it at once. Turn the resends off for
   this socket; the caller then resends itself after an unanswered SYN (uci_sock_no_syn_resend returns 1). Needs
   Windows 8 or later; 0 when that is not available. */
static inline int uci_sock_no_syn_resend(uci_sock_t s)
{
#ifdef SIO_TCP_INITIAL_RTO
    TCP_INITIAL_RTO_PARAMETERS p;
    DWORD n = 0;
    p.Rtt = TCP_INITIAL_RTO_UNSPECIFIED_RTT;
    p.MaxSynRetransmissions = TCP_INITIAL_RTO_NO_SYN_RETRANSMISSIONS;
    return WSAIoctl(s, SIO_TCP_INITIAL_RTO, &p, sizeof(p), NULL, 0, &n, NULL, NULL) == 0;
#else
    (void)s;
    return 0;
#endif
}

/* let a UDP socket send to a broadcast address (lwIP allows it without asking) */
static inline void uci_sock_broadcast(uci_sock_t s)
{
    BOOL one = TRUE;
    setsockopt(s, SOL_SOCKET, SO_BROADCAST, (const char *)&one, sizeof(one));
}

static inline int uci_send(uci_sock_t s, const void *p, size_t n)
{
    return send(s, (const char *)p, (int)n, 0);
}

static inline int uci_recv(uci_sock_t s, void *p, size_t n)
{
    return recv(s, (char *)p, (int)n, 0);
}

static inline int uci_sock_pending_error(uci_sock_t s)
{
    int err = 0;
    int len = sizeof(err);
    if (getsockopt(s, SOL_SOCKET, SO_ERROR, (char *)&err, &len) != 0) {
        return uci_sock_errno();
    }
    switch (err) {                              /* (a Winsock code) */
        case 0:               return 0;
        case WSAECONNREFUSED: return ECONNREFUSED;
        case WSAETIMEDOUT:    return ETIMEDOUT;
        case WSAEHOSTUNREACH: return EHOSTUNREACH;
        case WSAEHOSTDOWN:    return EHOSTUNREACH;
        case WSAENETUNREACH:  return ENETUNREACH;
        default:              return EIO;
    }
}

/* start a non-blocking connect: 0 connected, 1 in progress, -1 failed (errno value in *err) */
static inline int uci_connect_nb(uci_sock_t s, const struct sockaddr *a, int len, int *err)
{
    if (connect(s, a, len) == 0) {
        return 0;
    }
    *err = uci_sock_errno();
    return (*err == EWOULDBLOCK || *err == EINPROGRESS) ? 1 : -1;
}

/* the host's IPv4 address, netmask, gateway (12 bytes). Windows: the address the default route would use, from a
   UDP socket "connected" to a documentation address (no packet is sent); netmask 255.255.255.0 and gateway x.x.x.1
   assumed. 127.0.0.1 if there is none. */
static inline void uci_local_ipv4(unsigned char out[12])
{
    SOCKET s;
    struct sockaddr_in a;
    struct sockaddr_in me;
    int len = sizeof(me);

    memset(out, 0, 12);
    out[0] = 127; out[3] = 1; out[4] = 255;
    uci_sock_init();
    s = socket(AF_INET, SOCK_DGRAM, 0);
    if (s == INVALID_SOCKET) {
        return;
    }
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_port = htons(9);
    inet_pton(AF_INET, "192.0.2.1", &a.sin_addr);
    if (connect(s, (struct sockaddr *)&a, sizeof(a)) == 0 && getsockname(s, (struct sockaddr *)&me, &len) == 0) {
        memcpy(out, &me.sin_addr, 4);
        out[4] = 255; out[5] = 255; out[6] = 255; out[7] = 0;
        out[8] = out[0]; out[9] = out[1]; out[10] = out[2]; out[11] = 1;
    }
    closesocket(s);
}

#else   /* POSIX: UNIX_COMPILE, BEOS_COMPILE */

#include <fcntl.h>
#include <unistd.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <poll.h>

typedef int uci_sock_t;
#define UCI_NO_SOCK (-1)

static inline void uci_sock_init(void)
{
}

static inline int uci_sock_errno(void)
{
    return errno;
}

static inline void uci_sock_close(uci_sock_t s)
{
    close(s);
}

static inline int uci_poll(struct pollfd *p, unsigned int n, int ms)
{
    return poll(p, (nfds_t)n, ms);
}

static inline void uci_sock_setup(uci_sock_t s, int nodelay)
{
    int one = 1;
    fcntl(s, F_SETFL, fcntl(s, F_GETFL) | O_NONBLOCK);
#ifdef SO_NOSIGPIPE
    setsockopt(s, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
    if (nodelay) {
        setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    }
}

static inline void uci_sock_broadcast(uci_sock_t s)
{
    int one = 1;
    setsockopt(s, SOL_SOCKET, SO_BROADCAST, &one, sizeof(one));
}

static inline int uci_send(uci_sock_t s, const void *p, size_t n)
{
#ifdef MSG_NOSIGNAL
    return (int)send(s, p, n, MSG_NOSIGNAL);
#else
    return (int)send(s, p, n, 0);
#endif
}

static inline int uci_recv(uci_sock_t s, void *p, size_t n)
{
    return (int)recv(s, p, n, 0);
}

static inline int uci_sock_pending_error(uci_sock_t s)
{
    int err = 0;
    socklen_t len = sizeof(err);
    if (getsockopt(s, SOL_SOCKET, SO_ERROR, &err, &len) < 0) {
        return errno;
    }
    return err;
}

/* POSIX hosts report a refused connect at once (see the Winsock version) */
static inline int uci_sock_no_syn_resend(uci_sock_t s)
{
    (void)s;
    return 0;
}

static inline int uci_connect_nb(uci_sock_t s, const struct sockaddr *a, socklen_t len, int *err)
{
    if (connect(s, a, len) == 0) {
        return 0;
    }
    *err = errno;
    return *err == EINPROGRESS ? 1 : -1;
}

/* the host's first IPv4 interface address that is up and not loopback, its netmask, and x.x.x.1 of that net as
   the gateway (getifaddrs does not give the gateway); 127.0.0.1 if there is none */
static inline void uci_local_ipv4(unsigned char out[12])
{
    struct ifaddrs *ifa;
    struct ifaddrs *p;
    memset(out, 0, 12);
    out[0] = 127; out[3] = 1; out[4] = 255;
    if (getifaddrs(&ifa) != 0) {
        return;
    }
    for (p = ifa; p; p = p->ifa_next) {
        if (p->ifa_addr && p->ifa_addr->sa_family == AF_INET && !(p->ifa_flags & IFF_LOOPBACK)
            && (p->ifa_flags & IFF_UP)) {
            memcpy(out, &((struct sockaddr_in *)p->ifa_addr)->sin_addr, 4);
            if (p->ifa_netmask) {
                memcpy(out + 4, &((struct sockaddr_in *)p->ifa_netmask)->sin_addr, 4);
            }
            out[8] = out[0] & out[4];
            out[9] = out[1] & out[5];
            out[10] = out[2] & out[6];
            out[11] = (unsigned char)((out[3] & out[7]) | 1);
            break;
        }
    }
    freeifaddrs(ifa);
}

#endif  /* WINDOWS_COMPILE */

#define UCI_SOCK_OK(s) ((s) != UCI_NO_SOCK)

#endif
