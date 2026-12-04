/*
 * ultimate_uci_http.c - Ultimate Command Interface: HTTP target $06 (firmware 3.15+), on the host's sockets.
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
 * Facts from http_target.rst (1541u-documentation, "HTTP Target") unless marked ASSUMPTION.
 *
 * The program builds a request from "handles": a header object (verb, URL, header lines) and an optional body
 * object (binary, JSON object, JSON array or URL-encoded), sends it with DO_EXCHANGE_OBJ (the answer becomes a new
 * header object and body object, which it can query) or DO_EXCHANGE_RAW (the answer comes back as raw data).
 * 16 header and 16 body slots; they survive a C64 reset ("only when the cartridge is power-cycled").
 *
 * The exchange runs in a host thread, so the emulator keeps running while the program waits in "command busy".
 * Plain HTTP only, as the firmware: an "https://" URL sets port 443, and the exchange then connects to it without TLS
 * (http_target.h, HttpHeaderSlot; HttpJob takes host and port only). POSIX sockets or Winsock, and pthreads (macOS,
 * Linux, Windows).
 *
 * Checked against a C64 Ultimate (firmware 1.2.1, test/probe.c); where the probe did not reach, the firmware source
 * (github.com/GideonZ/1541ultimate, software/io/command_interface/http_target.cc and .h, api/json.h, Nov 2026,
 * newer than 1.2.1) decides. Where the two differ, 1.2.1 wins (e.g. the newer source frees all handles on a C64
 * reset; 1.2.1 keeps them, as documented: checked with test/http-reset.c).
 */

#include "vice.h"

/* (the whole target needs host sockets: VICE built with network support) */
#ifdef HAVE_NETWORK

#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>

#include "ultimate_uci_sock.h"

#include "lib.h"
#include "log.h"
#include "ultimate_uci_target.h"

#define HTTP_SLOTS          16          /* "16 header and 16 body handles" (HTTP_CMD_FREE_ALL) */
#define HTTP_NO_BODY        0xff        /* "When no body is to be sent, the value $FF can be used" */
#define HTTP_MAX_RESPONSE   (4 * 1024 * 1024)   /* what the host thread reads at most */
/* the firmware collects a response body in a 16 KB buffer and drops what does not fit ("Ditched, buffer full",
   network/http_request.cc attachment_to_buffer); its JSON parser takes at most 1000 tokens
   (convert_text_to_json_objects(..., 1000, ...)) */
#define HTTP_MAX_BODY       16384
/* least answer times measured on a C64 Ultimate 1.2.1, server on the LAN (test/latency.c, proof/latency/; minimum
   of 8 less the ~0.16 ms of the measurement). An exchange takes 155-250 ms there even on the LAN: a program that
   waits less fails on the machine, so VICE makes it wait as long. Commands not measured need nothing extra. */
#define HTTP_US_EXCHANGE_OBJ 154400     /* GET of a 154-byte JSON document: 154.6-251.7 ms */
#define HTTP_US_EXCHANGE_RAW 185600     /* GET of 100 bytes, RAW: 185.8-221.9 ms */
#define HTTP_US_HEADER_CREATE   540     /* 0.70-0.78 ms */
#define HTTP_US_BODY_QUERY      740     /* QUERY of a whole document: 0.90-1.53 ms */
#define HTTP_US_BODY_QUERY_KEY  370     /* QUERY "width": 0.53-0.78 ms (2026-11-23) */
#define HTTP_US_HEADER_ADD      370     /* 0.53-0.78 ms (2026-11-23) */
#define HTTP_US_HEADER_QUERY    160     /* 0.32-0.53 ms (2026-11-23) */
#define HTTP_US_HEADER_LIST     540     /* 0.70-0.78 ms (2026-11-23) */
#define HTTP_US_BODY_CREATE     160     /* 0.32-0.57 ms (2026-11-23); BODY_ADD_INT 0.28-0.53: nothing extra */
#define JSON_MAX_TOKENS     1000
#define HTTP_CONNECT_TIMEOUT_MS 10000
#define HTTP_TOTAL_TIMEOUT_MS   30000
#define JSON_MAX_DEPTH      32

/* verbs (HTTP_CMD_HEADER_CREATE) */
static const char * const verbs[10] = {
    NULL, "GET", "PUT", "POST", "PATCH", "DELETE", "HEAD", "OPTIONS", "CONNECT", "TRACE"
};

/* body formats (HTTP_CMD_BODY_CREATE) */
enum { B_BINARY = 1, B_JSON_OBJECT = 2, B_JSON_ARRAY = 3, B_URL_ENCODED = 4 };

/* value types (HTTP_CMD_BODY_QUERY / HTTP_CMD_BODY_ADD); J_NULL is not documented: ASSUMPTION, JSON null is
   reported as type $00 with no value */
enum { J_NULL = 0, J_INT = 1, J_BOOL = 2, J_STR = 3, J_OBJ = 4, J_ARR = 5 };

typedef struct jnode_s {
    int type;
    char *key;                  /* in an object; NULL in an array */
    int32_t i;                  /* J_INT, J_BOOL */
    char *s;                    /* J_STR */
    unsigned int slen;
    struct jnode_s *parent;
    struct jnode_s *first;
    struct jnode_s *last;
    struct jnode_s *next;
    unsigned int count;
} jnode_t;

typedef struct {
    char *key;
    char *value;
} hline_t;

typedef struct {
    int used;
    int response;               /* made by an exchange: first line is the status line */
    int verb;
    int https;
    char *host;                 /* without port */
    unsigned int port;
    char *path;
    char *first_line;           /* response: "HTTP/1.1 200 OK" */
    hline_t *lines;
    unsigned int n;
    unsigned int size;
} header_t;

typedef struct {
    int used;
    int format;
    jnode_t *root;
    jnode_t *cursor;
    uint8_t *bin;
    unsigned int binlen;
    unsigned int binsize;
} body_t;

static header_t headers[HTTP_SLOTS];
static body_t bodies[HTTP_SLOTS];

/* ------------------------------------------------------------------------- */
/* JSON tree */

static jnode_t *jnew(int type, const char *key, unsigned int keylen)
{
    jnode_t *j = lib_calloc(1, sizeof(jnode_t));
    j->type = type;
    if (key) {
        j->key = lib_malloc(keylen + 1);
        memcpy(j->key, key, keylen);
        j->key[keylen] = 0;
    }
    return j;
}

static void jfree(jnode_t *j)
{
    while (j) {
        jnode_t *next = j->next;
        jfree(j->first);
        lib_free(j->key);
        lib_free(j->s);
        lib_free(j);
        j = next;
    }
}

static void jappend(jnode_t *parent, jnode_t *child)
{
    jnode_t *c;
    /* in an object a new key replaces an existing one (ASSUMPTION: as HEADER_ADD does for header keys) */
    if (parent->type == J_OBJ && child->key) {
        jnode_t *prev = NULL;
        for (c = parent->first; c; prev = c, c = c->next) {
            if (c->key && strcasecmp(c->key, child->key) == 0) {   /* JSON_Object: keys without case */
                child->next = c->next;
                child->parent = parent;
                if (prev) {
                    prev->next = child;
                } else {
                    parent->first = child;
                }
                if (parent->last == c) {
                    parent->last = child;
                }
                c->next = NULL;
                jfree(c);
                return;
            }
        }
    }
    child->parent = parent;
    child->next = NULL;
    if (parent->last) {
        parent->last->next = child;
    } else {
        parent->first = child;
    }
    parent->last = child;
    parent->count++;
}

static void junlink(jnode_t *j)
{
    jnode_t *p = j->parent;
    jnode_t *c;
    jnode_t *prev = NULL;
    if (!p) {
        return;
    }
    for (c = p->first; c; prev = c, c = c->next) {
        if (c == j) {
            if (prev) {
                prev->next = c->next;
            } else {
                p->first = c->next;
            }
            if (p->last == c) {
                p->last = prev;
            }
            p->count--;
            break;
        }
    }
    j->next = NULL;
    j->parent = NULL;
}

static int jcontains(const jnode_t *outer, const jnode_t *inner)
{
    for (; inner; inner = inner->parent) {
        if (inner == outer) {
            return 1;
        }
    }
    return 0;
}

/* a JSON object's member, key without case (JSON_Object::get: strcasecmp) */
static jnode_t *jmember(jnode_t *obj, const char *key, unsigned int keylen)
{
    jnode_t *c;
    for (c = obj->first; c; c = c->next) {
        if (c->key && strlen(c->key) == keylen && strncasecmp(c->key, key, keylen) == 0) {
            return c;
        }
    }
    return NULL;
}

static char why_buf[96];

/* A path, as the firmware walks it (http_target.h HttpBodySlot::walk_path): segments separated by '/'; a segment is
   a key, or a key followed by one index "%n" or "[n]" into a list ("user/cars%2", "%1/name", "cars[2]"); keys
   match without case; an empty path is the root. The error texts are the firmware's (the C64 Ultimate 1.2.1 gave
   the two the probe tried: "ELEMENT nope NOT FOUND", "INDEX 9 OUT OF BOUNDS"). Returns NULL with *why set. */
static jnode_t *jpath(jnode_t *root, const char *path, unsigned int len, const char **why)
{
    jnode_t *cur = root;
    unsigned int pos = 0;
    unsigned int start = 0;

    *why = why_buf;
    if (!root) {
        snprintf(why_buf, sizeof(why_buf), "500 INTERNAL ERROR: CURRENT OBJECT IS NULL");
        return NULL;
    }
    if (len == 0) {
        return root;
    }
    for (;;) {
        char ch = pos < len ? path[pos] : 0;
        if (ch == '%' || ch == '[') {
            int bracket = ch == '[';
            unsigned int idx = 0;
            jnode_t *c;
            if (pos > start) {
                if (cur->type != J_OBJ) {
                    snprintf(why_buf, sizeof(why_buf), "400 BAD FORMAT: ELEMENT IS NOT AN OBJECT (%.*s)",
                             (int)(pos - start), path + start);
                    return NULL;
                }
                cur = jmember(cur, path + start, pos - start);
                if (!cur) {
                    snprintf(why_buf, sizeof(why_buf), "400 BAD FORMAT: ENTRY %.*s NOT FOUND",
                             (int)(pos - start), path + start);
                    return NULL;
                }
            }
            pos++;
            while (pos < len && path[pos] >= '0' && path[pos] <= '9') {
                idx = idx * 10 + (unsigned int)(path[pos] - '0');
                pos++;
            }
            if (cur->type != J_ARR) {
                snprintf(why_buf, sizeof(why_buf), "400 BAD FORMAT: ELEMENT IS NOT INDEXABLE (%u)", idx);
                return NULL;
            }
            for (c = cur->first; c && idx; c = c->next) {
                idx--;
            }
            if (!c) {
                unsigned int want = 0;
                unsigned int q = pos;
                while (q > 0 && path[q - 1] >= '0' && path[q - 1] <= '9') {
                    q--;
                }
                for (; q < pos; q++) {
                    want = want * 10 + (unsigned int)(path[q] - '0');
                }
                snprintf(why_buf, sizeof(why_buf), "400 BAD FORMAT: INDEX %u OUT OF BOUNDS", want);
                return NULL;
            }
            cur = c;
            if (bracket) {
                if (pos >= len || path[pos] != ']') {
                    snprintf(why_buf, sizeof(why_buf), "400 BAD FORMAT: EXPECTED ']' AFTER INDEX AT %u", pos);
                    return NULL;
                }
                pos++;
            } else if (pos < len && path[pos] != '/') {
                snprintf(why_buf, sizeof(why_buf), "400 BAD FORMAT: EXPECTED '/' AFTER INDEX AT %u", pos);
                return NULL;
            }
            if (pos >= len) {
                return cur;
            }
            pos++;                              /* skip the '/' (or whatever follows ']') */
            start = pos;
        } else if (ch == 0 || ch == '/') {
            if (pos == start) {
                snprintf(why_buf, sizeof(why_buf), "400 BAD FORMAT: EMPTY SEARCH STRING");
                return NULL;
            }
            if (cur->type != J_OBJ) {
                snprintf(why_buf, sizeof(why_buf), "400 BAD FORMAT: ELEMENT IS NOT AN OBJECT (%.*s)",
                         (int)(pos - start), path + start);
                return NULL;
            }
            cur = jmember(cur, path + start, pos - start);
            if (!cur) {
                snprintf(why_buf, sizeof(why_buf), "400 BAD FORMAT: ELEMENT %.*s NOT FOUND",
                         (int)(pos - start), path + start);
                return NULL;
            }
            if (pos >= len) {
                return cur;
            }
            pos++;
            start = pos;
        } else {
            pos++;
        }
    }
}

/* ------------------------------------------------------------------------- */
/* growable byte buffer */

typedef struct {
    uint8_t *p;
    unsigned int len;
    unsigned int size;
} buf_t;

static void bput(buf_t *b, const void *p, unsigned int n)
{
    if (b->len + n > b->size) {
        b->size = (b->len + n) * 2 + 64;
        b->p = lib_realloc(b->p, b->size);
    }
    memcpy(b->p + b->len, p, n);
    b->len += n;
}

static void bputc(buf_t *b, uint8_t c)
{
    bput(b, &c, 1);
}

static void bputs(buf_t *b, const char *s)
{
    bput(b, s, (unsigned int)strlen(s));
}

/* ------------------------------------------------------------------------- */
/* encoders */

/* the binary encoding of HTTP_CMD_BODY_QUERY. ASSUMPTION: strings and keys longer than 255 bytes, and objects or
   arrays with more than 255 entries, are cut to 255 (the length and count are one byte). */
static void enc_value(buf_t *b, const jnode_t *j)
{
    const jnode_t *c;

    bputc(b, (uint8_t)j->type);
    switch (j->type) {
        case J_INT:
            bputc(b, (uint8_t)(j->i & 0xff));
            bputc(b, (uint8_t)((j->i >> 8) & 0xff));
            bputc(b, (uint8_t)((j->i >> 16) & 0xff));
            bputc(b, (uint8_t)((j->i >> 24) & 0xff));
            break;
        case J_BOOL:
            bputc(b, j->i ? 1 : 0);
            break;
        case J_STR:
            /* express(): charout(strlen) - the low byte of the length - then the whole string */
            bputc(b, (uint8_t)(j->slen & 0xff));
            bput(b, j->s, j->slen);
            break;
        case J_OBJ:
        case J_ARR:
            /* the same for the count of entries: its low byte, then all of them */
            bputc(b, (uint8_t)(j->count & 0xff));
            for (c = j->first; c; c = c->next) {
                if (j->type == J_OBJ) {
                    unsigned int kl = (unsigned int)strlen(c->key ? c->key : "");
                    bputc(b, (uint8_t)(kl & 0xff));
                    bput(b, c->key ? c->key : "", kl);
                }
                enc_value(b, c);
            }
            break;
        default:
            break;
    }
}

/* a string as the firmware writes it: between quotes, as it stands - no escaping (JSON_String::render:
   format("\"%s\"")); strings read from a response keep their escapes (jstring), so they go back out unchanged */
static void json_string(buf_t *b, const char *s, unsigned int n)
{
    bputc(b, '"');
    bput(b, s, (unsigned int)strnlen(s, n));
    bputc(b, '"');
}

/* JSON as the C64 Ultimate 1.2.1 renders a request body (test/probe.c; the Content-Length of 104 matched):
     { \n  "width" : 500,\n  "visible" : true,\n  "title" : "Commodore Intl",\n  "user" : { \n  "cars" : [  ]\n}\n}\n
   an object "{ \n", then each entry '  "key" : value' followed by "," (not after the last) and "\n", then "}"
   (so an empty one is "{ \n}"; nested ones are indented the same, not deeper); an array "[ " values joined by
   ", " " ]"; the whole body ends in "\n" (api/json.h JSON_Object/JSON_List::render, HttpBodySlot::render). */
static void json_value(buf_t *b, const jnode_t *j)
{
    const jnode_t *c;
    char tmp[16];
    switch (j->type) {
        case J_NULL:
            bputs(b, "null");
            break;
        case J_INT:
            snprintf(tmp, sizeof(tmp), "%d", (int)j->i);
            bputs(b, tmp);
            break;
        case J_BOOL:
            bputs(b, j->i ? "true" : "false");
            break;
        case J_STR:
            json_string(b, j->s, j->slen);
            break;
        case J_OBJ:
            bputs(b, "{ \n");
            for (c = j->first; c; c = c->next) {
                bputs(b, "  ");
                json_string(b, c->key ? c->key : "", (unsigned int)strlen(c->key ? c->key : ""));
                bputs(b, " : ");
                json_value(b, c);
                if (c->next) {
                    bputc(b, ',');
                }
                bputc(b, '\n');
            }
            bputc(b, '}');
            break;
        case J_ARR:
            bputs(b, "[ ");
            for (c = j->first; c; c = c->next) {
                if (c != j->first) {
                    bputs(b, ", ");
                }
                json_value(b, c);
            }
            bputs(b, " ]");
            break;
    }
}

/* URL encoding: "width=500&visible=true&title=Commodore%20Intl". A nested object: the documentation shows
   "user=%7Bcars%3D%5B%5D%7D" ("{cars=[]}"), the C64 Ultimate 1.2.1 sends "user=%7Bcars%3A%5B%5D%7D" ("{cars:[]}")
   and ends the body with "\n" (test/probe.c); the firmware's form is used: keys as they are, values "compact"
   ({k:v,k:v}, [a,b], strings without quotes) and then percent-encoded (api/json.h JSON_Object::url,
   render_compact). */
static void url_plain(buf_t *b, const jnode_t *j)
{
    const jnode_t *c;
    char tmp[16];
    switch (j->type) {
        case J_NULL:
            break;
        case J_INT:
            snprintf(tmp, sizeof(tmp), "%d", (int)j->i);
            bputs(b, tmp);
            break;
        case J_BOOL:
            bputs(b, j->i ? "true" : "false");
            break;
        case J_STR:
            bput(b, j->s, j->slen);
            break;
        case J_OBJ:
        case J_ARR:
            bputc(b, j->type == J_OBJ ? '{' : '[');
            for (c = j->first; c; c = c->next) {
                if (c != j->first) {
                    bputc(b, ',');
                }
                if (j->type == J_OBJ) {
                    bputs(b, c->key ? c->key : "");
                    bputc(b, ':');
                }
                url_plain(b, c);
            }
            bputc(b, j->type == J_OBJ ? '}' : ']');
            break;
    }
}

static void url_escape(buf_t *b, const uint8_t *p, unsigned int n)
{
    const char *hex = uci_released_firmware() ? "0123456789ABCDEF" : "0123456789abcdef";
    unsigned int i;
    /* kept: letters, digits, _ - . * (components/pattern.cc url_encode); the rest as %XX, upper-case hex as the
       C64 Ultimate 1.2.1 sent it (the newer source writes lower case) */
    for (i = 0; i < n; i++) {
        uint8_t c = p[i];
        if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')
            || c == '-' || c == '_' || c == '.' || c == '*') {
            bputc(b, c);
        } else {
            bputc(b, '%');
            bputc(b, (uint8_t)hex[c >> 4]);
            bputc(b, (uint8_t)hex[c & 15]);
        }
    }
}

static void url_encode(buf_t *b, const jnode_t *root)
{
    const jnode_t *c;
    for (c = root->first; c; c = c->next) {
        buf_t v = { NULL, 0, 0 };
        if (c != root->first) {
            bputc(b, '&');
        }
        bputs(b, c->key ? c->key : "");          /* keys are not encoded */
        bputc(b, '=');
        url_plain(&v, c);
        url_escape(b, v.p, v.len);
        lib_free(v.p);
    }
}

/* the bytes sent for a body */
static void render_body(buf_t *b, const body_t *bd)
{
    switch (bd->format) {
        case B_BINARY:
            bput(b, bd->bin, bd->binlen);
            break;
        case B_URL_ENCODED:
            url_encode(b, bd->root);
            bputc(b, '\n');
            break;
        default:
            json_value(b, bd->root);
            bputc(b, '\n');
            break;
    }
}

static const char *body_content_type(int format)
{
    /* HTTP_CMD_DO_EXCHANGE_OBJ */
    switch (format) {
        case B_BINARY:
            return "application/octet-stream";
        case B_URL_ENCODED:
            return "application/x-www-form-urlencoded";
        default:
            return "application/json";
    }
}

/* ------------------------------------------------------------------------- */
/* JSON parser (for response bodies) */

typedef struct {
    const char *p;
    const char *end;
    int depth;
    int tokens;                 /* values and keys so far (JSON_MAX_TOKENS) */
} jparse_t;

static void jws(jparse_t *jp)
{
    while (jp->p < jp->end && (*jp->p == ' ' || *jp->p == '\t' || *jp->p == '\n' || *jp->p == '\r')) {
        jp->p++;
    }
}

static int hexval(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    return -1;
}

/* a JSON string at jp->p (after the quote) into a buffer. The C64 Ultimate 1.2.1 does not decode escapes: a
   string read back holds them as they stand in the document (backslash, n stays backslash, n; test/probe.c). */
static int jstring(jparse_t *jp, buf_t *out)
{
    while (jp->p < jp->end && *jp->p != '"') {
        char c = *jp->p++;
        bputc(out, (uint8_t)c);
        if (c == '\\') {
            if (jp->p >= jp->end) {
                return -1;
            }
            bputc(out, (uint8_t)*jp->p++);
        }
    }
    if (jp->p >= jp->end) {
        return -1;
    }
    jp->p++;                                    /* closing quote */
    return 0;
}

static jnode_t *jvalue(jparse_t *jp, const char *key, unsigned int keylen);

static jnode_t *jcontainer(jparse_t *jp, int type, const char *key, unsigned int keylen)
{
    jnode_t *j = jnew(type, key, keylen);
    char close = type == J_OBJ ? '}' : ']';

    if (++jp->depth > JSON_MAX_DEPTH) {
        jfree(j);
        return NULL;
    }
    jws(jp);
    if (jp->p < jp->end && *jp->p == close) {
        jp->p++;
        jp->depth--;
        return j;
    }
    for (;;) {
        jnode_t *c;
        jws(jp);
        if (type == J_OBJ) {
            buf_t k = { NULL, 0, 0 };
            if (jp->p >= jp->end || *jp->p != '"') {
                jfree(j);
                return NULL;
            }
            jp->p++;
            if (jstring(jp, &k) < 0) {
                lib_free(k.p);
                jfree(j);
                return NULL;
            }
            jws(jp);
            if (jp->p >= jp->end || *jp->p != ':') {
                lib_free(k.p);
                jfree(j);
                return NULL;
            }
            jp->p++;
            c = jvalue(jp, k.p ? (const char *)k.p : "", k.len);
            lib_free(k.p);
        } else {
            c = jvalue(jp, NULL, 0);
        }
        if (!c) {
            jfree(j);
            return NULL;
        }
        jappend(j, c);
        jws(jp);
        if (jp->p < jp->end && *jp->p == ',') {
            jp->p++;
            continue;
        }
        if (jp->p < jp->end && *jp->p == close) {
            jp->p++;
            break;
        }
        jfree(j);
        return NULL;
    }
    jp->depth--;
    return j;
}

static jnode_t *jvalue(jparse_t *jp, const char *key, unsigned int keylen)
{
    jnode_t *j;
    jp->tokens += key ? 2 : 1;                  /* the key is a token too */
    if (jp->tokens > JSON_MAX_TOKENS) {
        return NULL;
    }
    jws(jp);
    if (jp->p >= jp->end) {
        return NULL;
    }
    switch (*jp->p) {
        case '{':
            jp->p++;
            return jcontainer(jp, J_OBJ, key, keylen);
        case '[':
            jp->p++;
            return jcontainer(jp, J_ARR, key, keylen);
        case '"': {
            buf_t s = { NULL, 0, 0 };
            jp->p++;
            if (jstring(jp, &s) < 0) {
                lib_free(s.p);
                return NULL;
            }
            j = jnew(J_STR, key, keylen);
            j->slen = s.len;
            j->s = lib_malloc(s.len + 1);
            if (s.len) {
                memcpy(j->s, s.p, s.len);
            }
            j->s[s.len] = 0;
            lib_free(s.p);
            return j;
        }
        default:
            break;
    }
    if (jp->end - jp->p >= 4 && memcmp(jp->p, "true", 4) == 0) {
        jp->p += 4;
        j = jnew(J_BOOL, key, keylen);
        j->i = 1;
        return j;
    }
    if (jp->end - jp->p >= 5 && memcmp(jp->p, "false", 5) == 0) {
        jp->p += 5;
        return jnew(J_BOOL, key, keylen);
    }
    if (jp->end - jp->p >= 4 && memcmp(jp->p, "null", 4) == 0) {
        jp->p += 4;
        return jnew(J_INT, key, keylen);       /* null reads back as integer 0 (C64 Ultimate 1.2.1) */
    }
    {
        /* a number becomes J_INT as the firmware converts it: strtol(text, NULL, 0) of its 32-bit ARM
           (api/json.cc), so the integer part only (3.14 -> 3, 1.5e3 -> 1, -2.5E-2 -> -2), saturated to 32 bits
           (12345678901 -> 2147483647); checked on a C64 Ultimate 1.2.1 (test/probe2.c) */
        const char *s = jp->p;
        long long v;
        char tmp[40];
        unsigned int n;
        if (jp->p < jp->end && *jp->p == '-') {
            jp->p++;
        }
        while (jp->p < jp->end && ((*jp->p >= '0' && *jp->p <= '9') || *jp->p == '.' || *jp->p == 'e'
                                   || *jp->p == 'E' || *jp->p == '+' || *jp->p == '-')) {
            jp->p++;
        }
        n = (unsigned int)(jp->p - s);
        if (n == 0 || (n == 1 && *s == '-')) {
            return NULL;
        }
        if (n >= sizeof(tmp)) {
            n = sizeof(tmp) - 1;                /* (strtol stops long before: the value is saturated anyway) */
        }
        memcpy(tmp, s, n);
        tmp[n] = 0;
        v = strtoll(tmp, NULL, 0);
        if (v > INT32_MAX) {
            v = INT32_MAX;
        } else if (v < INT32_MIN) {
            v = INT32_MIN;
        }
        j = jnew(J_INT, key, keylen);
        j->i = (int32_t)v;
        return j;
    }
}

/* parse a whole document; NULL if it is not JSON */
static jnode_t *json_parse(const uint8_t *p, unsigned int n)
{
    jparse_t jp;
    jnode_t *j;
    jp.p = (const char *)p;
    jp.end = (const char *)p + n;
    jp.depth = 0;
    jp.tokens = 0;
    j = jvalue(&jp, NULL, 0);
    if (j) {
        jws(&jp);
        if (jp.p != jp.end) {
            jfree(j);
            j = NULL;
        }
    }
    return j;
}

/* ------------------------------------------------------------------------- */
/* slots */

static void header_clear(header_t *h)
{
    unsigned int i;
    for (i = 0; i < h->n; i++) {
        lib_free(h->lines[i].key);
        lib_free(h->lines[i].value);
    }
    lib_free(h->lines);
    lib_free(h->host);
    lib_free(h->path);
    lib_free(h->first_line);
    memset(h, 0, sizeof(*h));
}

static void body_clear(body_t *b)
{
    jfree(b->root);
    lib_free(b->bin);
    memset(b, 0, sizeof(*b));
}

static void body_init(body_t *b, int format)
{
    b->used = 1;
    b->format = format;
    if (format != B_BINARY) {
        b->root = jnew(format == B_JSON_ARRAY ? J_ARR : J_OBJ, NULL, 0);
        b->cursor = b->root;
    }
}

static int header_alloc(void)
{
    int i;
    for (i = 0; i < HTTP_SLOTS; i++) {
        if (!headers[i].used) {
            return i;
        }
    }
    return -1;
}

static int body_alloc(void)
{
    int i;
    for (i = 0; i < HTTP_SLOTS; i++) {
        if (!bodies[i].used) {
            return i;
        }
    }
    return -1;
}

/* header lines: keys compare without case (HTTP) */
static hline_t *header_find(header_t *h, const char *key, unsigned int keylen)
{
    unsigned int i;
    for (i = 0; i < h->n; i++) {
        if (strlen(h->lines[i].key) == keylen && strncasecmp(h->lines[i].key, key, keylen) == 0) {
            return &h->lines[i];
        }
    }
    return NULL;
}

static int header_has_exact(header_t *h, const char *key)
{
    unsigned int i;
    for (i = 0; i < h->n; i++) {
        if (strcmp(h->lines[i].key, key) == 0) {
            return 1;
        }
    }
    return 0;
}

static void header_set(header_t *h, const char *key, unsigned int keylen, const char *value, unsigned int vlen)
{
    hline_t *l = header_find(h, key, keylen);
    if (!l) {
        if (h->n == h->size) {
            h->size = h->size * 2 + 8;
            h->lines = lib_realloc(h->lines, h->size * sizeof(hline_t));
        }
        l = &h->lines[h->n++];
        l->key = lib_malloc(keylen + 1);
        memcpy(l->key, key, keylen);
        l->key[keylen] = 0;
    } else {
        lib_free(l->value);
    }
    l->value = lib_malloc(vlen + 1);
    memcpy(l->value, value, vlen);
    l->value[vlen] = 0;
}

/* ------------------------------------------------------------------------- */
/* the exchange, in a host thread (plain malloc/free there: nothing of VICE is touched by the thread) */

/* One exchange. The job is on the heap and shared with its thread: done, cancel and abandoned only under lock.
   When the emulator gives up on a job whose thread is still busy (an abort, a reset, a lookup that takes long),
   the thread is detached and frees the job itself when it finishes, so the emulator never waits for it. */
typedef struct {
    pthread_t thread;
    pthread_mutex_t lock;
    int active;                 /* a thread was started (emulator side only) */
    int done;                   /* the thread is finished (under lock) */
    int cancel;                 /* stop as soon as possible (under lock) */
    int abandoned;              /* nobody waits for it: the thread frees the job (under lock) */
    uci_allow_t allow;          /* UltimateUCIAllow when the exchange started */
    int raw;                    /* DO_EXCHANGE_RAW */
    int head;                   /* HEAD request: the answer has no body */
    char host[256];
    unsigned int port;
    uint8_t *req;               /* malloc */
    unsigned int reqlen;
    uint8_t *resp;              /* malloc, by the thread */
    unsigned int resplen;
    int failed;
    char why[96];
} xchg_t;

static xchg_t *x = NULL;   /* the current exchange, if any */

static int ms_since(const struct timespec *t0)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int)((t.tv_sec - t0->tv_sec) * 1000 + (t.tv_nsec - t0->tv_nsec) / 1000000);
}

/* find the end of the response header ("\r\n\r\n"); returns the offset of the body or -1 */
static int header_end(const uint8_t *p, unsigned int n)
{
    unsigned int i;
    for (i = 0; i + 3 < n; i++) {
        if (p[i] == '\r' && p[i + 1] == '\n' && p[i + 2] == '\r' && p[i + 3] == '\n') {
            return (int)i + 4;
        }
    }
    return -1;
}

/* the value of a response header field (case-insensitive key), copied into out; 0 if absent */
static int resp_field(const uint8_t *p, unsigned int hlen, const char *key, char *out, unsigned int outsize)
{
    unsigned int i = 0;
    unsigned int kl = (unsigned int)strlen(key);
    while (i < hlen) {
        unsigned int e = i;
        while (e < hlen && p[e] != '\r' && p[e] != '\n') {
            e++;
        }
        if (e - i > kl && strncasecmp((const char *)p + i, key, kl) == 0 && p[i + kl] == ':') {
            unsigned int s = i + kl + 1;
            unsigned int n;
            while (s < e && (p[s] == ' ' || p[s] == '\t')) {
                s++;
            }
            n = e - s < outsize - 1 ? e - s : outsize - 1;
            memcpy(out, p + s, n);
            out[n] = 0;
            return 1;
        }
        while (e < hlen && (p[e] == '\r' || p[e] == '\n')) {
            e++;
        }
        i = e;
    }
    return 0;
}

static int status_code(const uint8_t *p, unsigned int n)
{
    /* "HTTP/1.1 200 OK" */
    unsigned int i = 0;
    while (i < n && p[i] != ' ') {
        i++;
    }
    if (i + 4 > n) {
        return 0;
    }
    return atoi((const char *)p + i + 1);
}

/* de-chunk a chunked body into out; returns 1 when the last (0-size) chunk was seen */
static int dechunk(const uint8_t *p, unsigned int n, buf_t *out)
{
    unsigned int i = 0;
    for (;;) {
        unsigned long size = 0;
        int digits = 0;
        int h;
        while (i < n && (h = hexval((char)p[i])) >= 0) {
            size = size * 16 + (unsigned long)h;
            i++;
            digits++;
        }
        while (i < n && p[i] != '\n') {      /* chunk extensions, CR */
            i++;
        }
        if (i >= n || !digits) {
            return 0;
        }
        i++;
        if (size == 0) {
            return 1;
        }
        if (i + size > n) {
            if (out) {
                bput(out, p + i, n - i);
            }
            return 0;
        }
        if (out) {
            bput(out, p + i, (unsigned int)size);
        }
        i += (unsigned int)size;
        if (i < n && p[i] == '\r') {
            i++;
        }
        if (i < n && p[i] == '\n') {
            i++;
        }
    }
}

/* has the whole response arrived? (so a server that keeps the connection open does not stall the exchange) */
static int response_complete(const uint8_t *p, unsigned int n, int head)
{
    char v[64];
    int he = header_end(p, n);
    int code;
    if (he < 0) {
        return 0;
    }
    code = status_code(p, (unsigned int)he);
    if (head || code == 204 || code == 304 || (code >= 100 && code < 200)) {
        return 1;
    }
    if (resp_field(p, (unsigned int)he, "Transfer-Encoding", v, sizeof(v)) && strstr(v, "chunked")) {
        return dechunk(p + he, n - (unsigned int)he, NULL);
    }
    if (resp_field(p, (unsigned int)he, "Content-Length", v, sizeof(v))) {
        return n - (unsigned int)he >= (unsigned int)strtoul(v, NULL, 10);
    }
    return 0;                                   /* until the server closes */
}

static void xchg_free(xchg_t *j)
{
    pthread_mutex_destroy(&j->lock);
    free(j->req);
    free(j->resp);
    free(j);
}

static int xchg_cancelled(xchg_t *j)
{
    int c;
    pthread_mutex_lock(&j->lock);
    c = j->cancel;
    pthread_mutex_unlock(&j->lock);
    return c;
}

/* the thread's last word: done; if nobody waits for the job any more, free it */
static void xchg_finished(xchg_t *j)
{
    int abandoned;
    pthread_mutex_lock(&j->lock);
    j->done = 1;
    abandoned = j->abandoned;
    pthread_mutex_unlock(&j->lock);
    if (abandoned) {
        xchg_free(j);
    }
}

static int xchg_done(xchg_t *j)
{
    int d;
    pthread_mutex_lock(&j->lock);
    d = j->done;
    pthread_mutex_unlock(&j->lock);
    return d;
}

static void *xchg_thread(void *arg)
{
    struct addrinfo hints;
    struct addrinfo *res = NULL;
    char port[8];
    uci_sock_t fd = UCI_NO_SOCK;
    int rc;
    int err = 0;
    int resend;
    unsigned int sent = 0;
    unsigned int size = 0;
    struct timespec t0;
    struct pollfd pfd;

    xchg_t *j = arg;

    uci_sock_init();
    clock_gettime(CLOCK_MONOTONIC, &t0);
    snprintf(port, sizeof(port), "%u", j->port);
    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_INET;                  /* the Ultimate's stack is IPv4 */
    hints.ai_socktype = SOCK_STREAM;
    if (getaddrinfo(j->host, port, &hints, &res) != 0 || !res) {
        snprintf(j->why, sizeof(j->why), "cannot resolve %.60s", j->host);
        goto fail;
    }
    if (!uci_allow_match(&j->allow, ntohl(((struct sockaddr_in *)res->ai_addr)->sin_addr.s_addr))) {
        snprintf(j->why, sizeof(j->why), "%.60s is not in UltimateUCIAllow", j->host);
        goto fail;
    }
again:
    fd = socket(AF_INET, SOCK_STREAM, 0);
    if (!UCI_SOCK_OK(fd)) {
        snprintf(j->why, sizeof(j->why), "socket: %s", strerror(uci_sock_errno()));
        goto fail;
    }
    uci_sock_setup(fd, 0);
    resend = uci_sock_no_syn_resend(fd);       /* (Windows: a refusal is then reported at once) */
    rc = uci_connect_nb(fd, res->ai_addr, (int)res->ai_addrlen, &err);
    if (rc < 0) {
        snprintf(j->why, sizeof(j->why), "connect: %s", strerror(err));
        goto fail;
    }
    while (rc > 0) {                            /* wait for the connect */
        pfd.fd = fd;
        pfd.events = POLLOUT;
        pfd.revents = 0;
        if (uci_poll(&pfd, 1, 100) > 0) {
            err = uci_sock_pending_error(fd);
            if (err == ETIMEDOUT && resend && !xchg_cancelled(j) && ms_since(&t0) < HTTP_CONNECT_TIMEOUT_MS) {
                uci_sock_close(fd);             /* an unanswered SYN: send another (Winsock's resends are off) */
                fd = UCI_NO_SOCK;
                goto again;
            }
            if (err) {
                snprintf(j->why, sizeof(j->why), "connect: %s", strerror(err));
                goto fail;
            }
            break;
        }
        if (xchg_cancelled(j) || ms_since(&t0) > HTTP_CONNECT_TIMEOUT_MS) {
            snprintf(j->why, sizeof(j->why), xchg_cancelled(j) ? "aborted" : "connect timed out");
            goto fail;
        }
    }
    while (sent < j->reqlen) {                   /* send the request */
        int r = uci_send(fd, j->req + sent, j->reqlen - sent);
        if (r > 0) {
            sent += (unsigned int)r;
            continue;
        }
        err = r < 0 ? uci_sock_errno() : 0;
        if (r < 0 && (err == EAGAIN || err == EWOULDBLOCK || err == EINTR)) {
            pfd.fd = fd;
            pfd.events = POLLOUT;
            pfd.revents = 0;
            uci_poll(&pfd, 1, 100);
            if (!xchg_cancelled(j) && ms_since(&t0) <= HTTP_TOTAL_TIMEOUT_MS) {
                continue;
            }
        }
        snprintf(j->why, sizeof(j->why), "send failed");
        goto fail;
    }
    for (;;) {                                  /* read the answer */
        int r;
        if (j->resplen == size) {
            if (size >= HTTP_MAX_RESPONSE) {
                break;
            }
            size = size ? size * 2 : 16384;
            j->resp = realloc(j->resp, size);
        }
        r = uci_recv(fd, j->resp + j->resplen, size - j->resplen);
        if (r > 0) {
            j->resplen += (unsigned int)r;
            if (response_complete(j->resp, j->resplen, j->head)) {
                break;
            }
            continue;
        }
        if (r == 0) {
            break;                              /* the server closed: that is the end */
        }
        err = uci_sock_errno();
        if (err == EAGAIN || err == EWOULDBLOCK || err == EINTR) {
            pfd.fd = fd;
            pfd.events = POLLIN;
            pfd.revents = 0;
            uci_poll(&pfd, 1, 100);
            if (!xchg_cancelled(j) && ms_since(&t0) <= HTTP_TOTAL_TIMEOUT_MS) {
                continue;
            }
            snprintf(j->why, sizeof(j->why), xchg_cancelled(j) ? "aborted" : "timed out");
        } else {
            snprintf(j->why, sizeof(j->why), "recv: %s", strerror(err));
        }
        goto fail;
    }
    uci_sock_close(fd);
    freeaddrinfo(res);
    xchg_finished(j);
    return NULL;

fail:
    if (UCI_SOCK_OK(fd)) {
        uci_sock_close(fd);
    }
    if (res) {
        freeaddrinfo(res);
    }
    j->failed = 1;
    xchg_finished(j);
    return NULL;
}

/* the most bytes in a block of a streamed answer (RAW, BODY_QUERY): HTTP_MAX_REPLY_BYTES; 1.2.1 used the whole queue,
   the current firmware leaves one byte unused (command_target.h CMD_MAX_REPLY_BLOCK) */
static unsigned int http_block(void)
{
    return uci_released_firmware() ? UCI_DATA_QUEUE_SIZE : UCI_DATA_QUEUE_SIZE - 1;
}

/* drop the current exchange without waiting: a finished thread is joined, a busy one is told to stop and left
   to free the job itself */
static void xchg_cleanup(void)
{
    int done;

    if (!x) {
        return;
    }
    if (x->active) {
        pthread_mutex_lock(&x->lock);
        done = x->done;
        if (!done) {
            x->cancel = 1;
            x->abandoned = 1;
        }
        pthread_mutex_unlock(&x->lock);
        if (done) {
            pthread_join(x->thread, NULL);
        } else {
            pthread_detach(x->thread);
            x = NULL;                           /* the thread frees it */
            return;
        }
    }
    xchg_free(x);
    x = NULL;
}

/* ------------------------------------------------------------------------- */
/* command helpers */

/* a string argument: the rest of the command, up to an optional terminating zero (ASSUMPTION) */
static unsigned int arg_len(const uint8_t *p, unsigned int n)
{
    unsigned int i = 0;
    while (i < n && p[i] != 0) {
        i++;
    }
    return i;
}

static header_t *get_header(uint8_t h)
{
    return h < HTTP_SLOTS && headers[h].used ? &headers[h] : NULL;
}

static body_t *get_body(uint8_t h)
{
    return h < HTTP_SLOTS && bodies[h].used ? &bodies[h] : NULL;
}

static void reply_status_why(const char *code, const char *why)
{
    char s[UCI_STAT_QUEUE_SIZE];
    snprintf(s, sizeof(s), "%s: %s", code, why);
    uci_reply_done(s);
}

/* the cursor's container for an addition; NULL for a binary body */
static jnode_t *add_target(body_t *b)
{
    if (b->format == B_BINARY) {
        return NULL;
    }
    if (!b->cursor || (b->cursor->type != J_OBJ && b->cursor->type != J_ARR)) {
        b->cursor = b->root;
    }
    return b->cursor;
}

/* decode one value of the HTTP_CMD_BODY_ADD encoding; NULL on a format error */
static jnode_t *dec_value(const uint8_t *p, unsigned int n, unsigned int *pos, const char *key, unsigned int keylen,
                          int depth)
{
    jnode_t *j;
    unsigned int i = *pos;
    unsigned int cnt;
    unsigned int k;
    if (i >= n || depth > JSON_MAX_DEPTH) {
        return NULL;
    }
    switch (p[i++]) {
        case J_INT:
            if (i + 4 > n) {
                return NULL;
            }
            j = jnew(J_INT, key, keylen);
            j->i = (int32_t)((uint32_t)p[i] | ((uint32_t)p[i + 1] << 8) | ((uint32_t)p[i + 2] << 16)
                             | ((uint32_t)p[i + 3] << 24));
            i += 4;
            break;
        case J_BOOL:
            if (i + 1 > n) {
                return NULL;
            }
            j = jnew(J_BOOL, key, keylen);
            j->i = p[i++] ? 1 : 0;
            break;
        case J_STR:
            if (i + 1 > n || i + 1 + p[i] > n) {
                return NULL;
            }
            j = jnew(J_STR, key, keylen);
            j->slen = p[i];
            j->s = lib_malloc(j->slen + 1);
            memcpy(j->s, p + i + 1, j->slen);
            j->s[j->slen] = 0;
            i += 1 + j->slen;
            break;
        case J_OBJ:
        case J_ARR: {
            int type = p[i - 1];
            if (i + 1 > n) {
                return NULL;
            }
            cnt = p[i++];
            j = jnew(type, key, keylen);
            for (k = 0; k < cnt; k++) {
                jnode_t *c;
                if (type == J_OBJ) {
                    unsigned int kl;
                    if (i >= n || i + 1 + p[i] > n) {
                        jfree(j);
                        return NULL;
                    }
                    kl = p[i];
                    i++;
                    {
                        unsigned int q = i + kl;          /* the value follows the key */
                        c = dec_value(p, n, &q, (const char *)p + i, kl, depth + 1);
                        i = q;
                    }
                } else {
                    c = dec_value(p, n, &i, NULL, 0, depth + 1);
                }
                if (!c) {
                    jfree(j);
                    return NULL;
                }
                jappend(j, c);
            }
            break;
        }
        default:
            return NULL;
    }
    *pos = i;
    return j;
}

/* ------------------------------------------------------------------------- */
/* commands */

static void cmd_header_create(const uint8_t *c, unsigned int n)
{
    /* $06 $11 <VERB> <URL>: "the full resource specifier, including the hostname"; reply 1 byte, the handle;
       "507 NO HEADER SLOT" when none is free */
    unsigned int len;
    unsigned int s = 0;
    unsigned int hs;
    unsigned int he;
    const char *url;
    header_t *h;
    int slot;

    /* fewer than 7 command bytes (a URL under 4 characters) or a verb outside 1-9: "400 BAD COMMAND"
       (http_target.cc cmd_header_create) */
    if (n < 7 || c[2] < 1 || c[2] > 9) {
        uci_reply_done("400 BAD COMMAND");
        return;
    }
    url = (const char *)c + 3;
    len = arg_len(c + 3, n - 3);
    slot = header_alloc();
    if (slot < 0) {
        uci_reply_done("507 NO HEADER SLOT");
        return;
    }
    uci_reply_min_time_us(HTTP_US_HEADER_CREATE);
    h = &headers[slot];
    memset(h, 0, sizeof(*h));
    h->used = 1;
    h->verb = c[2];
    h->port = 80;
    /* "http://" or "https://" (port 443, but no TLS: see the top), then host[:port][/path] (HttpHeaderSlot) */
    if (len >= 7 && strncasecmp(url, "http://", 7) == 0) {
        s = 7;
    } else if (len >= 8 && strncasecmp(url, "https://", 8) == 0) {
        s = 8;
        h->https = 1;
        h->port = 443;
    }
    hs = s;
    while (s < len && url[s] != '/') {
        s++;
    }
    he = s;
    {
        unsigned int colon = hs;
        while (colon < he && url[colon] != ':') {
            colon++;
        }
        h->host = lib_malloc(colon - hs + 1);
        memcpy(h->host, url + hs, colon - hs);
        h->host[colon - hs] = 0;
        if (colon < he) {
            char port[8];
            unsigned int pl = he - colon - 1 < 7 ? he - colon - 1 : 7;
            memcpy(port, url + colon + 1, pl);
            port[pl] = 0;
            h->port = (unsigned int)atoi(port);
        }
    }
    if (s < len) {
        h->path = lib_malloc(len - s + 1);
        memcpy(h->path, url + s, len - s);
        h->path[len - s] = 0;
    } else {
        h->path = lib_strdup("/");
    }
    /* the firmware puts a Host line in the new header at once, without the port (C64 Ultimate 1.2.1:
       "Host: 10.0.0.2" for "10.0.0.2:8064/json"; test/probe.c) */
    header_set(h, "Host", 4, h->host, (unsigned int)strlen(h->host));
    uci_reply_byte((uint8_t)slot);
    uci_reply_done("000 OK");
}

static void cmd_header_add(const uint8_t *c, unsigned int n)
{
    /* $06 $13 <HANDLE> <HEADER LINE>: "Key: Value"; replaces an existing key; "500 BAD FORMAT" otherwise */
    header_t *h;
    const char *line;
    unsigned int len;
    unsigned int i;

    if (n < 7 || !(h = get_header(c[2]))) {
        uci_reply_done("400 BAD COMMAND");              /* http_target.cc cmd_header_add */
        return;
    }
    line = (const char *)c + 3;
    len = arg_len(c + 3, n - 3);
    for (i = 0; i + 1 < len && !(line[i] == ':' && line[i + 1] == ' '); i++) {
    }
    if (i == 0 || i + 1 >= len) {
        /* no ": " (the probe's "400 BAD COMMAND" for "bad" was the length check above) */
        uci_reply_done("500 BAD FORMAT");
        return;
    }
    header_set(h, line, i, line + i + 2, len - i - 2);
    uci_reply_done("000 OK");
}

/* the first line of a header: the request line, or the response's status line */
static void header_first_line(buf_t *b, const header_t *h)
{
    if (h->response) {
        bputs(b, h->first_line ? h->first_line : "");
    } else {
        bputs(b, verbs[h->verb]);
        bputc(b, ' ');
        bputs(b, h->path ? h->path : "/");
        bputs(b, " HTTP/1.1");
    }
}

static void cmd_header_list(const uint8_t *c, unsigned int n)
{
    /* $06 $15 <HANDLE> <INDEX>: 0 = the whole header, 1.. = one "Key: Value" entry;
       "400 INDEX OUT OF BOUNDS" past the end. As the C64 Ultimate 1.2.1 answers: each entry ends in a CR (no LF),
       the whole header is the entries one after the other, without the request or status line */
    header_t *h;
    buf_t b = { NULL, 0, 0 };
    unsigned int i;

    if (n != 4 || !(h = get_header(c[2]))) {
        uci_reply_done("400 BAD COMMAND");              /* http_target.cc cmd_header_list */
        return;
    }
    if (c[3] == 0) {
        for (i = 0; i < h->n; i++) {
            bputs(&b, h->lines[i].key);
            bputs(&b, ": ");
            bputs(&b, h->lines[i].value);
            bputs(&b, "\r");
        }
    } else if (c[3] <= h->n) {
        bputs(&b, h->lines[c[3] - 1].key);
        bputs(&b, ": ");
        bputs(&b, h->lines[c[3] - 1].value);
        bputs(&b, "\r");
    } else {
        uci_reply_done("400 INDEX OUT OF BOUNDS");
        return;
    }
    uci_reply_bytes(b.p, b.len);
    lib_free(b.p);
    uci_reply_done("000 OK");
}

static void cmd_body_add_single(const uint8_t *c, unsigned int n)
{
    /* $06 $23..$27 <HANDLE> <KEYLEN> <KEY> [value]: int (1-4 bytes, signed, LSB first), bool (1 byte),
       string (<LEN> <STRING>), object / array (none; the cursor moves into it).
       ASSUMPTION: in an array the key is ignored; a binary body answers "400 BAD REQUEST" */
    body_t *b;
    jnode_t *t;
    jnode_t *j;
    unsigned int kl;
    unsigned int v;
    int inarr;

    if (n < 4 || !(b = get_body(c[2]))) {
        uci_reply_done("400 BAD COMMAND");              /* http_target.cc cmd_body_add_primitive */
        return;
    }
    if (!(t = add_target(b))) {
        uci_reply_done("500 BAD FORMAT");               /* on a binary body (C64 Ultimate 1.2.1) */
        return;
    }
    kl = c[3];
    v = 4 + kl;
    if (v > n) {
        uci_reply_done("400 BAD COMMAND");
        return;
    }
    inarr = t->type == J_ARR;
    switch (c[1]) {
        case 0x23: {
            unsigned int il = n - v;
            unsigned int k;
            uint32_t u = 0;
            if (il < 1 || il > 4) {
                uci_reply_done("400 BAD COMMAND");
                return;
            }
            for (k = 0; k < il; k++) {
                u |= (uint32_t)c[v + k] << (8 * k);
            }
            if (il < 4 && (c[v + il - 1] & 0x80)) {
                u |= 0xffffffffu << (8 * il);   /* sign extension */
            }
            j = jnew(J_INT, inarr ? NULL : (const char *)c + 4, kl);
            j->i = (int32_t)u;
            break;
        }
        case 0x24:
            if (n - v != 1) {
                uci_reply_done("400 BAD COMMAND");
                return;
            }
            j = jnew(J_BOOL, inarr ? NULL : (const char *)c + 4, kl);
            j->i = c[v] ? 1 : 0;
            break;
        case 0x25:
            if (v + 1 > n || v + 1 + c[v] > n) {
                uci_reply_done("400 BAD COMMAND");
                return;
            }
            j = jnew(J_STR, inarr ? NULL : (const char *)c + 4, kl);
            j->slen = c[v];
            j->s = lib_malloc(j->slen + 1);
            memcpy(j->s, c + v + 1, j->slen);
            j->s[j->slen] = 0;
            break;
        default:                                /* 0x26 object, 0x27 array */
            j = jnew(c[1] == 0x26 ? J_OBJ : J_ARR, inarr ? NULL : (const char *)c + 4, kl);
            break;
    }
    jappend(t, j);
    if (j->type == J_OBJ || j->type == J_ARR) {
        b->cursor = j;                          /* "the current hierarchy level will be at the position of ..." */
    }
    uci_reply_done("000 OK");
}

static void cmd_body_add(const uint8_t *c, unsigned int n)
{
    /* $06 $2D <HANDLE> <ITEMS...>: in an object <KEYLEN> <KEY> <VALUE> entries, in an array <VALUE>s; the cursor does
       not move. ASSUMPTION: a format error adds nothing and answers "400 BAD FORMAT" */
    body_t *b;
    jnode_t *t;
    jnode_t *list = NULL;
    jnode_t *last = NULL;
    jnode_t *j;
    unsigned int i = 3;

    if (n < 4 || !(b = get_body(c[2]))) {
        uci_reply_done("400 BAD COMMAND");              /* http_target.cc cmd_body_add */
        return;
    }
    if (!(t = add_target(b))) {
        uci_reply_done("500 BAD FORMAT");               /* add_encoded on a binary body */
        return;
    }
    while (i < n) {
        if (t->type == J_OBJ) {
            unsigned int kl = c[i];
            unsigned int q = i + 1 + kl;
            if (q > n) {
                j = NULL;
            } else {
                j = dec_value(c, n, &q, (const char *)c + i + 1, kl, 0);
                i = q;
            }
        } else {
            j = dec_value(c, n, &i, NULL, 0, 0);
        }
        if (!j) {
            jfree(list);
            uci_reply_done("400 BAD FORMAT");
            return;
        }
        if (last) {
            last->next = j;
        } else {
            list = j;
        }
        last = j;
    }
    while (list) {
        j = list;
        list = list->next;
        j->next = NULL;
        jappend(t, j);
    }
    uci_reply_done("000 OK");
}

static void cmd_body_path(const uint8_t *c, unsigned int n)
{
    /* $06 $29 REMOVE, $2A QUERY, $2B MOVE: <HANDLE> <PATH>; "400 BAD FORMAT" with the reason when the path leads
       nowhere, "400 BAD REQUEST" for a bad handle */
    body_t *b;
    jnode_t *j;
    const char *why = "BAD PATH";
    buf_t out = { NULL, 0, 0 };

    if (n < 3 || !(b = get_body(c[2]))) {
        uci_reply_done("400 BAD REQUEST");
        return;
    }
    /* a binary body has no JSON root: walk_path answers "500 INTERNAL ERROR: CURRENT OBJECT IS NULL" for QUERY,
       REMOVE and MOVE alike (jpath with root NULL) */
    j = jpath(b->root, (const char *)c + 3, arg_len(c + 3, n - 3), &why);
    if (!j) {
        uci_reply_done(why);                    /* the firmware's whole status text */
        return;
    }
    switch (c[1]) {
        case 0x29:
            if (j == b->root) {
                reply_status_why("400 BAD FORMAT", "CANNOT REMOVE ROOT");
                return;
            }
            if (jcontains(j, b->cursor)) {
                b->cursor = j->parent;
            }
            junlink(j);
            jfree(j);
            break;
        case 0x2a:
            uci_reply_min_time_us(n > 3 ? HTTP_US_BODY_QUERY_KEY : HTTP_US_BODY_QUERY);
            /* streamed like a RAW answer, "000 OK" with every block (http_target.cc cmd_body_query, get_more_data) */
            enc_value(&out, j);
            uci_reply_bytes(out.p, out.len);
            lib_free(out.p);
            uci_reply_streamed();
            uci_reply_block_size(http_block());
            uci_reply_later_status("000 OK");
            break;
        default:
            /* MOVE onto a plain value is accepted too ("000 OK" on the C64 Ultimate 1.2.1); additions then go to
               the root (add_target) and UP goes to its parent */
            b->cursor = j;
            break;
    }
    uci_reply_done("000 OK");
}

static void cmd_exchange(const uint8_t *c, unsigned int n)
{
    /* $06 $31 / $32 <HEADER> <BODY>: body $FF = none. With a body, Content-Type (from the body type) and
       Content-Length are added unless the header has them. The C64 Ultimate 1.2.1 sends just that: the request
       line, the header's lines (Host is one, from HEADER_CREATE), Content-Type, Content-Length (test/probe.c). The
       end of the answer is found from Content-Length or the chunked encoding, or the server closing. */
    header_t *h;
    body_t *b = NULL;
    buf_t req = { NULL, 0, 0 }, bodybytes = { NULL, 0, 0 };
    unsigned int i;
    char tmp[300];

    /* a bad header handle: "400 BAD COMMAND"; a body handle that is not in use (not only $FF) means no body
       (http_target.cc cmd_exchange) */
    if (n < 4 || !(h = get_header(c[2]))) {
        uci_reply_done("400 BAD COMMAND");
        return;
    }
    b = get_body(c[3]);
    if (!h->host || !h->host[0]) {
        uci_reply_done("503 SERVICE UNAVAILABLE");
        return;
    }
    if (b) {
        render_body(&bodybytes, b);
    }
    header_first_line(&req, h);
    bputs(&req, "\r\n");
    if (!header_find(h, "Host", 4)) {
        if (h->port == 80) {
            snprintf(tmp, sizeof(tmp), "Host: %s\r\n", h->host);
        } else {
            snprintf(tmp, sizeof(tmp), "Host: %s:%u\r\n", h->host, h->port);
        }
        bputs(&req, tmp);
    }
    for (i = 0; i < h->n; i++) {
        bputs(&req, h->lines[i].key);
        bputs(&req, ": ");
        bputs(&req, h->lines[i].value);
        bputs(&req, "\r\n");
    }
    if (b && !header_has_exact(h, "Content-Type")) {   /* strcmp in render_with_body: case matters */
        snprintf(tmp, sizeof(tmp), "Content-Type: %s\r\n", body_content_type(b->format));
        bputs(&req, tmp);
    }
    if (b && !header_has_exact(h, "Content-Length")) {
        snprintf(tmp, sizeof(tmp), "Content-Length: %u\r\n", bodybytes.len);
        bputs(&req, tmp);
    }
    bputs(&req, "\r\n");
    if (bodybytes.len) {
        bput(&req, bodybytes.p, bodybytes.len);
    }
    lib_free(bodybytes.p);

    xchg_cleanup();
    uci_reply_min_time_us(c[1] == 0x32 ? HTTP_US_EXCHANGE_RAW : HTTP_US_EXCHANGE_OBJ);
    x = calloc(1, sizeof(*x));
    if (!x || pthread_mutex_init(&x->lock, NULL) != 0) {
        free(x);
        x = NULL;
        lib_free(req.p);
        uci_reply_done("503 SERVICE UNAVAILABLE");
        return;
    }
    uci_allow_get(&x->allow);
    x->raw = c[1] == 0x32;
    x->head = h->verb == 6;
    strncpy(x->host, h->host, sizeof(x->host) - 1);
    x->port = h->port;
    x->req = malloc(req.len);
    memcpy(x->req, req.p, req.len);
    x->reqlen = req.len;
    lib_free(req.p);
    log_message(uci_log, "UCI HTTP: %s http://%s:%u%s", verbs[h->verb], h->host, h->port, h->path);
    if (pthread_create(&x->thread, NULL, xchg_thread, x) != 0) {
        xchg_cleanup();
        uci_reply_done("503 SERVICE UNAVAILABLE");
        return;
    }
    x->active = 1;
    /* the reply is made by http_poll() when the thread is done */
}

/* the thread is done: turn the response into the reply */
static void exchange_finish(void)
{
    int he;
    int hslot;
    int bslot;
    unsigned int hlen;
    unsigned int blen;
    unsigned int i;
    const uint8_t *body;
    buf_t dech = { NULL, 0, 0 };
    char v[128];
    char status[UCI_STAT_QUEUE_SIZE];

    pthread_join(x->thread, NULL);
    x->active = 0;                              /* (joined: xchg_cleanup() only frees it now) */
    he = x->failed ? -1 : header_end(x->resp, x->resplen);
    if (he < 0) {
        log_message(uci_log, "UCI HTTP: failed: %s", x->failed ? x->why : "no valid response");
        xchg_cleanup();
        uci_reply_done("503 SERVICE UNAVAILABLE");
        return;
    }
    hlen = (unsigned int)he - 4;                /* without the empty line */
    body = x->resp + he;
    blen = x->resplen - (unsigned int)he;
    if (x->head) {
        blen = 0;
    } else if (resp_field(x->resp, hlen, "Transfer-Encoding", v, sizeof(v)) && strstr(v, "chunked")) {
        dechunk(body, blen, &dech);
        body = dech.p;
        blen = dech.len;
    } else if (resp_field(x->resp, hlen, "Content-Length", v, sizeof(v))) {
        unsigned long cl = strtoul(v, NULL, 10);
        if (cl < blen) {
            blen = (unsigned int)cl;
        }
    }
    if (blen > HTTP_MAX_BODY) {
        log_message(uci_log, "UCI HTTP: body of %u bytes cut to %u, as the firmware's buffer",
                    blen, (unsigned int)HTTP_MAX_BODY);
        blen = HTTP_MAX_BODY;
    }
    log_message(uci_log, "UCI HTTP: %u header bytes, %u body bytes", hlen, blen);

    if (x->raw) {
        /* DO_EXCHANGE_RAW: "the status channel will contain the entire response header, limited to 256 bytes";
           the data channel the body "as is" (here after removing a chunked transfer encoding) */
        /* C64 Ultimate 1.2.1: the status of the first block is the header including the empty line, every later
           block's status is "000 OK" (test/probe.c) */
        unsigned int sl = hlen + 4 < sizeof(status) - 1 ? hlen + 4 : (unsigned int)sizeof(status) - 1;
        memcpy(status, x->resp, sl);
        status[sl] = 0;
        if (blen) {
            uci_reply_bytes(body, blen);
        }
        uci_reply_later_status("000 OK");
        uci_reply_streamed();
        uci_reply_block_size(http_block());
        uci_reply_done(status);
    } else {
        /* DO_EXCHANGE_OBJ: a new header object and body object; data = their two handles; status = "the
           information given in the header of the response, including the response code" (ASSUMPTION: the status
           line without the protocol, e.g. "200 OK") */
        header_t *h;
        body_t *b;
        jnode_t *root = NULL;
        unsigned int ls = 0;
        unsigned int le;
        unsigned int s;

        /* the body must be JSON: else "400 NO VALID JSON" and no handles (C64 Ultimate 1.2.1 for a text/plain
           answer; test/probe.c). ASSUMPTION: the Content-Type does not matter, only whether the body parses */
        jnode_t *root0 = json_parse(body, blen);
        if (!root0 || (root0->type != J_OBJ && root0->type != J_ARR)) {
            jfree(root0);
            lib_free(dech.p);
            xchg_cleanup();
            uci_reply_done("400 NO VALID JSON");
            return;
        }
        hslot = header_alloc();
        bslot = body_alloc();
        if (hslot < 0 || bslot < 0) {
            jfree(root0);
            lib_free(dech.p);
            xchg_cleanup();
            uci_reply_done(hslot < 0 ? "507 NO HEADER SLOT" : "507 NO DATA SLOT");
            return;
        }
        h = &headers[hslot];
        memset(h, 0, sizeof(*h));
        h->used = 1;
        h->response = 1;
        /* status line, then "Key: Value" lines */
        for (le = 0; le < hlen && x->resp[le] != '\r' && x->resp[le] != '\n'; le++) {
        }
        h->first_line = lib_malloc(le + 1);
        memcpy(h->first_line, x->resp, le);
        h->first_line[le] = 0;
        for (s = 0; s < le && x->resp[s] != ' '; s++) {
        }
        snprintf(status, sizeof(status), "%s", s < le ? h->first_line + s + 1 : h->first_line);
        ls = le;
        while (ls < hlen) {
            while (ls < hlen && (x->resp[ls] == '\r' || x->resp[ls] == '\n')) {
                ls++;
            }
            for (le = ls; le < hlen && x->resp[le] != '\r' && x->resp[le] != '\n'; le++) {
            }
            for (i = ls; i < le && x->resp[i] != ':'; i++) {
            }
            if (i < le && i > ls) {
                unsigned int vs = i + 1;
                while (vs < le && (x->resp[vs] == ' ' || x->resp[vs] == '\t')) {
                    vs++;
                }
                header_set(h, (const char *)x->resp + ls, i - ls, (const char *)x->resp + vs, le - vs);
            }
            ls = le;
        }

        b = &bodies[bslot];
        memset(b, 0, sizeof(*b));
        root = root0;
        b->used = 1;
        b->format = root->type == J_ARR ? B_JSON_ARRAY : B_JSON_OBJECT;
        b->root = b->cursor = root;
        uci_reply_byte((uint8_t)hslot);
        uci_reply_byte((uint8_t)bslot);
        uci_reply_done(status);
    }
    lib_free(dech.p);
    xchg_cleanup();
}

static void http_poll(void)
{
    if (x && x->active && xchg_done(x)) {
        exchange_finish();
    }
}

static void http_command(const uint8_t *c, unsigned int n)
{
    body_t *b;
    header_t *h;
    int i;

    if (n < 2) {
        uci_reply_done("400 BAD COMMAND");
        return;
    }
    switch (c[1]) {
        case 0x01:  /* HTTP_CMD_IDENTIFY */
            uci_reply_string("ULTIMATE HTTP TARGET V1.0");
            uci_reply_done("000 OK");
            break;
        case 0x10:  /* HTTP_CMD_FREE_ALL: "will never fail" */
            for (i = 0; i < HTTP_SLOTS; i++) {
                header_clear(&headers[i]);
                body_clear(&bodies[i]);
            }
            uci_reply_done("000 OK");
            break;
        case 0x11:
            cmd_header_create(c, n);
            break;
        case 0x12:  /* HTTP_CMD_HEADER_FREE: "will never fail" */
            if (n >= 3 && c[2] < HTTP_SLOTS) {
                header_clear(&headers[c[2]]);
            }
            uci_reply_done("000 OK");
            break;
        case 0x13:
            uci_reply_min_time_us(HTTP_US_HEADER_ADD);
            cmd_header_add(c, n);
            break;
        case 0x14: {  /* HTTP_CMD_HEADER_QUERY: $06 $14 <HANDLE> <KEY>; "404 KEY NOT PRESENT" */
            hline_t *l;
            uci_reply_min_time_us(HTTP_US_HEADER_QUERY);
            if (n < 4 || !(h = get_header(c[2]))) {
                uci_reply_done("400 BAD COMMAND");      /* http_target.cc cmd_header_query */
                break;
            }
            l = header_find(h, (const char *)c + 3, arg_len(c + 3, n - 3));
            if (!l) {
                uci_reply_done("404 KEY NOT PRESENT");
                break;
            }
            uci_reply_string(l->value);
            uci_reply_done("000 OK");
            break;
        }
        case 0x15:
            uci_reply_min_time_us(HTTP_US_HEADER_LIST);
            cmd_header_list(c, n);
            break;
        case 0x21: {  /* HTTP_CMD_BODY_CREATE: $06 $21 <FORMAT>; "507 NO DATA SLOT" */
            int slot;
            uci_reply_min_time_us(HTTP_US_BODY_CREATE);
            if (n != 3) {
                uci_reply_done("400 BAD COMMAND");      /* http_target.cc cmd_body_create */
                break;
            }
            if (c[2] < B_BINARY || c[2] > B_URL_ENCODED) {
                uci_reply_done("500 BAD FORMAT");
                break;
            }
            slot = body_alloc();
            if (slot < 0) {
                uci_reply_done("507 NO DATA SLOT");
                break;
            }
            body_init(&bodies[slot], c[2]);
            uci_reply_byte((uint8_t)slot);
            uci_reply_done("000 OK");
            break;
        }
        case 0x22:  /* HTTP_CMD_BODY_FREE: "will never fail" */
            if (n >= 3 && c[2] < HTTP_SLOTS) {
                body_clear(&bodies[c[2]]);
            }
            uci_reply_done("000 OK");
            break;
        case 0x23: case 0x24: case 0x25: case 0x26: case 0x27:
            cmd_body_add_single(c, n);
            break;
        case 0x28:  /* HTTP_CMD_BODY_UP: "No error is generated when the pointer is already in the root" */
            if (n < 3 || !(b = get_body(c[2]))) {
                uci_reply_done("400 BAD COMMAND");      /* http_target.cc cmd_body_up */
                break;
            }
            if (b->cursor && b->cursor->parent) {
                b->cursor = b->cursor->parent;
            }
            uci_reply_done("000 OK");
            break;
        case 0x29: case 0x2a: case 0x2b:
            cmd_body_path(c, n);
            break;
        case 0x2c:  /* HTTP_CMD_BODY_ADD_BINARY: only on a binary body, else "400 BAD REQUEST"; a bad handle
                       "400 BAD COMMAND" (http_target.cc cmd_body_add_binary) */
            if (n < 3 || !(b = get_body(c[2]))) {
                uci_reply_done("400 BAD COMMAND");
                break;
            }
            if (b->format != B_BINARY) {
                uci_reply_done("400 BAD REQUEST");
                break;
            }
            if (b->binlen + (n - 3) > b->binsize) {
                b->binsize = (b->binlen + (n - 3)) * 2;
                b->bin = lib_realloc(b->bin, b->binsize);
            }
            memcpy(b->bin + b->binlen, c + 3, n - 3);
            b->binlen += n - 3;
            uci_reply_done("000 OK");
            break;
        case 0x2d:
            cmd_body_add(c, n);
            break;
        case 0x2e:  /* HTTP_CMD_BODY_CLEAR: back to the state right after BODY_CREATE */
            if (n < 3 || !(b = get_body(c[2]))) {
                uci_reply_done("400 BAD REQUEST");
                break;
            }
            {
                int fmt = b->format;
                body_clear(b);
                body_init(b, fmt);
            }
            uci_reply_done("000 OK");
            break;
        case 0x31: case 0x32:
            cmd_exchange(c, n);
            break;
        default:
            uci_reply_done("400 BAD COMMAND");   /* ASSUMPTION: an unknown command is a "bad command" */
            break;
    }
}

static void http_abort(void)
{
    xchg_cleanup();
}

static void http_shutdown(void)
{
    int i;
    xchg_cleanup();
    for (i = 0; i < HTTP_SLOTS; i++) {
        header_clear(&headers[i]);
        body_clear(&bodies[i]);
    }
}

/* a C64 reset: an exchange in flight is dropped (by the transport's abort). The handles: "Header and body resources
   are not automatically released when the Commodore 64 is reset" (HTTP_CMD_FREE_ALL), as on the C64 Ultimate 1.2.1
   (test/http-reset.c); the current firmware frees them all (http_target.cc c64_reset -> release_all) */
static void http_reset(void)
{
    if (!uci_released_firmware()) {
        http_shutdown();
    }
}

const uci_target_t uci_target_http = {
    0x06, "HTTP", http_command, http_poll, http_abort, http_reset, http_shutdown, NULL
};

#endif  /* HAVE_NETWORK */
