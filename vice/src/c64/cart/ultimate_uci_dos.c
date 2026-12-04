/*
 * ultimate_uci_dos.c - Ultimate Command Interface: Ultimate DOS targets $01/$02.
 *
 * Written by
 *  David Carlin <dcarlin@apache.org> (IDENTIFY, GET_TIME)
 *  retro-modern.net (files, directories, LOAD_REU/SAVE_REU on a host folder)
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
 * Facts from ultimate_dos_target.rst (1541u-documentation) and the firmware source (software/io/command_interface/
 * dos.cc, github.com/GideonZ/1541ultimate): the reply and status texts below are the firmware's.
 *
 * The file system is a host folder (UltimateUCIDosRoot) shown as "/". On a real Ultimate "/" holds the drives
 * (SD, Usb0, Temp, ...); a folder with sub-folders of those names gives the same paths. Without a folder the file
 * commands answer "21,UNKNOWN COMMAND", as before.
 *
 * Programs that use it: FABULA U64 (OPEN_FILE, LOAD_REU, SAVE_REU, CHANGE_DIR, OPEN_DIR/READ_DIR for its search).
 */

#include "vice.h"

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

#include "lib.h"
#include "log.h"
#include "reu.h"
#include "ultimate_uci_target.h"

#define DOS_CMD_IDENTIFY       0x01
#define DOS_CMD_OPEN_FILE      0x02
#define DOS_CMD_CLOSE_FILE     0x03
#define DOS_CMD_READ_DATA      0x04
#define DOS_CMD_WRITE_DATA     0x05
#define DOS_CMD_FILE_SEEK      0x06
#define DOS_CMD_FILE_INFO      0x07
#define DOS_CMD_FILE_STAT      0x08
#define DOS_CMD_DELETE_FILE    0x09
#define DOS_CMD_RENAME_FILE    0x0a
#define DOS_CMD_CHANGE_DIR     0x11
#define DOS_CMD_GET_PATH       0x12
#define DOS_CMD_OPEN_DIR       0x13
#define DOS_CMD_READ_DIR       0x14
#define DOS_CMD_COPY_UI_PATH   0x15
#define DOS_CMD_CREATE_DIR     0x16
#define DOS_CMD_LOAD_REU       0x21
#define DOS_CMD_SAVE_REU       0x22
#define DOS_CMD_GET_TIME       0x26

/* open modes (filesystem/fs_errors_flags.h) */
#define FA_READ             0x01
#define FA_WRITE            0x02
#define FA_CREATE_NEW       0x04
#define FA_CREATE_ALWAYS    0x08
#define FA_OPEN_ALWAYS      0x10

/* FAT attributes, as READ_DIR and FILE_INFO report them */
#define AM_RDO  0x01
#define AM_DIR  0x10
#define AM_ARC  0x20

#define PATH_MAX_LEN 512

/* the firmware has two instances, each with its own path, file and listing */
typedef struct dos_s {
    char path[PATH_MAX_LEN];    /* "/" or "/A/B/" (the firmware's form: with a slash at the end) */
    FILE *file;
    char file_name[PATH_MAX_LEN * 2];   /* its host path, for FILE_INFO */
    char **list;                /* the listing of the path (CHANGE_DIR, OPEN_DIR) */
    uint8_t *list_attr;
    int list_n;
    int list_size;
} dos_t;

static dos_t dos[2] = { { "/", NULL, "", NULL, NULL, 0, 0 }, { "/", NULL, "", NULL, NULL, 0, 0 } };

/* ------------------------------------------------------------------------- */
/* paths */

/* the DOS path \a p changed by \a arg (absolute "/X/Y", relative "X", "..", several parts with "/"), into \a out;
   ".." above "/" stays at "/" (Path::cd), so nothing outside the root can be named */
static void path_join(const char *p, const char *arg, char *out)
{
    char buf[PATH_MAX_LEN * 2];
    char *parts[64];
    int n = 0, i;
    char *s, *tok;

    if (arg[0] == '/') {
        snprintf(buf, sizeof(buf), "%s", arg);
    } else {
        snprintf(buf, sizeof(buf), "%s/%s", p, arg);
    }
    for (s = buf; (tok = strtok(s, "/")) != NULL; s = NULL) {
        if (!strcmp(tok, ".") || !tok[0]) {
            continue;
        }
        if (!strcmp(tok, "..")) {
            if (n) {
                n--;
            }
            continue;
        }
        if (n < 64) {
            parts[n++] = tok;
        }
    }
    out[0] = '/';
    out[1] = 0;
    for (i = 0; i < n; i++) {
        size_t l = strlen(out);
        snprintf(out + l, PATH_MAX_LEN - l, "%s/", parts[i]);
    }
}

/* the host path of the DOS path \a p (without the slash at the end) */
static void host_path(const char *p, char *out, size_t size)
{
    size_t l;
    snprintf(out, size, "%s%s", uci_dos_root(), p);
    l = strlen(out);
    while (l > 1 && out[l - 1] == '/') {
        out[--l] = 0;
    }
}

/* the host path of the name \a name in the current directory of \a d */
static void host_name(dos_t *d, const char *name, char *out, size_t size)
{
    char p[PATH_MAX_LEN];
    path_join(d->path, name, p);
    host_path(p, out, size);
}

/* FileSystem::get_error_string for an errno */
static const char *error_string(int e)
{
    switch (e) {
        case ENOENT:
            return "FILE DOESN'T EXIST";
        case ENOTDIR:
            return "PATH DOESN'T EXIST";
        case EACCES:
        case EPERM:
            return "ACCESS DENIED";
        case EEXIST:
            return "FILE EXISTS";
        case EROFS:
            return "WRITE PROTECTED";
        case ENAMETOOLONG:
        case EINVAL:
            return "INVALID NAME";
        default:
            return "DISK ERROR";
    }
}

/* ------------------------------------------------------------------------- */
/* listing */

static void list_free(dos_t *d)
{
    int i;
    for (i = 0; i < d->list_n; i++) {
        lib_free(d->list[i]);
    }
    d->list_n = 0;
}

static int list_cmp(const void *a, const void *b)
{
    return strcmp(*(char * const *)a, *(char * const *)b);
}

/* read the directory of the DOS path \a p into d->list; 0 ok, -1 cannot */
static int list_read(dos_t *d, const char *p)
{
    char hp[PATH_MAX_LEN * 2], full[PATH_MAX_LEN * 3];
    DIR *dir;
    struct dirent *e;
    struct stat st;
    int i;

    host_path(p, hp, sizeof(hp));
    dir = opendir(hp);
    if (dir == NULL) {
        return -1;
    }
    list_free(d);
    while ((e = readdir(dir)) != NULL) {
        if (e->d_name[0] == '.') {  /* ".", "..", and the host's hidden files (.DS_Store) */
            continue;
        }
        if (d->list_n == d->list_size) {
            d->list_size = d->list_size ? d->list_size * 2 : 64;
            d->list = lib_realloc(d->list, d->list_size * sizeof(*d->list));
            d->list_attr = lib_realloc(d->list_attr, d->list_size);
        }
        d->list[d->list_n++] = lib_strdup(e->d_name);
    }
    closedir(dir);
    /* FAT gives the order of creation; the host's order is arbitrary, sorted it is at least the same each time */
    qsort(d->list, d->list_n, sizeof(*d->list), list_cmp);
    for (i = 0; i < d->list_n; i++) {
        snprintf(full, sizeof(full), "%s/%s", hp, d->list[i]);
        d->list_attr[i] = AM_ARC;
        if (stat(full, &st) == 0) {
            if (S_ISDIR(st.st_mode)) {
                d->list_attr[i] = AM_DIR;
            } else if (!(st.st_mode & S_IWUSR)) {
                d->list_attr[i] |= AM_RDO;
            }
        }
    }
    return 0;
}

/* ------------------------------------------------------------------------- */

/* the 32-bit little-endian number at \a p */
static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* FILE_INFO / FILE_STAT reply: size(4) date(2) time(2) extension(3) attrib(1) name, FAT-coded date and time */
static int reply_info(const char *hp)
{
    struct stat st;
    struct tm *tm;
    uint8_t b[12];
    const char *name = strrchr(hp, '/');
    const char *dot;
    char nm[64];
    uint16_t date, tim;
    int i;

    if (stat(hp, &st) != 0) {
        return -1;
    }
    name = name ? name + 1 : hp;
    tm = localtime(&st.st_mtime);
    date = (uint16_t)(((tm->tm_year - 80) << 9) | ((tm->tm_mon + 1) << 5) | tm->tm_mday);
    tim = (uint16_t)((tm->tm_hour << 11) | (tm->tm_min << 5) | (tm->tm_sec / 2));
    b[0] = (uint8_t)st.st_size;
    b[1] = (uint8_t)(st.st_size >> 8);
    b[2] = (uint8_t)(st.st_size >> 16);
    b[3] = (uint8_t)(st.st_size >> 24);
    b[4] = (uint8_t)date;
    b[5] = (uint8_t)(date >> 8);
    b[6] = (uint8_t)tim;
    b[7] = (uint8_t)(tim >> 8);
    b[8] = b[9] = b[10] = ' ';
    dot = strrchr(name, '.');
    if (dot && !S_ISDIR(st.st_mode)) {
        for (i = 0; i < 3 && dot[1 + i]; i++) {
            b[8 + i] = (uint8_t)toupper((unsigned char)dot[1 + i]);
        }
    }
    b[11] = S_ISDIR(st.st_mode) ? AM_DIR : AM_ARC;
    uci_reply_bytes(b, 12);
    snprintf(nm, sizeof(nm), "%s", name);      /* strncpy(dos_info.filename, lfname, 63) */
    uci_reply_string(nm);
    return 0;
}

/* LOAD_REU / SAVE_REU: $01 $21|$22 addr(4) len(4) */
static void reu_transfer(dos_t *d, const uint8_t *c, unsigned int n, int load)
{
    uint32_t addr, len, done = 0;
    const char *status = "00,OK";
    const char *err = NULL;
    char text[64];
    uint8_t *buf;

    if (!d->file) {
        uci_reply_done("85,NO FILE OPEN");
        return;
    }
    addr = n >= 6 ? le32(c + 2) : 0;
    len = n >= 10 ? le32(c + 6) : 0;
    addr &= 0x00ffffff;
    len &= 0x01ffffff;                  /* "one bit more in order to save the whole 16 MB REU" */
    if (addr + len > 0x01000000) {
        len = 0x01000000 - addr;
        status = "02,REQUEST TRUNCATED";
    }
    buf = lib_malloc(len ? len : 1);
    if (load) {
        size_t got = fread(buf, 1, len, d->file);
        if (ferror(d->file)) {
            err = error_string(errno);
        }
        done = reu_host_copy(addr, buf, (unsigned int)got, 1);
        if (done < got) {
            log_warning(uci_log, "DOS LOAD_REU: only $%x of $%x bytes fit into the REU (enabled? size?)",
                        (unsigned int)done, (unsigned int)got);
        }
        snprintf(text, sizeof(text), "$%6x BYTES LOADED TO REU $%6x", (unsigned int)done, (unsigned int)addr);
        uci_reply_bytes((const uint8_t *)text, 35);
    } else {
        unsigned int have = reu_host_copy(addr, buf, len, 0);
        if (have < len) {
            memset(buf + have, 0xff, len - have);   /* nothing behind the configured size */
        }
        done = (uint32_t)fwrite(buf, 1, len, d->file);
        if (done < len) {
            err = error_string(errno);
        }
        fflush(d->file);
        snprintf(text, sizeof(text), "$%6x BYTES SAVED FROM REU $%6x", (unsigned int)done, (unsigned int)addr);
        uci_reply_bytes((const uint8_t *)text, 36);
    }
    lib_free(buf);
    uci_reply_done(err ? err : status);
}

static void dos_files(dos_t *d, const uint8_t *c, unsigned int n)
{
    char arg[PATH_MAX_LEN];
    char hp[PATH_MAX_LEN * 2];
    unsigned int al = n > 2 ? n - 2 : 0;

    /* the argument from byte 2 as a string ("command->message[command->length] = 0") */
    if (al >= sizeof(arg)) {
        al = sizeof(arg) - 1;
    }
    memcpy(arg, c + 2, al);
    arg[al] = 0;

    switch (c[1]) {
        case DOS_CMD_OPEN_FILE: {
            /* $01 $02 mode name */
            int mode = n >= 3 ? c[2] : 0;
            const char *name = n >= 3 ? arg + 1 : "";
            struct stat st;
            int exists;
            const char *how;

            if (d->file) {          /* "a second OPEN replaces the first" */
                fclose(d->file);
                d->file = NULL;
            }
            host_name(d, name, hp, sizeof(hp));
            exists = stat(hp, &st) == 0;
            if (exists && S_ISDIR(st.st_mode)) {
                uci_reply_done("ACCESS DENIED");
                break;
            }
            if (mode & FA_CREATE_ALWAYS) {
                how = "w+b";
            } else if (mode & FA_CREATE_NEW) {
                if (exists) {
                    uci_reply_done("FILE EXISTS");
                    break;
                }
                how = "w+b";
            } else if (mode & FA_OPEN_ALWAYS) {
                how = exists ? ((mode & FA_WRITE) ? "r+b" : "rb") : "w+b";
            } else if (mode & FA_WRITE) {
                how = "r+b";
            } else {
                how = "rb";
            }
            d->file = fopen(hp, how);
            if (!d->file) {
                uci_reply_done(error_string(errno));
                break;
            }
            snprintf(d->file_name, sizeof(d->file_name), "%s", hp);
            uci_reply_done("00,OK");
            break;
        }
        case DOS_CMD_CLOSE_FILE:
            if (d->file) {
                fclose(d->file);
                d->file = NULL;
                uci_reply_done("00,OK");
            } else {
                uci_reply_done("84,NO FILE TO CLOSE");
            }
            break;
        case DOS_CMD_READ_DATA: {
            /* $01 $04 len(2): the bytes in blocks of 512 (get_more_data), with an empty status */
            unsigned int want = n >= 4 ? (unsigned int)(c[2] | (c[3] << 8)) : 0;
            uint8_t buf[512];
            if (!d->file) {
                uci_reply_done("85,NO FILE OPEN");
                break;
            }
            uci_reply_block_size(512);
            while (want) {
                size_t k = want > 512 ? 512 : want;
                size_t got = fread(buf, 1, k, d->file);
                uci_reply_bytes(buf, (unsigned int)got);
                want -= (unsigned int)got;
                if (got < k) {
                    break;
                }
            }
            uci_reply_done(ferror(d->file) ? error_string(errno) : "");
            break;
        }
        case DOS_CMD_WRITE_DATA:
            /* $01 $05 x x data (the data from byte 4) */
            if (!d->file) {
                uci_reply_done("85,NO FILE OPEN");
                break;
            }
            if (n > 4 && fwrite(c + 4, 1, n - 4, d->file) < n - 4) {
                uci_reply_done(error_string(errno));
                break;
            }
            fflush(d->file);
            uci_reply_done("00,OK");
            break;
        case DOS_CMD_FILE_SEEK:
            if (!d->file) {
                uci_reply_done("85,NO FILE OPEN");
                break;
            }
            if (fseek(d->file, n >= 6 ? (long)le32(c + 2) : 0, SEEK_SET) != 0) {
                uci_reply_done(error_string(errno));
                break;
            }
            uci_reply_done("00,OK");
            break;
        case DOS_CMD_FILE_INFO:
            if (!d->file) {
                uci_reply_done("85,NO FILE OPEN");
                break;
            }
            fflush(d->file);
            uci_reply_done(reply_info(d->file_name) ? "82,FILE NOT FOUND" : "00,OK");
            break;
        case DOS_CMD_FILE_STAT:
            host_name(d, arg, hp, sizeof(hp));
            uci_reply_done(reply_info(hp) ? "82,FILE NOT FOUND" : "00,OK");
            break;
        case DOS_CMD_DELETE_FILE:
            host_name(d, arg, hp, sizeof(hp));
            uci_reply_done(remove(hp) == 0 ? "00,OK" : error_string(errno));
            break;
        case DOS_CMD_RENAME_FILE: {
            /* $01 $0A old 0 new */
            char hp2[PATH_MAX_LEN * 2];
            size_t ol = strlen(arg);
            const char *newname = ol + 1 < al ? arg + ol + 1 : "";
            host_name(d, arg, hp, sizeof(hp));
            host_name(d, newname, hp2, sizeof(hp2));
            uci_reply_done(rename(hp, hp2) == 0 ? "00,OK" : error_string(errno));
            break;
        }
        case DOS_CMD_CHANGE_DIR: {
            /* Dos::cd: the new path counts if its directory can be read, else "83,NO SUCH DIRECTORY" and the old
               one stays */
            char p[PATH_MAX_LEN];
            path_join(d->path, arg, p);
            if (list_read(d, p) == 0) {
                strcpy(d->path, p);
                uci_reply_done("00,OK");
            } else {
                uci_reply_done("83,NO SUCH DIRECTORY");
            }
            break;
        }
        case DOS_CMD_GET_PATH:
            uci_reply_string(d->path);
            uci_reply_done("00,OK");
            break;
        case DOS_CMD_OPEN_DIR:
            if (list_read(d, d->path) != 0) {
                uci_reply_done("86,CAN'T READ DIRECTORY");
            } else {
                uci_reply_done(d->list_n ? "00,OK" : "01,DIRECTORY EMPTY");
            }
            break;
        case DOS_CMD_READ_DIR: {
            /* one entry per block: attribute byte, then the name; "00,OK" with the last */
            int i;
            if (d->list_n == 0) {
                uci_reply_done("87,INTERNAL ERROR");
                break;
            }
            for (i = 0; i < d->list_n; i++) {
                uci_reply_byte(d->list_attr[i]);
                uci_reply_string(d->list[i]);
                uci_reply_block_end();
            }
            uci_reply_done("00,OK");
            break;
        }
        case DOS_CMD_COPY_UI_PATH:
            uci_reply_done("99,FUNCTION NOT IMPLEMENTED");
            break;
        case DOS_CMD_CREATE_DIR:
            host_name(d, arg, hp, sizeof(hp));
#ifdef _WIN32
            uci_reply_done(mkdir(hp) == 0 ? "00,OK" : error_string(errno));
#else
            uci_reply_done(mkdir(hp, 0777) == 0 ? "00,OK" : error_string(errno));
#endif
            break;
        case DOS_CMD_LOAD_REU:
            reu_transfer(d, c, n, 1);
            break;
        case DOS_CMD_SAVE_REU:
            reu_transfer(d, c, n, 0);
            break;
        default:
            uci_reply_done("21,UNKNOWN COMMAND");
            break;
    }
}

static void dos_command(dos_t *d, const uint8_t *c, unsigned int n)
{
    if (n >= 2 && c[1] == DOS_CMD_IDENTIFY) {
        /* DOS_CMD_IDENTIFY: "an identification string, such as ULTIMATE-II DOS V1.0"; 1.2 is the version that
           has GET_TIME */
        uci_reply_string("ULTIMATE-II DOS V1.2");
        uci_reply_done("00,OK");
    } else if (n >= 2 && c[1] == DOS_CMD_GET_TIME) {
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
    } else if (n >= 2 && uci_dos_root()[0]) {
        dos_files(d, c, n);
    } else {
        uci_reply_done("21,UNKNOWN COMMAND");
    }
}

static void dos1_command(const uint8_t *c, unsigned int n)
{
    dos_command(&dos[0], c, n);
}

static void dos2_command(const uint8_t *c, unsigned int n)
{
    dos_command(&dos[1], c, n);
}

static void dos_shutdown(dos_t *d)
{
    if (d->file) {
        fclose(d->file);
        d->file = NULL;
    }
    list_free(d);
    lib_free(d->list);
    lib_free(d->list_attr);
    d->list = NULL;
    d->list_attr = NULL;
    d->list_size = 0;
}

static void dos1_shutdown(void)
{
    dos_shutdown(&dos[0]);
}

static void dos2_shutdown(void)
{
    dos_shutdown(&dos[1]);
}

/* "Two instances of this DOS are located at targets 1 and 2" (core_uci_architecture, "Queues") */
const uci_target_t uci_target_dos1 = { 0x01, "DOS 1", dos1_command, NULL, NULL, NULL, dos1_shutdown, NULL };
const uci_target_t uci_target_dos2 = { 0x02, "DOS 2", dos2_command, NULL, NULL, NULL, dos2_shutdown, NULL };
