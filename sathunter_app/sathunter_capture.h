/*
 * SatHunter — portable SD-card capture table (deduplicated, CSV serialisable).
 * Pure C99, no Flipper dependencies, so it can be unit-tested on a PC.
 *
 * A real (non-Demo) satellite is "captured" while it is locked (used in the
 * fix) or has SNR >= SH_CAP_SNR_MIN. One row per unique constellation+PRN.
 *
 * CSV format (/ext/apps_data/sathunter/captures.csv):
 *   constellation,prn,best_snr,min_elev,max_elev,last_az,locked_seen,captures_count
 *   GPS,7,41,12,77,95,1,5
 */
#ifndef SATHUNTER_CAPTURE_H
#define SATHUNTER_CAPTURE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#include "sathunter_nmea.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SH_CAP_MAX      128u
#define SH_CAP_SNR_MIN  30u
#define SH_CAP_HEADER   "constellation,prn,best_snr,min_elev,max_elev,last_az,locked_seen,captures_count"

typedef struct {
    uint8_t cons;
    uint16_t prn;
    uint8_t best_snr;
    int8_t min_elev; /* 91 = unknown */
    int8_t max_elev; /* -1 = unknown */
    int16_t last_az; /* -1 = unknown */
    bool locked_seen;
    uint16_t captures_count; /* number of snapshots in which it qualified */
} ShCapture;

typedef struct {
    ShCapture items[SH_CAP_MAX];
    uint8_t count;
    bool dirty; /* needs writing to SD */
    uint16_t dropped_full; /* new satellites ignored because the table was full */
} ShCaptureTable;

static inline void sh_cap_init(ShCaptureTable* t) {
    memset(t, 0, sizeof(*t));
}

static inline int sh_cap_find(const ShCaptureTable* t, uint8_t cons, uint16_t prn) {
    for(uint8_t i = 0; i < t->count; i++) {
        if(t->items[i].cons == cons && t->items[i].prn == prn) return i;
    }
    return -1;
}

static inline bool sh_cap_qualifies(const ShSat* s) {
    return s->locked || s->snr >= SH_CAP_SNR_MIN;
}

/* Record one observation. Returns true if the satellite is now (or already) in the table. */
static inline bool sh_cap_observe(ShCaptureTable* t, const ShSat* s, bool demo) {
    if(demo) return false; /* never log Demo sky */
    if(!sh_cap_qualifies(s)) return false;
    if(s->cons == ShConstUnknown || s->prn == 0) return false;

    int idx = sh_cap_find(t, s->cons, s->prn);
    if(idx < 0) {
        if(t->count >= SH_CAP_MAX) {
            t->dropped_full++;
            return false;
        }
        ShCapture* c = &t->items[t->count++];
        memset(c, 0, sizeof(*c));
        c->cons = s->cons;
        c->prn = s->prn;
        c->best_snr = s->snr;
        c->min_elev = (s->elev >= 0) ? s->elev : 91;
        c->max_elev = (s->elev >= 0) ? s->elev : -1;
        c->last_az = s->az;
        c->locked_seen = s->locked;
        c->captures_count = 1;
        t->dirty = true;
        return true;
    }

    ShCapture* c = &t->items[idx];
    if(c->captures_count < 0xFFFF) c->captures_count++;
    if(s->az >= 0) c->last_az = s->az;
    if(s->locked && !c->locked_seen) {
        c->locked_seen = true;
        t->dirty = true;
    }
    if(s->snr > c->best_snr) {
        c->best_snr = s->snr;
        t->dirty = true;
    }
    if(s->elev >= 0) {
        if(s->elev < c->min_elev) {
            c->min_elev = s->elev;
            t->dirty = true;
        }
        if(s->elev > c->max_elev) {
            c->max_elev = s->elev;
            /* max elevation alone does not force a write; saved on next flush */
        }
    }
    return true;
}

/* Record every qualifying satellite of a snapshot. Returns number of qualifying sats. */
static inline uint8_t sh_cap_observe_state(ShCaptureTable* t, const ShState* st, bool demo) {
    if(demo) return 0;
    uint8_t n = 0;
    for(uint8_t i = 0; i < st->count; i++) {
        if(sh_cap_observe(t, &st->sats[i], false)) n++;
    }
    return n;
}

static inline uint8_t sh_const_from_code(const char* code) {
    if(strncmp(code, "GPS", 3) == 0) return ShConstGps;
    if(strncmp(code, "GLO", 3) == 0) return ShConstGlonass;
    if(strncmp(code, "GAL", 3) == 0) return ShConstGalileo;
    if(strncmp(code, "BDS", 3) == 0) return ShConstBeidou;
    if(strncmp(code, "QZS", 3) == 0) return ShConstQzss;
    if(strncmp(code, "NIC", 3) == 0) return ShConstNavic;
    return ShConstUnknown;
}

/* Merge one CSV row (used when loading). Existing rows keep the best values. */
static inline bool sh_cap_parse_row(ShCaptureTable* t, const char* row) {
    char buf[96];
    strncpy(buf, row, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = 0;
    size_t L = strlen(buf);
    while(L && (buf[L - 1] == '\r' || buf[L - 1] == '\n' || buf[L - 1] == ' ')) buf[--L] = 0;
    if(L == 0) return false;
    if(strncmp(buf, "constellation", 13) == 0) return false;

    char* f[8];
    int n = 0;
    f[n++] = buf;
    for(char* p = buf; *p; p++) {
        if(*p == ',') {
            *p = 0;
            if(n < 8) f[n++] = p + 1;
        }
    }
    if(n < 8) return false;
    uint8_t cons = sh_const_from_code(f[0]);
    int prn = atoi(f[1]);
    if(cons == ShConstUnknown || prn <= 0 || prn > 999) return false;

    int idx = sh_cap_find(t, cons, (uint16_t)prn);
    ShCapture* c;
    if(idx < 0) {
        if(t->count >= SH_CAP_MAX) return false;
        c = &t->items[t->count++];
        memset(c, 0, sizeof(*c));
        c->cons = cons;
        c->prn = (uint16_t)prn;
        c->min_elev = 91;
        c->max_elev = -1;
        c->last_az = -1;
    } else {
        c = &t->items[idx];
    }
    int best = atoi(f[2]);
    int mn = atoi(f[3]);
    int mx = atoi(f[4]);
    int az = atoi(f[5]);
    int lk = atoi(f[6]);
    long cnt = (long)atoi(f[7]);
    if(best > c->best_snr) c->best_snr = (uint8_t)(best > 255 ? 255 : best);
    if(mn >= 0 && mn < c->min_elev) c->min_elev = (int8_t)mn;
    if(mx > c->max_elev) c->max_elev = (int8_t)(mx > 90 ? 90 : mx);
    if(az >= 0) c->last_az = (int16_t)az;
    if(lk) c->locked_seen = true;
    if(cnt > 0) {
        long sum = (long)c->captures_count + cnt;
        c->captures_count = (uint16_t)(sum > 0xFFFF ? 0xFFFF : sum);
    }
    return true;
}

/* Load a whole CSV file (any newline style). Returns number of rows accepted. */
static inline uint16_t sh_cap_parse_csv(ShCaptureTable* t, const char* csv) {
    uint16_t rows = 0;
    const char* p = csv;
    char line[96];
    while(*p) {
        size_t n = 0;
        while(*p && *p != '\n') {
            if(n < sizeof(line) - 1) line[n++] = *p;
            p++;
        }
        if(*p == '\n') p++;
        line[n] = 0;
        if(sh_cap_parse_row(t, line)) rows++;
    }
    return rows;
}

/* Serialise the table to CSV. Returns length written (excluding NUL). */
static inline size_t sh_cap_write_csv(const ShCaptureTable* t, char* out, size_t out_sz) {
    if(out_sz == 0) return 0;
    size_t len = 0;
    int w = snprintf(out, out_sz, SH_CAP_HEADER "\n");
    if(w < 0 || (size_t)w >= out_sz) {
        out[out_sz - 1] = 0;
        return strlen(out);
    }
    len = (size_t)w;
    for(uint8_t i = 0; i < t->count; i++) {
        const ShCapture* c = &t->items[i];
        w = snprintf(
            out + len,
            out_sz - len,
            "%s,%u,%u,%d,%d,%d,%u,%u\n",
            sh_const_code(c->cons),
            (unsigned)c->prn,
            (unsigned)c->best_snr,
            (int)c->min_elev,
            (int)c->max_elev,
            (int)c->last_az,
            c->locked_seen ? 1u : 0u,
            (unsigned)c->captures_count);
        if(w < 0 || (size_t)w >= out_sz - len) {
            out[out_sz - 1] = 0;
            return strlen(out);
        }
        len += (size_t)w;
    }
    return len;
}

#ifdef __cplusplus
}
#endif

#endif
