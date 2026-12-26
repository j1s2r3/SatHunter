/*
 * SatHunter — portable NMEA-0183 parser + compact BLE frame builder.
 * Pure C99, no Flipper dependencies, so it can be unit-tested on a PC.
 *
 * Understands:
 *   $xxGSV  satellites in view (PRN, elevation, azimuth, SNR), multi-part
 *   $xxGSA  satellites used in the fix (locked) + fix type + HDOP
 *   $xxGGA  fix quality, satellites used, HDOP, altitude
 *   $xxRMC  fix valid/invalid
 * Talkers: GP (GPS), GL (GLONASS), GA (Galileo), GB/BD (BeiDou), GQ/QZ (QZSS),
 *          GI (NavIC), GN (combined; GSA system-ID field used when present).
 */
#ifndef SATHUNTER_NMEA_H
#define SATHUNTER_NMEA_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SH_MAX_SATS      48u
#define SH_LINE_MAX      100u
#define SH_STALE_MS      6000u /* drop a satellite not reported for 6 s */
#define SH_CONST_COUNT   7u

typedef enum {
    ShConstUnknown = 0,
    ShConstGps = 1,
    ShConstGlonass = 2,
    ShConstGalileo = 3,
    ShConstBeidou = 4,
    ShConstQzss = 5,
    ShConstNavic = 6,
} ShConst;

typedef struct {
    uint8_t cons;
    uint16_t prn;
    int8_t elev; /* degrees, -1 = unknown */
    int16_t az; /* degrees, -1 = unknown */
    uint8_t snr; /* dB-Hz, 0 = not tracked / unknown */
    bool locked; /* used in position fix */
    uint32_t seen_ms;
    uint32_t lock_ms;
} ShSat;

typedef struct {
    uint8_t cons;
    uint8_t total_msgs;
    uint8_t next_msg;
    uint8_t count;
    ShSat sats[SH_MAX_SATS];
} ShGsvAccum;

typedef struct {
    ShSat sats[SH_MAX_SATS];
    uint8_t count;

    ShGsvAccum acc[SH_CONST_COUNT];

    uint8_t fix_quality; /* GGA field 6: 0 none, 1 GPS, 2 DGPS, ... */
    uint8_t fix_type; /* GSA field 2: 1 none, 2 2D, 3 3D */
    bool rmc_valid;
    uint8_t sats_used; /* GGA field 7 */
    int16_t hdop_x10; /* -1 unknown */
    int16_t alt_m; /* metres, 0 if unknown */
    bool have_alt;

    uint32_t lines_ok;
    uint32_t lines_bad_crc;
    uint32_t lines_ignored;
    uint32_t last_sentence_ms;
    bool any_sentence;
} ShState;

/* Line assembler: turns a byte stream into complete '\n'-terminated lines. */
typedef struct {
    char buf[SH_LINE_MAX];
    uint8_t len;
    bool overflow;
} ShLineBuf;

static inline const char* sh_const_code(uint8_t c) {
    switch(c) {
    case ShConstGps: return "GPS";
    case ShConstGlonass: return "GLO";
    case ShConstGalileo: return "GAL";
    case ShConstBeidou: return "BDS";
    case ShConstQzss: return "QZS";
    case ShConstNavic: return "NIC";
    default: return "UNK";
    }
}

static inline void sh_state_init(ShState* st) {
    memset(st, 0, sizeof(*st));
    st->hdop_x10 = -1;
}

static inline void sh_line_init(ShLineBuf* lb) {
    memset(lb, 0, sizeof(*lb));
}

/* Feed one byte. Returns true when a full line is ready in lb->buf. */
static inline bool sh_line_feed(ShLineBuf* lb, char c, char* out, size_t out_sz) {
    if(c == '\n' || c == '\r') {
        bool ready = false;
        if(lb->len > 0 && !lb->overflow) {
            lb->buf[lb->len] = 0;
            strncpy(out, lb->buf, out_sz - 1);
            out[out_sz - 1] = 0;
            ready = true;
        }
        lb->len = 0;
        lb->overflow = false;
        return ready;
    }
    if(c == '$') { /* resync on sentence start */
        lb->len = 0;
        lb->overflow = false;
    }
    if(lb->len < SH_LINE_MAX - 1) {
        lb->buf[lb->len++] = c;
    } else {
        lb->overflow = true;
    }
    return false;
}

static inline int sh_hexval(char c) {
    if(c >= '0' && c <= '9') return c - '0';
    if(c >= 'A' && c <= 'F') return c - 'A' + 10;
    if(c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

/* Validate "$...*HH". Returns true if checksum ok; strips checksum in place. */
static inline bool sh_nmea_check_and_strip(char* line) {
    if(line[0] != '$') return false;
    char* star = strchr(line, '*');
    if(!star) return false;
    int hi = sh_hexval(star[1]);
    int lo = star[1] ? sh_hexval(star[2]) : -1;
    if(hi < 0 || lo < 0) return false;
    uint8_t cs = 0;
    for(char* p = line + 1; p < star; p++) cs ^= (uint8_t)*p;
    if(cs != (uint8_t)((hi << 4) | lo)) return false;
    *star = 0;
    return true;
}

/* Split in place by commas. Returns field count. Empty fields are "". */
static inline int sh_split(char* s, char* fields[], int max_fields) {
    int n = 0;
    fields[n++] = s;
    for(char* p = s; *p; p++) {
        if(*p == ',') {
            *p = 0;
            if(n < max_fields) fields[n++] = p + 1;
        }
    }
    return n;
}

static inline uint8_t sh_talker_const(const char* f0) {
    if(f0[0] != '$' || !f0[1] || !f0[2]) return ShConstUnknown;
    char a = f0[1], b = f0[2];
    if(a == 'G' && b == 'P') return ShConstGps;
    if(a == 'G' && b == 'L') return ShConstGlonass;
    if(a == 'G' && b == 'A') return ShConstGalileo;
    if((a == 'G' && b == 'B') || (a == 'B' && b == 'D')) return ShConstBeidou;
    if((a == 'G' && b == 'Q') || (a == 'Q' && b == 'Z')) return ShConstQzss;
    if(a == 'G' && b == 'I') return ShConstNavic;
    return ShConstUnknown; /* GN or other */
}

static inline int sh_atoi_or(const char* s, int def) {
    if(!s || !*s) return def;
    return atoi(s);
}

/* "1.23" -> 12 (x10, rounded/truncated to 1 decimal). -1 if empty. */
static inline int16_t sh_parse_x10(const char* s) {
    if(!s || !*s) return -1;
    int whole = 0, frac = 0;
    bool neg = false;
    const char* p = s;
    if(*p == '-') {
        neg = true;
        p++;
    }
    while(*p >= '0' && *p <= '9') whole = whole * 10 + (*p++ - '0');
    if(*p == '.' && p[1] >= '0' && p[1] <= '9') frac = p[1] - '0';
    int v = whole * 10 + frac;
    return (int16_t)(neg ? -v : v);
}

static inline int sh_find_sat(const ShState* st, uint8_t cons, uint16_t prn) {
    for(uint8_t i = 0; i < st->count; i++) {
        if(st->sats[i].prn == prn && (cons == ShConstUnknown || st->sats[i].cons == cons))
            return i;
    }
    return -1;
}

static inline ShSat* sh_upsert(ShState* st, uint8_t cons, uint16_t prn, uint32_t now) {
    int idx = sh_find_sat(st, cons, prn);
    if(idx < 0 && st->count < SH_MAX_SATS) {
        idx = st->count++;
        memset(&st->sats[idx], 0, sizeof(ShSat));
        st->sats[idx].elev = -1;
        st->sats[idx].az = -1;
    }
    if(idx < 0) {
        /* table full: replace the stalest entry */
        idx = 0;
        for(uint8_t i = 1; i < st->count; i++)
            if(st->sats[i].seen_ms < st->sats[idx].seen_ms) idx = i;
        memset(&st->sats[idx], 0, sizeof(ShSat));
        st->sats[idx].elev = -1;
        st->sats[idx].az = -1;
    }
    ShSat* s = &st->sats[idx];
    s->cons = cons;
    s->prn = prn;
    s->seen_ms = now;
    return s;
}

static inline void sh_remove_at(ShState* st, uint8_t i) {
    if(i >= st->count) return;
    memmove(&st->sats[i], &st->sats[i + 1], sizeof(ShSat) * (st->count - i - 1));
    st->count--;
}

/* Guess constellation from a GSA/GSV PRN when the talker is GN. */
static inline uint8_t sh_guess_const_from_prn(uint16_t prn) {
    if(prn >= 65 && prn <= 96) return ShConstGlonass;
    if(prn >= 193 && prn <= 202) return ShConstQzss;
    if(prn >= 301 && prn <= 336) return ShConstGalileo;
    if(prn >= 401 && prn <= 437) return ShConstBeidou;
    if(prn >= 1 && prn <= 32) return ShConstGps;
    return ShConstUnknown;
}

static inline uint8_t sh_sysid_const(int sysid) {
    switch(sysid) {
    case 1: return ShConstGps;
    case 2: return ShConstGlonass;
    case 3: return ShConstGalileo;
    case 4: return ShConstBeidou;
    case 5: return ShConstQzss;
    case 6: return ShConstNavic;
    default: return ShConstUnknown;
    }
}

static inline void sh_handle_gsv(ShState* st, char* f[], int n, uint32_t now) {
    if(n < 4) return;
    uint8_t cons = sh_talker_const(f[0]);
    int total = sh_atoi_or(f[1], 0);
    int msg = sh_atoi_or(f[2], 0);
    if(total <= 0 || msg <= 0 || msg > total) return;

    /* satellite quadruples start at field 4; a trailing signal-ID field (NMEA 4.10+)
       is ignored because the quadruple count is computed from the field count. */
    int nf = n - 4;
    int quads = nf / 4;

    if(cons == ShConstUnknown) {
        /* GN GSV: infer from first PRN present */
        for(int q = 0; q < quads; q++) {
            int prn = sh_atoi_or(f[4 + q * 4], 0);
            if(prn > 0) {
                cons = sh_guess_const_from_prn((uint16_t)prn);
                break;
            }
        }
        if(cons == ShConstUnknown) cons = ShConstGps;
    }

    ShGsvAccum* a = &st->acc[cons];
    if(msg == 1) {
        a->cons = cons;
        a->total_msgs = (uint8_t)total;
        a->next_msg = 1;
        a->count = 0;
    }
    if(a->next_msg != msg || a->total_msgs != total) {
        /* lost part of the sequence: wait for the next msg 1 */
        a->next_msg = 0;
        return;
    }

    for(int q = 0; q < quads && q < 4; q++) {
        int prn = sh_atoi_or(f[4 + q * 4], 0);
        if(prn <= 0) continue;
        if(a->count >= SH_MAX_SATS) break;
        ShSat* s = &a->sats[a->count++];
        memset(s, 0, sizeof(*s));
        uint8_t sc = cons;
        if(cons == ShConstGps && prn >= 33 && prn <= 64) sc = cons; /* SBAS stays GPS bucket */
        s->cons = sc;
        s->prn = (uint16_t)prn;
        s->elev = (int8_t)sh_atoi_or(f[5 + q * 4], -1);
        s->az = (int16_t)sh_atoi_or(f[6 + q * 4], -1);
        s->snr = (uint8_t)sh_atoi_or(f[7 + q * 4], 0);
        s->seen_ms = now;
    }
    a->next_msg = (uint8_t)(msg + 1);

    if(msg == total) {
        /* Sequence complete: replace this constellation's entries. */
        for(uint8_t i = 0; i < st->count;) {
            if(st->sats[i].cons == cons) {
                bool still = false;
                for(uint8_t j = 0; j < a->count; j++)
                    if(a->sats[j].prn == st->sats[i].prn) still = true;
                if(!still) {
                    sh_remove_at(st, i);
                    continue;
                }
            }
            i++;
        }
        for(uint8_t j = 0; j < a->count; j++) {
            ShSat* src = &a->sats[j];
            ShSat* dst = sh_upsert(st, cons, src->prn, now);
            dst->elev = src->elev;
            dst->az = src->az;
            dst->snr = src->snr;
        }
        a->next_msg = 0;
        a->count = 0;
    }
}

static inline void sh_handle_gsa(ShState* st, char* f[], int n, uint32_t now) {
    if(n < 3) return;
    uint8_t talker = sh_talker_const(f[0]);
    int fix_type = sh_atoi_or(f[2], 1);
    /* Combined receivers send one GSA per constellation: keep the best. */
    if(talker != ShConstUnknown || st->fix_type < 2) st->fix_type = (uint8_t)fix_type;

    /* System ID: present in NMEA 4.10+ as a field after VDOP (index 18). */
    uint8_t sys = ShConstUnknown;
    int prn_end = 15; /* fields 3..14 are PRNs */
    if(n >= 19) {
        sys = sh_sysid_const(sh_atoi_or(f[18], 0));
    } else if(n == 18) {
        /* some receivers omit nothing; 18 fields => no system id */
    }
    uint8_t cons = sys != ShConstUnknown ? sys : talker;

    /* Clear previous locks for this constellation (or all if unknown). */
    for(uint8_t i = 0; i < st->count; i++) {
        if(cons == ShConstUnknown || st->sats[i].cons == cons) st->sats[i].locked = false;
    }
    if(fix_type < 2) {
        /* no fix from this GSA; if it had no constellation info, clear all */
        if(cons == ShConstUnknown)
            for(uint8_t i = 0; i < st->count; i++) st->sats[i].locked = false;
    }

    for(int k = 3; k < prn_end && k < n; k++) {
        int prn = sh_atoi_or(f[k], 0);
        if(prn <= 0) continue;
        uint8_t c = cons;
        if(c == ShConstUnknown) {
            /* GN without system ID: find the PRN in any constellation */
            int idx = sh_find_sat(st, ShConstUnknown, (uint16_t)prn);
            c = idx >= 0 ? st->sats[idx].cons : sh_guess_const_from_prn((uint16_t)prn);
        }
        /* GLONASS GSA may list slot 1..24 while GSV lists 65..96 */
        if(c == ShConstGlonass && prn < 65) prn += 64;
        int idx = sh_find_sat(st, c, (uint16_t)prn);
        if(idx < 0 && c != ShConstUnknown) idx = sh_find_sat(st, ShConstUnknown, (uint16_t)prn);
        if(idx >= 0) {
            st->sats[idx].locked = true;
            st->sats[idx].lock_ms = now;
        }
    }

    if(n > 16) {
        int16_t h = sh_parse_x10(f[16]);
        if(h >= 0) st->hdop_x10 = h;
    }
}

static inline void sh_handle_gga(ShState* st, char* f[], int n, uint32_t now) {
    (void)now;
    if(n < 10) return;
    st->fix_quality = (uint8_t)sh_atoi_or(f[6], 0);
    st->sats_used = (uint8_t)sh_atoi_or(f[7], 0);
    int16_t h = sh_parse_x10(f[8]);
    if(h >= 0) st->hdop_x10 = h;
    if(f[9] && *f[9]) {
        st->alt_m = (int16_t)(sh_parse_x10(f[9]) / 10);
        st->have_alt = true;
    }
    if(st->fix_quality == 0) {
        for(uint8_t i = 0; i < st->count; i++) st->sats[i].locked = false;
    }
}

static inline void sh_handle_rmc(ShState* st, char* f[], int n, uint32_t now) {
    (void)now;
    if(n < 3) return;
    st->rmc_valid = (f[2][0] == 'A');
    if(!st->rmc_valid && st->fix_quality == 0) {
        for(uint8_t i = 0; i < st->count; i++) st->sats[i].locked = false;
    }
}

/* Parse one complete line (with or without trailing CR). Returns true if used. */
static inline bool sh_parse_line(ShState* st, const char* line_in, uint32_t now) {
    char line[SH_LINE_MAX + 8];
    strncpy(line, line_in, sizeof(line) - 1);
    line[sizeof(line) - 1] = 0;
    size_t L = strlen(line);
    while(L > 0 && (line[L - 1] == '\r' || line[L - 1] == '\n')) line[--L] = 0;

    if(line[0] != '$') {
        st->lines_ignored++;
        return false;
    }
    if(!sh_nmea_check_and_strip(line)) {
        st->lines_bad_crc++;
        return false;
    }
    char* f[24];
    int n = sh_split(line, f, 24);
    if(strlen(f[0]) < 6) {
        st->lines_ignored++;
        return false;
    }
    const char* type = f[0] + strlen(f[0]) - 3;
    bool used = true;
    if(strcmp(type, "GSV") == 0) {
        sh_handle_gsv(st, f, n, now);
    } else if(strcmp(type, "GSA") == 0) {
        sh_handle_gsa(st, f, n, now);
    } else if(strcmp(type, "GGA") == 0) {
        sh_handle_gga(st, f, n, now);
    } else if(strcmp(type, "RMC") == 0) {
        sh_handle_rmc(st, f, n, now);
    } else {
        used = false;
        st->lines_ignored++;
    }
    if(used) {
        st->lines_ok++;
        st->last_sentence_ms = now;
        st->any_sentence = true;
    }
    return used;
}

/* Remove satellites not refreshed recently. */
static inline void sh_expire(ShState* st, uint32_t now) {
    for(uint8_t i = 0; i < st->count;) {
        if(now - st->sats[i].seen_ms > SH_STALE_MS) {
            sh_remove_at(st, i);
            continue;
        }
        i++;
    }
}

static inline uint8_t sh_count_locked(const ShState* st) {
    uint8_t n = 0;
    for(uint8_t i = 0; i < st->count; i++)
        if(st->sats[i].locked) n++;
    return n;
}

static inline uint8_t sh_count_const(const ShState* st, uint8_t cons, bool locked_only) {
    uint8_t n = 0;
    for(uint8_t i = 0; i < st->count; i++)
        if(st->sats[i].cons == cons && (!locked_only || st->sats[i].locked)) n++;
    return n;
}

static inline bool sh_has_fix(const ShState* st) {
    return st->fix_quality > 0 || st->fix_type >= 2;
}

/*
 * Frame protocol (ASCII, newline-delimited), Flipper -> phone:
 *   H,SH1,<seq>,0,<baud>                     (4th field reserved, always 0)\n            start of a snapshot
 *   F,<fix>,<used>,<hdop x10>,<alt m>,<visible>,<locked>\n
 *   S,<CONS>,<prn>,<elev>,<az>,<snr>,<locked>\n  one per satellite
 *   E,<seq>\n                                   end of snapshot
 * Positions are deliberately NOT sent.
 */

/* Build the snapshot into out. Returns length. */
static inline size_t sh_build_snapshot(
    const ShState* st,
    uint16_t seq,
    bool demo,
    uint32_t baud,
    char* out,
    size_t out_sz) {
    size_t len = 0;
    int w = snprintf(
        out, out_sz, "H,SH1,%u,%u,%lu\n", (unsigned)seq, demo ? 1u : 0u, (unsigned long)baud);
    if(w < 0) return 0;
    len += (size_t)w;
    if(len >= out_sz) return out_sz - 1;
    w = snprintf(
        out + len,
        out_sz - len,
        "F,%u,%u,%d,%d,%u,%u\n",
        sh_has_fix(st) ? (st->fix_quality ? st->fix_quality : 1u) : 0u,
        (unsigned)st->sats_used,
        (int)st->hdop_x10,
        st->have_alt ? (int)st->alt_m : 0,
        (unsigned)st->count,
        (unsigned)sh_count_locked(st));
    if(w < 0) return len;
    len += (size_t)w;
    for(uint8_t i = 0; i < st->count; i++) {
        if(len >= out_sz) break;
        const ShSat* s = &st->sats[i];
        w = snprintf(
            out + len,
            out_sz - len,
            "S,%s,%u,%d,%d,%u,%u\n",
            sh_const_code(s->cons),
            (unsigned)s->prn,
            (int)s->elev,
            (int)s->az,
            (unsigned)s->snr,
            s->locked ? 1u : 0u);
        if(w < 0) break;
        len += (size_t)w;
    }
    if(len < out_sz) {
        w = snprintf(out + len, out_sz - len, "E,%u\n", (unsigned)seq);
        if(w > 0) len += (size_t)w;
    }
    if(len >= out_sz) len = out_sz - 1;
    out[len] = 0;
    return len;
}

/*
 * Chunker: yields the next piece of <= max_chunk bytes, never splitting a line
 * unless a single line is longer than max_chunk.
 */
static inline size_t
    sh_next_chunk(const char* data, size_t len, size_t offset, size_t max_chunk) {
    if(offset >= len) return 0;
    size_t remain = len - offset;
    if(remain <= max_chunk) return remain;
    size_t best = 0;
    for(size_t i = 0; i < max_chunk; i++) {
        if(data[offset + i] == '\n') best = i + 1;
    }
    return best ? best : max_chunk;
}

#ifdef __cplusplus
}
#endif

#endif
