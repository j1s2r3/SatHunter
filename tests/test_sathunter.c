/* Host unit tests for the SatHunter NMEA parser and BLE framing. */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "../sathunter_app/sathunter_nmea.h"
#include "../sathunter_app/sathunter_capture.h"

static int fails = 0, checks = 0;
#define CK(cond, msg)                                                          \
    do {                                                                       \
        checks++;                                                              \
        if(cond) {                                                             \
            printf("PASS %s\n", msg);                                          \
        } else {                                                               \
            fails++;                                                           \
            printf("FAIL %s (line %d)\n", msg, __LINE__);                      \
        }                                                                      \
    } while(0)

/* Append NMEA checksum to a sentence body given WITHOUT leading '$'. */
static void nmea(char* out, const char* body) {
    uint8_t cs = 0;
    for(const char* p = body; *p; p++) cs ^= (uint8_t)*p;
    sprintf(out, "$%s*%02X", body, cs);
}

static bool feed(ShState* st, const char* body, uint32_t now) {
    char line[128];
    nmea(line, body);
    return sh_parse_line(st, line, now);
}

static const ShSat* find(const ShState* st, uint8_t c, uint16_t prn) {
    for(uint8_t i = 0; i < st->count; i++)
        if(st->sats[i].cons == c && st->sats[i].prn == prn) return &st->sats[i];
    return NULL;
}


static void demo_fill(ShState* st) {
    sh_state_init(st);
    for(int i = 0; i < 6; i++) {
        ShSat* s = &st->sats[st->count++];
        memset(s, 0, sizeof(*s));
        s->cons = (i % 2) ? ShConstGalileo : ShConstGps;
        s->prn = (uint16_t)(3 + i);
        s->elev = (int8_t)(20 + i * 10);
        s->az = (int16_t)(i * 50);
        s->snr = 40;
        s->locked = true;
    }
}

int main(void) {
    ShState st;
    char line[128];

    /* --- checksum --- */
    sh_state_init(&st);
    nmea(line, "GPGSV,1,1,01,07,45,120,38");
    CK(sh_nmea_check_and_strip(strcpy((char[128]){0}, line)), "valid checksum accepted");
    line[strlen(line) - 1] = (line[strlen(line) - 1] == '0') ? '1' : '0';
    CK(!sh_parse_line(&st, line, 0), "corrupt checksum rejected");
    CK(st.lines_bad_crc == 1, "bad crc counted");
    CK(!sh_parse_line(&st, "GPGSV,1,1,01*00", 0), "missing $ rejected");
    CK(!sh_parse_line(&st, "$GPGSV,1,1,01", 0), "missing checksum rejected");

    /* --- GPGSV single message --- */
    sh_state_init(&st);
    CK(feed(&st, "GPGSV,1,1,03,03,62,020,45,07,41,095,38,08,15,160,22", 1000), "GPGSV parsed");
    CK(st.count == 3, "GPGSV 3 sats");
    const ShSat* s = find(&st, ShConstGps, 7);
    CK(s && s->elev == 41 && s->az == 95 && s->snr == 38, "GPS-07 fields");

    /* --- multi-part GPGSV (3 messages, 9 sats) --- */
    sh_state_init(&st);
    feed(&st, "GPGSV,3,1,09,01,10,020,30,02,20,040,31,03,30,060,32,04,40,080,33", 1000);
    CK(st.count == 0, "multi-part not committed before last message");
    feed(&st, "GPGSV,3,2,09,05,50,100,34,06,60,120,35,07,70,140,36,08,80,160,37", 1000);
    feed(&st, "GPGSV,3,3,09,09,05,180,", 1000);
    CK(st.count == 9, "multi-part GSV assembled 9 sats");
    s = find(&st, ShConstGps, 9);
    CK(s && s->elev == 5 && s->az == 180 && s->snr == 0, "sat with empty SNR -> 0");

    /* satellite disappears next cycle */
    feed(&st, "GPGSV,2,1,08,01,10,020,30,02,20,040,31,03,30,060,32,04,40,080,33", 2000);
    feed(&st, "GPGSV,2,2,08,05,50,100,34,06,60,120,35,07,70,140,36,08,80,160,37", 2000);
    CK(st.count == 8 && find(&st, ShConstGps, 9) == NULL, "vanished satellite removed");

    /* lost middle message -> sequence dropped, previous data kept */
    feed(&st, "GPGSV,3,1,09,11,10,020,30,12,20,040,31,13,30,060,32,14,40,080,33", 3000);
    feed(&st, "GPGSV,3,3,09,19,05,180,20", 3000);
    CK(st.count == 8 && find(&st, ShConstGps, 11) == NULL, "broken multi-part sequence ignored");

    /* NMEA 4.10 signal ID trailing field */
    sh_state_init(&st);
    feed(&st, "GPGSV,1,1,02,03,62,020,45,07,41,095,38,1", 1000);
    CK(st.count == 2 && find(&st, ShConstGps, 7), "GSV with trailing signal ID");

    /* --- other constellations --- */
    sh_state_init(&st);
    feed(&st, "GLGSV,1,1,02,65,55,060,40,72,33,140,35", 1000);
    feed(&st, "GAGSV,1,1,02,04,47,040,39,11,80,180,44", 1000);
    feed(&st, "BDGSV,1,1,02,204,58,080,41,211,36,190,30", 1000);
    feed(&st, "GBGSV,1,1,03,204,58,080,41,211,36,190,30,219,18,330,29", 1000);
    CK(find(&st, ShConstGlonass, 65) && find(&st, ShConstGlonass, 72), "GLGSV -> GLONASS");
    CK(find(&st, ShConstGalileo, 4) && find(&st, ShConstGalileo, 11), "GAGSV -> Galileo");
    CK(find(&st, ShConstBeidou, 204) && find(&st, ShConstBeidou, 211), "BDGSV -> BeiDou");
    CK(find(&st, ShConstBeidou, 219) != NULL, "GBGSV -> BeiDou");
    CK(st.count == 7, "constellation total 7");
    /* same PRN number in different constellations stays distinct */
    feed(&st, "GPGSV,1,1,01,04,10,10,10", 1000);
    CK(find(&st, ShConstGps, 4) && find(&st, ShConstGalileo, 4) && st.count == 8,
       "PRN 4 GPS and Galileo distinct");

    /* --- GNGSA with system IDs (NMEA 4.10) --- */
    feed(&st, "GNGSA,A,3,04,11,,,,,,,,,,,1.8,1.0,1.5,3", 1100);
    CK(find(&st, ShConstGalileo, 4)->locked && find(&st, ShConstGalileo, 11)->locked,
       "GNGSA sysid 3 locks Galileo 4 & 11");
    CK(!find(&st, ShConstGps, 4)->locked, "GNGSA sysid 3 does not lock GPS 4");
    feed(&st, "GNGSA,A,3,65,,,,,,,,,,,,1.8,1.0,1.5,2", 1100);
    CK(find(&st, ShConstGlonass, 65)->locked, "GNGSA sysid 2 locks GLONASS 65");
    CK(st.fix_type == 3, "GSA fix type 3D");
    CK(st.hdop_x10 == 10, "GSA HDOP 1.0");
    CK(sh_count_locked(&st) == 3, "3 locked");

    /* GLONASS GSA listing slot numbers 1..24 */
    feed(&st, "GLGSA,A,3,08,,,,,,,,,,,,2.0,1.1,1.6", 1100);
    CK(find(&st, ShConstGlonass, 72)->locked, "GLGSA slot 08 -> PRN 72 locked");

    /* lock released when next GSA for that constellation omits it */
    feed(&st, "GNGSA,A,3,11,,,,,,,,,,,,1.8,1.0,1.5,3", 1200);
    CK(!find(&st, ShConstGalileo, 4)->locked && find(&st, ShConstGalileo, 11)->locked,
       "Galileo 4 unlocked on next GSA");
    CK(find(&st, ShConstGlonass, 72)->locked, "GLONASS locks untouched by Galileo GSA");

    /* GNGSA without system id, PRN matched wherever it exists */
    sh_state_init(&st);
    feed(&st, "BDGSV,1,1,01,204,58,080,41", 1000);
    feed(&st, "GNGSA,A,3,204,,,,,,,,,,,,1.8,1.0,1.5", 1000);
    CK(find(&st, ShConstBeidou, 204)->locked, "GNGSA no sysid matches BeiDou 204");

    /* --- GGA / RMC --- */
    sh_state_init(&st);
    feed(&st, "GPGSV,1,1,01,07,41,095,38", 1000);
    feed(&st, "GPGSA,A,3,07,,,,,,,,,,,,1.8,0.9,1.5", 1000);
    CK(find(&st, ShConstGps, 7)->locked, "GPGSA locks GPS 7");
    CK(feed(&st, "GNGGA,001043.00,0000.0000,S,00000.0000,E,1,08,0.9,32.4,M,40.0,M,,", 1000),
       "GNGGA parsed");
    CK(st.fix_quality == 1 && st.sats_used == 8, "GGA fix quality & sats used");
    CK(st.hdop_x10 == 9, "GGA HDOP 0.9");
    CK(st.alt_m == 32 && st.have_alt, "GGA altitude 32 m");
    CK(sh_has_fix(&st), "has fix");
    feed(&st, "GNRMC,001043.00,A,0000.0000,S,00000.0000,E,0.0,,010100,,,A", 1000);
    CK(st.rmc_valid, "RMC valid");
    feed(&st, "GNGGA,001044.00,,,,,0,00,99.9,,,,,,", 2000);
    CK(st.fix_quality == 0 && !find(&st, ShConstGps, 7)->locked, "GGA no fix clears locks");
    CK(!sh_has_fix(&st) || st.fix_type >= 2, "fix state consistent");

    /* --- stale expiry --- */
    sh_state_init(&st);
    feed(&st, "GPGSV,1,1,01,07,41,095,38", 1000);
    sh_expire(&st, 1000 + SH_STALE_MS - 1);
    CK(st.count == 1, "not expired before timeout");
    sh_expire(&st, 1000 + SH_STALE_MS + 1);
    CK(st.count == 0, "expired after timeout");

    /* --- line assembler with split/garbled stream --- */
    {
        ShLineBuf lb;
        sh_line_init(&lb);
        char out[SH_LINE_MAX + 4];
        char good[128];
        nmea(good, "GPGSV,1,1,01,07,41,095,38");
        char stream[300];
        snprintf(stream, sizeof(stream), "xx\x01garbage%s\r\n%s\r\n", good, good);
        sh_state_init(&st);
        int lines = 0;
        for(size_t i = 0; i < strlen(stream); i++) {
            if(sh_line_feed(&lb, stream[i], out, sizeof(out))) {
                lines++;
                sh_parse_line(&st, out, 1000);
            }
        }
        CK(lines == 2, "assembler yields 2 lines");
        CK(st.lines_ok == 2 && st.count == 1, "assembler resyncs on $ after garbage");
        /* overly long line is dropped */
        lines = 0;
        for(int i = 0; i < 200; i++)
            if(sh_line_feed(&lb, 'A', out, sizeof(out))) lines++;
        if(sh_line_feed(&lb, '\n', out, sizeof(out))) lines++;
        CK(lines == 0, "overlong line dropped");
    }

    /* --- snapshot framing --- */
    sh_state_init(&st);
    feed(&st, "GPGSV,1,1,02,03,62,020,45,07,41,095,38", 1000);
    feed(&st, "GLGSV,1,1,01,65,55,060,40", 1000);
    feed(&st, "GPGSA,A,3,07,,,,,,,,,,,,1.8,0.9,1.5", 1000);
    feed(&st, "GNGGA,001043.00,,,,,1,08,0.9,32.4,M,40.0,M,,", 1000);
    char snap[2048];
    size_t len = sh_build_snapshot(&st, 5, false, 9600, snap, sizeof(snap));
    printf("--- snapshot ---\n%s--- end ---\n", snap);
    CK(strncmp(snap, "H,SH1,5,0,9600\n", 15) == 0, "snapshot header");
    CK(strstr(snap, "F,1,8,9,32,3,1\n") != NULL, "snapshot fix line");
    CK(strstr(snap, "S,GPS,7,41,95,38,1\n") != NULL, "snapshot GPS-07 locked");
    CK(strstr(snap, "S,GPS,3,62,20,45,0\n") != NULL, "snapshot GPS-03 unlocked");
    CK(strstr(snap, "S,GLO,65,55,60,40,0\n") != NULL, "snapshot GLO-65");
    CK(strstr(snap, "E,5\n") != NULL, "snapshot end");
    CK(len == strlen(snap), "snapshot length");
    CK(strstr(snap, "0000.0000") == NULL, "no position in snapshot");

    /* --- chunking to <= 20 bytes, never splitting lines --- */
    {
        size_t off = 0, chunks = 0;
        bool ok = true, lines_whole = true;
        char rebuilt[2048];
        size_t rl = 0;
        while(off < len) {
            size_t c = sh_next_chunk(snap, len, off, 20);
            if(c == 0 || c > 20) ok = false;
            if(off + c < len && snap[off + c - 1] != '\n') lines_whole = false;
            memcpy(rebuilt + rl, snap + off, c);
            rl += c;
            off += c;
            chunks++;
        }
        rebuilt[rl] = 0;
        CK(ok, "all chunks <= 20 bytes");
        CK(lines_whole, "chunks end on newline");
        CK(strcmp(rebuilt, snap) == 0, "chunks reassemble exactly");
        printf("snapshot %u bytes in %u chunks\n", (unsigned)len, (unsigned)chunks);
    }

    /* full sky: 40 sats still fits and chunks */
    sh_state_init(&st);
    for(int i = 1; i <= 32; i++) {
        st.sats[st.count++] = (ShSat){.cons = ShConstGps, .prn = (uint16_t)i, .elev = 45, .az = 180, .snr = 40};
    }
    len = sh_build_snapshot(&st, 6, true, 115200, snap, sizeof(snap));
    CK(len < sizeof(snap) - 1 && strstr(snap, "H,SH1,6,1,115200\n"), "32-sat snapshot fits");


    /* ================= SD capture table ================= */
    {
        ShCaptureTable t, t2;
        ShSat a = {.cons = ShConstGps, .prn = 7, .elev = 41, .az = 95, .snr = 38, .locked = true};
        sh_cap_init(&t);
        CK(sh_cap_observe(&t, &a, false), "locked GPS-7 captured");
        CK(t.count == 1 && t.dirty, "new capture added and dirty");
        t.dirty = false;
        a.snr = 35; a.elev = 45;
        sh_cap_observe(&t, &a, false);
        CK(t.count == 1, "same constellation+PRN deduplicated");
        CK(!t.dirty, "no improvement -> not dirty");
        CK(t.items[0].captures_count == 2, "captures_count increments per qualifying snapshot");
        a.snr = 44;
        sh_cap_observe(&t, &a, false);
        CK(t.items[0].best_snr == 44 && t.dirty, "better SNR updates best_snr and marks dirty");
        t.dirty = false;
        a.elev = 12;
        sh_cap_observe(&t, &a, false);
        CK(t.items[0].min_elev == 12 && t.dirty, "lower elevation updates min_elev and marks dirty");
        CK(t.items[0].max_elev == 45, "max_elev tracks highest");
        t.dirty = false;
        a.elev = 60; a.az = 200;
        sh_cap_observe(&t, &a, false);
        CK(t.items[0].min_elev == 12 && t.items[0].max_elev == 60 && t.items[0].last_az == 200,
           "min kept, max raised, last azimuth stored");

        /* qualification: unlocked and weak -> not captured */
        ShSat weak = {.cons = ShConstGps, .prn = 8, .elev = 10, .az = 160, .snr = 22, .locked = false};
        CK(!sh_cap_observe(&t, &weak, false) && t.count == 1, "unlocked SNR<30 not captured");
        ShSat strong = {.cons = ShConstGalileo, .prn = 11, .elev = 70, .az = 180, .snr = 30, .locked = false};
        CK(sh_cap_observe(&t, &strong, false) && t.count == 2, "unlocked SNR>=30 captured");
        CK(!t.items[1].locked_seen, "strong-but-unlocked recorded as not locked");
        strong.locked = true;
        t.dirty = false;
        sh_cap_observe(&t, &strong, false);
        CK(t.items[1].locked_seen && t.dirty, "locked_seen set later");

        /* same PRN different constellation stays separate */
        ShSat glo = {.cons = ShConstGlonass, .prn = 7, .elev = 30, .az = 10, .snr = 33, .locked = false};
        sh_cap_observe(&t, &glo, false);
        CK(t.count == 3, "GPS-7 and GLO-7 stored separately");

        /* unknown elevation */
        ShSat noel = {.cons = ShConstBeidou, .prn = 204, .elev = -1, .az = -1, .snr = 40, .locked = true};
        sh_cap_observe(&t, &noel, false);
        int bi = sh_cap_find(&t, ShConstBeidou, 204);
        CK(bi >= 0 && t.items[bi].min_elev == 91, "unknown elevation stored as 91");

        /* Demo exclusion */
        ShCaptureTable d;
        sh_cap_init(&d);
        demo_fill(&st);
        CK(sh_cap_observe_state(&d, &st, true) == 0 && d.count == 0 && !d.dirty, "Demo snapshot logs nothing");
        ShSat ds = {.cons = ShConstGps, .prn = 3, .elev = 62, .az = 20, .snr = 45, .locked = true};
        CK(!sh_cap_observe(&d, &ds, true) && d.count == 0, "Demo satellite observation ignored");
        CK(sh_cap_observe_state(&d, &st, false) > 0 && d.count > 0, "same snapshot logged when live");

        /* CSV round trip */
        char csv[8192];
        size_t cl = sh_cap_write_csv(&t, csv, sizeof(csv));
        printf("--- captures.csv ---\n%s--- end ---\n", csv);
        CK(strncmp(csv, SH_CAP_HEADER "\n", strlen(SH_CAP_HEADER) + 1) == 0, "CSV header written");
        CK(cl == strlen(csv), "CSV length");
        sh_cap_init(&t2);
        uint16_t rows = sh_cap_parse_csv(&t2, csv);
        CK(rows == t.count && t2.count == t.count, "CSV round trip row count");
        bool same = t2.count == t.count;
        for(uint8_t i = 0; same && i < t.count; i++) {
            const ShCapture* x = &t.items[i];
            const ShCapture* y = &t2.items[i];
            same = x->cons == y->cons && x->prn == y->prn && x->best_snr == y->best_snr &&
                   x->min_elev == y->min_elev && x->max_elev == y->max_elev && x->last_az == y->last_az &&
                   x->locked_seen == y->locked_seen && x->captures_count == y->captures_count;
        }
        CK(same, "CSV round trip preserves every field");
        CK(!t2.dirty, "loading does not mark dirty");

        /* CRLF + junk rows tolerated */
        sh_cap_init(&t2);
        rows = sh_cap_parse_csv(&t2, SH_CAP_HEADER "\r\nGPS,7,41,12,77,95,1,5\r\ngarbage\r\nBDS,204,40,91,-1,-1,1,1\r\nXXX,1,1,1,1,1,1,1\nGPS,9\n");
        CK(rows == 2 && t2.count == 2, "CRLF parsed, junk/unknown rows skipped");
        CK(t2.items[0].best_snr == 41 && t2.items[0].min_elev == 12 && t2.items[0].captures_count == 5,
           "loaded row values");

        /* persistence across sessions: load, then observe better values */
        a.snr = 50; a.elev = 5; a.locked = true;
        sh_cap_observe(&t2, &a, false);
        CK(t2.count == 2 && t2.items[0].best_snr == 50 && t2.items[0].min_elev == 5 &&
               t2.items[0].captures_count == 6 && t2.dirty,
           "session continues from loaded table");

        /* duplicate rows in file merge, keeping best */
        sh_cap_init(&t2);
        sh_cap_parse_csv(&t2, "GPS,7,30,40,50,10,0,2\nGPS,7,45,20,60,11,1,3\n");
        CK(t2.count == 1 && t2.items[0].best_snr == 45 && t2.items[0].min_elev == 20 &&
               t2.items[0].max_elev == 60 && t2.items[0].locked_seen && t2.items[0].captures_count == 5,
           "duplicate CSV rows merged");

        /* capacity limit */
        sh_cap_init(&t2);
        for(int i = 1; i <= 140; i++) {
            ShSat q = {.cons = ShConstBeidou, .prn = (uint16_t)i, .elev = 30, .az = 0, .snr = 35, .locked = true};
            sh_cap_observe(&t2, &q, false);
        }
        CK(t2.count == SH_CAP_MAX && t2.dropped_full == 12, "table capped at 128 unique satellites");
        cl = sh_cap_write_csv(&t2, csv, sizeof(csv));
        CK(cl < sizeof(csv) - 1, "full table CSV fits buffer");
    }

    printf("CHECKS %d FAILURES %d\n", checks, fails);
    return fails ? 1 : 0;
}
