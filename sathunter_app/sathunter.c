/*
 * SatHunter — live GNSS satellite viewer/streamer for Flipper Zero + Apex 5 V2.
 *
 * Reads raw NMEA from the Apex 5 V2 GPS on LPUART (Flipper pins 15/16), parses
 * GSV/GSA/GGA/RMC, shows live satellite counts on the Flipper screen and streams
 * compact newline-delimited snapshots over the Flipper BLE Serial profile to the
 * SatHunter radar web app (Bluefy on iPhone).
 *
 * Never touches 5V (pin 1) or USART (pins 13/14), so the ESP32-C5 / Marauder
 * stays off and untouched.
 *
 * Target: Momentum mntm-012 (API 87.1), target f7.
 *
 * Controls:
 *   OK     toggle DEMO sky (simulated satellites, streamed over BLE too)
 *   Left   cycle GPS baud: AUTO -> 9600 -> 38400 -> 115200 -> AUTO
 *   Right  switch Flipper screen page (overview / constellations)
 *   Back   exit (restores the default Bluetooth profile)
 */

#include <furi.h>
#include <furi_hal.h>
#include <furi_hal_serial.h>
#include <furi_hal_serial_control.h>
#include <furi_hal_bt.h>
#include <bt/bt_service/bt.h>
#include <profiles/serial_profile.h>
#include <expansion/expansion.h>
#include <gui/gui.h>
#include <storage/storage.h>
#include <input/input.h>

#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#include "sathunter_nmea.h"
#include "sathunter_capture.h"

#define TAG "SatHunter"

#define TICK_MS          100u
#define SNAPSHOT_TICKS   10u /* 1 snapshot per second */
#define BLE_CHUNK        20u /* safe for the default 23-byte ATT MTU on iOS */
#define RX_STREAM_SIZE   1024u
#define SNAPSHOT_BUF     2048u
#define TXQ_SIZE         4096u
#define BAUD_PROBE_TICKS 20u /* 2 s per baud while auto-detecting */

static const uint32_t sh_bauds[] = {9600u, 38400u, 115200u};
#define BAUD_COUNT 3u

typedef enum {
    EventTick,
    EventInput,
} EventType;

typedef struct {
    EventType type;
    InputEvent input;
} AppEvent;

typedef struct {
    FuriMutex* mutex;
    FuriMessageQueue* queue;
    FuriStreamBuffer* rx_stream;
    FuriHalSerialHandle* serial;
    bool serial_open;
    bool uart_busy;

    Expansion* expansion;
    Gui* gui;
    ViewPort* view_port;
    FuriTimer* timer;

    Bt* bt;
    FuriHalBleProfileBase* profile;
    volatile bool ble_connected;
    bool bt_was_active;
    bool bt_started;

    ShState gps;
    ShState demo_state;
    ShLineBuf linebuf;

    bool demo;
    uint8_t baud_mode; /* 0 = auto, 1..3 = sh_bauds[mode-1] */
    uint8_t baud_idx; /* currently applied index */
    bool baud_locked; /* auto mode found valid NMEA */
    uint8_t probe_ticks;
    uint32_t last_ok_count;
    uint32_t last_rx_tick;
    uint32_t rx_bytes;
    uint32_t ticks;
    uint16_t seq;
    uint8_t page;
    bool running;

    char snapshot[SNAPSHOT_BUF];
    size_t snapshot_len;

    uint8_t txq[TXQ_SIZE];
    size_t txq_head;
    size_t txq_len;
    uint32_t ble_sent_bytes;
    uint32_t ble_dropped;

    Storage* storage;
    ShCaptureTable* captures; /* persistent real-sky captures (heap) */
    bool captures_changed; /* any change incl. counters, saved on exit */
    uint32_t last_flush_tick;
    bool sd_ok;
} SatHunterApp;

/* ------------------------------------------------------------------ */
/* UART (LPUART = pins 15/16)                                          */
/* ------------------------------------------------------------------ */

static void uart_rx_cb(FuriHalSerialHandle* handle, FuriHalSerialRxEvent event, void* context) {
    SatHunterApp* app = context;
    if(event & FuriHalSerialRxEventData) {
        while(furi_hal_serial_async_rx_available(handle)) {
            uint8_t b = furi_hal_serial_async_rx(handle);
            furi_stream_buffer_send(app->rx_stream, &b, 1, 0);
        }
    }
}

static void uart_close(SatHunterApp* app) {
    if(app->serial) {
        furi_hal_serial_async_rx_stop(app->serial);
        furi_hal_serial_deinit(app->serial);
        furi_hal_serial_control_release(app->serial);
        app->serial = NULL;
    }
    app->serial_open = false;
}

static uint32_t current_baud(const SatHunterApp* app) {
    return sh_bauds[app->baud_idx % BAUD_COUNT];
}

static void uart_open(SatHunterApp* app) {
    uart_close(app);
    furi_stream_buffer_reset(app->rx_stream);
    sh_line_init(&app->linebuf);
    app->serial = furi_hal_serial_control_acquire(FuriHalSerialIdLpuart);
    if(!app->serial) {
        app->uart_busy = true;
        return;
    }
    app->uart_busy = false;
    furi_hal_serial_init(app->serial, current_baud(app));
    furi_hal_serial_async_rx_start(app->serial, uart_rx_cb, app, false);
    app->serial_open = true;
}

/* ------------------------------------------------------------------ */
/* Bluetooth                                                           */
/* ------------------------------------------------------------------ */

static uint16_t ble_serial_cb(SerialServiceEvent event, void* context) {
    SatHunterApp* app = context;
    /* We only stream outward; any incoming bytes are ignored. */
    UNUSED(event);
    UNUSED(app);
    return 256;
}

static void bt_status_cb(BtStatus status, void* context) {
    SatHunterApp* app = context;
    app->ble_connected = (status == BtStatusConnected);
}

static void txq_push(SatHunterApp* app, const uint8_t* data, size_t len) {
    if(len > TXQ_SIZE - app->txq_len) {
        /* queue full (phone slow or not subscribed): drop oldest whole queue */
        app->txq_head = 0;
        app->txq_len = 0;
        app->ble_dropped++;
        if(len > TXQ_SIZE) return;
    }
    for(size_t i = 0; i < len; i++) {
        app->txq[(app->txq_head + app->txq_len) % TXQ_SIZE] = data[i];
        app->txq_len++;
    }
}

static void txq_pump(SatHunterApp* app) {
    if(!app->profile || !app->ble_connected) {
        app->txq_head = 0;
        app->txq_len = 0;
        return;
    }
    /* at most a few chunks per 100 ms tick keeps the BLE stack happy */
    for(int n = 0; n < 6 && app->txq_len > 0; n++) {
        uint8_t chunk[BLE_CHUNK];
        size_t want = app->txq_len < BLE_CHUNK ? app->txq_len : BLE_CHUNK;
        /* prefer ending on a newline */
        size_t cut = 0;
        for(size_t i = 0; i < want; i++) {
            if(app->txq[(app->txq_head + i) % TXQ_SIZE] == '\n') cut = i + 1;
        }
        size_t len = cut ? cut : want;
        for(size_t i = 0; i < len; i++) chunk[i] = app->txq[(app->txq_head + i) % TXQ_SIZE];
        if(!ble_profile_serial_tx(app->profile, chunk, (uint16_t)len)) break;
        app->txq_head = (app->txq_head + len) % TXQ_SIZE;
        app->txq_len -= len;
        app->ble_sent_bytes += len;
    }
}

/* ------------------------------------------------------------------ */
/* Demo sky                                                            */
/* ------------------------------------------------------------------ */

static void demo_generate(ShState* st, uint32_t t_s) {
    static const struct {
        uint8_t cons;
        uint16_t prn;
        int base_el;
        int base_az;
        int speed; /* azimuth drift */
    } sky[] = {
        {ShConstGps, 3, 62, 20, 1},    {ShConstGps, 7, 41, 95, -1},
        {ShConstGps, 8, 15, 160, 1},   {ShConstGps, 11, 74, 250, 1},
        {ShConstGps, 17, 28, 300, -1}, {ShConstGps, 22, 9, 340, 1},
        {ShConstGps, 30, 50, 200, -1}, {ShConstGlonass, 65, 55, 60, 1},
        {ShConstGlonass, 72, 33, 140, -1}, {ShConstGlonass, 81, 12, 230, 1},
        {ShConstGlonass, 88, 68, 310, -1}, {ShConstGalileo, 4, 47, 40, -1},
        {ShConstGalileo, 11, 80, 180, 1},  {ShConstGalileo, 19, 22, 270, 1},
        {ShConstGalileo, 26, 6, 120, -1},  {ShConstBeidou, 204, 58, 80, 1},
        {ShConstBeidou, 211, 36, 190, -1}, {ShConstBeidou, 219, 18, 330, 1},
        {ShConstBeidou, 226, 70, 10, -1},
    };
    const size_t n = sizeof(sky) / sizeof(sky[0]);
    sh_state_init(st);
    uint8_t used = 0;
    for(size_t i = 0; i < n; i++) {
        ShSat* s = &st->sats[st->count++];
        memset(s, 0, sizeof(*s));
        s->cons = sky[i].cons;
        s->prn = sky[i].prn;
        /* slow elevation bobbing + azimuth drift */
        int phase = (int)((t_s / 3u + i * 7u) % 40u);
        int tri = phase < 20 ? phase : 40 - phase; /* 0..20 */
        int el = sky[i].base_el + tri - 10;
        if(el < 1) el = 1;
        if(el > 89) el = 89;
        int az = (sky[i].base_az + sky[i].speed * (int)(t_s / 2u)) % 360;
        if(az < 0) az += 360;
        s->elev = (int8_t)el;
        s->az = (int16_t)az;
        int snr = 18 + el / 2 + (int)((t_s + i * 3u) % 5u);
        if(el < 10) snr -= 6;
        s->snr = (uint8_t)snr;
        s->locked = (el >= 15) && (snr >= 28);
        if(s->locked) used++;
    }
    st->fix_quality = 1;
    st->fix_type = 3;
    st->sats_used = used;
    st->hdop_x10 = 9;
    st->alt_m = 25;
    st->have_alt = true;
    st->any_sentence = true;
}

/* ------------------------------------------------------------------ */
/* SD card capture log                                                 */
/* ------------------------------------------------------------------ */

#define SH_DATA_DIR      EXT_PATH("apps_data/sathunter")
#define SH_CAPTURE_PATH  SH_DATA_DIR "/captures.csv"
#define SH_FLUSH_TICKS   50u /* at most one SD write every 5 s */
#define SH_CSV_BUF       (64u + SH_CAP_MAX * 48u)
#define SH_LOAD_MAX      16384u

static void captures_load(SatHunterApp* app) {
    storage_simply_mkdir(app->storage, EXT_PATH("apps_data"));
    storage_simply_mkdir(app->storage, SH_DATA_DIR);
    app->sd_ok = storage_common_stat(app->storage, SH_DATA_DIR, NULL) == FSE_OK;
    File* f = storage_file_alloc(app->storage);
    if(storage_file_open(f, SH_CAPTURE_PATH, FSAM_READ, FSOM_OPEN_EXISTING)) {
        uint64_t size = storage_file_size(f);
        if(size > SH_LOAD_MAX) size = SH_LOAD_MAX;
        char* buf = malloc((size_t)size + 1u);
        if(buf) {
            size_t got = storage_file_read(f, buf, (size_t)size);
            buf[got] = 0;
            sh_cap_parse_csv(app->captures, buf);
            free(buf);
        }
        app->sd_ok = true;
    }
    storage_file_close(f);
    storage_file_free(f);
    app->captures->dirty = false;
    app->captures_changed = false;
}

static bool captures_save(SatHunterApp* app) {
    char* buf = malloc(SH_CSV_BUF);
    if(!buf) return false;
    size_t len = sh_cap_write_csv(app->captures, buf, SH_CSV_BUF);
    bool ok = false;
    File* f = storage_file_alloc(app->storage);
    if(storage_file_open(f, SH_CAPTURE_PATH, FSAM_WRITE, FSOM_CREATE_ALWAYS)) {
        ok = storage_file_write(f, buf, len) == len;
    }
    storage_file_close(f);
    storage_file_free(f);
    free(buf);
    app->sd_ok = ok;
    if(ok) {
        app->captures->dirty = false;
        app->captures_changed = false;
        app->last_flush_tick = app->ticks;
    }
    return ok;
}

static void captures_update(SatHunterApp* app) {
    if(app->demo) return; /* Demo sky is never logged */
    uint8_t before_dirty = app->captures->dirty ? 1 : 0;
    uint8_t n = sh_cap_observe_state(app->captures, &app->gps, false);
    if(n > 0) app->captures_changed = true;
    (void)before_dirty;
    if(app->captures->dirty && (app->ticks - app->last_flush_tick) >= SH_FLUSH_TICKS) {
        captures_save(app);
    }
}

/* ------------------------------------------------------------------ */
/* Logic                                                               */
/* ------------------------------------------------------------------ */

static void apply_baud_mode(SatHunterApp* app) {
    if(app->baud_mode == 0) {
        app->baud_locked = false;
        app->probe_ticks = 0;
    } else {
        app->baud_idx = (uint8_t)(app->baud_mode - 1);
        app->baud_locked = true;
    }
    uart_open(app);
}

static void process_rx(SatHunterApp* app) {
    uint8_t b;
    char line[SH_LINE_MAX + 4];
    uint32_t now = app->ticks * TICK_MS;
    size_t budget = 512;
    while(budget-- && furi_stream_buffer_receive(app->rx_stream, &b, 1, 0) == 1) {
        app->rx_bytes++;
        app->last_rx_tick = app->ticks;
        if(sh_line_feed(&app->linebuf, (char)b, line, sizeof(line))) {
            sh_parse_line(&app->gps, line, now);
        }
    }
}

static void baud_autodetect(SatHunterApp* app) {
    if(app->baud_mode != 0) return;
    if(app->gps.lines_ok != app->last_ok_count) {
        app->last_ok_count = app->gps.lines_ok;
        app->baud_locked = true;
        app->probe_ticks = 0;
        return;
    }
    if(app->baud_locked) {
        /* lost valid data for a long time: resume probing */
        if(app->ticks - app->last_rx_tick > 150u && app->rx_bytes > 0) {
            app->baud_locked = false;
        }
        return;
    }
    if(++app->probe_ticks >= BAUD_PROBE_TICKS) {
        app->probe_ticks = 0;
        app->baud_idx = (uint8_t)((app->baud_idx + 1) % BAUD_COUNT);
        uart_open(app);
    }
}

static const ShState* active_state(const SatHunterApp* app) {
    return app->demo ? &app->demo_state : &app->gps;
}

static void make_snapshot(SatHunterApp* app) {
    const ShState* st = active_state(app);
    app->seq++;
    app->snapshot_len = sh_build_snapshot(
        st, app->seq, app->demo, current_baud(app), app->snapshot, sizeof(app->snapshot));
    if(app->ble_connected) {
        txq_push(app, (const uint8_t*)app->snapshot, app->snapshot_len);
    }
}

static void tick(SatHunterApp* app) {
    app->ticks++;
    process_rx(app);
    baud_autodetect(app);
    if(!app->serial_open && !app->uart_busy && (app->ticks % 20u) == 0) uart_open(app);
    if(app->uart_busy && (app->ticks % 20u) == 0) uart_open(app);

    uint32_t now = app->ticks * TICK_MS;
    if((app->ticks % SNAPSHOT_TICKS) == 0) {
        sh_expire(&app->gps, now);
        if(app->demo) demo_generate(&app->demo_state, app->ticks / 10u);
        captures_update(app);
        make_snapshot(app);
    }
    txq_pump(app);
}

static void handle_input(SatHunterApp* app, const InputEvent* in) {
    if(in->type != InputTypeShort && in->type != InputTypeLong) return;
    if(in->key == InputKeyBack && in->type == InputTypeShort) {
        app->running = false;
    } else if(in->key == InputKeyOk && in->type == InputTypeShort) {
        app->demo = !app->demo;
        if(app->demo) demo_generate(&app->demo_state, app->ticks / 10u);
        app->txq_head = 0;
        app->txq_len = 0;
        make_snapshot(app);
    } else if(in->key == InputKeyLeft && in->type == InputTypeShort) {
        app->baud_mode = (uint8_t)((app->baud_mode + 1) % (BAUD_COUNT + 1));
        apply_baud_mode(app);
    } else if(in->key == InputKeyRight && in->type == InputTypeShort) {
        app->page ^= 1u;
    }
}

/* ------------------------------------------------------------------ */
/* Drawing                                                             */
/* ------------------------------------------------------------------ */

static void draw_callback(Canvas* canvas, void* context) {
    SatHunterApp* app = context;
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    const ShState* st = active_state(app);
    char buf[40];

    canvas_clear(canvas);
    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str(canvas, 2, 9, "SatHunter");
    canvas_set_font(canvas, FontSecondary);

    /* status badges top-right */
    const char* ble = !app->bt_started ? "BT ERR" :
                      app->ble_connected ? "BLE LINK" :
                      app->bt_was_active ? "BLE ADV" : "BT OFF";
    canvas_draw_str_aligned(canvas, 126, 9, AlignRight, AlignBottom, ble);
    canvas_draw_line(canvas, 0, 11, 127, 11);

    if(app->page == 0) {
        if(app->demo) {
            canvas_draw_str(canvas, 2, 21, "DEMO sky");
        } else if(app->uart_busy || !app->serial_open) {
            canvas_draw_str(canvas, 2, 21, "GPS port busy");
        } else if(app->gps.lines_ok == 0) {
            canvas_draw_str(canvas, 2, 21, app->rx_bytes ? "GPS: bad data" : "GPS: no data");
        } else {
            canvas_draw_str(canvas, 2, 21, sh_has_fix(st) ? "GPS: FIX" : "GPS: no fix");
        }

        snprintf(
            buf,
            sizeof(buf),
            "%lu%s",
            (unsigned long)current_baud(app),
            (app->baud_mode == 0) ? (app->baud_locked ? " A" : " A?") : "");
        canvas_draw_str_aligned(canvas, 126, 21, AlignRight, AlignBottom, buf);

        snprintf(
            buf,
            sizeof(buf),
            "Visible %u   Locked %u",
            (unsigned)st->count,
            (unsigned)sh_count_locked(st));
        canvas_draw_str(canvas, 2, 32, buf);

        if(st->hdop_x10 >= 0) {
            snprintf(
                buf,
                sizeof(buf),
                "HDOP %d.%d  Alt %dm",
                st->hdop_x10 / 10,
                st->hdop_x10 % 10,
                st->have_alt ? st->alt_m : 0);
        } else {
            snprintf(buf, sizeof(buf), "HDOP --   Alt --");
        }
        canvas_draw_str(canvas, 2, 42, buf);

        snprintf(
            buf,
            sizeof(buf),
            "GP%u GL%u GA%u BD%u",
            (unsigned)sh_count_const(st, ShConstGps, false),
            (unsigned)sh_count_const(st, ShConstGlonass, false),
            (unsigned)sh_count_const(st, ShConstGalileo, false),
            (unsigned)sh_count_const(st, ShConstBeidou, false));
        canvas_draw_str(canvas, 2, 52, buf);
        snprintf(
            buf,
            sizeof(buf),
            app->sd_ok ? "SD:%u" : "SD:--",
            (unsigned)app->captures->count);
        canvas_draw_str_aligned(canvas, 126, 52, AlignRight, AlignBottom, buf);
    } else {
        static const uint8_t cs[4] = {ShConstGps, ShConstGlonass, ShConstGalileo, ShConstBeidou};
        static const char* names[4] = {"GPS", "GLO", "GAL", "BDS"};
        for(int i = 0; i < 4; i++) {
            uint8_t vis = sh_count_const(st, cs[i], false);
            uint8_t lck = sh_count_const(st, cs[i], true);
            snprintf(buf, sizeof(buf), "%s %u/%u", names[i], (unsigned)lck, (unsigned)vis);
            canvas_draw_str(canvas, 2 + (i % 2) * 64, 22 + (i / 2) * 10, buf);
        }
        snprintf(
            buf,
            sizeof(buf),
            "NMEA ok %lu  bad %lu",
            (unsigned long)app->gps.lines_ok,
            (unsigned long)app->gps.lines_bad_crc);
        canvas_draw_str(canvas, 2, 42, buf);
        snprintf(
            buf,
            sizeof(buf),
            "BLE tx %lu B  SD:%u%s",
            (unsigned long)app->ble_sent_bytes,
            (unsigned)app->captures->count,
            app->demo ? " DEMO" : "");
        canvas_draw_str(canvas, 2, 52, buf);
    }

    canvas_draw_str_aligned(
        canvas, 64, 63, AlignCenter, AlignBottom, app->demo ? "OK: Live GPS" : "OK: Demo sky");
    furi_mutex_release(app->mutex);
}

static void input_callback(InputEvent* input_event, void* context) {
    SatHunterApp* app = context;
    AppEvent ev = {.type = EventInput, .input = *input_event};
    furi_message_queue_put(app->queue, &ev, 0);
}

static void timer_callback(void* context) {
    SatHunterApp* app = context;
    AppEvent ev = {.type = EventTick};
    furi_message_queue_put(app->queue, &ev, 0);
}

/* ------------------------------------------------------------------ */
/* Entry point                                                         */
/* ------------------------------------------------------------------ */

int32_t sathunter_app(void* p) {
    UNUSED(p);
    SatHunterApp* app = malloc(sizeof(SatHunterApp));
    memset(app, 0, sizeof(SatHunterApp));
    sh_state_init(&app->gps);
    sh_state_init(&app->demo_state);
    sh_line_init(&app->linebuf);

    app->mutex = furi_mutex_alloc(FuriMutexTypeNormal);
    app->queue = furi_message_queue_alloc(8, sizeof(AppEvent));
    app->rx_stream = furi_stream_buffer_alloc(RX_STREAM_SIZE, 1);
    app->running = true;
    app->baud_mode = 0;
    app->baud_idx = 0; /* start probing at 9600 (GPS module default) */

    /* Persistent capture log on the SD card */
    app->captures = malloc(sizeof(ShCaptureTable));
    sh_cap_init(app->captures);
    app->storage = furi_record_open(RECORD_STORAGE);
    captures_load(app);

    /* Take the serial port cleanly from the Expansion service */
    app->expansion = furi_record_open(RECORD_EXPANSION);
    expansion_disable(app->expansion);

    uart_open(app);

    /* Bluetooth: take over the BLE serial profile (closes any RPC/phone-app session) */
    app->bt = furi_record_open(RECORD_BT);
    app->bt_was_active = furi_hal_bt_is_active();
    bt_disconnect(app->bt);
    furi_delay_ms(200);
    app->profile = bt_profile_start(app->bt, ble_profile_serial, NULL);
    if(app->profile) {
        app->bt_started = true;
        ble_profile_serial_set_event_callback(app->profile, 256, ble_serial_cb, app);
        bt_set_status_changed_callback(app->bt, bt_status_cb, app);
    }

    app->gui = furi_record_open(RECORD_GUI);
    app->view_port = view_port_alloc();
    view_port_draw_callback_set(app->view_port, draw_callback, app);
    view_port_input_callback_set(app->view_port, input_callback, app);
    gui_add_view_port(app->gui, app->view_port, GuiLayerFullscreen);

    app->timer = furi_timer_alloc(timer_callback, FuriTimerTypePeriodic, app);
    furi_timer_start(app->timer, furi_ms_to_ticks(TICK_MS));

    AppEvent ev;
    while(app->running) {
        if(furi_message_queue_get(app->queue, &ev, FuriWaitForever) != FuriStatusOk) continue;
        furi_mutex_acquire(app->mutex, FuriWaitForever);
        if(ev.type == EventTick) {
            tick(app);
        } else {
            handle_input(app, &ev.input);
        }
        furi_mutex_release(app->mutex);
        view_port_update(app->view_port);
    }

    furi_timer_stop(app->timer);
    furi_timer_free(app->timer);

    furi_mutex_acquire(app->mutex, FuriWaitForever);
    uart_close(app);
    if(app->captures_changed || app->captures->dirty) captures_save(app);
    furi_mutex_release(app->mutex);

    if(app->profile) {
        ble_profile_serial_set_event_callback(app->profile, 0, NULL, NULL);
    }
    bt_set_status_changed_callback(app->bt, NULL, NULL);
    bt_disconnect(app->bt);
    furi_delay_ms(200);
    bt_profile_restore_default(app->bt);
    furi_record_close(RECORD_BT);

    gui_remove_view_port(app->gui, app->view_port);
    view_port_free(app->view_port);
    furi_record_close(RECORD_GUI);
    furi_record_close(RECORD_STORAGE);

    expansion_enable(app->expansion);
    furi_record_close(RECORD_EXPANSION);

    furi_stream_buffer_free(app->rx_stream);
    furi_message_queue_free(app->queue);
    furi_mutex_free(app->mutex);
    free(app->captures);
    free(app);
    return 0;
}
