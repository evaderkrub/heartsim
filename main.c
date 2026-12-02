/* heartsim -- BLE heart rate monitor simulator, DISPLAY half.
 *
 * This half simulates a heart: it schedules beats from a base rate and a
 * mode, draws a sweeping ECG trace and a pulsing heart, and once a second
 * sends the sensor state to the ESP32 half over OneWili peer streams. The
 * ESP32 half (esp32/ in this folder) is a standard Bluetooth LE Heart Rate
 * sensor: Heart Rate Service 0x180D (Measurement 0x2A37 notify, Body Sensor
 * Location 0x2A38, Control Point 0x2A39), Battery Service 0x180F and Device
 * Information 0x180A. Phones and fitness apps see it as a chest strap.
 *
 * Messages (first byte is the type, multi-byte fields little-endian):
 *   DISPLAY -> ESP32  0x10 HR_STATE   seq u16, bpm u16 (0 = no contact),
 *                                     energy_kj u16, battery u8, flags u8
 *                                     (bit0 skin contact, bit1 advertise),
 *                                     location u8, rr_n u8 (<= 8),
 *                                     rr[rr_n] u16 in 1/1024 s
 *   ESP32 -> DISPLAY  0x11 STATUS     seq u16, ble u8 (0 starting, 1 advertising,
 *                                     2 connected, 3 off, 4 error), hr_notify u8,
 *                                     batt_notify u8, notifies u32, mtu u16,
 *                                     peer[6] (LSB first), uptime_s u32,
 *                                     drops u32, states_rx u32  (30 bytes)
 *                     0x12 ENERGY_RESET  a client wrote 0x01 to the control point
 *   DISPLAY -> ESP32  0x13 BEAT       kind u8 (0 normal, 1 PVC), bpm u8: flash the
 *                                     ESP32's RGB LED (red, amber for a PVC)
 * Unknown types are ignored; short ones are counted as malformed.
 *
 * Controls (bottom row, each label above its front-panel button; touch works
 * too): grey MODE (steady, workout, arrhythmia), yellow BPM-, green BPM+,
 * blue CONTACT (skin contact on/off), red BLE (advertising on/off). NAV up/down
 * +-1 BPM, left/right -+10 BPM, OK or nav centre resets energy. HOLD HOME 5 s
 * leaves the app, HOLD PAGE 5 s shows About.
 *
 * RTT channel 0: a "stats:" line every 2 s, and commands on the down buffer:
 * stats, bpm <n>, mode <0..2>, contact <0|1>, ble <0|1>, reset, help. */
#include "fw2.h"
#include "platform/diag.h"
#include "pico/stdlib.h"
#include "pico/time.h"
#include "onewili.h"
#include "onewili_fwgui.h"
#include "onewili_stream.h"
#include "input/app_recovery_onewili.h"
#include "input/picpwr.h"
#include "input/uartkbd.h"
#include "agentio/agentio.h"
#include "SEGGER_RTT.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define APP_VERSION_STR "002"

#define MSG_HR_STATE     0x10
#define MSG_STATUS       0x11
#define MSG_ENERGY_RESET 0x12
#define MSG_BEAT         0x13
#define STATUS_LEN       30
#define RR_MAX           8
#define FLAG_CONTACT     0x01
#define FLAG_ADVERTISE   0x02
#define LOCATION_CHEST   1

#define BPM_MIN          30
#define BPM_MAX          220
#define STATE_PERIOD_MS  1000
#define STALE_MS         3000
#define UI_PERIOD_MS     200
#define STATS_PERIOD_MS  2000
#define TOUCH_PERIOD_MS  20
#define ZONES_RESEND_MS  5000
#define FLASH_MS         150
#define DRAIN_MAX        64
#define HEART_BIG_MS     140

/* RGB565, byte-swapped to the panel's wire order. */
#define BE(c)    ((uint16_t)((((c) >> 8) & 0xFFu) | (((c) & 0xFFu) << 8)))
#define C_BG     BE(0x0000)
#define C_WHITE  BE(0xFFFF)
#define C_GREY   BE(0x8410)
#define C_DGREY  BE(0x2104)
#define C_GRID   BE(0x0120)
#define C_RED    BE(0xF800)
#define C_DRED   BE(0x6000)
#define C_GREEN  BE(0x07E0)
#define C_YEL    BE(0xFFE0)
#define C_CYAN   BE(0x07FF)
#define C_BLUE   BE(0x041F)
#define C_TITLE  BE(0x4000)
/* The five front-panel buttons, in the stock menu bar's colours. */
#define C_KEY_GREY   BE(0xD69A)
#define C_KEY_YELLOW BE(0xFF06)
#define C_KEY_GREEN  BE(0x1200)
#define C_KEY_BLUE   BE(0x00F8)
#define C_KEY_RED    BE(0x8007)

static ow_device dev;                    /* ~33 KB: never on the stack */
static uint8_t   rx_buf[OW_STREAM_MTU];
static char      text_id[32];
static char      text_args[512];
static char      line[768];

static uint32_t now_ms(void) { return to_ms_since_boot(get_absolute_time()); }
static void put_u16(uint8_t* p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static uint16_t get_u16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }

static const char* st_name(int s) {
    static const char* const names[] = { "ok", "arg", "io", "timeout", "failed", "protocol", "buffer" };
    return s >= 0 && s < (int)(sizeof names / sizeof names[0]) ? names[s] : "?";
}

/* Small xorshift PRNG: beat jitter and trace noise. */
static uint32_t rng_state = 0x1234567u;
static uint32_t rng(void) {
    uint32_t x = rng_state;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    return rng_state = x;
}
/* Uniform in [-1, 1). */
static float rngf(void) { return (float)(rng() & 0xFFFFu) / 32768.0f - 1.0f; }

/* ── the simulated heart ───────────────────────────────────────────────── */
typedef enum { MODE_STEADY, MODE_WORKOUT, MODE_ARRHYTHMIA, MODE_COUNT } sim_mode;
static const char* const MODE_NAMES[MODE_COUNT] = { "STEADY", "WORKOUT", "ARRHYTHMIA" };

typedef enum { BEAT_NORMAL, BEAT_PVC } beat_kind;
typedef struct { uint32_t t; uint16_t rr; uint8_t kind; } beat_t;

#define BEAT_HIST 4
static struct {
    int       base_bpm;
    sim_mode  mode;
    int       contact;
    int       advertise;
    uint32_t  mode_t0;           /* workout phase starts here */
    beat_t    hist[BEAT_HIST];   /* last beats, newest at [0] */
    int       hist_n;
    beat_t    next;              /* scheduled, not happened yet */
    float     inst_bpm;          /* from the last RR */
    float     avg_bpm;           /* from the mean of the last BEAT_HIST RRs: what is reported */
    uint16_t  rr_q[RR_MAX];      /* RRs since the last HR_STATE, 1/1024 s */
    int       rr_n;
    uint32_t  beats;
    float     energy_kj;
    uint32_t  energy_t;
    int       battery;
    uint32_t  battery_t;
    uint32_t  heart_big_until;
    int       beat_pending;      /* a beat to announce to the ESP32 (its LED) */
    uint8_t   beat_kind;
} sim;

/* The rate the mode is aiming at right now. */
static float sim_target_bpm(uint32_t now) {
    float b = (float)sim.base_bpm;
    if (sim.mode == MODE_WORKOUT) {
        /* A 2-minute interval: warm up, push, recover. */
        float ph = (float)((now - sim.mode_t0) % 120000u) / 120000.0f;
        b += 45.0f * sinf(ph * 6.2831853f - 1.5707963f) + 45.0f;
    }
    if (b < BPM_MIN) b = BPM_MIN;
    if (b > BPM_MAX) b = BPM_MAX;
    return b;
}

/* Picks the beat after `from` (the one that just happened). */
static void sim_schedule(uint32_t from, uint32_t now) {
    float rr = 60000.0f / sim_target_bpm(now);
    uint8_t kind = BEAT_NORMAL;
    switch (sim.mode) {
    case MODE_STEADY:
    case MODE_WORKOUT:
        /* Normal sinus variability: a few percent, slow-ish wander. */
        rr *= 1.0f + 0.03f * rngf();
        break;
    case MODE_ARRHYTHMIA:
        /* Irregularly irregular, with an occasional early ectopic beat
         * followed by a compensatory pause. */
        if (sim.hist_n && sim.hist[0].kind == BEAT_PVC) {
            rr *= 1.45f;
        } else if ((rng() % 7u) == 0) {
            rr *= 0.6f;
            kind = BEAT_PVC;
        } else {
            rr *= 1.0f + 0.22f * rngf();
        }
        break;
    default:
        break;
    }
    if (rr < 250.0f) rr = 250.0f;
    sim.next.t = from + (uint32_t)rr;
    sim.next.rr = (uint16_t)rr;
    sim.next.kind = kind;
}

static void sim_init(uint32_t now) {
    memset(&sim, 0, sizeof sim);
    sim.base_bpm = 72;
    sim.mode = MODE_STEADY;
    sim.contact = 1;
    sim.advertise = 1;
    sim.mode_t0 = now;
    sim.battery = 100;
    sim.battery_t = now;
    sim.energy_t = now;
    sim.inst_bpm = sim.avg_bpm = 72.0f;
    sim_schedule(now, now);
}

/* Fires due beats; returns 1 if one fired. */
static int sim_tick(uint32_t now) {
    int fired = 0;
    while ((int32_t)(now - sim.next.t) >= 0) {
        beat_t b = sim.next;
        memmove(&sim.hist[1], &sim.hist[0], sizeof(beat_t) * (BEAT_HIST - 1));
        sim.hist[0] = b;
        if (sim.hist_n < BEAT_HIST) sim.hist_n++;
        sim.beats++;
        sim.inst_bpm = 60000.0f / (float)b.rr;
        {
            uint32_t sum = 0;
            for (int i = 0; i < sim.hist_n; i++) sum += sim.hist[i].rr;
            sim.avg_bpm = 60000.0f * (float)sim.hist_n / (float)sum;
        }
        if (sim.contact) {
            uint32_t rr1024 = ((uint32_t)b.rr * 1024u + 500u) / 1000u;
            if (sim.rr_n == RR_MAX) {     /* nobody took them: keep the newest */
                memmove(&sim.rr_q[0], &sim.rr_q[1], sizeof(uint16_t) * (RR_MAX - 1));
                sim.rr_n--;
            }
            sim.rr_q[sim.rr_n++] = (uint16_t)rr1024;
            sim.heart_big_until = now + HEART_BIG_MS;
            sim.beat_pending = 1;
            sim.beat_kind = b.kind;
        }
        sim_schedule(b.t, now);
        fired = 1;
    }
    /* Energy: Keytel et al. (2005) for a 35-year-old 75 kg man, in kJ/min. */
    if ((uint32_t)(now - sim.energy_t) >= 1000u) {
        float dt_min = (float)(now - sim.energy_t) / 60000.0f;
        float kj_min = 0.6309f * sim.inst_bpm - 33.13f;
        if (sim.contact && kj_min > 0.0f) sim.energy_kj += kj_min * dt_min;
        if (sim.energy_kj > 65535.0f) sim.energy_kj = 65535.0f;
        sim.energy_t = now;
    }
    /* The battery loses 1% every 3 minutes and stops at 5%. */
    if ((uint32_t)(now - sim.battery_t) >= 180000u) {
        sim.battery_t = now;
        if (sim.battery > 5) sim.battery--;
    }
    return fired;
}

static int sim_reported_bpm(void) {
    int b;
    if (!sim.contact) return 0;
    b = (int)(sim.avg_bpm + 0.5f);
    return b < 0 ? 0 : b > 255 ? 255 : b;
}

/* ── the ECG waveform ──────────────────────────────────────────────────── */
static float gauss(float t, float mu, float w, float a) {
    float d = (t - mu) / w;
    return a * expf(-0.5f * d * d);
}

/* Millivolt-ish value `t` ms after a beat's R peak. */
static float beat_wave(float t, const beat_t* b) {
    if (t < -260.0f || t > 700.0f) return 0.0f;
    if (b->kind == BEAT_PVC) {
        /* No P wave, wide and tall QRS, inverted T. */
        return gauss(t, -10.0f, 22.0f, 1.25f) + gauss(t, 45.0f, 25.0f, -0.55f)
             + gauss(t, 260.0f, 70.0f, -0.35f);
    }
    {
        float tt = 0.36f * (float)b->rr;          /* T moves in with the rate */
        if (tt > 300.0f) tt = 300.0f;
        if (tt < 160.0f) tt = 160.0f;
        return gauss(t, -160.0f, 22.0f, 0.12f) + gauss(t, -28.0f, 7.0f, -0.12f)
             + gauss(t, 0.0f, 9.0f, 1.0f) + gauss(t, 26.0f, 9.0f, -0.25f)
             + gauss(t, tt, 45.0f, 0.30f);
    }
}

static float ecg_at(uint32_t t) {
    float v = beat_wave((float)(int32_t)(t - sim.next.t), &sim.next);
    for (int i = 0; i < sim.hist_n; i++) v += beat_wave((float)(int32_t)(t - sim.hist[i].t), &sim.hist[i]);
    return v;
}

/* ── layout ────────────────────────────────────────────────────────────── */
#define TITLE_H   28
#define HEART_CX  56
#define HEART_CY  86
#define HEART_R   44           /* half-width of the big heart */
#define BPM_X     112
#define BPM_Y     44
#define BPM_SCALE 7
#define COL_R     264
#define ROW0      32
#define PITCH2    17
#define ECG_TOP   146
#define ECG_BOT   264
#define ECG_BASE  232
#define ECG_GAIN  80.0f
#define ECG_PX_MS 6            /* one column every 6 ms: 2.9 s across */
#define ECG_GAP   10
#define BTN_Y     276
#define BTN_H     40
#define KEY_W     ((ST7796_W - 12) / 5)
#define KEY_PITCH (KEY_W + 3)
#define KEY_X(i)  ((i) * KEY_PITCH)

/* The heart: (x^2 + y^2 - 1)^3 - x^2 y^3 <= 0, sampled once per size into
 * at most two runs per row (the lobes split the top rows). */
#define HEART_ROWS (2 * HEART_R + 2)
typedef struct { int16_t x0[2], x1[2]; uint8_t n; } heart_row;
static heart_row heart_big[HEART_ROWS], heart_small[HEART_ROWS];

static void heart_build(heart_row* rows, float r) {
    for (int ry = 0; ry < HEART_ROWS; ry++) {
        float y = -((float)(ry - HEART_ROWS / 2) / r) * 1.15f + 0.15f;
        int in = 0;
        heart_row* hr = &rows[ry];
        hr->n = 0;
        for (int rx = -HEART_R - 1; rx <= HEART_R + 1; rx++) {
            float x = (float)rx / r * 1.15f;
            float a = x * x + y * y - 1.0f;
            int inside = a * a * a - x * x * y * y * y <= 0.0f;
            if (inside && !in && hr->n < 2) { hr->x0[hr->n] = (int16_t)rx; in = 1; }
            if (!inside && in) { hr->x1[hr->n] = (int16_t)(rx - 1); hr->n++; in = 0; }
        }
        if (in) { hr->x1[hr->n] = (int16_t)(HEART_R + 1); hr->n++; }
    }
}

static int heart_shown = -1;             /* 0 small, 1 big, 2 grey */
static void heart_draw(int state) {
    const heart_row* rows = state == 1 ? heart_big : heart_small;
    uint16_t c = state == 2 ? C_DGREY : state == 1 ? C_RED : C_DRED;
    if (state == heart_shown) return;
    heart_shown = state;
    st7796_fill_rect(HEART_CX - HEART_R - 2, HEART_CY - HEART_ROWS / 2, 2 * HEART_R + 5, HEART_ROWS, C_BG);
    for (int ry = 0; ry < HEART_ROWS; ry++)
        for (int k = 0; k < rows[ry].n; k++)
            st7796_fill_rect(HEART_CX + rows[ry].x0[k], HEART_CY - HEART_ROWS / 2 + ry,
                             rows[ry].x1[k] - rows[ry].x0[k] + 1, 1, c);
}

/* ── padded text fields, redrawn only on change ───────────────────────── */
enum { F_BPM, F_BPMLBL, F_BLE, F_NOTIFY, F_MODE, F_TARGET, F_RR, F_ENERGY, F_BATT, F_LINK, F_COUNT };
typedef struct { int16_t x, y; uint8_t scale, width; } field_pos;
static const field_pos FIELDS[F_COUNT] = {
    [F_BPM]    = { BPM_X, BPM_Y, BPM_SCALE, 3 },
    [F_BPMLBL] = { BPM_X, BPM_Y + 8 * BPM_SCALE + 4, 2, 11 },
    [F_BLE]    = { COL_R, ROW0 + 0 * PITCH2, 2, 17 },
    [F_NOTIFY] = { COL_R, ROW0 + 1 * PITCH2, 2, 17 },
    [F_MODE]   = { COL_R, ROW0 + 2 * PITCH2, 2, 17 },
    [F_TARGET] = { COL_R, ROW0 + 3 * PITCH2, 2, 17 },
    [F_RR]     = { COL_R, ROW0 + 4 * PITCH2, 2, 17 },
    [F_ENERGY] = { COL_R, ROW0 + 5 * PITCH2, 2, 17 },
    [F_BATT]   = { COL_R, ROW0 + 6 * PITCH2, 1, 34 },
    [F_LINK]   = { 226, 10, 1, 42 },
};
static char     shown[F_COUNT][48];
static uint16_t shown_fg[F_COUNT];

static void field(int id, uint16_t fg, const char* fmt, ...) __attribute__((format(printf, 3, 4)));
static void field(int id, uint16_t fg, const char* fmt, ...) {
    char text[48], padded[48];
    const field_pos* f = &FIELDS[id];
    va_list ap;
    int n;
    va_start(ap, fmt);
    vsnprintf(text, sizeof text, fmt, ap);
    va_end(ap);
    n = (int)strlen(text);
    if (n > f->width) n = f->width;
    memcpy(padded, text, (size_t)n);
    memset(padded + n, ' ', (size_t)(f->width - n));
    padded[f->width] = 0;
    if (shown_fg[id] == fg && strcmp(shown[id], padded) == 0) return;
    strcpy(shown[id], padded);
    shown_fg[id] = fg;
    st7796_draw_text(f->x, f->y, f->scale, fg, C_BG, padded);
}

/* ── ECG sweep ─────────────────────────────────────────────────────────── */
static struct { int x; int prev_y; uint32_t t; } sweep;

static void ecg_grid_column(int x) {
    st7796_fill_rect(x, ECG_TOP, 1, ECG_BOT - ECG_TOP, (x % 40) == 0 ? C_GRID : C_BG);
    if ((x % 40) != 0)
        for (int y = ECG_TOP + ((ECG_BASE - ECG_TOP) % 20); y < ECG_BOT; y += 20)
            st7796_fill_rect(x, y, 1, 1, C_GRID);
}

static void ecg_clear(uint32_t now) {
    for (int x = 0; x < ST7796_W; x++) ecg_grid_column(x);
    sweep.x = 0;
    sweep.prev_y = ECG_BASE;
    sweep.t = now;
}

static void ecg_step(uint32_t now) {
    int guard = 0;
    while ((int32_t)(now - (sweep.t + ECG_PX_MS)) >= 0 && guard++ < 40) {
        int y, y0, y1;
        float v;
        sweep.t += ECG_PX_MS;
        if (sim.contact) v = ecg_at(sweep.t) + 0.015f * rngf();
        else v = 0.06f * rngf();               /* lead off: just noise */
        y = ECG_BASE - (int)(v * ECG_GAIN);
        if (y < ECG_TOP + 1) y = ECG_TOP + 1;
        if (y > ECG_BOT - 2) y = ECG_BOT - 2;
        ecg_grid_column((sweep.x + ECG_GAP) % ST7796_W);   /* erase ahead */
        y0 = y < sweep.prev_y ? y : sweep.prev_y;
        y1 = y < sweep.prev_y ? sweep.prev_y : y;
        if (sweep.x == 0) y0 = y1 = y;                    /* no line back from the right edge */
        st7796_fill_rect(sweep.x, y0, 2, y1 - y0 + 2, sim.contact ? C_GREEN : C_YEL);
        sweep.prev_y = y;
        sweep.x = (sweep.x + 1) % ST7796_W;
    }
    if (guard >= 40) sweep.t = now;    /* fell far behind (About page): skip ahead */
}

/* ── ESP32 link ────────────────────────────────────────────────────────── */
static struct {
    int      valid;
    uint16_t seq;
    uint8_t  ble, hr_notify, batt_notify;
    uint32_t notifies;
    uint16_t mtu;
    uint8_t  peer[6];
    uint32_t uptime_s, drops, states_rx;
    uint32_t rx_ms;
} esp;

static struct {
    uint32_t tx_ok, tx_refused, beats_tx, rx, status, resets, unknown, malformed, foreign, poll_errors, text_lines;
    uint16_t seq;
} st;

static int      esp_mode_result = -1;
static uint32_t rails_live;
static int      rails_valid;

static int esp_live(uint32_t now) { return esp.valid && (uint32_t)(now - esp.rx_ms) <= STALE_MS; }

static void energy_reset(const char* why) {
    sim.energy_kj = 0.0f;
    DIAG("heartsim: energy reset (%s)\n", why);
}

static ow_status state_send(void) {
    uint8_t p[11 + 2 * RR_MAX];
    uint32_t o = 0;
    int bpm = sim_reported_bpm();
    ow_status s;
    p[o++] = MSG_HR_STATE;
    put_u16(p + o, st.seq); o += 2;
    put_u16(p + o, (uint16_t)bpm); o += 2;
    put_u16(p + o, (uint16_t)sim.energy_kj); o += 2;
    p[o++] = (uint8_t)sim.battery;
    p[o++] = (uint8_t)((sim.contact ? FLAG_CONTACT : 0) | (sim.advertise ? FLAG_ADVERTISE : 0));
    p[o++] = LOCATION_CHEST;
    p[o++] = (uint8_t)(sim.contact ? sim.rr_n : 0);
    if (sim.contact)
        for (int i = 0; i < sim.rr_n; i++) { put_u16(p + o, sim.rr_q[i]); o += 2; }
    s = ow_stream_write(&dev, OW_PEER_ESP32, p, o);
    if (s == OW_OK) {
        st.tx_ok++;
        st.seq++;
        sim.rr_n = 0;              /* delivered or lost, they are not re-sent */
    } else {
        st.tx_refused++;           /* keep the RRs for the next try */
    }
    return s;
}

/* One per beat, best effort: a refused or lost BEAT is just a missed flash. */
static void beat_send(void) {
    uint8_t p[3] = { MSG_BEAT, sim.beat_kind, (uint8_t)sim_reported_bpm() };
    sim.beat_pending = 0;
    if (ow_stream_write(&dev, OW_PEER_ESP32, p, sizeof p) == OW_OK) st.beats_tx++;
    else st.tx_refused++;
}

static void status_rx(const uint8_t* d, int n, uint32_t now) {
    if (n < STATUS_LEN) { st.malformed++; return; }
    esp.seq         = get_u16(d + 1);
    esp.ble         = d[3];
    esp.hr_notify   = d[4];
    esp.batt_notify = d[5];
    esp.notifies    = ow_stream_get_u32(d + 6);
    esp.mtu         = get_u16(d + 10);
    memcpy(esp.peer, d + 12, 6);
    esp.uptime_s    = ow_stream_get_u32(d + 18);
    esp.drops       = ow_stream_get_u32(d + 22);
    esp.states_rx   = ow_stream_get_u32(d + 26);
    if (!esp.valid) DIAG("heartsim: ESP32 half reporting (ble state %u)\n", esp.ble);
    esp.valid = 1;
    esp.rx_ms = now;
    st.status++;
}

static void datagram_rx(ow_peer src, const uint8_t* d, int n, uint32_t now) {
    st.rx++;
    if (src != OW_PEER_ESP32) { st.foreign++; return; }
    switch (d[0]) {
    case MSG_STATUS:       status_rx(d, n, now); break;
    case MSG_ENERGY_RESET: st.resets++; energy_reset("control point"); break;
    default:               st.unknown++; break;
    }
}

static void stream_drain(void) {
    ow_peer src = OW_PEER_MAIN;
    uint32_t now = now_ms();
    int n, guard = 0;
    while (guard++ < DRAIN_MAX && (n = ow_stream_poll(&dev, &src, rx_buf, sizeof rx_buf)) != 0) {
        if (n < 0) { st.poll_errors++; continue; }
        datagram_rx(src, rx_buf, n, now);
    }
}

/* MAIN tees text events here; an undrained FIFO drops whole frames. */
static void text_drain(void) {
    int guard = 0;
    while (guard++ < DRAIN_MAX &&
           ow_poll_text_line(&dev, text_id, sizeof text_id, text_args, sizeof text_args) == 1)
        st.text_lines++;
}

static void zones_report(uint32_t now) {
    static uint32_t sent_mask, sent_at;
    static int sent;
    uint32_t rails;
    if (!picpwr_rails(&rails)) return;
    rails_live = rails;
    rails_valid = 1;
    if (sent && rails == sent_mask && (uint32_t)(now - sent_at) < ZONES_RESEND_MS) return;
    ow_fwgui_send_power_zones(rails);
    sent = 1;
    sent_mask = rails;
    sent_at = now;
}

/* ── buttons ───────────────────────────────────────────────────────────── */
typedef enum { ACT_MODE, ACT_DOWN, ACT_UP, ACT_CONTACT, ACT_BLE, ACT_COUNT } action_t;
typedef struct { const char* label; uint16_t bg, fg; } button_t;
static const button_t buttons[ACT_COUNT] = {
    [ACT_MODE]    = { "MODE",    C_KEY_GREY,   C_BG },
    [ACT_DOWN]    = { "BPM-",    C_KEY_YELLOW, C_BG },
    [ACT_UP]      = { "BPM+",    C_KEY_GREEN,  C_WHITE },
    [ACT_CONTACT] = { "CONTACT", C_KEY_BLUE,   C_WHITE },
    [ACT_BLE]     = { "BLE",     C_KEY_RED,    C_WHITE },
};
static int      flash_btn = -1;
static uint32_t flash_until;
static int      state_dirty;

static void button_draw(int i, int lit) {
    const button_t* b = &buttons[i];
    int x = KEY_X(i), tw = (int)strlen(b->label) * 12;
    st7796_fill_rect(x, BTN_Y, KEY_W, BTN_H, b->bg);
    st7796_draw_text(x + (KEY_W - tw) / 2, BTN_Y + (BTN_H - 16) / 2, 2, b->fg, b->bg, b->label);
    if (lit) {
        st7796_fill_rect(x, BTN_Y, KEY_W, 3, b->fg);
        st7796_fill_rect(x, BTN_Y + BTN_H - 3, KEY_W, 3, b->fg);
        st7796_fill_rect(x, BTN_Y, 3, BTN_H, b->fg);
        st7796_fill_rect(x + KEY_W - 3, BTN_Y, 3, BTN_H, b->fg);
    }
}

static void button_flash(int i, uint32_t now) {
    if (flash_btn >= 0 && flash_btn != i) button_draw(flash_btn, 0);
    flash_btn = i;
    flash_until = now + FLASH_MS;
    button_draw(i, 1);
}

static void bpm_adjust(int d) {
    sim.base_bpm += d;
    if (sim.base_bpm < BPM_MIN) sim.base_bpm = BPM_MIN;
    if (sim.base_bpm > BPM_MAX) sim.base_bpm = BPM_MAX;
    DIAG("heartsim: base bpm %d\n", sim.base_bpm);
}

static void mode_set(int m, uint32_t now) {
    sim.mode = (sim_mode)(m % MODE_COUNT);
    sim.mode_t0 = now;
    DIAG("heartsim: mode %s\n", MODE_NAMES[sim.mode]);
}

static void contact_set(int on) {
    sim.contact = on ? 1 : 0;
    sim.rr_n = 0;
    state_dirty = 1;
    DIAG("heartsim: skin contact %s\n", sim.contact ? "on" : "off");
}

static void ble_set(int on) {
    sim.advertise = on ? 1 : 0;
    state_dirty = 1;
    DIAG("heartsim: BLE %s\n", sim.advertise ? "on" : "off");
}

static void action_run(action_t a, uint32_t now) {
    button_flash((int)a, now);
    switch (a) {
    case ACT_MODE:    mode_set((int)sim.mode + 1, now); break;
    case ACT_DOWN:    bpm_adjust(-5); break;
    case ACT_UP:      bpm_adjust(+5); break;
    case ACT_CONTACT: contact_set(!sim.contact); break;
    case ACT_BLE:     ble_set(!sim.advertise); break;
    default:          break;
    }
}

/* ── screen ────────────────────────────────────────────────────────────── */
static void screen_static(uint32_t now) {
    st7796_fill_rect(0, 0, ST7796_W, TITLE_H, C_TITLE);
    st7796_draw_text(8, 6, 2, C_WHITE, C_TITLE, "HEARTSIM");
    st7796_draw_text(112, 5, 1, C_YEL, C_TITLE, "BLE HEART RATE");
    st7796_draw_text(112, 16, 1, C_GREY, C_TITLE, "v" APP_VERSION_STR " HOME 5S EXIT");
    st7796_fill_rect(COL_R - 8, ROW0, 1, ECG_TOP - ROW0 - 6, C_DGREY);
    st7796_fill_rect(0, ECG_TOP - 3, ST7796_W, 1, C_DGREY);
    st7796_fill_rect(0, 269, ST7796_W, 1, C_DGREY);
    for (int i = 0; i < ACT_COUNT; i++) button_draw(i, 0);
    ecg_clear(now);
}

static void screen_redraw(uint32_t now) {
    st7796_fill_screen(C_BG);
    memset(shown, 0, sizeof shown);
    heart_shown = -1;
    flash_btn = -1;
    screen_static(now);
}

static const char* ble_name(uint8_t s) {
    static const char* const names[] = { "BLE STARTING", "ADVERTISING", "CONNECTED", "BLE OFF", "BLE ERROR" };
    return s < 5 ? names[s] : "BLE ?";
}

static void ui_update(uint32_t now) {
    int bpm = sim_reported_bpm();
    int live = esp_live(now);

    if (sim.contact) field(F_BPM, C_WHITE, "%3d", bpm);
    else field(F_BPM, C_GREY, " --");
    field(F_BPMLBL, sim.contact ? C_GREY : C_YEL, "%s", sim.contact ? "BPM" : "NO CONTACT");

    if (!live) {
        field(F_BLE, C_YEL, "%s", esp.valid ? "ESP32 LOST" : "NO ESP32 HALF");
        field(F_NOTIFY, C_GREY, "%s", sim.advertise ? "ble wanted: on" : "ble wanted: off");
    } else {
        uint16_t c = esp.ble == 2 ? C_GREEN : esp.ble == 1 ? C_CYAN : esp.ble == 4 ? C_RED : C_GREY;
        field(F_BLE, c, "%s", ble_name(esp.ble));
        if (esp.ble == 2)
            field(F_NOTIFY, esp.hr_notify ? C_GREEN : C_YEL, "notify %s %u", esp.hr_notify ? "on" : "off",
                  (unsigned)esp.notifies);
        else
            field(F_NOTIFY, C_GREY, "%s", sim.advertise ? "as \"HeartSim\"" : "radio quiet");
    }
    field(F_MODE, C_CYAN, "%s", MODE_NAMES[sim.mode]);
    field(F_TARGET, C_WHITE, "base %d bpm", sim.base_bpm);
    if (sim.hist_n) field(F_RR, C_WHITE, "rr %u ms%s", (unsigned)sim.hist[0].rr,
                          sim.hist[0].kind == BEAT_PVC ? " PVC" : "");
    else field(F_RR, C_GREY, "rr --");
    field(F_ENERGY, C_WHITE, "energy %u kJ", (unsigned)sim.energy_kj);
    field(F_BATT, C_GREY, "battery %d%%  chest  beats %u", sim.battery, (unsigned)sim.beats);
    if (live && esp.ble == 2)
        field(F_LINK, C_GREEN, "peer %02X:%02X:%02X:%02X:%02X:%02X mtu %u", esp.peer[5], esp.peer[4],
              esp.peer[3], esp.peer[2], esp.peer[1], esp.peer[0], (unsigned)esp.mtu);
    else if (live)
        field(F_LINK, C_GREY, "esp32 up %us  states %u", (unsigned)esp.uptime_s, (unsigned)esp.states_rx);
    else if (esp_mode_result >= 0 && esp_mode_result != OW_OK)
        field(F_LINK, C_RED, "esp32 mode FAILED (%s)", st_name(esp_mode_result));
    else
        field(F_LINK, C_GREY, "waiting for the esp32 half");
}

/* ── input ─────────────────────────────────────────────────────────────── */
static void touch_poll(uint32_t now) {
    static int was_down;
    uint16_t x, y;
    int down = ft6336_poll(&x, &y);
    if (down && !was_down && y + 4 >= BTN_Y) {
        for (int i = 0; i < ACT_COUNT; i++)
            if (x >= KEY_X(i) && x < KEY_X(i) + KEY_W) { action_run((action_t)i, now); break; }
    }
    was_down = down;
}

static void keys_poll(uint32_t now) {
    static uint32_t page_down_at;
    static int page_down;
    uartkbd_event_t ev;
    while (uartkbd_next_event(&ev)) {
        if (ev.btn == UARTKBD_BTN_PAGE) {
            if (ev.pressed) { page_down = 1; page_down_at = now; }
            else if (page_down && (uint32_t)(now - page_down_at) >= 4500u) screen_redraw(now);
            if (!ev.pressed) page_down = 0;
            continue;
        }
        if (!ev.pressed) continue;
        switch (ev.btn) {
        case UARTKBD_BTN_GREY:       action_run(ACT_MODE, now); break;
        case UARTKBD_BTN_YELLOW:     action_run(ACT_DOWN, now); break;
        case UARTKBD_BTN_GREEN:      action_run(ACT_UP, now); break;
        case UARTKBD_BTN_BLUE:       action_run(ACT_CONTACT, now); break;
        case UARTKBD_BTN_RED:        action_run(ACT_BLE, now); break;
        case UARTKBD_BTN_NAV_UP:     bpm_adjust(+1); break;
        case UARTKBD_BTN_NAV_DOWN:   bpm_adjust(-1); break;
        case UARTKBD_BTN_NAV_RIGHT:  bpm_adjust(+10); break;
        case UARTKBD_BTN_NAV_LEFT:   bpm_adjust(-10); break;
        case UARTKBD_BTN_OK:
        case UARTKBD_BTN_NAV_CENTER: energy_reset("button"); break;
        default:                     break;
        }
    }
}

/* ── RTT stats and commands ────────────────────────────────────────────── */
static void stats_emit(const char* prefix) {
    uint32_t now = now_ms();
    ow_fwgui_stats ls;
    int n;
    ow_fwgui_get_stats(&ls);
    n = snprintf(line, sizeof line,
        "%s ms=%u bpm=%d base=%d mode=%s contact=%d adv=%d beats=%u rr_ms=%u energy_kj=%u batt=%d"
        " esp=%s esp_ble=%u hr_notify=%u batt_notify=%u notifies=%u mtu=%u esp_up=%u esp_drops=%u esp_states=%u"
        " tx=%u beat_tx=%u txref=%u rx=%u status=%u resets=%u unk=%u mal=%u foreign=%u pollerr=%u drops=%u"
        " main=%u espmode_st=%s rails=%x\n",
        prefix, (unsigned)now, sim_reported_bpm(), sim.base_bpm, MODE_NAMES[sim.mode], sim.contact,
        sim.advertise, (unsigned)sim.beats, (unsigned)(sim.hist_n ? sim.hist[0].rr : 0),
        (unsigned)sim.energy_kj, sim.battery,
        esp_live(now) ? "live" : esp.valid ? "stale" : "none", esp.ble, esp.hr_notify, esp.batt_notify,
        (unsigned)esp.notifies, (unsigned)esp.mtu, (unsigned)esp.uptime_s, (unsigned)esp.drops,
        (unsigned)esp.states_rx,
        (unsigned)st.tx_ok, (unsigned)st.beats_tx, (unsigned)st.tx_refused, (unsigned)st.rx, (unsigned)st.status, (unsigned)st.resets,
        (unsigned)st.unknown, (unsigned)st.malformed, (unsigned)st.foreign, (unsigned)st.poll_errors,
        (unsigned)ow_stream_drops(&dev), (unsigned)ls.stream_confirmed,
        esp_mode_result < 0 ? "none" : st_name(esp_mode_result), (unsigned)rails_live);
    if (n < 0) return;
    if ((size_t)n >= sizeof line) { n = (int)sizeof line - 1; line[n - 1] = '\n'; }
    SEGGER_RTT_Write(0, line, (unsigned)n);
}

static void dispatch(char* cmd) {
    char* argv[4];
    int argc = 0;
    char* p = cmd;
    uint32_t now = now_ms();
    while (*p && argc < 4) {
        while (*p == ' ' || *p == '\t') p++;
        if (!*p) break;
        argv[argc++] = p;
        while (*p && *p != ' ' && *p != '\t') p++;
        if (*p) *p++ = 0;
    }
    if (argc == 0) return;
    if (strcmp(argv[0], "stats") == 0) {
        stats_emit("=stats:");
    } else if (strcmp(argv[0], "bpm") == 0 && argc > 1) {
        bpm_adjust(atoi(argv[1]) - sim.base_bpm);
        SEGGER_RTT_printf(0, "=bpm %d\n", sim.base_bpm);
    } else if (strcmp(argv[0], "mode") == 0 && argc > 1) {
        mode_set(atoi(argv[1]), now);
        SEGGER_RTT_printf(0, "=mode %s\n", MODE_NAMES[sim.mode]);
    } else if (strcmp(argv[0], "contact") == 0 && argc > 1) {
        contact_set(atoi(argv[1]));
        SEGGER_RTT_printf(0, "=contact %d\n", sim.contact);
    } else if (strcmp(argv[0], "ble") == 0 && argc > 1) {
        ble_set(atoi(argv[1]));
        SEGGER_RTT_printf(0, "=ble %d\n", sim.advertise);
    } else if (strcmp(argv[0], "reset") == 0) {
        energy_reset("rtt");
        SEGGER_RTT_printf(0, "=reset\n");
    } else if (strcmp(argv[0], "help") == 0) {
        SEGGER_RTT_printf(0, "=cmds: stats | bpm <n> | mode <0..2> | contact <0|1> | ble <0|1> | reset\n");
    } else {
        SEGGER_RTT_printf(0, "=err unknown command %s\n", argv[0]);
    }
}

static void rtt_poll(void) {
    static char cmd[96];
    static unsigned len;
    uint8_t b[64];
    unsigned n;
    while ((n = SEGGER_RTT_Read(0, b, sizeof b)) > 0) {
        for (unsigned i = 0; i < n; i++) {
            char c = (char)b[i];
            if (c == '\n' || c == '\r') {
                if (len) { cmd[len] = 0; dispatch(cmd); }
                len = 0;
            } else if (len + 1 < sizeof cmd) {
                cmd[len++] = c;
            }
        }
    }
}

int main(void) {
    uint32_t now, next_state, next_ui, next_stats, next_touch;
    int touch_ok;

    board_init();
    fw2_app_recovery_init();
    st7796_init();
    fw2_app_about_use_lcd();
    agentio_init();            /* before the first draw: it owns the capture shadow */
    st7796_fill_screen(C_BG);
    board_backlight_set(1);
    touch_ok = ft6336_init();
    heart_build(heart_big, (float)HEART_R);
    heart_build(heart_small, (float)HEART_R * 0.82f);
    now = now_ms();
    rng_state ^= time_us_32();
    sim_init(now);
    screen_static(now);
    field(F_LINK, C_YEL, "powering the esp32...");

    /* The ESP32-C5 is power zone 5: a BSP app must hold it up itself. */
    picpwr_keep_awake(picpwr_zone_bit(PICPWR_ZONE_WIFI_BT));
    picpwr_release_unused();

    field(F_LINK, C_YEL, "opening the MAIN link...");
    while (fw2_app_recovery_open_onewili(&dev) != OW_OK) {
        fw2_app_recovery_task();
        DIAG("heartsim: FwGUI link open failed, retry in 1 s\n");
        fw2_app_recovery_sleep_ms(1000);
    }
    zones_report(now_ms());
    /* MAIN routes the ESP32's OneWili traffic only in OneWili API mode. */
    esp_mode_result = (int)ow_wireless_e_sp32_mode(&dev, 1);
    DIAG("heartsim: up v%s (touch %s), ESP32 Mode <- OneWili API: %s\n", APP_VERSION_STR,
         touch_ok ? "ok" : "MISSING", st_name(esp_mode_result));

    now = now_ms();
    sweep.t = now;
    next_state = now + STATE_PERIOD_MS;
    next_ui = now;
    next_stats = now + STATS_PERIOD_MS;
    next_touch = now;
    for (;;) {
        fw2_app_recovery_task();
        agentio_task();
        stream_drain();
        text_drain();
        now = now_ms();
        sim_tick(now);
        if (sim.beat_pending) beat_send();
        ecg_step(now);
        heart_draw(!sim.contact ? 2 : (int32_t)(sim.heart_big_until - now) > 0 ? 1 : 0);
        if ((int32_t)(now - next_touch) >= 0) {
            next_touch = now + TOUCH_PERIOD_MS;
            touch_poll(now);
        }
        keys_poll(now);
        rtt_poll();
        if (state_dirty || (int32_t)(now - next_state) >= 0) {
            next_state = now + STATE_PERIOD_MS;
            state_dirty = 0;
            state_send();
            zones_report(now);
        }
        if (flash_btn >= 0 && (int32_t)(now - flash_until) >= 0) {
            button_draw(flash_btn, 0);
            flash_btn = -1;
        }
        if ((int32_t)(now - next_ui) >= 0) {
            next_ui = now + UI_PERIOD_MS;
            ui_update(now);
        }
        if ((int32_t)(now - next_stats) >= 0) {
            next_stats = now + STATS_PERIOD_MS;
            stats_emit("stats:");
        }
    }
}
