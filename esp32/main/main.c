/* heartsim, ESP32 half -- a standard Bluetooth LE heart rate sensor.
 *
 * Pairs with the display app apps/heartsim. The display half owns the
 * simulation and sends HR_STATE about once a second over OneWili peer
 * streams; this half turns each one into a Heart Rate Measurement
 * notification and reports the radio's state back.
 *
 * GATT (Bluetooth SIG assigned numbers, so any HRM client recognises it):
 *   0x180D Heart Rate         0x2A37 Measurement (notify)
 *                             0x2A38 Body Sensor Location (read)
 *                             0x2A39 Control Point (write: 0x01 resets energy)
 *   0x180F Battery            0x2A19 Battery Level (read, notify)
 *   0x180A Device Information 0x2A29 Manufacturer, 0x2A24 Model, 0x2A26 Firmware
 * Advertised as "HeartSim", appearance 0x0341 (heart rate belt), services
 * 0x180D and 0x180F listed.
 *
 * The ESP32's RGB LED flashes on every beat the display half announces
 * (BEAT): red for a normal beat, amber for a PVC.
 *
 * Messages: see apps/heartsim/main.c (HR_STATE 0x10, STATUS 0x11,
 * ENERGY_RESET 0x12, BEAT 0x13). */
#include <stdint.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "driver/rmt_tx.h"

#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#include "onewili_esp32.h"

#define MSG_HR_STATE     0x10
#define MSG_STATUS       0x11
#define MSG_ENERGY_RESET 0x12
#define MSG_BEAT         0x13
#define HR_STATE_MIN     11
#define RR_MAX           8
#define FLAG_CONTACT     0x01
#define FLAG_ADVERTISE   0x02
#define STATE_STALE_MS   5000

enum { BLE_STARTING = 0, BLE_ADVERTISING = 1, BLE_CONNECTED = 2, BLE_OFF = 3, BLE_ERROR = 4 };

/* Heart Rate Measurement flags (HRS 1.0, 3.1.1.1). */
#define HRM_CONTACT_DETECTED  0x02
#define HRM_CONTACT_SUPPORTED 0x04
#define HRM_ENERGY_PRESENT    0x08
#define HRM_RR_PRESENT        0x10

static const char* TAG = "heartsim";
static const char* DEVICE_NAME = "HeartSim";

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }
static void put_u16(uint8_t* p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put_u32(uint8_t* p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static uint16_t get_u16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }

/* Written by the NimBLE host task (GAP events) and the app task; every field
 * is a word or smaller, read and written whole. */
static struct {
    volatile int      synced;
    volatile int      ble_state;
    volatile uint16_t conn;          /* BLE_HS_CONN_HANDLE_NONE when idle */
    volatile int      hr_notify, batt_notify;
    volatile uint16_t mtu;
    uint8_t           peer[6];
    volatile int      energy_reset_pending;
    uint8_t           own_addr_type;
} ble = { .conn = BLE_HS_CONN_HANDLE_NONE };

/* The last HR_STATE from the display half. */
static struct {
    int      valid;
    uint32_t rx_ms;
    uint16_t bpm, energy;
    uint8_t  battery, flags, location;
    uint8_t  rr_n;
    uint16_t rr[RR_MAX];
    uint32_t count;
} hr = { .battery = 100, .location = 1, .flags = FLAG_ADVERTISE };

static struct {
    uint16_t seq;
    uint32_t notifies, notify_fail, status_refused, unknown, malformed;
} s;

/* ── the RGB LED ────────────────────────────────────────────────────────
 * A chain on GPIO 27, colour order GRB, behind a slow level shifter: no
 * standard LED preset times it right. These are the timings measured in
 * onewili/esp32/examples/dualcpu (0.8 us zero, 2.0 us one, 4 us per bit).
 * Powered by the board's RGB LED rail (zone 10), which the display half
 * holds up; the state is re-sent once a second in case the rail cycled. */
#define LED_GPIO        27
#define LED_PIXELS      32
#define LED_TICK_HZ     20000000
#define LED_T0H_TICKS   16
#define LED_T1H_TICKS   40
#define LED_BIT_TICKS   80
#define LED_FLASH_MS    120
#define LED_REFRESH_MS  1000
#define LED_LEVEL       96

static rmt_channel_handle_t s_led_chan;
static rmt_encoder_handle_t s_led_enc;
static struct {
    int      on;
    uint32_t off_at, refresh_at;
    uint32_t flashes, errors, beats_rx;
} led;

static void led_init(void)
{
    rmt_tx_channel_config_t chan = {
        .gpio_num = LED_GPIO,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = LED_TICK_HZ,
        .mem_block_symbols = 64,
        .trans_queue_depth = 2,
    };
    rmt_bytes_encoder_config_t enc = {
        .bit0 = { .level0 = 1, .duration0 = LED_T0H_TICKS,
                  .level1 = 0, .duration1 = LED_BIT_TICKS - LED_T0H_TICKS },
        .bit1 = { .level0 = 1, .duration0 = LED_T1H_TICKS,
                  .level1 = 0, .duration1 = LED_BIT_TICKS - LED_T1H_TICKS },
        .flags.msb_first = 1,
    };
    if (rmt_new_tx_channel(&chan, &s_led_chan) != ESP_OK
        || rmt_new_bytes_encoder(&enc, &s_led_enc) != ESP_OK
        || rmt_enable(s_led_chan) != ESP_OK) {
        ESP_LOGW(TAG, "RGB LED not available");
        s_led_chan = NULL;
    }
}

static void led_show(uint8_t r, uint8_t g, uint8_t b)
{
    static uint8_t grb[LED_PIXELS * 3];
    const rmt_transmit_config_t tx = { .loop_count = 0 };
    if (!s_led_chan) return;
    for (int i = 0; i < LED_PIXELS; i++) {
        grb[i * 3] = g; grb[i * 3 + 1] = r; grb[i * 3 + 2] = b;
    }
    /* Waiting for the frame keeps frames apart: the idle-low gap latches them. */
    if (rmt_transmit(s_led_chan, s_led_enc, grb, sizeof grb, &tx) != ESP_OK
        || rmt_tx_wait_all_done(s_led_chan, 100) != ESP_OK)
        led.errors++;
}

static void led_beat(uint8_t kind)
{
    uint32_t t = now_ms();
    led.beats_rx++;
    if (kind == 1) led_show(LED_LEVEL, LED_LEVEL / 3, 0);    /* PVC: amber */
    else led_show(LED_LEVEL, 0, 0);                         /* normal: red */
    led.on = 1;
    led.flashes++;
    led.off_at = t + LED_FLASH_MS;
    led.refresh_at = t + LED_REFRESH_MS;
}

/* Turns a flash off when due and re-sends "off" once a second. Returns the
 * longest the loop may sleep before this needs to run again. */
static uint32_t led_tick(uint32_t t)
{
    if (led.on && (int32_t)(t - led.off_at) >= 0) {
        led_show(0, 0, 0);
        led.on = 0;
        led.refresh_at = t + LED_REFRESH_MS;
    } else if (!led.on && (int32_t)(t - led.refresh_at) >= 0) {
        led_show(0, 0, 0);
        led.refresh_at = t + LED_REFRESH_MS;
    }
    if (led.on) {
        int32_t left = (int32_t)(led.off_at - t);
        return left <= 0 ? 1u : (uint32_t)left;
    }
    return 100;
}

static uint16_t hrm_handle, batt_handle;
static uint8_t  batt_notified = 0xFF;

/* ── GATT ──────────────────────────────────────────────────────────────── */
static int chr_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt* ctxt, void* arg);

#define CHR_HRM       1
#define CHR_LOCATION  2
#define CHR_CONTROL   3
#define CHR_BATTERY   4
#define CHR_MFR       5
#define CHR_MODEL     6
#define CHR_FW        7

static const struct ble_gatt_svc_def gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(0x180D),
        .characteristics = (struct ble_gatt_chr_def[]) {
            { .uuid = BLE_UUID16_DECLARE(0x2A37), .access_cb = chr_access, .arg = (void*)CHR_HRM,
              .flags = BLE_GATT_CHR_F_NOTIFY, .val_handle = &hrm_handle },
            { .uuid = BLE_UUID16_DECLARE(0x2A38), .access_cb = chr_access, .arg = (void*)CHR_LOCATION,
              .flags = BLE_GATT_CHR_F_READ },
            { .uuid = BLE_UUID16_DECLARE(0x2A39), .access_cb = chr_access, .arg = (void*)CHR_CONTROL,
              .flags = BLE_GATT_CHR_F_WRITE },
            { 0 },
        },
    },
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(0x180F),
        .characteristics = (struct ble_gatt_chr_def[]) {
            { .uuid = BLE_UUID16_DECLARE(0x2A19), .access_cb = chr_access, .arg = (void*)CHR_BATTERY,
              .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY, .val_handle = &batt_handle },
            { 0 },
        },
    },
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(0x180A),
        .characteristics = (struct ble_gatt_chr_def[]) {
            { .uuid = BLE_UUID16_DECLARE(0x2A29), .access_cb = chr_access, .arg = (void*)CHR_MFR,
              .flags = BLE_GATT_CHR_F_READ },
            { .uuid = BLE_UUID16_DECLARE(0x2A24), .access_cb = chr_access, .arg = (void*)CHR_MODEL,
              .flags = BLE_GATT_CHR_F_READ },
            { .uuid = BLE_UUID16_DECLARE(0x2A26), .access_cb = chr_access, .arg = (void*)CHR_FW,
              .flags = BLE_GATT_CHR_F_READ },
            { 0 },
        },
    },
    { 0 },
};

/* Builds a Heart Rate Measurement from the last HR_STATE. */
static int hrm_build(uint8_t* p)
{
    int o = 1;
    uint8_t f = HRM_CONTACT_SUPPORTED;                   /* uint8 BPM format */
    if (hr.flags & FLAG_CONTACT) f |= HRM_CONTACT_DETECTED;
    p[o++] = (uint8_t)(hr.bpm > 255 ? 255 : hr.bpm);
    f |= HRM_ENERGY_PRESENT;
    put_u16(p + o, hr.energy); o += 2;
    if (hr.rr_n) {
        f |= HRM_RR_PRESENT;
        for (int i = 0; i < hr.rr_n; i++) { put_u16(p + o, hr.rr[i]); o += 2; }
    }
    p[0] = f;
    return o;
}

static int chr_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt* ctxt, void* arg)
{
    (void)conn; (void)attr;
    const char* str = NULL;
    switch ((int)(intptr_t)arg) {
    case CHR_LOCATION:
        return os_mbuf_append(ctxt->om, &hr.location, 1) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    case CHR_BATTERY:
        return os_mbuf_append(ctxt->om, &hr.battery, 1) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    case CHR_CONTROL: {
        uint8_t v[4];
        uint16_t n = 0;
        if (ble_hs_mbuf_to_flat(ctxt->om, v, sizeof v, &n) != 0 || n != 1) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        if (v[0] != 0x01) return 0x80;                   /* HRS: Control Point Not Supported */
        ble.energy_reset_pending = 1;
        ESP_LOGI(TAG, "control point: reset energy expended");
        return 0;
    }
    case CHR_MFR:   str = "FreeWili"; break;
    case CHR_MODEL: str = "HeartSim"; break;
    case CHR_FW:    str = "2"; break;
    default:        return BLE_ATT_ERR_UNLIKELY;
    }
    return os_mbuf_append(ctxt->om, str, (uint16_t)strlen(str)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

/* ── GAP ───────────────────────────────────────────────────────────────── */
static int gap_event(struct ble_gap_event* ev, void* arg);

static void adv_start(void)
{
    struct ble_hs_adv_fields f;
    static const ble_uuid16_t uuids[] = { BLE_UUID16_INIT(0x180D), BLE_UUID16_INIT(0x180F) };
    struct ble_gap_adv_params p = { .conn_mode = BLE_GAP_CONN_MODE_UND, .disc_mode = BLE_GAP_DISC_MODE_GEN };
    int rc;

    if (!ble.synced || ble.conn != BLE_HS_CONN_HANDLE_NONE || ble_gap_adv_active()) return;
    memset(&f, 0, sizeof f);
    f.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    f.name = (const uint8_t*)DEVICE_NAME;
    f.name_len = (uint8_t)strlen(DEVICE_NAME);
    f.name_is_complete = 1;
    f.uuids16 = uuids;
    f.num_uuids16 = 2;
    f.uuids16_is_complete = 1;
    f.appearance = 0x0341;
    f.appearance_is_present = 1;
    rc = ble_gap_adv_set_fields(&f);
    if (rc == 0) rc = ble_gap_adv_start(ble.own_addr_type, NULL, BLE_HS_FOREVER, &p, gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "advertising failed: %d", rc);
        ble.ble_state = BLE_ERROR;
        return;
    }
    ble.ble_state = BLE_ADVERTISING;
    ESP_LOGI(TAG, "advertising as %s", DEVICE_NAME);
}

static void radio_quiet(void)
{
    if (ble_gap_adv_active()) ble_gap_adv_stop();
    if (ble.conn != BLE_HS_CONN_HANDLE_NONE) ble_gap_terminate(ble.conn, BLE_ERR_REM_USER_CONN_TERM);
    if (ble.conn == BLE_HS_CONN_HANDLE_NONE) ble.ble_state = BLE_OFF;
}

static int gap_event(struct ble_gap_event* ev, void* arg)
{
    (void)arg;
    switch (ev->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (ev->connect.status == 0) {
            struct ble_gap_conn_desc d;
            ble.conn = ev->connect.conn_handle;
            ble.mtu = 23;
            if (ble_gap_conn_find(ev->connect.conn_handle, &d) == 0) memcpy(ble.peer, d.peer_id_addr.val, 6);
            ble.ble_state = BLE_CONNECTED;
            batt_notified = 0xFF;
            ESP_LOGI(TAG, "connected");
        } else {
            ble.conn = BLE_HS_CONN_HANDLE_NONE;
            if (hr.flags & FLAG_ADVERTISE) adv_start();
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "disconnected (reason 0x%x)", ev->disconnect.reason);
        ble.conn = BLE_HS_CONN_HANDLE_NONE;
        ble.hr_notify = ble.batt_notify = 0;
        memset(ble.peer, 0, sizeof ble.peer);
        ble.ble_state = BLE_OFF;
        if (hr.flags & FLAG_ADVERTISE) adv_start();
        break;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        if (ble.conn == BLE_HS_CONN_HANDLE_NONE && (hr.flags & FLAG_ADVERTISE)) adv_start();
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (ev->subscribe.attr_handle == hrm_handle) ble.hr_notify = ev->subscribe.cur_notify;
        if (ev->subscribe.attr_handle == batt_handle) ble.batt_notify = ev->subscribe.cur_notify;
        ESP_LOGI(TAG, "subscribe handle %u notify %u", ev->subscribe.attr_handle, ev->subscribe.cur_notify);
        break;
    case BLE_GAP_EVENT_MTU:
        ble.mtu = ev->mtu.value;
        break;
    default:
        break;
    }
    return 0;
}

static void on_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    if (rc == 0) rc = ble_hs_id_infer_auto(0, &ble.own_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "no BLE address: %d", rc);
        ble.ble_state = BLE_ERROR;
        return;
    }
    ble.synced = 1;
    if (hr.flags & FLAG_ADVERTISE) adv_start();
    else ble.ble_state = BLE_OFF;
}

static void on_reset(int reason)
{
    ESP_LOGW(TAG, "NimBLE host reset: %d", reason);
    ble.synced = 0;
    ble.ble_state = BLE_STARTING;
}

static void host_task(void* arg)
{
    (void)arg;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static esp_err_t ble_start(void)
{
    esp_err_t e = nimble_port_init();
    if (e != ESP_OK) return e;
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;
    ble_svc_gap_init();
    ble_svc_gatt_init();
    if (ble_gatts_count_cfg(gatt_svcs) != 0 || ble_gatts_add_svcs(gatt_svcs) != 0) return ESP_FAIL;
    ble_svc_gap_device_name_set(DEVICE_NAME);
    ble_svc_gap_device_appearance_set(0x0341);
    nimble_port_freertos_init(host_task);
    return ESP_OK;
}

static void notify(uint16_t handle, const uint8_t* p, int n)
{
    struct os_mbuf* om;
    if (ble.conn == BLE_HS_CONN_HANDLE_NONE) return;
    om = ble_hs_mbuf_from_flat(p, (uint16_t)n);
    if (!om || ble_gatts_notify_custom(ble.conn, handle, om) != 0) s.notify_fail++;
    else s.notifies++;
}

/* ── peer streams ──────────────────────────────────────────────────────── */
static void hr_state_rx(const uint8_t* d, int n)
{
    uint8_t rr_n;
    int adv_was;
    if (n < HR_STATE_MIN) { s.malformed++; return; }
    rr_n = d[10];
    if (rr_n > RR_MAX || n < HR_STATE_MIN + 2 * rr_n) { s.malformed++; return; }
    adv_was = hr.flags & FLAG_ADVERTISE;
    hr.bpm = get_u16(d + 3);
    hr.energy = get_u16(d + 5);
    hr.battery = d[7] > 100 ? 100 : d[7];
    hr.flags = d[8];
    hr.location = d[9];
    hr.rr_n = rr_n;
    for (int i = 0; i < rr_n; i++) hr.rr[i] = get_u16(d + 11 + 2 * i);
    hr.valid = 1;
    hr.rx_ms = now_ms();
    hr.count++;

    if ((hr.flags & FLAG_ADVERTISE) != adv_was || !ble.synced) {
        if (hr.flags & FLAG_ADVERTISE) adv_start();
        else radio_quiet();
    } else if ((hr.flags & FLAG_ADVERTISE) && ble.conn == BLE_HS_CONN_HANDLE_NONE) {
        adv_start();                                     /* no-op while advertising */
    }

    if (ble.hr_notify) {
        uint8_t p[4 + 2 * RR_MAX];
        notify(hrm_handle, p, hrm_build(p));
    }
    if (ble.batt_notify && hr.battery != batt_notified) {
        batt_notified = hr.battery;
        notify(batt_handle, &hr.battery, 1);
    }
}

static void status_send(ow_device* dev)
{
    uint8_t p[30];
    p[0] = MSG_STATUS;
    put_u16(p + 1, s.seq++);
    p[3] = (uint8_t)ble.ble_state;
    p[4] = (uint8_t)ble.hr_notify;
    p[5] = (uint8_t)ble.batt_notify;
    put_u32(p + 6, s.notifies);
    put_u16(p + 10, ble.mtu);
    memcpy(p + 12, ble.peer, 6);
    put_u32(p + 18, now_ms() / 1000);
    put_u32(p + 22, ow_stream_drops(dev));
    put_u32(p + 26, hr.count);
    /* A refused write is normal (link not open, window full): send the next. */
    if (ow_stream_write(dev, OW_PEER_DISPLAY, p, sizeof p) != OW_OK) s.status_refused++;
}

static void app_task(void* arg)
{
    (void)arg;
    ow_device* dev = heap_caps_calloc(1, sizeof *dev, MALLOC_CAP_SPIRAM);
    if (!dev) { ESP_LOGE(TAG, "no memory for the OneWili device"); vTaskDelete(NULL); return; }

    while (ow_open_bnose(dev) != OW_OK) {
        ESP_LOGW(TAG, "main CPU not answering yet");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    ESP_LOGI(TAG, "OneWili open");
    led_init();
    led_show(0, 0, 0);

    uint32_t next_status = now_ms(), next_log = now_ms() + 5000;
    for (;;) {
        uint8_t buf[OW_STREAM_MTU];
        ow_peer from = OW_PEER_MAIN;
        int n;
        while ((n = ow_stream_poll(dev, &from, buf, sizeof buf)) > 0) {
            if (from != OW_PEER_DISPLAY) { s.unknown++; continue; }
            if (buf[0] == MSG_HR_STATE) hr_state_rx(buf, n);
            else if (buf[0] == MSG_BEAT && n >= 2) led_beat(buf[1]);
            else if (buf[0] == MSG_BEAT) s.malformed++;
            else s.unknown++;
        }

        if (ble.energy_reset_pending) {
            uint8_t m = MSG_ENERGY_RESET;
            if (ow_stream_write(dev, OW_PEER_DISPLAY, &m, 1) == OW_OK) ble.energy_reset_pending = 0;
        }

        const uint32_t t = now_ms();
        const uint32_t sleep_ms = led_tick(t);
        /* The display half gone quiet: stop claiming a heartbeat. */
        if (hr.valid && (uint32_t)(t - hr.rx_ms) > STATE_STALE_MS) {
            hr.valid = 0;
            ESP_LOGW(TAG, "display half silent; notifications paused");
        }
        if ((int32_t)(t - next_status) >= 0) {
            next_status = t + 1000;
            status_send(dev);
            ow_esp32_set_heartbeat(0, 0, ble.ble_state == BLE_CONNECTED ? 3 : ble.ble_state == BLE_ADVERTISING ? 1 : 0);
        }
        if ((int32_t)(t - next_log) >= 0) {
            next_log = t + 5000;
            ESP_LOGI(TAG, "ble=%d conn=%u hr_notify=%d bpm=%u states=%u beats=%u flashes=%u led_err=%u notifies=%u fail=%u status_ref=%u unk=%u mal=%u drops=%u",
                     ble.ble_state, (unsigned)ble.conn, ble.hr_notify, hr.bpm, (unsigned)hr.count,
                     (unsigned)led.beats_rx, (unsigned)led.flashes, (unsigned)led.errors,
                     (unsigned)s.notifies, (unsigned)s.notify_fail, (unsigned)s.status_refused,
                     (unsigned)s.unknown, (unsigned)s.malformed, (unsigned)ow_stream_drops(dev));
        }
        ow_bnose_wait(OW_BNOSE_WAIT_STREAM, sleep_ms);
    }
}

void app_main(void)
{
    /* First: the main CPU drops an ESP32 it has not heard from for two seconds. */
    ESP_ERROR_CHECK(ow_esp32_link_start());

    esp_err_t e = ble_start();
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "BLE start failed: %s", esp_err_to_name(e));
        ble.ble_state = BLE_ERROR;
    }

    /* OneWili calls need a 16 KB stack; PSRAM is fine, this task never writes flash. */
    xTaskCreateWithCaps(app_task, "heartsim", 16 * 1024, NULL, 5, NULL, MALLOC_CAP_SPIRAM);
}
