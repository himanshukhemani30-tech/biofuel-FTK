#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>
#include <limits.h>
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "esp_nimble_hci.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"

#include "host/ble_hs.h"
#include "host/ble_gatt.h"

#include "../libraries/ds1820b/ds1820b.h"

// ---------- CONFIG ----------
#define TAG "APP"
#define DS18B20_GPIO GPIO_NUM_4     // DS18B20 DQ pin (needs external 4.7k pull-up to 3V3)
#define SAMPLE_PERIOD_MS 1000       // 1 Hz sampling
#define SESSION_SECONDS  30         // collect 30 samples
#define NVS_NS  "log"
#define NVS_KEY "csv"
// ----------------------------

// UUIDs (random 128-bit) — service + 3 chars (DATA, CTRL, STATUS)
static const ble_uuid128_t SVC_UUID  =
    BLE_UUID128_INIT(0xDE,0xAD,0xBE,0xEF,0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,0x00,0x01,0xA1,0xB2);
static const ble_uuid128_t DATA_UUID =
    BLE_UUID128_INIT(0xDE,0xAD,0xBE,0xEF,0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,0x00,0x02,0xA1,0xB2);
static const ble_uuid128_t CTRL_UUID =
    BLE_UUID128_INIT(0xDE,0xAD,0xBE,0xEF,0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,0x00,0x03,0xA1,0xB2);
static const ble_uuid128_t STATUS_UUID =
    BLE_UUID128_INIT(0xDE,0xAD,0xBE,0xEF,0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,0x00,0x04,0xA1,0xB2);

// BLE state
static uint16_t s_conn = BLE_HS_CONN_HANDLE_NONE;
static uint16_t s_data_val_handle = 0;
static uint16_t s_status_val_handle = 0;
static uint8_t  s_data_notify = 0;
static uint8_t  s_status_notify = 0;

// session record (relative time captured; absolute computed on export if base epoch set)
typedef struct __attribute__((packed)) {
    int16_t  temp_centi;   // e.g., 2550 => 25.50C
    uint16_t t_ms;         // elapsed ms since START (0..30000)
} rec_t;

static rec_t   s_recs[SESSION_SECONDS];  // 30 records
static uint16_t s_count = 0;
static int64_t  s_start_us = 0;
static bool     s_active = false;        // sampling active

// Optional absolute time base (from phone via CTRL "TIME <epoch>")
static int64_t  s_epoch_base_ms = 0;     // 0 => not set
static bool     s_have_epoch = false;

// CSV build + chunking for DATA notifications
static char     s_txt[4096];     // CSV text buffer
static uint16_t s_txt_len = 0;   // total CSV bytes
static uint16_t s_txt_pos = 0;   // next byte to send

// current chunk served via gatt_cb(DATA)
static uint8_t  s_cur_chunk[256];
static uint16_t s_cur_len = 0;

// timers
static esp_timer_handle_t s_tick = NULL; // 1s sampler during session
static esp_timer_handle_t s_tx   = NULL; // TX pump for CSV chunks (~20ms)
static esp_timer_handle_t s_hb   = NULL; // 1s STATUS heartbeat

// forward decls
static int  gap_cb(struct ble_gap_event *e, void *arg);
static int  gatt_cb(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ct, void *arg);
static void on_sync(void);
static void host_task(void *);

static void build_dump_text(void);
static void save_text_to_nvs(void);
static bool load_text_from_nvs(void);
static void send_next_chunk(void);
static void tx_cb(void *arg);
static void hb_cb(void *arg);
static bool parse_time_command(const uint8_t *buf, int len);

// ---- GATT: 1 service with DATA (READ|NOTIFY), CTRL (WRITE), STATUS (READ|NOTIFY)
static const struct ble_gatt_svc_def gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &SVC_UUID.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {   // DATA: CSV dump (chunked) -> READ | NOTIFY
                .uuid = &DATA_UUID.u,
                .access_cb = gatt_cb,
                .val_handle = &s_data_val_handle,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY
            },
            {   // CTRL: TIME/START/STOP -> WRITE
                .uuid = &CTRL_UUID.u,
                .access_cb = gatt_cb,
                .flags = BLE_GATT_CHR_F_WRITE
            },
            {   // STATUS: "CONNECTED" heartbeat -> READ | NOTIFY
                .uuid = &STATUS_UUID.u,
                .access_cb = gatt_cb,
                .val_handle = &s_status_val_handle,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY
            },
            {0}
        }
    },
    {0}
};

// ---- CSV helpers
static void build_dump_text(void) {
    // Header always uses "timestamp_ms" (absolute if available else elapsed)
    int n = snprintf(s_txt, sizeof(s_txt),
                     "CSV,UTF-8\n"
                     "timestamp_ms,temp_centi\n");
    for (uint16_t i = 0; i < s_count && n < (int)sizeof(s_txt); i++) {
        uint32_t elapsed_ms = s_recs[i].t_ms;
        int64_t ts_ms = s_have_epoch ? (s_epoch_base_ms + (int64_t)elapsed_ms)
                                     : (int64_t)elapsed_ms;
        int wrote = snprintf(s_txt + n, sizeof(s_txt) - n,
                             "%lld,%d\n",
                             (long long)ts_ms,
                             (int)s_recs[i].temp_centi);
        if (wrote <= 0) break;
        n += wrote;
    }
    if (n < 0) n = 0;
    if (n > (int)sizeof(s_txt)) n = sizeof(s_txt);
    s_txt_len = (uint16_t)n;
    s_txt_pos = 0;
    ESP_LOGI(TAG, "CSV built: %u bytes (%s time)",
             (unsigned)s_txt_len, s_have_epoch ? "absolute" : "relative");
}

static void save_text_to_nvs(void) {
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, NVS_KEY, s_txt, s_txt_len);
        nvs_commit(h);
        nvs_close(h);
        ESP_LOGI(TAG, "CSV saved to NVS (%u bytes)", (unsigned)s_txt_len);
    } else {
        ESP_LOGE(TAG, "NVS open failed");
    }
}

static bool load_text_from_nvs(void) {
    nvs_handle_t h;
    size_t need = sizeof(s_txt);
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
    esp_err_t er = nvs_get_blob(h, NVS_KEY, s_txt, &need);
    nvs_close(h);
    if (er == ESP_OK && need > 0) {
        s_txt_len = (uint16_t)need;
        s_txt_pos = 0;
        ESP_LOGI(TAG, "CSV loaded from NVS (%u bytes)", (unsigned)need);
        return true;
    }
    return false;
}

// ---- TX pump: copy next slice to s_cur_chunk and notify once
static void send_next_chunk(void) {
    if (s_conn == BLE_HS_CONN_HANDLE_NONE || !s_data_notify) return;
    if (s_txt_pos >= s_txt_len) return;

    uint16_t mtu = ble_att_mtu(s_conn); if (mtu < 23) mtu = 23;
    uint16_t max_payload = mtu - 3; // ATT notification header = 3
    uint16_t remaining = s_txt_len - s_txt_pos;
    uint16_t this_len = (remaining < max_payload) ? remaining : max_payload;
    if (this_len > sizeof(s_cur_chunk)) this_len = sizeof(s_cur_chunk);

    memcpy(s_cur_chunk, s_txt + s_txt_pos, this_len);
    s_cur_len = this_len;

    // Let NimBLE fetch from access_cb (READ) and pack into notify
    ble_gatts_chr_updated(s_data_val_handle);

    s_txt_pos += this_len;
}

static void tx_cb(void *arg) {
    (void)arg;
    if (s_conn != BLE_HS_CONN_HANDLE_NONE && s_data_notify && s_txt_pos < s_txt_len) {
        send_next_chunk();
    } else {
        if (s_tx) esp_timer_stop(s_tx);
    }
}

// ---- STATUS heartbeat: notifies "CONNECTED" once per second
static void hb_cb(void *arg) {
    (void)arg;
    if (s_conn != BLE_HS_CONN_HANDLE_NONE && s_status_notify) {
        ble_gatts_chr_updated(s_status_val_handle);
        // ESP_LOGI(TAG, "HB tick");
    }
}

// ---- 1s sampler during session
static void tick_cb(void *arg) {
    (void)arg;
    if (!s_active) return;

    int32_t c;
    bool ok = ds18b20_read_centi(&c);
    int64_t now_us = esp_timer_get_time();
    uint32_t elapsed_ms = (uint32_t)((now_us - s_start_us) / 1000);
    if (elapsed_ms > 30000) elapsed_ms = 30000;

    if (ok && s_count < SESSION_SECONDS) {
        rec_t *r = &s_recs[s_count++];
        if (c < INT16_MIN) {
            c = INT16_MIN;
        } else if (c > INT16_MAX) {
            c = INT16_MAX;
        }
        r->temp_centi = (int16_t)c;
        r->t_ms = (uint16_t)elapsed_ms;
        ESP_LOGI(TAG, "[%02u] %d centiC @ %u ms", s_count, (int)r->temp_centi, (unsigned)r->t_ms);
    } else if (!ok) {
        ESP_LOGW(TAG, "Sensor read failed");
    }

    if (s_count >= SESSION_SECONDS) {
        // end session
        esp_timer_stop(s_tick);
        s_active = false;

        build_dump_text();
        save_text_to_nvs();

        // if client ready, start TX pump (20ms period) to send CSV chunks
        if (!s_tx) {
            const esp_timer_create_args_t t = { .callback = tx_cb, .name = "tx" };
            esp_timer_create(&t, &s_tx);
        }
        if (s_conn != BLE_HS_CONN_HANDLE_NONE && s_data_notify && s_txt_len) {
            // Kick one immediately so you see text right away
            send_next_chunk();
            esp_timer_start_periodic(s_tx, 20 * 1000); // 20ms
        }
        ESP_LOGI(TAG, "Session complete: %u recs → CSV %u bytes", (unsigned)s_count, (unsigned)s_txt_len);
    }
}

// ---- TIME command parser: "TIME <epoch>"
static bool parse_time_command(const uint8_t *buf, int len) {
    // Accept "TIME <digits>"
    const char *p = (const char*)buf;
    if (len < 4) return false;
    if (strncasecmp(p, "TIME", 4) != 0) return false;

    // Skip spaces
    int i = 4;
    while (i < len && isspace((unsigned char)p[i])) i++;
    if (i >= len) return false;

    // Parse digits
    int j = i;
    while (j < len && isdigit((unsigned char)p[j])) j++;
    if (j == i) return false;

    char tmp[20];
    int nd = j - i;
    if (nd >= (int)sizeof(tmp)) return false;
    memcpy(tmp, p + i, nd); tmp[nd] = 0;

    long long v = atoll(tmp);  // seconds or ms
    if (nd <= 10) {
        // assume seconds
        s_epoch_base_ms = v * 1000LL;
    } else {
        // assume milliseconds
        s_epoch_base_ms = v;
    }
    s_have_epoch = true;
    ESP_LOGI(TAG, "TIME set: base_epoch_ms=%lld", (long long)s_epoch_base_ms);
    return true;
}

// ---- GATT access
static int gatt_cb(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ct, void *arg) {
    (void)conn; (void)attr; (void)arg;

    if (ble_uuid_cmp(ct->chr->uuid, &DATA_UUID.u) == 0) {
        if (ct->op == BLE_GATT_ACCESS_OP_READ_CHR) {
            if (s_cur_len) {
                os_mbuf_append(ct->om, s_cur_chunk, s_cur_len);
            } else {
                const char *msg = "NO_DATA\n";
                os_mbuf_append(ct->om, msg, strlen(msg));
            }
            return 0;
        }
        return BLE_ATT_ERR_UNLIKELY;
    }

    if (ble_uuid_cmp(ct->chr->uuid, &CTRL_UUID.u) == 0) {
        if (ct->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
            uint8_t tmp[32];
            int len = OS_MBUF_PKTLEN(ct->om);
            if (len > (int)sizeof(tmp)) len = sizeof(tmp);
            os_mbuf_copydata(ct->om, 0, len, tmp);

            // TIME <epoch>
            if (parse_time_command(tmp, len)) {
                return 0;
            }

            // START
            if (len >= 5 && !strncasecmp((char*)tmp, "START", 5)) {
                // reset session
                s_count = 0;
                s_txt_len = 0; s_txt_pos = 0; s_cur_len = 0;
                s_start_us = esp_timer_get_time();
                if (!s_tick) {
                    const esp_timer_create_args_t a = { .callback = tick_cb, .name = "tick" };
                    esp_timer_create(&a, &s_tick);
                }
                esp_timer_stop(s_tick);
                esp_timer_start_periodic(s_tick, (uint64_t)SAMPLE_PERIOD_MS * 1000ULL);
                s_active = true;
                ESP_LOGI(TAG, "START: collecting for %d s (%s time)",
                         SESSION_SECONDS, s_have_epoch ? "absolute" : "relative");
                return 0;
            }
            // STOP (abort)
            if (len >= 4 && !strncasecmp((char*)tmp, "STOP", 4)) {
                if (s_tick) esp_timer_stop(s_tick);
                s_active = false;
                s_count = 0;
                s_txt_len = 0; s_txt_pos = 0; s_cur_len = 0;
                ESP_LOGI(TAG, "STOP: aborted");
                return 0;
            }

            return 0;
        }
        return BLE_ATT_ERR_UNLIKELY;
    }

    if (ble_uuid_cmp(ct->chr->uuid, &STATUS_UUID.u) == 0) {
        if (ct->op == BLE_GATT_ACCESS_OP_READ_CHR) {
            const char *ok = "CONNECTED";
            os_mbuf_append(ct->om, ok, strlen(ok));
            return 0;
        }
        return BLE_ATT_ERR_UNLIKELY;
    }

    return BLE_ATT_ERR_UNLIKELY;
}

// ---- GAP events (minimal)
static int gap_cb(struct ble_gap_event *e, void *arg) {
    (void)arg;
    switch (e->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (e->connect.status == 0) {
            s_conn = e->connect.conn_handle;
            ESP_LOGI(TAG, "Connected");
        } else {
            // resume minimal advertising so phone can retry
            uint8_t at; ble_hs_id_infer_auto(0, &at);
            struct ble_gap_adv_params p = {0};
            p.conn_mode = BLE_GAP_CONN_MODE_UND;
            p.disc_mode = BLE_GAP_DISC_MODE_GEN;
            ble_gap_adv_start(at, NULL, BLE_HS_FOREVER, &p, gap_cb, NULL);
        }
        return 0;

    case BLE_GAP_EVENT_SUBSCRIBE:
        if (e->subscribe.attr_handle == s_data_val_handle) {
            s_data_notify = e->subscribe.cur_notify;
            ESP_LOGI(TAG, "DATA subscribe: handle=%u notify=%d",
                     e->subscribe.attr_handle, e->subscribe.cur_notify);
            if (s_data_notify) {
                // If we already have CSV (from previous session or NVS), start pumping
                if (s_txt_len == 0) {
                    (void)load_text_from_nvs();
                }
                if (s_txt_len && !s_tx) {
                    const esp_timer_create_args_t t = { .callback = tx_cb, .name = "tx" };
                    esp_timer_create(&t, &s_tx);
                }
                if (s_txt_len && s_tx) {
                    // Kick one immediate notify so you see text right away
                    send_next_chunk();
                    esp_timer_start_periodic(s_tx, 20 * 1000); // 20ms pump
                }
            } else {
                if (s_tx) esp_timer_stop(s_tx);
            }
        }
        if (e->subscribe.attr_handle == s_status_val_handle) {
            s_status_notify = e->subscribe.cur_notify;
            ESP_LOGI(TAG, "STATUS subscribe: handle=%u notify=%d",
                     e->subscribe.attr_handle, e->subscribe.cur_notify);

            if (s_status_notify) {
                if (!s_hb) {
                    const esp_timer_create_args_t h = { .callback = hb_cb, .name = "hb" };
                    esp_timer_create(&h, &s_hb);
                }
                esp_timer_start_periodic(s_hb, 1000ULL * 1000ULL);

                // Send an immediate first heartbeat
                ble_gatts_chr_updated(s_status_val_handle);
            } else if (s_hb) {
                esp_timer_stop(s_hb);
            }
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT: {
        ESP_LOGI(TAG, "Disconnected");
        s_conn = BLE_HS_CONN_HANDLE_NONE;
        s_data_notify = 0;
        s_status_notify = 0;
        if (s_tx)   esp_timer_stop(s_tx);
        if (s_hb)   esp_timer_stop(s_hb);
        if (s_tick) esp_timer_stop(s_tick);

        // minimal advertising to allow reconnect
        uint8_t at; ble_hs_id_infer_auto(0, &at);
        struct ble_gap_adv_params p = {0};
        p.conn_mode = BLE_GAP_CONN_MODE_UND;
        p.disc_mode = BLE_GAP_DISC_MODE_GEN;
        ble_gap_adv_start(at, NULL, BLE_HS_FOREVER, &p, gap_cb, NULL);
        return 0;
    }

    default:
        return 0;
    }
}

// ---- minimal advertising (required to connect)
static void on_sync(void) {
    uint8_t addr_type; ble_hs_id_infer_auto(0, &addr_type);
    struct ble_hs_adv_fields f = {0};
    f.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    ble_gap_adv_set_fields(&f);
    struct ble_gap_adv_params p = {0};
    p.conn_mode = BLE_GAP_CONN_MODE_UND;
    p.disc_mode = BLE_GAP_DISC_MODE_GEN;
    ble_gap_adv_start(addr_type, NULL, BLE_HS_FOREVER, &p, gap_cb, NULL);
}

// ---- NimBLE host task
static void host_task(void *param) {
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void app_main(void) {
    ESP_ERROR_CHECK(nvs_flash_init());

    // BLE bringup
    ESP_ERROR_CHECK(esp_nimble_hci_and_controller_init());
    nimble_port_init();
    ESP_ERROR_CHECK(ble_gatts_count_cfg(gatt_svcs));
    ESP_ERROR_CHECK(ble_gatts_add_svcs(gatt_svcs));
    ble_hs_cfg.sync_cb = on_sync;
    nimble_port_freertos_init(host_task);

    ESP_LOGI(TAG, "Handles: DATA=%u STATUS=%u", s_data_val_handle, s_status_val_handle);

    // Sensor init
    if (!ds18b20_init(DS18B20_GPIO)) {
        ESP_LOGE(TAG, "DS18B20 init failed on GPIO %d", DS18B20_GPIO);
    }

    ESP_LOGI(TAG, "Phone: connect → enable NOTIFY on STATUS & DATA → (optional) TIME <epoch> → START (30s) → CSV pushed.");
}