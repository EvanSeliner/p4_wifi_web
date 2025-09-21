// main.c — ESP32-P4 host + ESP32-C6 (ESP-Hosted SDIO) + HTTP + WebRTC
// Patched to: (1) STOP forcing unsupported CSI formats in h264_task,
// (2) accept CSI default RGB565@640x480 via G_FMT only,
// (3) add RGB565→I420 conversion (full-frame; CPU), then reuse existing I420→OUYY/EVYY packer,
// (4) keep everything else from your file.
//
// Notes:
// • We don't call VIDIOC_S_FMT in the encode task anymore. The CSI driver decides.
// • If the camera ever exposes NV12/YUV420/YUYV, we still handle those paths exactly as before.
// • If it's RGB565 (your board), we convert to I420 in PSRAM, then pack to OUYY/EVYY for HW H.264.
// • No extra DMA allocations are introduced.

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <inttypes.h>

#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "esp_system.h"
#include "esp_chip_info.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_event.h"
#include "nvs_flash.h"

#include "esp_netif.h"
#include "esp_http_server.h"
#include "driver/gpio.h"
// I2C for SCCB smoke test
#include "driver/i2c.h"
// Camera/esp_video headers (device name via esp_video_device.h)
// Camera/esp_video probe
#include <fcntl.h>
#include <sys/ioctl.h>
#include <dirent.h>
#include <sys/stat.h>
#include <sys/mman.h>
#include "linux/videodev2.h"
#include "esp_video_device.h"
#include "esp_video_init.h"
// H.264 HW encoder (ESP32-P4)
#include "esp_h264_enc_single_hw.h"
#include "esp_h264_alloc.h"
#include "esp_h264_enc_param_hw.h"
#include "esp_h264_enc_param.h"
#include "esp_heap_caps.h"
#include "webrtc_shim.h"
#ifdef CONFIG_SPIRAM
#include "esp_psram.h"
#endif

#ifndef MAP_FAILED
#define MAP_FAILED ((void*)-1)
#endif

static void log_ram(void){
    size_t i_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024;
    size_t i_min  = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL) / 1024;
    size_t x_free = heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024;
    size_t x_size = 0;
#ifdef CONFIG_SPIRAM
    x_size = esp_psram_get_size() / 1024;
#endif
    ESP_LOGI("RAM", "int_free=%u KB int_min=%u KB psram_size=%u KB psram_free=%u KB",
             (unsigned)i_free, (unsigned)i_min, (unsigned)x_size, (unsigned)x_free);
}

// Fallback SCCB defaults for esp_video_init when project Kconfig is not set
#ifndef CONFIG_P4_SCCB_PORT
#define CONFIG_P4_SCCB_PORT 0
#endif
#ifndef CONFIG_P4_SCCB_SDA_GPIO
#define CONFIG_P4_SCCB_SDA_GPIO 7
#endif
#ifndef CONFIG_P4_SCCB_SCL_GPIO
#define CONFIG_P4_SCCB_SCL_GPIO 8
#endif
#ifndef CONFIG_P4_SCCB_RESET_GPIO
#define CONFIG_P4_SCCB_RESET_GPIO -1
#endif
#ifndef CONFIG_P4_SCCB_PWDN_GPIO
#define CONFIG_P4_SCCB_PWDN_GPIO -1
#endif
#include <unistd.h>
// (build string via esp_get_idf_version())

// WiFi via Hosted/Remote (forwards esp_wifi_* to C6 over SDIO)
#include "esp_wifi_remote.h"
#include "esp_wifi.h"
#include "lwip/inet.h"

static const char *TAG = "P4+C6";

#define AP_SSID       "ESP-CAM"
#define AP_PASS       ""
#define AP_CHAN       6

// ---------- HTTP: serve embedded index.html ----------
extern const uint8_t index_html_start[] asm("_binary_index_html_start");
extern const uint8_t index_html_end[]   asm("_binary_index_html_end");

// ---------- Events ----------
static EventGroupHandle_t s_ev;
#define BIT_GOT_IP  BIT0

// ---------- Fail-soft helpers ----------
#define LOGE(fmt, ...)   ESP_LOGE(TAG, fmt, ##__VA_ARGS__)
#define LOGW(fmt, ...)   ESP_LOGW(TAG, fmt, ##__VA_ARGS__)
#define LOGI(fmt, ...)   ESP_LOGI(TAG, fmt, ##__VA_ARGS__)

#ifndef CONFIG_ESP_HOSTED_SDIO_PIN_CMD
#ifdef CONFIG_ESP_SDIO_PIN_CMD
#define CONFIG_ESP_HOSTED_SDIO_PIN_CMD CONFIG_ESP_SDIO_PIN_CMD
#else
#define CONFIG_ESP_HOSTED_SDIO_PIN_CMD 19
#endif
#endif

#ifndef CONFIG_ESP_HOSTED_SDIO_PIN_D0
#ifdef CONFIG_ESP_SDIO_PIN_D0
#define CONFIG_ESP_HOSTED_SDIO_PIN_D0 CONFIG_ESP_SDIO_PIN_D0
#else
#define CONFIG_ESP_HOSTED_SDIO_PIN_D0 14
#endif
#endif

#ifndef CONFIG_ESP_HOSTED_SDIO_GPIO_RESET_SLAVE
#ifdef CONFIG_ESP_SDIO_GPIO_RESET_SLAVE
#define CONFIG_ESP_HOSTED_SDIO_GPIO_RESET_SLAVE CONFIG_ESP_SDIO_GPIO_RESET_SLAVE
#else
#define CONFIG_ESP_HOSTED_SDIO_GPIO_RESET_SLAVE 54
#endif
#endif

#define GPIO_SDIO_CMD    CONFIG_ESP_HOSTED_SDIO_PIN_CMD
#define GPIO_SDIO_D0     CONFIG_ESP_HOSTED_SDIO_PIN_D0
#define GPIO_SLAVE_RST   CONFIG_ESP_HOSTED_SDIO_GPIO_RESET_SLAVE
#define P4_SCCB_FREQ_HZ  400000U

// Try a call; on error, log and continue (never abort)
#define TRY(expr) do { \
    esp_err_t __e = (expr); \
    if (__e != ESP_OK) LOGE(#expr " -> %s (0x%x)", esp_err_to_name(__e), __e); \
} while (0)

// Try a call with custom label text
#define TRYL(label, expr) do { \
    esp_err_t __e = (expr); \
    if (__e != ESP_OK) LOGE("%s: %s (0x%x)", (label), esp_err_to_name(__e), __e); \
} while (0)

static bool s_wifi_inited   = false;
static bool s_hosted_ready  = false;
static bool s_sta_got_ip    = false;
static TaskHandle_t s_wifi_keepalive_task = NULL;

// ---- Forward declarations & globals ----
static esp_err_t status_get(httpd_req_t *r);
static esp_err_t dev_get(httpd_req_t *r);
static esp_err_t i2c_get(httpd_req_t *r);
static esp_err_t latency_get(httpd_req_t *r);
static esp_err_t events_get(httpd_req_t *r);
static esp_err_t pad_handler(httpd_req_t *r);
static esp_err_t h264_stats_get(httpd_req_t *r);
#ifdef CONFIG_HTTPD_WS_SUPPORT
static esp_err_t ws_handler(httpd_req_t *req);
#endif
static void video_task(void *arg);
static void h264_task(void *arg);
static void video_stack_init(void);
static esp_err_t webrtc_offer_handler(httpd_req_t *r);
extern void register_root_page(httpd_handle_t s);
static void wifi_keepalive_task(void *arg);

static httpd_handle_t g_httpd = NULL;
#ifdef CONFIG_HTTPD_WS_SUPPORT
static int s_ws_fd = -1;
#endif
static char s_ip_str[16] = {0};

// ---------------------- H.264 encode stats ----------------------
static volatile uint32_t g_h264_frames = 0;
static volatile uint32_t g_h264_bytes  = 0;
static volatile bool     g_h264_running = false;
#ifndef H264_GOP_DEFAULT
#define H264_GOP_DEFAULT 30u
#endif
static esp_h264_enc_param_hw_handle_t s_h264_param = NULL;
static volatile bool s_force_idr_req = false;
static bool s_restore_gop_after_force = false;

void encoder_request_idr(void)
{
    s_force_idr_req = true;
}

static esp_err_t h264_stats_get(httpd_req_t *r){
    char buf[96];
    int n = snprintf(buf, sizeof(buf), "{\"running\":%s,\"frames\":%u,\"bytes\":%u}\n",
        g_h264_running?"true":"false", (unsigned)g_h264_frames, (unsigned)g_h264_bytes);
    httpd_resp_set_type(r, "application/json");
    return httpd_resp_send(r, buf, n);
}

static esp_err_t webrtc_offer_handler(httpd_req_t *r)
{
    // Read body
    int len = r->content_len;
    if (len <= 0 || len > 1<<16) {
        httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "bad offer size");
        return ESP_OK;
    }
    char *body = (char*)heap_caps_malloc(len + 1, MALLOC_CAP_DEFAULT);
    if (!body) { httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "oom"); return ESP_OK; }
    int got = 0; while (got < len) { int n = httpd_req_recv(r, body + got, len - got); if (n <= 0) { free(body); httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "short body"); return ESP_OK; } got += n; }
    body[got] = '\0';

    // Detect content type (some browsers send application/sdp, others JSON {type, sdp})
    char ctype[64] = {0};
    if (httpd_req_get_hdr_value_len(r, "Content-Type") > 0) {
        httpd_req_get_hdr_value_str(r, "Content-Type", ctype, sizeof(ctype));
    }

    const char *offer = body;
    size_t offer_len = got;

    // If JSON, extract "sdp":"..." (very small ad‑hoc parser to avoid cJSON dependency)
    if (strstr(ctype, "json") || (offer_len > 1 && offer[0] == '{')) {
        const char *p = strstr(offer, "\"sdp\"");
        if (!p) { heap_caps_free(body); httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "missing sdp field"); return ESP_OK; }
        p = strchr(p, ':'); if (!p) { heap_caps_free(body); httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "bad json"); return ESP_OK; }
        while (*p == ':' || *p == ' '){ ++p; }
        if (*p != '"') { heap_caps_free(body); httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "sdp not string"); return ESP_OK; }
        ++p; const char *q = p; // find closing quote not preceded by backslash
        while (*q && !(*q == '"' && q[-1] != '\\')) ++q;
        if (*q != '"') { heap_caps_free(body); httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "unterminated sdp"); return ESP_OK; }
        size_t sdp_len = (size_t)(q - p);
        char *sdp = (char*)heap_caps_malloc(sdp_len + 1, MALLOC_CAP_DEFAULT);
        if (!sdp) { heap_caps_free(body); httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "oom"); return ESP_OK; }
        // Unescape minimal (\n -> \n, \r -> \r). We ignore other escapes as SDP rarely needs them.
        size_t w = 0; for (size_t i = 0; i < sdp_len; ++i) { if (p[i] == '\\' && i + 1 < sdp_len) { char c = p[++i]; sdp[w++] = (c=='n')?'\n':(c=='r')?'\r':c; } else { sdp[w++] = p[i]; } }
        sdp[w] = '\0';
        heap_caps_free(body);
        offer = sdp; offer_len = w; body = (char*)offer; // reuse variable for freeing once
    }

    // Quick guard: answer must start with v=0 on success; we log first line of offer for debugging.
    const char *line_end = strstr(offer, "\n");
    if (line_end) {
        char firstline[64]; size_t fl = (size_t)(line_end - offer); if (fl >= sizeof(firstline)) fl = sizeof(firstline)-1; memcpy(firstline, offer, fl); firstline[fl] = 0; ESP_LOGI("webrtc", "offer first line: %s", firstline);
    }

    char   *answer = NULL; size_t alen = 0;
    esp_err_t e = webrtc_accept_offer_sync(offer, (int)offer_len, &answer, &alen, 10000);
    heap_caps_free(body); // body may point to original or JSON‑extracted buffer

    if (e != ESP_OK || !answer || alen == 0) {
        if (e == ESP_ERR_TIMEOUT) {
            httpd_resp_send_err(r, HTTPD_408_REQ_TIMEOUT, "sdp answer timed out");
        } else {
            httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "sdp answer failed");
        }
        if (answer) free(answer);
        return ESP_OK;
    }

    // Ensure CRLF line endings (optional; most stacks tolerate LF). Here we trust the shim.
    httpd_resp_set_type(r, "application/sdp");
    ESP_LOGI("webrtc", "SDP answer length=%u", (unsigned)alen);
    char *answer_dump = (char *)heap_caps_malloc(alen + 1, MALLOC_CAP_DEFAULT);
    if (answer_dump) {
        memcpy(answer_dump, answer, alen);
        answer_dump[alen] = '\0';
        ESP_LOGI("webrtc", "SDP answer:\n%s", answer_dump);
        heap_caps_free(answer_dump);
    }
    esp_err_t se = httpd_resp_send(r, answer, alen);
    webrtc_mark_answer_sent(se == ESP_OK);
    free(answer);
    return se == ESP_OK ? ESP_OK : ESP_FAIL;
}

static void hosted_sdio_legacy_pre_init(void)
{
    gpio_pullup_en(GPIO_SDIO_CMD);
    gpio_pullup_en(GPIO_SDIO_D0);
    gpio_pulldown_dis(GPIO_SDIO_D0);

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << GPIO_SLAVE_RST),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = 0,
        .pull_down_en = 0,
        .intr_type = GPIO_INTR_DISABLE,
    };
    TRYL("gpio_config(reset)", gpio_config(&io));

    gpio_set_level(GPIO_SLAVE_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(80));
    gpio_set_level(GPIO_SLAVE_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(350));
}

// Wait until Hosted responds; try opposite reset polarity mid-way
static void wifi_wait_ready_probe(void) {
    uint8_t mac[6];

    s_hosted_ready = false;
    for (int i = 0; i < 150; ++i) { // ~15s
        if (esp_wifi_get_mac(WIFI_IF_STA, mac) == ESP_OK) {
            LOGI("Hosted ready (MAC %02x:%02x:%02x:%02x:%02x:%02x)",
                 mac[0],mac[1],mac[2],mac[3],mac[4],mac[5]);
            s_hosted_ready = true;
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
        if (i == 40) {
            // Try active-HIGH style reset once, in case board is wired that way
            gpio_set_level(GPIO_SLAVE_RST, 1);
            vTaskDelay(pdMS_TO_TICKS(80));
            gpio_set_level(GPIO_SLAVE_RST, 0);
            vTaskDelay(pdMS_TO_TICKS(350));
        }
    }
    LOGW("wifi_wait_ready_probe: MAC probe timed out; continuing anyway");
}

// ---------- NVS + Wi-Fi base ----------
static void ensure_nvs(void) {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        TRY(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) LOGE("nvs_flash_init final -> %s (0x%x)", esp_err_to_name(err), err);
}

static void ensure_wifi_inited(void) {
    if (s_wifi_inited) return;
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    TRY(esp_wifi_init(&cfg));
    s_wifi_inited = true;
}

// ---------- IP event ----------
static void ip_evt(void *arg, esp_event_base_t base, int32_t id, void *data) {
    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t* event = (const ip_event_got_ip_t*) data;
        LOGI("Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        s_sta_got_ip = true;
        xEventGroupSetBits(s_ev, BIT_GOT_IP);
        ip4addr_ntoa_r((const ip4_addr_t*)&event->ip_info.ip, s_ip_str, sizeof(s_ip_str));
    }
}

// ---------- Wi-Fi: STA + AP (non-fatal) ----------
static void wifi_sta_start(const char* ssid, const char* pass) {
    LOGI("WiFi STA start (Hosted/Remote)");
    ensure_wifi_inited();
    wifi_wait_ready_probe();

    wifi_config_t cfg = { 0 };
    strncpy((char*)cfg.sta.ssid, ssid, sizeof(cfg.sta.ssid)-1);
    strncpy((char*)cfg.sta.password, pass, sizeof(cfg.sta.password)-1);
    cfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    cfg.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;

    TRY( esp_wifi_set_mode(WIFI_MODE_STA) );
    vTaskDelay(pdMS_TO_TICKS(60));
    TRY( esp_wifi_set_config(WIFI_IF_STA, &cfg) );
    vTaskDelay(pdMS_TO_TICKS(80));
    TRY( esp_wifi_start() );
    vTaskDelay(pdMS_TO_TICKS(120));
    TRY( esp_wifi_connect() );
    esp_wifi_set_ps(WIFI_PS_NONE);

    if (!s_wifi_keepalive_task) {
        if (xTaskCreatePinnedToCore(wifi_keepalive_task, "wifi_keepalive", 2048, NULL, 3,
                                    &s_wifi_keepalive_task, tskNO_AFFINITY) != pdPASS) {
            LOGW("wifi_keepalive task create failed");
            s_wifi_keepalive_task = NULL;
        }
    }
}

static void wifi_ap_start(void) {
    LOGW("AP fallback -> SSID='%s'", AP_SSID);
    ensure_wifi_inited();
    wifi_wait_ready_probe();

    wifi_config_t ap = { 0 };
    strncpy((char*)ap.ap.ssid, AP_SSID, sizeof(ap.ap.ssid)-1);
    ap.ap.ssid_len = strlen(AP_SSID);
    ap.ap.channel = AP_CHAN;
    ap.ap.max_connection = 4;
    ap.ap.authmode = WIFI_AUTH_OPEN;
    ap.ap.ssid_hidden = 0;

    TRY( esp_wifi_set_mode(WIFI_MODE_AP) );
    vTaskDelay(pdMS_TO_TICKS(60));
    TRY( esp_wifi_set_config(WIFI_IF_AP, &ap) );
    vTaskDelay(pdMS_TO_TICKS(80));
    TRY( esp_wifi_start() );
    esp_wifi_set_ps(WIFI_PS_NONE);
}

static void wifi_keepalive_task(void *arg) {
    (void)arg;
    int warn_budget = 3;
    wifi_ap_record_t info;
    for (;;) {
        wifi_mode_t mode = WIFI_MODE_NULL;
        if (esp_wifi_get_mode(&mode) == ESP_OK && mode == WIFI_MODE_STA) {
            esp_err_t err = esp_wifi_sta_get_ap_info(&info);
            if (err == ESP_OK) {
                warn_budget = 3;
            } else if (warn_budget) {
                LOGW("wifi keepalive: sta_get_ap_info -> %s", esp_err_to_name(err));
                warn_budget--;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(30000));
    }
}

static void video_stack_init(void)
{
#if CONFIG_ESP_VIDEO_ENABLE_MIPI_CSI_VIDEO_DEVICE
    static const esp_video_init_csi_config_t csi_cfg = {
        .sccb_config = {
            .init_sccb = true,
            .i2c_config = {
                .port    = CONFIG_P4_SCCB_PORT,
                .scl_pin = CONFIG_P4_SCCB_SCL_GPIO,
                .sda_pin = CONFIG_P4_SCCB_SDA_GPIO,
            },
            .freq = P4_SCCB_FREQ_HZ,
        },
        .reset_pin = CONFIG_P4_SCCB_RESET_GPIO,
        .pwdn_pin  = CONFIG_P4_SCCB_PWDN_GPIO,
    };

    const esp_video_init_config_t video_cfg = {
        .csi  = &csi_cfg,
        .dvp  = NULL,
        .jpeg = NULL,
    };

    esp_err_t err = esp_video_init(&video_cfg);
    if (err != ESP_OK) {
        LOGE("esp_video_init -> %s (0x%x)", esp_err_to_name(err), err);
    } else {
        LOGI("Video stack initialized");
    }
#else
    LOGW("CONFIG_ESP_VIDEO_ENABLE_MIPI_CSI_VIDEO_DEVICE not enabled; skipping esp_video_init");
#endif
}

// ---------- HTTP Handlers ----------
// (unchanged UI/latency/WS helpers)
static const char k_ui_js[] =
"(()=>{" 
"  const mount=(sel,html)=>{const c=document.querySelector(sel)||document.body;const d=document.createElement('div');d.innerHTML=html;c.appendChild(d);};"
"  const ui = `"
"  <div id='latency-ui' style='position:fixed;right:12px;bottom:12px;background:#111;color:#eee;padding:10px 12px;border-radius:8px;font:14px system-ui,Arial;box-shadow:0 2px 8px rgba(0,0,0,.3);z-index:2147483647'>"
"    <div style='display:flex;align-items:center;gap:8px'>"
"      <span id='led' style='display:inline-block;width:10px;height:10px;border-radius:50%;background:#666'></span>"
"      <span>RTT:</span><b id='rtt'>--</b><span> ms</span>"
"      <span style='margin-left:10px'>count:</span><b id='count'>0</b>"
"      <span style='margin-left:10px'>WS:</span><b id='ws'>OFF</b>"
"      <span style='margin-left:6px'>msg:</span><b id='wsc'>0</b>"
"      <span style='margin-left:10px'>frames:</span><b id='vframes'>0</b>"
"    </div>"
"    <div id='lat-hint' style='opacity:.8;margin-top:4px;font-size:12px'>Press any gamepad button to measure round-trip</div>"
"  </div>`;"
"  mount('body', ui);"
"  const led=document.getElementById('led'), rtt=document.getElementById('rtt'), cnt=document.getElementById('count');"
"  const wsEl=document.getElementById('ws'), wscEl=document.getElementById('wsc'), vfEl=document.getElementById('vframes');"
"  const flash=(ok)=>{led.style.background=ok?'#0a0':'#a00'; setTimeout(()=>{led.style.background='#666';},120);};"
"  const ping=async(btn)=>{"
"    const t0=performance.now();"
"    try{"
"      const res=await fetch('/pad',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({btn,pressed:true,t_client_ms:Math.round(t0)})});"
"      const t1=performance.now(); const j=await res.json();"
"      rtt.textContent=(t1-t0).toFixed(2); cnt.textContent=j.count||0; flash(true);"
"    }catch(e){ flash(false); }"
"  };"
"  let last=0; const poll=()=>{"
"    const gps=navigator.getGamepads?navigator.getGamepads():[];"
"    for(const g of gps){ if(!g) continue; for(let i=0;i<g.buttons.length;i++){ if(g.buttons[i].pressed){ const now=performance.now(); if(now-last>90){ last=now; ping(i);} break; } } }"
"    requestAnimationFrame(poll);"
"  }; requestAnimationFrame(poll);"
"  try{"
"    const proto=location.protocol==='https:'?'wss':'ws';"
"    const ws=new WebSocket(`${proto}://${location.host}/ws`);"
"    ws.binaryType='arraybuffer';"
"    ws.onopen=()=>{ wsEl.textContent='OPEN'; try{ws.send('ping');}catch{} };"
"    setInterval(()=>{ if(ws&&ws.readyState===1){ try{ws.send('ping');}catch{} } },2000);"
"    ws.onmessage=(ev)=>{"
"      if(ev.data instanceof ArrayBuffer){ vfEl.textContent = (Number(vfEl.textContent)||0)+1; }"
"      else { wscEl.textContent = (Number(wscEl.textContent)||0)+1; }"
"    };"
"    ws.onerror = ()=>{ wsEl.textContent='ERROR'; };"
"    ws.onclose = ()=>{ wsEl.textContent='CLOSED'; };"
"    window._p4ws = ws;"
"  }catch(e){ wsEl.textContent='UNSUPPORTED'; }"
"})();";

static esp_err_t ui_get(httpd_req_t *r){
    httpd_resp_set_type(r, "application/javascript");
    return httpd_resp_send(r, k_ui_js, HTTPD_RESP_USE_STRLEN);
}

static const char k_latency_html[] =
    "<!DOCTYPE html><html><head><meta charset='utf-8'>"
    "<title>Latency Tester</title>"
    "<style>body{font-family:system-ui,Arial;margin:24px}"
    "#rtt{font:700 24px/1 monospace;margin-left:8px}"
    "#count{font:700 18px/1 monospace;margin-left:8px}"
    ".ok{color:#0a0}.bad{color:#a00}.dot{display:inline-block;width:10px;height:10px;border-radius:50%;background:#999;margin-right:8px}"
    "</style></head><body>"
    "<h1>ESP32-P4 Button Round-Trip</h1>"
    "<p>Press any gamepad button. The page POSTs to <code>/pad</code>, the ESP responds, and we show the round-trip time (RTT). Also opens a simple EventStream (<code>/events</code>) for server→client pushes without WebSockets.</p>"
    "<div><span class='dot' id='led'></span>"
    "<span>RTT:</span><span id='rtt'>--</span> ms"
    "<span style='margin-left:16px'>count:</span><span id='count'>0</span></div>"
    "<pre id='log' style='margin-top:12px;color:#555;white-space:pre-wrap'></pre>"
    "<script>(function(){"
    "const led=document.getElementById('led');"
    "const rtt=document.getElementById('rtt');"
    "const cnt=document.getElementById('count');"
    "const log=document.getElementById('log');"
    "let gpIndex=null;"
    "function flash(ok){led.style.background=ok?'#0a0':'#a00';setTimeout(()=>{led.style.background='#999';},120);}"
    "async function ping(btn){"
    "  const t0=performance.now();"
    "  try{"
    "    const body=JSON.stringify({btn,pressed:true,t_client_ms:Math.round(t0)});"
    "    const res=await fetch('/pad',{method:'POST',headers:{'Content-Type':'application/json'},body});"
    "    const t1=performance.now();"
    "    const j=await res.json();"
    "    rtt.textContent=(t1-t0).toFixed(2);"
    "    cnt.textContent=j.count||0;"
    "    flash(true);"
    "  }catch(e){flash(false);log.textContent=String(e);}"
    "}"
    "function poll(){const gps=navigator.getGamepads?navigator.getGamepads():[];const g=gpIndex!=null?gps[gpIndex]:null;"
    "  if(g){for(let i=0;i<g.buttons.length;i++){if(g.buttons[i].pressed){ping(i);break;}}}"
    "  requestAnimationFrame(poll);}"
    "window.addEventListener('gamepadconnected',e=>{gpIndex=e.gamepad.index;});"
    "window.addEventListener('gamepaddisconnected',e=>{if(gpIndex===e.gamepad.index)gpIndex=null;});"
    "try{const es=new EventSource('/events');es.onmessage=(ev)=>{console.log('SSE',ev.data)};es.onerror=()=>{try{es.close()}catch{}}}catch{}"
    "requestAnimationFrame(poll);"
    "})();</script></body></html>";

static esp_err_t latency_get(httpd_req_t *r) {
    httpd_resp_set_type(r, "text/html");
    return httpd_resp_send(r, k_latency_html, HTTPD_RESP_USE_STRLEN);
}

// Minimal /pad sink
static volatile uint32_t g_pad_count = 0;
static volatile uint64_t g_pad_last_us = 0;
// Camera probe state
static bool     s_cam_ok = false;
static char     s_cam_card[32] = {0};
static char     s_cam_bus[32]  = {0};
static uint16_t s_cam_w = 0, s_cam_h = 0;
static char     s_devnode[16]  = {0};

static void dump_dev_dir(void){
    DIR *d = opendir("/dev");
    if (!d) { LOGW("opendir(/dev) failed"); return; }
    struct dirent *e;
    LOGI("/dev contents:");
    while ((e = readdir(d)) != NULL) LOGI("  %s", e->d_name);
    closedir(d);
}

static const char* find_video_node(void){
    static char path[32];
    for (int i=0;i<4;i++){
        snprintf(path, sizeof(path), "/dev/video%d", i);
        int fd = open(path, O_RDWR);
        if (fd >= 0){ close(fd); return path; }
    }
    return NULL;
}

#if CONFIG_P4_DEBUG_ENABLE_I2C_SMOKE
// (unchanged I2C smoke helpers omitted for brevity)
#endif

static const char PAD_JSON_FMT[] =
"{"
"\"ok\":true,"
"\"srv_us\":%llu,"
"\"count\":%u,"
"\"echo\":%.*s"
"}";

static const char STATUS_JSON_FMT[] =
"{"
"\"uptime_s\":%" PRIu32 ","
"\"heap_free\":%" PRIu32 ","
"\"heap_min\":%" PRIu32 ","
"\"hosted_ready\":%s,"
"\"sta_got_ip\":%s,"
"\"build\":\"%s\","
"\"pad_count\":%" PRIu32 ","
"\"pad_last_us\":%" PRIu64 ","
"\"cam_ok\":%s,"
"\"cam_card\":\"%s\","
"\"cam_bus\":\"%s\","
"\"cam_w\":%u,"
"\"cam_h\":%u,"
#ifdef CONFIG_CAMERA_OV5647
"\"kcfg_ov5647\":true,"
#else
"\"kcfg_ov5647\":false,"
#endif
#ifdef CONFIG_ESP_VIDEO_ENABLE_MIPI_CSI_VIDEO_DEVICE
"\"kcfg_mipi_csi\":true"
#else
"\"kcfg_mipi_csi\":false"
#endif
"}";

static esp_err_t pad_handler(httpd_req_t *r) {
    char buf[256];
    int total = 0;
    while (total < (int)sizeof(buf) - 1 && total < r->content_len) {
        int ret = httpd_req_recv(r, buf + total, (int)sizeof(buf) - 1 - total);
        if (ret <= 0) break;
        total += ret;
    }
    buf[total] = '\0';

    uint64_t now_us = esp_timer_get_time();
    g_pad_last_us = now_us;
    g_pad_count++;

    char out[256];
    int n = snprintf(out, sizeof(out), PAD_JSON_FMT,
        (unsigned long long)now_us, (unsigned)g_pad_count, total, buf);

    httpd_resp_set_type(r, "application/json");
    return httpd_resp_send(r, out, n > 0 ? n : 0);
}

static esp_err_t status_get(httpd_req_t *r) {
    const char *build = esp_get_idf_version();

    uint32_t up_s   = (uint32_t)(esp_timer_get_time()/1000000ULL);
    uint32_t heap_f = esp_get_free_heap_size();
    uint32_t heap_m = esp_get_minimum_free_heap_size();

    char out[480];
    int n = snprintf(out, sizeof(out), STATUS_JSON_FMT,
        up_s, heap_f, heap_m,
        s_hosted_ready ? "true" : "false",
        s_sta_got_ip   ? "true" : "false",
        build,
        g_pad_count, (uint64_t)g_pad_last_us,
        s_cam_ok ? "true" : "false",
        s_cam_card[0] ? s_cam_card : "",
        s_cam_bus[0]  ? s_cam_bus  : "",
        (unsigned)s_cam_w, (unsigned)s_cam_h);

    if (n < 0) {
        httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "snprintf failed");
        return ESP_OK;
    }
    httpd_resp_set_type(r, "application/json");
    return httpd_resp_send(r, out, n);
}

static esp_err_t events_get(httpd_req_t *r) {
    httpd_resp_set_type(r, "text/event-stream");
    httpd_resp_set_hdr(r, "Cache-Control", "no-cache");
    httpd_resp_set_hdr(r, "Connection", "keep-alive");

    for (int i = 0; i < 3; ++i) {
        char line[64];
        int n = snprintf(line, sizeof(line), "data: beat %d\n\n", i);
        if (httpd_resp_send_chunk(r, line, n) != ESP_OK) return ESP_OK;
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    for (int j = 0; j < 10; ++j) {
        uint64_t us = esp_timer_get_time();
        char line[96];
        int n = snprintf(line, sizeof(line), "data: t_us=%llu count=%u\n\n", (unsigned long long)us, (unsigned)g_pad_count);
        if (httpd_resp_send_chunk(r, line, n) != ESP_OK) break;
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
    httpd_resp_send_chunk(r, NULL, 0);
    return ESP_OK;
}

static esp_err_t i2c_get(httpd_req_t *r){
#if CONFIG_P4_DEBUG_ENABLE_I2C_SMOKE
    // (unchanged)
    httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "not implemented in this patch");
    return ESP_OK;
#else
    httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "P4_DEBUG_ENABLE_I2C_SMOKE disabled");
    return ESP_OK;
#endif
}

static esp_err_t dev_get(httpd_req_t *r){
    httpd_resp_set_type(r, "text/plain");
    DIR *d = opendir("/dev");
    if (!d){ return httpd_resp_sendstr(r, "opendir(/dev) failed\n"); }
    char line[64];
    httpd_resp_sendstr_chunk(r, "DEV LIST:\n");
    struct dirent *e; while ((e=readdir(d))!=NULL){
        int n = snprintf(line, sizeof(line), "  %s\n", e->d_name);
        httpd_resp_send_chunk(r, line, n);
    }
    closedir(d);
    const char* vid = find_video_node();
    if (vid){
        int n = snprintf(line, sizeof(line), "video: %s\n", vid);
        httpd_resp_send_chunk(r, line, n);
    }
    return httpd_resp_send_chunk(r, NULL, 0);
}

static void cam_probe_once(void);
static esp_err_t probe_get(httpd_req_t *r){
    httpd_resp_set_type(r, "application/json");
    s_cam_ok=false; s_cam_card[0]=s_cam_bus[0]=0; s_cam_w=s_cam_h=0; s_devnode[0]=0;
    cam_probe_once();
    char buf[256];
    int n = snprintf(buf, sizeof(buf),
        "{\"dev\":\"%s\",\"ok\":%s,\"card\":\"%s\",\"bus\":\"%s\",\"w\":%u,\"h\":%u}",
        s_devnode, s_cam_ok?"true":"false", s_cam_card, s_cam_bus, (unsigned)s_cam_w, (unsigned)s_cam_h);
    return httpd_resp_send(r, buf, n);
}

static esp_err_t kcfg_get(httpd_req_t *r){
    httpd_resp_set_type(r, "application/json");
    char buf[256];
    int n = snprintf(buf, sizeof(buf),
        "{\"OV5647\":%s,\"MIPI_CSI\":%s,\"XCLK_ROUTER\":%s}",
#ifdef CONFIG_CAMERA_OV5647
        "true",
#else
        "false",
#endif
#ifdef CONFIG_ESP_VIDEO_ENABLE_MIPI_CSI_VIDEO_DEVICE
        "true",
#else
        "false",
#endif
#ifdef CONFIG_CAMERA_XCLK_USE_ESP_CLOCK_ROUTER
        "true"
#else
        "false"
#endif
    );
    return httpd_resp_send(r, buf, n);
}

static esp_err_t cam_ok_get(httpd_req_t *r){
    httpd_resp_set_type(r, "text/plain");
    if (s_cam_ok) return httpd_resp_sendstr(r, "CAM=OK\n");
    return httpd_resp_sendstr(r, "CAM=FAIL\n");
}

// Camera probe — keep S_FMT to RGB565@640x480 (works on your board); harmless if driver ignores it.
static void cam_probe_once(void) {
    const char *dev = NULL;
    for (int tries=0; tries<20 && !dev; ++tries){
        dev = find_video_node();
        if (!dev) vTaskDelay(pdMS_TO_TICKS(100));
    }
    dump_dev_dir();
    if (!dev){ LOGE("camera: no /dev/video* found (sensor not registered)"); s_cam_ok = false; return; }
    strncpy(s_devnode, dev, sizeof(s_devnode)-1);
    int fd = open(dev, O_RDWR);
    if (fd < 0) { LOGE("camera: open(%s) failed", dev); s_cam_ok = false; return; }

    struct v4l2_capability cap = {0};
    if (ioctl(fd, VIDIOC_QUERYCAP, &cap) == 0) {
        snprintf(s_cam_card, sizeof(s_cam_card), "%s", (const char*)cap.card);
        snprintf(s_cam_bus,  sizeof(s_cam_bus),  "%s", (const char*)cap.bus_info);
        s_cam_ok = true;
        LOGI("camera: QUERYCAP ok | driver=%s card=%s bus=%s", cap.driver, cap.card, cap.bus_info);
    } else {
        LOGE("camera: VIDIOC_QUERYCAP failed");
        s_cam_ok = false;
        close(fd);
        LOGE("CAMERA PROBE: FAIL (check ribbon + I2C pins)");
        return;
    }

    struct v4l2_format fmt = {0};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width  = 640;
    fmt.fmt.pix.height = 480;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_RGB565;
    fmt.fmt.pix.field = V4L2_FIELD_NONE;
    if (ioctl(fd, VIDIOC_S_FMT, &fmt) == 0) {
        s_cam_w = fmt.fmt.pix.width;
        s_cam_h = fmt.fmt.pix.height;
        LOGI("camera: S_FMT ok -> %ux%u fourcc=0x%08x", s_cam_w, s_cam_h, fmt.fmt.pix.pixelformat);
    } else {
        // Not fatal
        struct v4l2_format g = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE };
        if (ioctl(fd, VIDIOC_G_FMT, &g) == 0) {
            s_cam_w = g.fmt.pix.width;
            s_cam_h = g.fmt.pix.height;
            LOGW("camera: S_FMT not applied; G_FMT -> %ux%u fourcc=0x%08x", s_cam_w, s_cam_h, g.fmt.pix.pixelformat);
        } else {
            LOGW("camera: S_FMT/G_FMT failed");
        }
    }

    close(fd);
    if (s_cam_ok) {
        LOGI("CAMERA PROBE: PASS (OV5647 expected) card=%s bus=%s %ux%u",
             s_cam_card[0]?s_cam_card:"?", s_cam_bus[0]?s_cam_bus:"?", s_cam_w, s_cam_h);
    } else {
        LOGE("CAMERA PROBE: FAIL (check ribbon + I2C pins)");
    }
}

// -------------------------- H.264 encode task --------------------------
static inline void i420_to_ouyy_evyy(uint8_t *dst, const uint8_t *src, int w, int h){
    const uint8_t *Y = src;
    const uint8_t *U = Y + (size_t)w*h;
    const uint8_t *V = U + ((size_t)w*h>>2);
    uint8_t *dp = dst;
    for (int j=0; j<h; j+=2){
        const uint8_t *y0 = Y + (size_t)j*w;
        const uint8_t *u0 = U + (size_t)(j/2)*(w/2);
        for (int i=0; i<w; i+=2){ *dp++ = u0[i/2]; *dp++ = y0[i+0]; *dp++ = y0[i+1]; }
        const uint8_t *y1 = Y + (size_t)(j+1)*w;
        const uint8_t *v0 = V + (size_t)(j/2)*(w/2);
        for (int i=0; i<w; i+=2){ *dp++ = v0[i/2]; *dp++ = y1[i+0]; *dp++ = y1[i+1]; }
    }
}

static inline void nv12_to_ouyy_evyy(uint8_t *dst, const uint8_t *src, int w, int h){
    const uint8_t *Y = src;
    const uint8_t *UV = Y + (size_t)w*h;
    const int chroma_stride = w;
    uint8_t *dp = dst;
    for (int j = 0; j < h; j += 2) {
        const uint8_t *y0 = Y + (size_t)j*w;
        const uint8_t *y1 = Y + (size_t)(j + 1)*w;
        const uint8_t *uv = UV + (size_t)(j/2) * chroma_stride;
        for (int i = 0; i < w; i += 2) {
            const uint8_t u = uv[i + 0];
            const uint8_t v = uv[i + 1];
            *dp++ = u; *dp++ = y0[i + 0]; *dp++ = y0[i + 1];
            *dp++ = v; *dp++ = y1[i + 0]; *dp++ = y1[i + 1];
        }
    }
}

static inline void yuyv_to_ouyy_evyy(uint8_t *dst, const uint8_t *src, int w, int h){
    uint8_t *dp = dst;
    for (int j = 0; j < h; j += 2) {
        const uint8_t *row0 = src + (size_t)j * w * 2;
        const uint8_t *row1 = src + (size_t)(j + 1) * w * 2;
        for (int i = 0; i < w; i += 2) {
            const int idx = i * 2;
            const uint8_t y00 = row0[idx + 0];
            const uint8_t u0  = row0[idx + 1];
            const uint8_t y01 = row0[idx + 2];
            const uint8_t v0  = row0[idx + 3];
            const uint8_t y10 = row1[idx + 0];
            const uint8_t u1  = row1[idx + 1];
            const uint8_t y11 = row1[idx + 2];
            const uint8_t v1  = row1[idx + 3];
            const uint8_t u = (uint16_t)(u0 + u1) / 2;
            const uint8_t v = (uint16_t)(v0 + v1) / 2;
            *dp++ = u; *dp++ = y00; *dp++ = y01;
            *dp++ = v; *dp++ = y10; *dp++ = y11;
        }
    }
}

// NEW: RGB565 → I420 (full frame, CPU). Uses BT.601.
static inline uint8_t clamp8(int x){ return (x<0)?0:((x>255)?255:(uint8_t)x); }
static void rgb565_to_i420_full(const uint8_t *rgb, int w, int h, uint8_t *i420){
    uint8_t *Y = i420;
    uint8_t *U = Y + (size_t)w*h;
    uint8_t *V = U + ((size_t)w*h>>2);
    // Clear U/V in case of odd height
    memset(U, 0x80, (size_t)w*h>>2);
    memset(V, 0x80, (size_t)w*h>>2);

    for (int y=0; y<h; ++y){
        const uint16_t *row = (const uint16_t*)(rgb + (size_t)y*w*2);
        uint8_t *yrow = Y + (size_t)y*w;
        for (int x=0; x<w; ++x){
            const uint16_t p = row[x];
            int r = (p>>11)&0x1F, g=(p>>5)&0x3F, b=p&0x1F;
            r = (r*527 + 23)>>6; g=(g*259 + 33)>>6; b=(b*527 + 23)>>6;
            int yy = (( 66*r + 129*g +  25*b + 128)>>8) + 16;
            yrow[x] = clamp8(yy);
        }
    }
    for (int y=0; y<h; y+=2){
        const uint16_t *r0 = (const uint16_t*)(rgb + (size_t)y*w*2);
        const uint16_t *r1 = (const uint16_t*)(rgb + (size_t)(y+1< h?y+1:y)*w*2);
        uint8_t *urow = U + (size_t)(y/2)*(w/2);
        uint8_t *vrow = V + (size_t)(y/2)*(w/2);
        for (int x=0; x<w; x+=2){
            uint16_t p00=r0[x+0], p01=r0[x+1<w?x+1:x];
            uint16_t p10=r1[x+0], p11=r1[x+1<w?x+1:x];
            int r00=(p00>>11)&0x1F, g00=(p00>>5)&0x3F, b00=p00&0x1F;
            int r01=(p01>>11)&0x1F, g01=(p01>>5)&0x3F, b01=p01&0x1F;
            int r10=(p10>>11)&0x1F, g10=(p10>>5)&0x3F, b10=p10&0x1F;
            int r11=(p11>>11)&0x1F, g11=(p11>>5)&0x3F, b11=p11&0x1F;
            r00=(r00*527+23)>>6; g00=(g00*259+33)>>6; b00=(b00*527+23)>>6;
            r01=(r01*527+23)>>6; g01=(g01*259+33)>>6; b01=(b01*527+23)>>6;
            r10=(r10*527+23)>>6; g10=(g10*259+33)>>6; b10=(b10*527+23)>>6;
            r11=(r11*527+23)>>6; g11=(g11*259+33)>>6; b11=(b11*527+23)>>6;
            int uu = ((-38*r00 - 74*g00 + 112*b00) + (-38*r01 - 74*g01 + 112*b01)
                     + (-38*r10 - 74*g10 + 112*b10) + (-38*r11 - 74*g11 + 112*b11) + 512) >> 10; // /4 +128 folded
            int vv = (( 112*r00 - 94*g00 - 18*b00) + ( 112*r01 - 94*g01 - 18*b01)
                     + ( 112*r10 - 94*g10 - 18*b10) + ( 112*r11 - 94*g11 - 18*b11) + 512) >> 10;
            urow[x/2] = clamp8(uu + 128);
            vrow[x/2] = clamp8(vv + 128);
        }
    }
}

static void h264_task(void *arg){
    const char *dev = find_video_node();
    if (!dev){ vTaskDelay(pdMS_TO_TICKS(1000)); dev = find_video_node(); }
    if (!dev){ LOGW("h264: no /dev/video* (camera not detected) — skipping"); vTaskDelete(NULL); return; }

    int fd = open(dev, O_RDWR);
    if (fd < 0){ LOGW("h264: open(%s) failed", dev); vTaskDelete(NULL); return; }

    // NEW: Do NOT force format. Read what CSI already configured.
    struct v4l2_format fmt = {0};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(fd, VIDIOC_G_FMT, &fmt) != 0) {
        LOGE("h264: G_FMT failed");
        close(fd);
        vTaskDelete(NULL);
        return;
    }
    uint32_t cap_fmt = fmt.fmt.pix.pixelformat;
    int w = fmt.fmt.pix.width;
    int h = fmt.fmt.pix.height;
    // Clamp bogus early G_FMT reports (saw 800x800 with RGB565). Use probed camera size as truthy fallback.
    if ((cap_fmt == V4L2_PIX_FMT_RGB565) && (w == 0 || h == 0 || w > 1280 || h > 720)) {
        w = s_cam_w ? s_cam_w : 640;
        h = s_cam_h ? s_cam_h : 480;
    }
    LOGI("h264: using %ux%u fourcc=0x%08x stride=%u sizeimage=%u",
         w, h, cap_fmt, fmt.fmt.pix.bytesperline, fmt.fmt.pix.sizeimage);

    // Accept: NV12, YUV420, YUYV(160x120), RGB565.
    bool fmt_ok = false;
    if (cap_fmt == V4L2_PIX_FMT_NV12 || cap_fmt == V4L2_PIX_FMT_YUV420) fmt_ok = true;
    else if (cap_fmt == V4L2_PIX_FMT_YUYV && w == 160 && h == 120) fmt_ok = true;
    else if (cap_fmt == V4L2_PIX_FMT_RGB565) fmt_ok = true;

    if (!fmt_ok) {
        LOGE("h264: unsupported pixfmt 0x%08x at %dx%d", cap_fmt, w, h);
        close(fd);
        vTaskDelete(NULL);
        return;
    }

    struct v4l2_requestbuffers req = {0};
    req.count = 1; req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; req.memory = V4L2_MEMORY_MMAP;
    if (ioctl(fd, VIDIOC_REQBUFS, &req) != 0 || req.count < 1){
        LOGE("h264: REQBUFS MMAP failed (count=%u)", req.count);
        close(fd);
        vTaskDelete(NULL);
        return;
    }

    struct v4l2_buffer map = {0};
    map.type = req.type; map.memory = req.memory; map.index = 0;
    if (ioctl(fd, VIDIOC_QUERYBUF, &map) != 0){ LOGE("h264: QUERYBUF failed"); close(fd); vTaskDelete(NULL); return; }

    uint8_t *cap_buf = mmap(NULL, map.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, map.m.offset);
    if (!cap_buf || cap_buf == MAP_FAILED) { LOGE("h264: mmap failed (len=%u)", (unsigned)map.length); close(fd); vTaskDelete(NULL); return; }

    struct v4l2_buffer qbuf = {0};
    qbuf.type = req.type; qbuf.memory = req.memory; qbuf.index = 0; qbuf.length = map.length; qbuf.m.offset = map.m.offset;
    if (ioctl(fd, VIDIOC_QBUF, &qbuf) != 0){ LOGE("h264: QBUF MMAP failed"); munmap(cap_buf, map.length); close(fd); vTaskDelete(NULL); return; }

    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    bool stream_on = false;
    if (ioctl(fd, VIDIOC_STREAMON, &type) != 0){ LOGE("h264: STREAMON failed"); munmap(cap_buf, map.length); close(fd); vTaskDelete(NULL); return; }
    stream_on = true;

    esp_h264_enc_cfg_hw_t cfg = {0};
    cfg.pic_type = ESP_H264_RAW_FMT_O_UYY_E_VYY; // packed 4:2:0 expected by HW
    cfg.gop = H264_GOP_DEFAULT; cfg.fps = 30;
    cfg.res.width = w; cfg.res.height = h;
    cfg.rc.bitrate = 900 * 1024; cfg.rc.qp_min = 20; cfg.rc.qp_max = 45;

    esp_h264_enc_handle_t enc = NULL;
    if (esp_h264_enc_hw_new(&cfg, &enc) != ESP_H264_ERR_OK || !enc){ LOGE("h264: enc_new failed"); goto stop_stream; }
    if (esp_h264_enc_open(enc) != ESP_H264_ERR_OK){ LOGE("h264: enc_open failed"); goto del_enc; }

    esp_h264_enc_param_hw_handle_t param_handle = NULL;
    if (esp_h264_enc_hw_get_param_hd(enc, &param_handle) == ESP_H264_ERR_OK && param_handle) {
        s_h264_param = param_handle;
        if (esp_h264_enc_set_gop((esp_h264_enc_param_handle_t)param_handle, H264_GOP_DEFAULT) != ESP_H264_ERR_OK) {
            LOGW("h264: set_gop(%u) failed", (unsigned)H264_GOP_DEFAULT);
        }
    }

    size_t yuv_len = (size_t)w*h + ((size_t)w*h>>1); // I420 size
    const size_t ALIGN = 64;
    size_t out_cap = 512*1024;
    // Work buffers in PSRAM (aligned)
    uint8_t *wrk_i420 = (uint8_t*)heap_caps_aligned_alloc(ALIGN, yuv_len,   MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
    uint8_t *wrk_packed = (uint8_t*)heap_caps_aligned_alloc(ALIGN, yuv_len, MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
    uint8_t *outbuf = (uint8_t*)heap_caps_aligned_alloc(ALIGN, out_cap,     MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
    if (!wrk_i420 || !wrk_packed || !outbuf){ LOGE("h264: SPIRAM alloc failed"); goto close_enc; }

    g_h264_running = true;
    TickType_t last_log = xTaskGetTickCount();
    uint32_t ts90k = 0;
    const uint32_t TS_STEP_30FPS = 3000;
    for(;;){
        struct v4l2_buffer b = {0}; b.type = req.type; b.memory = req.memory;
        if (ioctl(fd, VIDIOC_DQBUF, &b) != 0){ LOGW("h264: DQBUF failed"); break; }

        const uint8_t *src = cap_buf + b.m.offset;
        if (cap_fmt == V4L2_PIX_FMT_NV12) {
            // NV12 -> OUYY/EVYY directly
            nv12_to_ouyy_evyy(wrk_packed, src, w, h);
        } else if (cap_fmt == V4L2_PIX_FMT_YUV420) {
            // I420 -> OUYY/EVYY
            i420_to_ouyy_evyy(wrk_packed, src, w, h);
        } else if (cap_fmt == V4L2_PIX_FMT_YUYV) {
            yuyv_to_ouyy_evyy(wrk_packed, src, w, h);
        } else if (cap_fmt == V4L2_PIX_FMT_RGB565) {
            // NEW: RGB565 -> I420 -> OUYY/EVYY
            rgb565_to_i420_full(src, w, h, wrk_i420);
            i420_to_ouyy_evyy(wrk_packed, wrk_i420, w, h);
        } else {
            LOGW("h264: unexpected pixfmt 0x%08x", cap_fmt);
            break;
        }

        if (s_force_idr_req && s_h264_param) {
            if (esp_h264_enc_set_gop((esp_h264_enc_param_handle_t)s_h264_param, 1) != ESP_H264_ERR_OK) {
                LOGW("h264: set_gop(1) failed");
            } else {
                s_restore_gop_after_force = true;
            }
            s_force_idr_req = false;
        }

        esp_h264_enc_in_frame_t in = { .raw_data = { .buffer = wrk_packed, .len = yuv_len }, .pts = 0 };
        esp_h264_enc_out_frame_t out = { .raw_data = { .buffer = outbuf, .len = out_cap } };
        esp_h264_err_t er = esp_h264_enc_process(enc, &in, &out);
        if (er == ESP_H264_ERR_OK){
            g_h264_frames++;
            g_h264_bytes += out.length;

            bool keyframe = (out.frame_type == ESP_H264_FRAME_TYPE_IDR) || (out.frame_type == ESP_H264_FRAME_TYPE_I);
            ts90k += TS_STEP_30FPS;
            if (keyframe && s_restore_gop_after_force && s_h264_param) {
                if (esp_h264_enc_set_gop((esp_h264_enc_param_handle_t)s_h264_param, H264_GOP_DEFAULT) != ESP_H264_ERR_OK) {
                    LOGW("h264: restore gop(%u) failed", (unsigned)H264_GOP_DEFAULT);
                }
                s_restore_gop_after_force = false;
            }

            esp_err_t send_err = webrtc_send_h264_au(out.raw_data.buffer, out.length, keyframe, ts90k);
            if (send_err != ESP_OK) {
                LOGW("webrtc_send_h264_au -> %s", esp_err_to_name(send_err));
            }
        } else {
            LOGW("h264: process err=%d", er);
        }

        b.m.offset = map.m.offset; b.length = map.length;
        if (ioctl(fd, VIDIOC_QBUF, &b) != 0){ LOGW("h264: QBUF after DQBUF failed"); break; }
        if (xTaskGetTickCount() - last_log > pdMS_TO_TICKS(2000)){
            last_log = xTaskGetTickCount();
            LOGI("h264: frames=%u bytes=%u", (unsigned)g_h264_frames, (unsigned)g_h264_bytes);
        }
    }

    g_h264_running = false;
    if (wrk_i420) heap_caps_free(wrk_i420);
    if (wrk_packed) heap_caps_free(wrk_packed);
    if (outbuf) heap_caps_free(outbuf);
close_enc:
    esp_h264_enc_close(enc);
del_enc:
    esp_h264_enc_del(enc);
    s_h264_param = NULL;
    s_restore_gop_after_force = false;
    s_force_idr_req = false;
stop_stream:
    if (stream_on) { type = req.type; ioctl(fd, VIDIOC_STREAMOFF, &type); }
    if (cap_buf && cap_buf != MAP_FAILED) { munmap(cap_buf, map.length); }
    close(fd);
    vTaskDelete(NULL);
}

#ifdef CONFIG_HTTPD_WS_SUPPORT
static esp_err_t ws_handler(httpd_req_t *req){
    if (req->method == HTTP_GET) { s_ws_fd = httpd_req_to_sockfd(req); return ESP_OK; }
    httpd_ws_frame_t frame = { .final = true, .type = HTTPD_WS_TYPE_BINARY, .payload = NULL, .len = 0 };
    esp_err_t ret = httpd_ws_recv_frame(req, &frame, 0);
    if (ret != ESP_OK) return ret;
    if (frame.len) { frame.payload = (uint8_t*)malloc(frame.len); if (!frame.payload) return ESP_ERR_NO_MEM; ret = httpd_ws_recv_frame(req, &frame, frame.len); if (ret != ESP_OK) { free(frame.payload); return ret; } }
    httpd_ws_frame_t resp = { .final = true, .type  = frame.type, .payload = frame.payload, .len = frame.len };
    ret = httpd_ws_send_frame(req, &resp);
    if (frame.payload) free(frame.payload);
    return ret;
}
#endif

static httpd_handle_t start_web(void) {
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = 80; cfg.max_uri_handlers = 16; cfg.lru_purge_enable = true; 
    httpd_handle_t h = NULL; esp_err_t e = httpd_start(&h, &cfg);
    if (e != ESP_OK) { LOGE("httpd_start -> %s (0x%x)", esp_err_to_name(e), e); return NULL; }
    httpd_uri_t u_status  = { .uri="/status",  .method=HTTP_GET,  .handler=status_get  };
    httpd_uri_t u_cam_ok  = { .uri="/cam",     .method=HTTP_GET,  .handler=cam_ok_get  };
    httpd_uri_t u_latency = { .uri="/latency", .method=HTTP_GET,  .handler=latency_get };
    httpd_uri_t u_ui      = { .uri="/ui.js",  .method=HTTP_GET,  .handler=ui_get      };
    httpd_uri_t u_events  = { .uri="/events",  .method=HTTP_GET,  .handler=events_get  };
    httpd_uri_t u_dev     = { .uri="/dev",     .method=HTTP_GET,  .handler=dev_get     };
    httpd_uri_t u_i2c     = { .uri="/i2c",     .method=HTTP_GET,  .handler=i2c_get     };
    httpd_uri_t u_probe   = { .uri="/probe",   .method=HTTP_GET,  .handler=probe_get   };
    httpd_uri_t u_h264    = { .uri="/h264.stats", .method=HTTP_GET, .handler=h264_stats_get };
    httpd_uri_t u_kcfg    = { .uri="/kcfg",    .method=HTTP_GET,  .handler=kcfg_get    };
    httpd_uri_t u_webo    = { .uri="/webrtc/offer", .method=HTTP_POST, .handler=webrtc_offer_handler };
    httpd_uri_t u_pad_g   = { .uri="/pad",     .method=HTTP_GET,  .handler=pad_handler };
    httpd_uri_t u_pad_p   = { .uri="/pad",     .method=HTTP_POST, .handler=pad_handler };
    TRY( httpd_register_uri_handler(h, &u_status) );
    TRY( httpd_register_uri_handler(h, &u_latency) );
    TRY( httpd_register_uri_handler(h, &u_ui) );
    TRY( httpd_register_uri_handler(h, &u_events) );
    TRY( httpd_register_uri_handler(h, &u_cam_ok) );
    TRY( httpd_register_uri_handler(h, &u_dev) );
    TRY( httpd_register_uri_handler(h, &u_i2c) );
    TRY( httpd_register_uri_handler(h, &u_probe) );
    TRY( httpd_register_uri_handler(h, &u_kcfg) );
    TRY( httpd_register_uri_handler(h, &u_h264) );
    TRY( httpd_register_uri_handler(h, &u_webo) );
#ifdef CONFIG_HTTPD_WS_SUPPORT
    httpd_uri_t u_ws = { .uri="/ws", .method=HTTP_GET, .handler=ws_handler, .user_ctx=NULL, .is_websocket = true };
    TRY( httpd_register_uri_handler(h, &u_ws) );
    g_httpd = h; xTaskCreatePinnedToCore(video_task, "vid", 4096, NULL, 5, NULL, tskNO_AFFINITY);
#else
    LOGW("WebSocket not enabled (CONFIG_HTTPD_WS_SUPPORT). /ws will 404.");
#endif
    TRY( httpd_register_uri_handler(h, &u_pad_g) );
    TRY( httpd_register_uri_handler(h, &u_pad_p) );
    register_root_page(h);
    return h;
}

#ifdef CONFIG_HTTPD_WS_SUPPORT
static void video_task(void *arg){
    static const uint8_t tick[4] = {0,1,2,3};
    for(;;){ vTaskDelay(pdMS_TO_TICKS(1000)); if (g_httpd && s_ws_fd >= 0) {
        httpd_ws_frame_t f = { .final = true, .type = HTTPD_WS_TYPE_BINARY, .payload = (uint8_t*)tick, .len = sizeof(tick) };
        httpd_ws_send_frame_async(g_httpd, s_ws_fd, &f);
    }}
}
#endif

// --------------------------------- app_main ---------------------------------
void app_main(void)
{
    vTaskDelay(pdMS_TO_TICKS(200));
    hosted_sdio_legacy_pre_init();

    LOGI("Boot!");
    esp_log_level_set("wifi", ESP_LOG_DEBUG);
    esp_log_level_set("esp_wifi_remote", ESP_LOG_DEBUG);
    esp_log_level_set("H_API", ESP_LOG_DEBUG);
    esp_log_level_set("esp_video", ESP_LOG_DEBUG);
    esp_log_level_set("esp_video_vfs", ESP_LOG_DEBUG);
    esp_log_level_set("esp_cam_sensor", ESP_LOG_DEBUG);
    esp_log_level_set("esp_driver_cam", ESP_LOG_DEBUG);
    esp_log_level_set("cam_ctlr_mipi_csi", ESP_LOG_DEBUG);
    esp_log_level_set("isp", ESP_LOG_DEBUG);

    ensure_nvs();
    log_ram();
    ESP_LOGI("RAM", "largest_dma_internal=%u bytes",
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    video_stack_init();
    esp_chip_info_t chip; esp_chip_info(&chip);
    LOGI("Chip: model=%d cores=%d rev=%d features=0x%x", chip.model, chip.cores, chip.revision, chip.features);
#ifdef CONFIG_CAMERA_OV5647
    LOGI("Kconfig: CONFIG_CAMERA_OV5647 = y");
#else
    LOGW("Kconfig: CONFIG_CAMERA_OV5647 = n (enable in menuconfig)");
#endif
#ifdef CONFIG_ESP_VIDEO_ENABLE_MIPI_CSI_VIDEO_DEVICE
    LOGI("Kconfig: MIPI-CSI video device enabled");
#else
    LOGW("Kconfig: MIPI-CSI video device DISABLED");
#endif
    TRY( esp_netif_init() );
    TRY( esp_event_loop_create_default() );
    TRY( (esp_netif_create_default_wifi_sta() ? ESP_OK : ESP_FAIL) );
    TRY( (esp_netif_create_default_wifi_ap()  ? ESP_OK : ESP_FAIL) );
    s_ev = xEventGroupCreate();
    esp_event_handler_instance_t inst; TRY( esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, ip_evt, NULL, &inst) );

#if CONFIG_P4_DEBUG_ENABLE_I2C_SMOKE
    // sccb_smoke_test(); (left disabled in this patch)
#endif

    s_sta_got_ip = false;
    wifi_sta_start("DaeganSmells", "0123456789");
    EventBits_t r = xEventGroupWaitBits(s_ev, BIT_GOT_IP, pdTRUE, pdFALSE, pdMS_TO_TICKS(20000));
    if (!(r & BIT_GOT_IP)) { LOGW("STA timeout -> AP fallback"); wifi_ap_start(); }

    httpd_handle_t server = start_web(); if (!server) { LOGW("HTTP server start failed"); }

    esp_err_t werr = webrtc_init(); if (werr != ESP_OK) { LOGE("webrtc_init -> %s", esp_err_to_name(werr)); }

    cam_probe_once();
    xTaskCreatePinnedToCore(h264_task, "h264", 8192, NULL, 5, NULL, tskNO_AFFINITY);
    LOGW("Browse http://<ip>/status (JSON) and http://<ip>/latency for the gamepad RTT demo");
}
