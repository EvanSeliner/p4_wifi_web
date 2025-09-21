#include "webrtc_shim.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <ctype.h>
#include "esp_log.h"
#include "esp_check.h"
#include "esp_timer.h"
#include "esp_http_server.h"
#include "esp_peer.h"
#include "esp_peer_default.h"
#include "esp_netif.h"
#include "lwip/sockets.h"
#include "lwip/inet.h"
#include "lwip/ip4_addr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#define WEBRTC_TASK_STACK   (12 * 1024)
#define WEBRTC_TASK_PRIORITY 5
#define WEBRTC_LOOP_DELAY_MS 10

static const char *TAG = "webrtc";

typedef struct {
    esp_peer_handle_t peer;
    SemaphoreHandle_t answer_sem;
    SemaphoreHandle_t lock;
    char             *answer_buf;
    size_t            answer_len;
    bool              waiting_answer;
    bool              connected;
    esp_timer_handle_t delayed_idr;
} webrtc_peer_ctx_t;

static webrtc_peer_ctx_t s_ctx = {0};
static TaskHandle_t s_peer_task = NULL;

static esp_err_t ensure_peer_started(void);
static char *sdp_remove_local_candidates(const char *sdp_in);

static char *sdp_replace_line(const char *sdp_in, const char *prefix, const char *replacement)
{
    if (!sdp_in || !prefix || !replacement) {
        return NULL;
    }

    const char *line = strstr(sdp_in, prefix);
    if (!line) {
        return NULL;
    }

    const char *line_end = strstr(line, "\r\n");
    size_t sep_len = 2;
    if (!line_end) {
        line_end = strchr(line, '\n');
        sep_len = 1;
    }
    if (!line_end) {
        line_end = line + strlen(line);
        sep_len = 0;
    }

    const char *after = line_end + sep_len;
    size_t head_len = (size_t)(line - sdp_in);
    size_t repl_len = strlen(replacement);
    size_t tail_len = strlen(after);

    char *out = malloc(head_len + repl_len + tail_len + 1);
    if (!out) {
        return NULL;
    }
    memcpy(out, sdp_in, head_len);
    memcpy(out + head_len, replacement, repl_len);
    memcpy(out + head_len + repl_len, after, tail_len);
    out[head_len + repl_len + tail_len] = '\0';
    return out;
}

static char *sdp_insert_after(const char *sdp_in, const char *prefix, const char *insert_line)
{
    if (!sdp_in || !prefix || !insert_line) {
        return NULL;
    }

    const char *line = strstr(sdp_in, prefix);
    if (!line) {
        return NULL;
    }

    const char *line_end = strstr(line, "\r\n");
    size_t sep_len = 2;
    if (!line_end) {
        line_end = strchr(line, '\n');
        sep_len = 1;
    }
    if (!line_end) {
        line_end = line + strlen(line);
        sep_len = 0;
    }

    const char *after = line_end + sep_len;
    size_t head_len = (size_t)(after - sdp_in);
    size_t insert_len = strlen(insert_line);
    size_t tail_len = strlen(after);

    char *out = malloc(head_len + insert_len + tail_len + 1);
    if (!out) {
        return NULL;
    }

    memcpy(out, sdp_in, head_len);
    memcpy(out + head_len, insert_line, insert_len);
    memcpy(out + head_len + insert_len, after, tail_len);
    out[head_len + insert_len + tail_len] = '\0';
    return out;
}

static char *sdp_remove_local_candidates(const char *sdp_in)
{
    if (!sdp_in) {
        return NULL;
    }

    size_t n = strlen(sdp_in);
    char *out = malloc(n + 1);
    if (!out) {
        return NULL;
    }

    const char *p = sdp_in;
    char *w = out;

    while (*p) {
        const char *line = p;
        const char *eol = strstr(p, "\r\n");
        size_t sep_len = 2;
        if (!eol) {
            eol = strchr(p, '\n');
            sep_len = 1;
        }
        if (!eol) {
            eol = p + strlen(p);
            sep_len = 0;
        }

        size_t linelen = (size_t)(eol - p);

        if (linelen > 12 && strncmp(line, "a=candidate:", 12) == 0) {
            if (strstr(line, ".local")) {
                // Skip this line
                if (sep_len > 0) {
                    p = eol + sep_len;
                } else {
                    break;
                }
                continue;
            }
        }

        memcpy(w, line, linelen);
        w += linelen;

        if (sep_len > 0) {
            memcpy(w, eol, sep_len);
            w += sep_len;
            p = eol + sep_len;
        } else {
            break;
        }
    }
    *w = '\0';
    return out;
}

static bool http_peer_ipv4(httpd_req_t *r, char out[16])
{
    int fd = httpd_req_to_sockfd(r);
    if (fd < 0) {
        return false;
    }
    struct sockaddr_in addr = {0};
    socklen_t len = sizeof(addr);
    if (getpeername(fd, (struct sockaddr *)&addr, &len) != 0) {
        return false;
    }
    uint32_t ip = ntohl(addr.sin_addr.s_addr);
    snprintf(out, 16, "%u.%u.%u.%u",
             (unsigned)((ip >> 24) & 0xFF), (unsigned)((ip >> 16) & 0xFF),
             (unsigned)((ip >> 8) & 0xFF), (unsigned)(ip & 0xFF));
    return true;
}

static bool get_local_ipv4(char out[16])
{
    if (!out) {
        return false;
    }
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (!netif) {
        return false;
    }
    esp_netif_ip_info_t info;
    if (esp_netif_get_ip_info(netif, &info) != ESP_OK || info.ip.addr == 0) {
        return false;
    }
    ip4addr_ntoa_r((const ip4_addr_t *)&info.ip, out, 16);
    return true;
}

static bool extract_numeric_ip(const char *start, const char *end, char out[16])
{
    size_t len = (size_t)(end - start);
    if (len == 0 || len >= 16) {
        return false;
    }
    memcpy(out, start, len);
    out[len] = '\0';
    for (size_t i = 0; i < len; ++i) {
        if (!isdigit((unsigned char)out[i]) && out[i] != '.') {
            return false;
        }
    }
    return true;
}

static bool find_fallback_ip(const char *sdp, char out[16])
{
    const char *p = sdp;
    while ((p = strstr(p, "raddr=")) != NULL) {
        p += 6;
        const char *q = p;
        while (*q && *q != ' ' && *q != '\r' && *q != '\n') {
            ++q;
        }
        if (extract_numeric_ip(p, q, out)) {
            return true;
        }
    }
    p = sdp;
    while ((p = strstr(p, "a=candidate:")) != NULL) {
        const char *line_end = strstr(p, "\r\n");
        if (!line_end) {
            line_end = p + strlen(p);
        }
        int token = 0;
        const char *addr_s = NULL;
        const char *addr_e = NULL;
        for (const char *cur = p; cur < line_end; ++cur) {
            if (cur == p || *(cur - 1) == ' ') {
                if (token == 4) {
                    addr_s = cur;
                }
            }
            if (*cur == ' ' || cur == line_end - 1) {
                if (token == 4) {
                    addr_e = (*cur == ' ') ? cur : cur + 1;
                    break;
                }
                token++;
            }
        }
        if (addr_s && addr_e && extract_numeric_ip(addr_s, addr_e, out)) {
            return true;
        }
        p = line_end;
    }
    return false;
}

static char *sdp_rewrite_candidates_with_fallback(const char *sdp_in, const char *ip)
{
    if (!sdp_in) {
        return NULL;
    }

    char fallback[16] = {0};
    if (ip && strcmp(ip, "0.0.0.0") != 0) {
        strncpy(fallback, ip, sizeof(fallback));
    } else {
        find_fallback_ip(sdp_in, fallback);
    }

    if (!fallback[0]) {
        return NULL;
    }

    size_t n = strlen(sdp_in);
    char *out = malloc(n + 128);
    if (!out) {
        return NULL;
    }

    const char *p = sdp_in;
    char *w = out;

    while (*p) {
        const char *line = p;
        const char *eol = strstr(p, "\r\n");
        size_t linelen = eol ? (size_t)(eol - p) : strlen(p);
        bool replaced = false;

        if (linelen >= 9 && strncmp(line, "c=IN IP4 ", 9) == 0) {
            const char *addr = line + 9;
            size_t addrlen = linelen - 9;
            bool is_zero = (addrlen == 7) && strncmp(addr, "0.0.0.0", 7) == 0;
            if (is_zero) {
                memcpy(w, "c=IN IP4 ", 9);
                w += 9;
                size_t ipl = strlen(fallback);
                memcpy(w, fallback, ipl);
                w += ipl;
                replaced = true;
            }
        }

        if (!replaced && linelen > 12 && strncmp(line, "a=candidate:", 12) == 0) {
            const char *addr_s = NULL;
            const char *addr_e = NULL;
            int token = 0;
            for (size_t i = 0; i < linelen; ++i) {
                if (i == 0 || line[i - 1] == ' ') {
                    if (token == 4) {
                        addr_s = &line[i];
                    }
                }
                if (line[i] == ' ' || i == linelen - 1) {
                    if (token == 4) {
                        addr_e = (line[i] == ' ') ? &line[i] : &line[i + 1];
                        break;
                    }
                    token++;
                }
            }
            if (addr_s && addr_e) {
                bool non_numeric = false;
                for (const char *q = addr_s; q < addr_e; ++q) {
                    if (!isdigit((unsigned char)*q) && *q != '.') {
                        non_numeric = true;
                        break;
                    }
                }
                bool is_zero = ((addr_e - addr_s) == 7) && strncmp(addr_s, "0.0.0.0", 7) == 0;
                if (is_zero) {
                    size_t pre = (size_t)(addr_s - line);
                    memcpy(w, line, pre);
                    w += pre;
                    size_t ipl = strlen(fallback);
                    memcpy(w, fallback, ipl);
                    w += ipl;
                    size_t post = (size_t)((line + linelen) - addr_e);
                    memcpy(w, addr_e, post);
                    w += post;
                    replaced = true;
                }
            }
        }

        if (!replaced) {
            memcpy(w, line, linelen);
            w += linelen;
        }

        if (eol) {
            memcpy(w, "\r\n", 2);
            w += 2;
            p = eol + 2;
        } else {
            break;
        }
    }
    *w = '\0';
    return out;
}

static char *sdp_add_ice_lite(const char *sdp)
{
    if (!sdp || strstr(sdp, "a=ice-lite")) {
        return NULL;
    }
    const char *anchor = strstr(sdp, "\r\na=ice-ufrag:");
    size_t len = strlen(sdp);
    if (anchor) {
        const char insert[] = "\r\na=ice-lite";
        size_t prefix = (size_t)(anchor - sdp);
        size_t add = sizeof(insert) - 1;
        char *out = malloc(len + add + 1);
        if (!out) {
            return NULL;
        }
        memcpy(out, sdp, prefix);
        memcpy(out + prefix, insert, add);
        memcpy(out + prefix + add, sdp + prefix, len - prefix + 1);
        return out;
    }
    const char append[] = "\r\na=ice-lite\r\n";
    size_t add = sizeof(append) - 1;
    char *out = malloc(len + add + 1);
    if (!out) {
        return NULL;
    }
    memcpy(out, sdp, len);
    memcpy(out + len, append, add);
    out[len + add] = '\0';
    return out;
}

static char *sdp_ensure_end_of_candidates(const char *sdp)
{
    if (!sdp || strstr(sdp, "a=end-of-candidates")) {
        return NULL;
    }
    size_t len = strlen(sdp);
    // Trim trailing whitespace
    while (len > 0 && isspace((unsigned char)sdp[len-1])) {
        len--;
    }

    const char append[] = "\r\na=end-of-candidates\r\n";
    size_t add = sizeof(append) - 1;
    char *out = malloc(len + add + 1);
    if (!out) {
        return NULL;
    }
    memcpy(out, sdp, len);
    memcpy(out + len, append, add);
    out[len + add] = '\0';
    return out;
}

static void free_answer_locked(void)
{
    if (s_ctx.answer_buf) {
        free(s_ctx.answer_buf);
        s_ctx.answer_buf = NULL;
        s_ctx.answer_len = 0;
    }
}

static int peer_state_cb(esp_peer_state_t state, void *opaque)
{
    (void)opaque;
    if (state == ESP_PEER_STATE_CONNECTED) {
        ESP_LOGI(TAG, "Peer connected");
        s_ctx.connected = true;
    } else if (state == ESP_PEER_STATE_DISCONNECTED || state == ESP_PEER_STATE_CLOSED) {
        ESP_LOGW(TAG, "Peer disconnected");
        s_ctx.connected = false;
    }
    return 0;
}

static int peer_msg_cb(esp_peer_msg_t *msg, void *opaque)
{
    (void)opaque;
    if (!msg || !msg->data || msg->size <= 0) {
        return ESP_PEER_ERR_INVALID_ARG;
    }
    if (msg->type == ESP_PEER_MSG_TYPE_SDP) {
        if (xSemaphoreTake(s_ctx.lock, pdMS_TO_TICKS(50)) == pdTRUE) {
            free_answer_locked();
            s_ctx.answer_buf = (char *)malloc(msg->size + 1);
            if (s_ctx.answer_buf) {
                memcpy(s_ctx.answer_buf, msg->data, msg->size);
                s_ctx.answer_buf[msg->size] = '\0';
                s_ctx.answer_len = msg->size;
            } else {
                ESP_LOGE(TAG, "OOM saving SDP answer");
            }
            bool notify = s_ctx.waiting_answer;
            s_ctx.waiting_answer = false;
            xSemaphoreGive(s_ctx.lock);
            if (notify && s_ctx.answer_buf) {
                xSemaphoreGive(s_ctx.answer_sem);
            }
        }
    } else if (msg->type == ESP_PEER_MSG_TYPE_CANDIDATE) {
        ESP_LOGI(TAG, "peer_msg_cb: received trickle ICE candidate:\n%s", msg->data);
        ESP_LOGI(TAG, "Ignoring trickle ICE candidate (%d bytes)", msg->size);
    } else {
        ESP_LOGI(TAG, "peer_msg_cb: received message of type %d", msg->type);
    }
    return 0;
}

static void peer_loop_task(void *arg)
{
    (void)arg;
    while (1) {
        if (s_ctx.peer) {
            esp_peer_main_loop(s_ctx.peer);
        }
        vTaskDelay(pdMS_TO_TICKS(WEBRTC_LOOP_DELAY_MS));
    }
}

static void delayed_idr_cb(void *arg)
{
    (void)arg;
    encoder_request_idr();
}

static void schedule_initial_idr(void)
{
    encoder_request_idr();
    if (s_ctx.delayed_idr) {
        esp_timer_stop(s_ctx.delayed_idr);
        esp_timer_start_once(s_ctx.delayed_idr, 300000); // 300 ms
    }
}

static esp_err_t webrtc_handle_offer_common(const char *offer, size_t offer_len,
                                            const char *peer_ip_hint, uint32_t timeout_ms,
                                            char **answer_out, size_t *answer_len_out)
{
    if (!offer || offer_len == 0 || !answer_out || !answer_len_out) {
        return ESP_ERR_INVALID_ARG;
    }

    *answer_out = NULL;
    *answer_len_out = 0;

    ESP_RETURN_ON_ERROR(ensure_peer_started(), TAG, "peer");

    int content_len = (int)offer_len;
    int null_terminated_len = content_len + 1;
    char *offer_buf = malloc(null_terminated_len);
    if (!offer_buf) {
        return ESP_ERR_NO_MEM;
    }
    memcpy(offer_buf, offer, content_len);
    offer_buf[content_len] = '\0';

    if (!strstr(offer_buf, "a=candidate:")) {
        ESP_LOGW(TAG, "Offer missing ICE candidates");
        free(offer_buf);
        return ESP_ERR_INVALID_ARG;
    }

    char profile_id[7] = {0};
    const char *fmtp_line_offer = strstr(offer_buf, "a=fmtp:102");
    if (fmtp_line_offer) {
        const char *profile_id_str = strstr(fmtp_line_offer, "profile-level-id=");
        if (profile_id_str) {
            profile_id_str += strlen("profile-level-id=");
            if (sscanf(profile_id_str, "%6s", profile_id) != 1) {
                profile_id[0] = '\0';
            }
        }
    }

    char replace_ip[16] = {0};
    bool hint_valid = false;
    if (peer_ip_hint && peer_ip_hint[0]) {
        hint_valid = strcmp(peer_ip_hint, "0.0.0.0") != 0;
        if (hint_valid) {
            strncpy(replace_ip, peer_ip_hint, sizeof(replace_ip) - 1);
        }
    }
    if (!hint_valid) {
        find_fallback_ip(offer_buf, replace_ip);
    }

    char *filtered_offer = sdp_remove_local_candidates(offer_buf);
    const char *use_sdp = filtered_offer ? filtered_offer : offer_buf;
    size_t use_len = strlen(use_sdp);
    const char *log_ip = replace_ip[0] ? replace_ip : (hint_valid ? peer_ip_hint : "?");
    ESP_LOGI(TAG, "Processing offer from %s", log_ip);

    if (xSemaphoreTake(s_ctx.lock, pdMS_TO_TICKS(2000)) != pdTRUE) {
        if (filtered_offer) {
            free(filtered_offer);
        }
        free(offer_buf);
        return ESP_ERR_TIMEOUT;
    }
    free_answer_locked();
    s_ctx.waiting_answer = true;
    if (s_ctx.answer_sem) {
        xSemaphoreTake(s_ctx.answer_sem, 0);
    }
    xSemaphoreGive(s_ctx.lock);

    esp_peer_msg_t msg = {
        .type = ESP_PEER_MSG_TYPE_SDP,
        .data = (uint8_t *)use_sdp,
        .size = (int)use_len,
    };

    int pret = esp_peer_send_msg(s_ctx.peer, &msg);
    if (filtered_offer) {
        free(filtered_offer);
    }
    
    if (pret != ESP_PEER_ERR_NONE) {
        ESP_LOGE(TAG, "esp_peer_send_msg failed (%d)", pret);
        if (xSemaphoreTake(s_ctx.lock, pdMS_TO_TICKS(200)) == pdTRUE) {
            s_ctx.waiting_answer = false;
            xSemaphoreGive(s_ctx.lock);
        }
        free(offer_buf);
        return ESP_FAIL;
    }

    uint32_t wait_ms = timeout_ms ? timeout_ms : 5000;
    if (xSemaphoreTake(s_ctx.answer_sem, pdMS_TO_TICKS(wait_ms)) != pdTRUE) {
        ESP_LOGE(TAG, "Timed out waiting for SDP answer");
        if (xSemaphoreTake(s_ctx.lock, pdMS_TO_TICKS(200)) == pdTRUE) {
            s_ctx.waiting_answer = false;
            xSemaphoreGive(s_ctx.lock);
        }
        free(offer_buf);
        return ESP_ERR_TIMEOUT;
    }

    if (xSemaphoreTake(s_ctx.lock, pdMS_TO_TICKS(2000)) != pdTRUE) {
        ESP_LOGE(TAG, "Failed to lock state after answer");
        free(offer_buf);
        return ESP_ERR_TIMEOUT;
    }
    char *answer = s_ctx.answer_buf;
    size_t answer_len = s_ctx.answer_len;
    s_ctx.answer_buf = NULL;
    s_ctx.answer_len = 0;
    xSemaphoreGive(s_ctx.lock);

    if (!answer) {
        ESP_LOGE(TAG, "Answer buffer missing");
        free(offer_buf);
        return ESP_FAIL;
    }

    char local_ip[16] = {0};
    if (get_local_ipv4(local_ip)) {
        char *rew = sdp_rewrite_candidates_with_fallback(answer, local_ip);
        if (rew) {
            free(answer);
            answer = rew;
            answer_len = strlen(answer);
        }
    }

    char *lite = sdp_add_ice_lite(answer);
    if (lite) {
        free(answer);
        answer = lite;
        answer_len = strlen(answer);
    }

    char *eoc = sdp_ensure_end_of_candidates(answer);
    if (eoc) {
        free(answer);
        answer = eoc;
        answer_len = strlen(answer);
    }

    char *msid = sdp_replace_line(answer, "a=msid-semantic:", "a=msid-semantic: WMS stream0\r\n");
    if (msid) {
        free(answer);
        answer = msid;
        answer_len = strlen(answer);
    }

    char *fmtp102 = NULL;
    if (profile_id[0] != '\0') {
        char new_fmtp[128];
        snprintf(new_fmtp, sizeof(new_fmtp), "a=fmtp:102 level-asymmetry-allowed=1;packetization-mode=1;profile-level-id=%s\r\n", profile_id);
        fmtp102 = sdp_replace_line(answer, "a=fmtp:102", new_fmtp);
    } else {
        // Fallback to the old hardcoded value if parsing fails
        fmtp102 = sdp_replace_line(answer, "a=fmtp:102", "a=fmtp:102 level-asymmetry-allowed=1;packetization-mode=1;profile-level-id=4d001f\r\n");
    }

    if (fmtp102) {
        free(answer);
        answer = fmtp102;
        answer_len = strlen(answer);
    }

    const char *ssrc_line = strstr(answer, "a=ssrc:");
    if (ssrc_line) {
        const char *colon = strchr(ssrc_line, ':');
        if (colon) {
            colon++;
            const char *end = colon;
            while (*end && *end != ' ' && *end != '\r' && *end != '\n') {
                end++;
            }
            size_t ssrc_len = (size_t)(end - colon);
            if (ssrc_len > 0 && ssrc_len < 32) {
                char ssrc_buf[32];
                memcpy(ssrc_buf, colon, ssrc_len);
                ssrc_buf[ssrc_len] = '\0';

                char insert_line[80];
                int n = snprintf(insert_line, sizeof(insert_line), "a=ssrc:%s msid:stream0 video0\r\n", ssrc_buf);
                if (n > 0 && (size_t)n < sizeof(insert_line)) {
                    char *with_msid = sdp_insert_after(answer, "a=ssrc:", insert_line);
                    if (with_msid) {
                        free(answer);
                        answer = with_msid;
                        answer_len = strlen(answer);
                    }
                }
            }
        }
    }

    char *with_msid_line = sdp_insert_after(answer, "a=sendrecv", "a=msid:stream0 video0\r\n");
    if (with_msid_line) {
        free(answer);
        answer = with_msid_line;
        answer_len = strlen(answer);
    }
    
    free(offer_buf);

    *answer_out = answer;
    *answer_len_out = answer_len;
    return ESP_OK;
}

static esp_err_t ensure_peer_started(void)
{
    if (s_ctx.peer) {
        return ESP_OK;
    }

    esp_peer_default_cfg_t def_cfg = {
        .agent_recv_timeout = 100,
    };

    esp_peer_ice_server_cfg_t stun_server = {
        .stun_url = "stun:stun.l.google.com:19302",
    };

    esp_peer_cfg_t cfg = {
        .server_lists = &stun_server,
        .server_num = 1,
        .role = ESP_PEER_ROLE_CONTROLLED,
        .ice_trans_policy = ESP_PEER_ICE_TRANS_POLICY_ALL,
        .audio_dir = ESP_PEER_MEDIA_DIR_NONE,
        .video_dir = ESP_PEER_MEDIA_DIR_SEND_ONLY,
        .video_info = {
            .codec = ESP_PEER_VIDEO_CODEC_H264,
            .width = 320,
            .height = 240,
            .fps = 30,
        },
        .no_auto_reconnect = true,
        .enable_data_channel = false,
        .manual_ch_create = false,
        .ctx = &s_ctx,
        .on_state = peer_state_cb,
        .on_msg = peer_msg_cb,
        .extra_cfg = &def_cfg,
        .extra_size = sizeof(def_cfg),
    };

    const esp_peer_ops_t *ops = esp_peer_get_default_impl();
    if (!ops) {
        ESP_LOGE(TAG, "esp_peer_get_default_impl failed");
        return ESP_FAIL;
    }

    ESP_RETURN_ON_ERROR(esp_peer_pre_generate_cert(), TAG, "cert");

    esp_peer_handle_t handle = NULL;
    int ret = esp_peer_open(&cfg, ops, &handle);
    if (ret != ESP_PEER_ERR_NONE) {
        ESP_LOGE(TAG, "esp_peer_open failed (%d)", ret);
        return ESP_FAIL;
    }

    s_ctx.peer = handle;
    if (!s_ctx.answer_sem) {
        s_ctx.answer_sem = xSemaphoreCreateBinary();
    }
    if (!s_ctx.lock) {
        s_ctx.lock = xSemaphoreCreateMutex();
    }
    if (!s_ctx.answer_sem || !s_ctx.lock) {
        ESP_LOGE(TAG, "Failed to create synchronization primitives");
        return ESP_ERR_NO_MEM;
    }
    if (s_ctx.answer_sem) {
        xSemaphoreTake(s_ctx.answer_sem, 0);
    }
    if (!s_ctx.delayed_idr) {
        esp_timer_create_args_t tcfg = {
            .callback = delayed_idr_cb,
            .arg = NULL,
            .name = "webrtc_idr",
        };
        if (esp_timer_create(&tcfg, &s_ctx.delayed_idr) != ESP_OK) {
            ESP_LOGW(TAG, "Failed to create delayed IDR timer");
        }
    }
    s_ctx.connected = false;

    if (s_peer_task == NULL) {
        if (xTaskCreatePinnedToCore(peer_loop_task, "webrtc_peer", WEBRTC_TASK_STACK, 
                                    NULL, WEBRTC_TASK_PRIORITY, &s_peer_task, tskNO_AFFINITY) != pdPASS) {
            ESP_LOGE(TAG, "Failed to create peer loop task");
            return ESP_FAIL;
        }
    }

    ret = esp_peer_new_connection(s_ctx.peer);
    if (ret != ESP_PEER_ERR_NONE) {
        ESP_LOGE(TAG, "esp_peer_new_connection failed (%d)", ret);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "WebRTC peer created");
    return ESP_OK;
}

esp_err_t webrtc_init(void)
{
    return ensure_peer_started();
}

esp_err_t webrtc_set_sps_pps(const uint8_t *sps, size_t sps_len,
                             const uint8_t *pps, size_t pps_len)
{
    ESP_LOGI(TAG, "SPS/PPS cached: %u / %u", (unsigned)sps_len, (unsigned)pps_len);
    (void)sps;
    (void)sps_len;
    (void)pps;
    (void)pps_len;
    return ESP_OK;
}

esp_err_t webrtc_accept_offer_sync(const char *offer, int offer_len,
                                   char **answer_out, size_t *answer_len_out,
                                   uint32_t timeout_ms)
{
    if (!offer || offer_len <= 0 || !answer_out || !answer_len_out) {
        return ESP_ERR_INVALID_ARG;
    }
    return webrtc_handle_offer_common(offer, (size_t)offer_len, NULL,
                                      timeout_ms, answer_out, answer_len_out);
}

void webrtc_mark_answer_sent(bool delivered)
{
    if (delivered) {
        schedule_initial_idr();
    }
}

esp_err_t webrtc_send_h264_au(const uint8_t *au, size_t len, bool keyframe, uint32_t ts90k)
{
    (void)keyframe;
    if (!s_ctx.peer || !s_ctx.connected) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_peer_video_frame_t frame = {
        .pts = ts90k,
        .data = (uint8_t *)au,
        .size = (int)len,
    };
    int ret = esp_peer_send_video(s_ctx.peer, &frame);
    if (ret == ESP_PEER_ERR_NONE) {
        return ESP_OK;
    } else if (ret == ESP_PEER_ERR_WOULD_BLOCK) {
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGE(TAG, "esp_peer_send_video failed (%d)", ret);
    return ESP_FAIL;
}

esp_err_t webrtc_http_offer(struct httpd_req *r)
{
    int len = r->content_len;
    if (len <= 0 || len > 16 * 1024) {
        return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "bad sdp");
    }

    char *offer = malloc(len);
    if (!offer) {
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "oom");
    }

    int got = httpd_req_recv(r, offer, len);
    if (got <= 0) {
        free(offer);
        return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "recv");
    }

    char peer_ip[16] = {0};
    bool got_ip = http_peer_ipv4(r, peer_ip);

    char *answer = NULL;
    size_t answer_len = 0;
    esp_err_t err = webrtc_handle_offer_common(offer, (size_t)got,
                                               got_ip ? peer_ip : NULL,
                                               5000, &answer, &answer_len);
    free(offer);

    if (err != ESP_OK) {
        if (err == ESP_ERR_INVALID_ARG) {
            return httpd_resp_send_err(r, 488, "invalid offer");
        } else if (err == ESP_ERR_TIMEOUT) {
            return httpd_resp_send_err(r, HTTPD_408_REQ_TIMEOUT, "timeout");
        } else if (err == ESP_ERR_NO_MEM) {
            return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "oom");
        }
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "peer");
    }

    httpd_resp_set_type(r, "application/sdp");
    esp_err_t rc = httpd_resp_send(r, answer, answer_len);
    webrtc_mark_answer_sent(rc == ESP_OK);
    free(answer);
    return rc;
}