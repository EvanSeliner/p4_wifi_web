#pragma once
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

// Init the PeerConnection + H.264 track
esp_err_t webrtc_init(void);

// HTTP handler for /webrtc/offer (browser posts SDP offer, device returns answer)
struct httpd_req;
esp_err_t webrtc_http_offer(struct httpd_req *r);

// Synchronous SDP offer handling (caller frees answer with free()).
esp_err_t webrtc_accept_offer_sync(const char *offer, int offer_len,
                                   char **answer_out, size_t *answer_len_out,
                                   uint32_t timeout_ms);

// Notify shim when SDP answer was delivered to client.
void webrtc_mark_answer_sent(bool delivered);

// Feed one Annex-B access unit (one frame or aggregation of NALs) into WebRTC.
// ts90k = RTP timestamp in 90 kHz clock.
esp_err_t webrtc_send_h264_au(const uint8_t *au, size_t len, bool keyframe, uint32_t ts90k);

// Provide SPS/PPS to the track (call once you’ve parsed them from your stream)
esp_err_t webrtc_set_sps_pps(const uint8_t *sps, size_t sps_len,
                             const uint8_t *pps, size_t pps_len);

// Called by RTCP PLI to force a keyframe on encoder (you implement this)
void encoder_request_idr(void);

// Helpers you likely already have; stub here if not.
bool h264_find_sps_pps_from_au(const uint8_t *annexb, size_t len,
                               const uint8_t **sps, size_t *sps_len,
                               const uint8_t **pps, size_t *pps_len);
