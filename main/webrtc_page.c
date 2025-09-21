#include "esp_http_server.h"
#include <string.h>

static const char PAGE[] =
"<!doctype html><meta name=viewport content=\"width=device-width,initial-scale=1\">"
"<body style='margin:0;background:#000;display:flex;align-items:center;justify-content:center;height:100vh'>"
"<video id=v playsinline autoplay muted style='max-width:100%;max-height:100%;background:#000'></video>"
"<button id=go style='position:fixed;bottom:24px;left:50%;transform:translateX(-50%);padding:12px 18px;font-size:16px'>Start stream</button>"
"<script>"
"const v=document.getElementById('v'),btn=document.getElementById('go');"
"btn.onclick=async()=>{btn.disabled=true;try{"
"const pc=new RTCPeerConnection({iceServers:[{urls:'stun:stun.l.google.com:19302'}]});"
"const tx=pc.addTransceiver('video',{direction:'recvonly'});"
"if(tx.setCodecPreferences){const caps=RTCRtpReceiver.getCapabilities('video');"
"const h264=caps.codecs.filter(c=>c.mimeType==='video/H264'&&/(^|;)packetization-mode=1(;$|)/.test(c.sdpFmtpLine||''));"
"if(h264.length)tx.setCodecPreferences(h264);}"
"pc.ontrack=e=>{v.srcObject=e.streams[0];v.play().catch(()=>{});};"
"const waitIce=()=>new Promise(res=>{if(pc.iceGatheringState==='complete')return res();let done=false;const finish=()=>{if(done)return;done=true;res();};const chk=()=>{if(pc.iceGatheringState==='complete'){pc.removeEventListener('icegatheringstatechange',chk);finish();}};pc.addEventListener('icegatheringstatechange',chk);pc.addEventListener('icecandidate',e=>{if(!e.candidate)finish();},{once:true});});"
"const offer=await pc.createOffer({offerToReceiveVideo:true});await pc.setLocalDescription(offer);"
"await waitIce();"
"const fullOffer=pc.localDescription;"
"const res=await fetch('/webrtc/offer',{method:'POST',headers:{'content-type':'application/sdp'},body:fullOffer.sdp});"
"const ans=await res.text();await pc.setRemoteDescription({type:'answer',sdp:ans});"
"}catch(e){alert('Failed:'+e);btn.disabled=false;}};"
"</script>";

static esp_err_t root_get(httpd_req_t *r){
    httpd_resp_set_type(r,"text/html");
    return httpd_resp_send(r, PAGE, strlen(PAGE));
}

void register_root_page(httpd_handle_t s){
    httpd_uri_t root = {.uri="/", .method=HTTP_GET, .handler=root_get, .user_ctx=NULL};
    httpd_register_uri_handler(s, &root);
}
