#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

// Find startcode (00 00 01 or 00 00 00 01)
static const uint8_t* sc_find(const uint8_t* p, const uint8_t* end){
    for (; p+3 <= end; ++p){
        if (p+4 <= end && p[0]==0 && p[1]==0 && p[2]==0 && p[3]==1) return p+4;
        if (p[0]==0 && p[1]==0 && p[2]==1) return p+3;
    }
    return NULL;
}

static void next_nal(const uint8_t **p, const uint8_t *end, const uint8_t **nstart, const uint8_t **nend){
    const uint8_t* s = sc_find(*p, end);
    if (!s){ *nstart=*nend=NULL; return; }
    const uint8_t* e = sc_find(s, end);
    if (!e) e = end;
    *nstart = s; *nend = e; *p = e;
}

bool h264_find_sps_pps_from_au(const uint8_t *annexb, size_t len,
                               const uint8_t **sps, size_t *sps_len,
                               const uint8_t **pps, size_t *pps_len)
{
    const uint8_t *p = annexb, *end = annexb + len;
    const uint8_t *ns,*ne;
    *sps = *pps = NULL; *sps_len = *pps_len = 0;
    while (p < end){
        next_nal(&p, end, &ns, &ne);
        if (!ns) break;
        if (ne-ns < 1) continue;
        uint8_t nal_type = ns[0] & 0x1F;
        if (nal_type == 7 && !*sps){ *sps = ns; *sps_len = (size_t)(ne-ns); }
        if (nal_type == 8 && !*pps){ *pps = ns; *pps_len = (size_t)(ne-ns); }
        if (*sps && *pps) return true;
    }
    return false;
}
