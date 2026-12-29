// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

// Private wire format shared by the camera and the USB/LOCAL readers.
// One user_data_unregistered message immediately before the first IDR slice.
namespace cb_h264 {
constexpr uint8_t uuid[] = {0xa7,0x13,0x71,0xc0,0x54,0x13,0x48,0xfe,
                            0xab,0x41,0x43,0x42,0x53,0x45,0x49,0x01};
struct Metadata {
    uint64_t sequence, timestamp_ns;
    uint32_t width, height, left_us, right_us;
};

// The first byte of an Annex B start code, or n if none remains.
inline size_t start(const uint8_t *p, size_t n, size_t pos) {
    for (; pos + 2 < n; ++pos) {
        if (!p[pos] && !p[pos+1] && p[pos+2] == 1)
            return pos && !p[pos-1] ? pos-1 : pos;
    }
    return n;
}
inline size_t nal_header(const uint8_t *p, size_t pos) {
    return pos + (p[pos+2] == 1 ? 3 : 4);
}
inline bool prefix(const uint8_t *p, size_t n, const Metadata &m,
                   std::vector<uint8_t> &header, size_t &body) {
    bool sps=false, pps=false;
    if (!p || n<5) return false;
    body = start(p,n,0);
    while (body<n) {
        size_t h=nal_header(p, body);
        if (h+1>=n) return false;
        const auto type=p[h]&31;
        if (type==5) break;
        if (type==7) sps=true;
        if (type==8) pps=true;
        body=start(p,n,h+1);
    }
    if (!sps || !pps || body==n) return false;
    header.assign(p,p+body);
    header.insert(header.end(),{0,0,0,1,6,5,48});
    header.insert(header.end(),uuid,uuid+sizeof(uuid));
    unsigned zeros=0;
    auto write=[&](auto value) {
        for (size_t i=0; i<sizeof(value); ++i,value>>=8) {
            const auto b=static_cast<uint8_t>(value);
            if (zeros==2 && b<=3) {
                header.push_back(3);
                zeros=0;
            }
            header.push_back(b);
            zeros=b?0:zeros+1;
        }
    };
    write(m.sequence); write(m.timestamp_ns); write(m.width); write(m.height);
    write(m.left_us); write(m.right_us);
    header.push_back(0x80);
    return true;
}

inline bool parse(const uint8_t *p, size_t n, Metadata &m) {
    if (!p || n<5) return false;
    bool sps=false,pps=false,found=false;
    for (size_t pos=start(p,n,0);pos<n;) {
        const size_t h=nal_header(p,pos);
        if (h+1>=n || (p[h]&128)) return false;
        const auto type=p[h]&31;
        if (type==5) return sps && pps && found;
        if (type==7) sps=true;
        if (type==8) pps=true;
        if (type==1) return false;
        pos=start(p,n,h+1);
        const uint8_t *s=p+h+1;
        if (type!=6 || pos-h-1<51 || s[0]!=5 || s[1]!=48 ||
            std::memcmp(s+2,uuid,sizeof(uuid))) continue;
        if (found) return false;
        uint8_t raw[32];
        unsigned zeros=0; size_t used=0;
        for (s+=18; s<p+pos && used<sizeof(raw); ++s) {
            if (zeros==2 && *s==3) {
                if (++s>=p+pos || *s>3) return false;
                zeros=0;
            }
            raw[used++]=*s;
            zeros=*s?0:zeros+1;
        }
        if (used!=sizeof(raw) || s>=p+pos || *s!=0x80) return false;
        const auto *src=raw;
        auto read=[&](auto &v) {
            v=0;
            for(size_t i=0;i<sizeof(v);++i) v|=uint64_t(*src++)<<(8*i);
        };
        read(m.sequence); read(m.timestamp_ns); read(m.width); read(m.height);
        read(m.left_us); read(m.right_us);
        found=m.sequence && m.width && m.height;
    }
    return false;
}
} // namespace cb_h264
