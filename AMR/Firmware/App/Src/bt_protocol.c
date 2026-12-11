#include "bt_protocol.h"
#include <string.h>
void Put16(uint8_t *p,uint16_t v) { p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8); }
void Put32(uint8_t *p,uint32_t v) { Put16(p,(uint16_t)v);Put16(p+2,(uint16_t)(v>>16)); }
uint16_t Get16(const uint8_t *p) { return (uint16_t)(p[0]|((uint16_t)p[1]<<8)); }
uint32_t Get32(const uint8_t *p) { return Get16(p)|((uint32_t)Get16(p+2)<<16); }
uint16_t Protocol_CRC(const uint8_t *p,uint16_t n) {
    uint16_t crc=0xffffU;uint16_t i;uint8_t bit;
    for(i=0;i<n;i++) { crc^=(uint16_t)p[i]<<8;
        for(bit=0;bit<8;bit++) crc=(uint16_t)((crc&0x8000U)?(crc<<1)^0x1021U:crc<<1);
    }return crc;
}
uint16_t Protocol_Encode(uint8_t *out,uint8_t type,uint16_t seq,uint32_t ms,
    uint16_t flags,const uint8_t *payload,uint16_t n) {
    if(n>PROTO_MAX_PAYLOAD || (n && !payload)) return 0;
    out[0]=0xa5;out[1]=0x5a;out[2]=1;out[3]=type;Put16(out+4,n);
    Put16(out+6,seq);Put32(out+8,ms);Put16(out+12,flags);
    if(n) memcpy(out+14,payload,n);
    Put16(out+14+n,Protocol_CRC(out+2,(uint16_t)(12+n)));
    return (uint16_t)(n+16);
}
void Protocol_Init(ProtocolParser *p) { memset(p,0,sizeof(*p)); }
static void Remove(ProtocolParser *p,uint16_t n) {
    p->used=(uint16_t)(p->used-n);if(p->used) memmove(p->bytes,p->bytes+n,p->used);
}
void Protocol_Feed(ProtocolParser *p,const uint8_t *data,uint16_t size,
    ProtocolReceiver receive,void *ctx) {
    uint16_t i,n,total;ProtocolFrame f;
    for(i=0;i<size;i++) {
        if(p->used==PROTO_MAX_FRAME) {Remove(p,1);p->format_errors++;}
        p->bytes[p->used++]=data[i];
        for(;;) {
            if(p->used<2) break;
            if(p->bytes[0]!=0xa5 || p->bytes[1]!=0x5a) {Remove(p,1);p->discarded++;continue;}
            if(p->used<6) break;
            n=Get16(p->bytes+4);
            if(p->bytes[2]!=1 || n>PROTO_MAX_PAYLOAD) {Remove(p,1);p->format_errors++;continue;}
            total=(uint16_t)(n+16);if(p->used<total) break;
            if(Protocol_CRC(p->bytes+2,(uint16_t)(12+n))!=Get16(p->bytes+14+n)) {
                p->crc_errors++;Remove(p,1);continue;
            }
            f.type=p->bytes[3];f.sequence=Get16(p->bytes+6);f.timestamp_ms=Get32(p->bytes+8);
            f.flags=Get16(p->bytes+12);f.length=n;f.payload=p->bytes+14;
            p->frames++;if(receive) receive(&f,ctx);Remove(p,total);
        }
    }
}
