#ifndef WEEK3_PROTOCOL_H
#define WEEK3_PROTOCOL_H
#include <stdint.h>
#define PROTO_MAX_PAYLOAD 768U
#define PROTO_MAX_FRAME (PROTO_MAX_PAYLOAD+16U)
#define MSG_SCAN 1U
#define MSG_IMU 2U
#define MSG_STATUS 3U
#define MSG_ENCODER 4U
#define MSG_BOOT 5U
#define MSG_CONTROL 6U
#define MSG_HELLO 0x80U
#define MSG_ACK 0x81U
#define MSG_ZERO 0x82U
#define MSG_CALIBRATE 0x83U
#define MSG_RETRY 0x84U
#define MSG_ARM_NAV 0x86U
typedef struct {
    uint8_t bytes[PROTO_MAX_FRAME];
    uint16_t used;
    uint32_t frames, crc_errors, format_errors, discarded;
} ProtocolParser;
typedef struct {
    uint8_t type;
    uint16_t sequence, flags, length;
    uint32_t timestamp_ms;
    const uint8_t *payload;
} ProtocolFrame;
typedef void (*ProtocolReceiver)(const ProtocolFrame *frame, void *context);
uint16_t Protocol_CRC(const uint8_t *data, uint16_t size);
uint16_t Protocol_Encode(uint8_t *out, uint8_t type, uint16_t seq,
    uint32_t ms, uint16_t flags, const uint8_t *payload, uint16_t size);
void Protocol_Init(ProtocolParser *parser);
void Protocol_Feed(ProtocolParser *parser, const uint8_t *data, uint16_t size,
    ProtocolReceiver receive, void *context);
void Put16(uint8_t *p,uint16_t v);
void Put32(uint8_t *p,uint32_t v);
uint16_t Get16(const uint8_t *p);
uint32_t Get32(const uint8_t *p);
#endif
