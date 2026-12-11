#ifndef ENCODER_TELEMETRY_H
#define ENCODER_TELEMETRY_H
#include <stdint.h>
#define ENCODER_PAYLOAD_BYTES 60U
typedef struct {
 uint32_t session,fw_version,samples;
 int32_t left_total,right_total,left_delta,right_delta;
 uint32_t motor_active,outputs_idle,nav_inhibited,stops,epoch;
 uint32_t uid0,uid1,uid2;
} EncoderTelemetry;
uint16_t EncoderTelemetry_Pack(uint8_t *out,uint16_t capacity,const EncoderTelemetry *data);
#endif
