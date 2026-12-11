#include "encoder_telemetry.h"
#include "bt_protocol.h"
uint16_t EncoderTelemetry_Pack(uint8_t *out,uint16_t capacity,const EncoderTelemetry *d)
{
 uint32_t values[15];unsigned i;
 if(!out || !d || capacity<ENCODER_PAYLOAD_BYTES)return 0;
 values[0]=d->session;values[1]=d->fw_version;values[2]=d->samples;
 values[3]=(uint32_t)d->left_total;values[4]=(uint32_t)d->right_total;
 values[5]=(uint32_t)d->left_delta;values[6]=(uint32_t)d->right_delta;
 values[7]=d->motor_active;values[8]=d->outputs_idle;values[9]=d->nav_inhibited;
 values[10]=d->stops;values[11]=d->epoch;
 values[12]=d->uid0;values[13]=d->uid1;values[14]=d->uid2;
 for(i=0;i<15;i++)Put32(out+4U*i,values[i]);
 return ENCODER_PAYLOAD_BYTES;
}
