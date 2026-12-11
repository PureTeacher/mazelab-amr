#ifndef TELEMETRY_SCHEDULE_H
#define TELEMETRY_SCHEDULE_H
#include <stdint.h>
/* Periods and elapsed age must be less than one uint32 wrap. At an already
   due deadline yield one RTOS tick rather than spin while DMA owns a slot. */
static inline uint32_t Telemetry_Wait(uint32_t now,uint32_t then,uint32_t period,uint32_t cap)
{
 uint32_t age=now-then,left;
 if(age>=period)return 1U;
 left=period-age;
 return left<cap?left:cap;
}
#endif
