#ifndef DMA_GUARD_H
#define DMA_GUARD_H
#include <stdint.h>
int DmaGuard_Safe(uint32_t half,uint32_t ndtr,uint32_t age_us);
int DmaGuard_Unchanged(uint32_t before,uint32_t after,uint32_t half,uint32_t ndtr,uint32_t elapsed_us);
#endif
