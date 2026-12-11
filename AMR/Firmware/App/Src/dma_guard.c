#include "dma_guard.h"
#include "roboConifg.h"
/* Conservative 460800/10 wire-rate bound for a 1024 byte half. */
int DmaGuard_Safe(uint32_t half,uint32_t ndtr,uint32_t age_us) {
 if(half>1U || ndtr==0U || ndtr>LIDAR_DMA_SIZE || age_us>=APP_LIDAR_HALF_SAFE_US) return 0;
 return half != (ndtr>LIDAR_HALF_SIZE?0U:1U);
}
int DmaGuard_Unchanged(uint32_t before,uint32_t after,uint32_t half,uint32_t ndtr,uint32_t elapsed_us) {
 return before==after && DmaGuard_Safe(half,ndtr,elapsed_us);
}
