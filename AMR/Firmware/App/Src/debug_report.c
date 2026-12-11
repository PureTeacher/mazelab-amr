#include "debug_report.h"
#include "board.h"
#include "roboConifg.h"
#include <string.h>
volatile Diagnostics g_diag;
static uint32_t last_ms,last_lidar,last_bt,last_imu,last_fresh;
void Diagnostics_Init(void) {
 memset((void*)&g_diag,0,sizeof(g_diag));g_diag.fw_version=APP_FW_VERSION;
 g_diag.lidar_half_min_us=0xffffffffU;last_ms=HAL_GetTick();
 last_lidar=last_bt=last_imu=last_fresh=0;
}
void Diagnostics_Service(uint32_t reads,uint32_t fresh) {
 uint32_t now=HAL_GetTick(),dt=now-last_ms;g_diag.uptime_ms=now;
 if(dt>=1000U) {
  g_diag.lidar_bytes_per_s=(uint32_t)(((uint64_t)(g_diag.lidar_bytes-last_lidar)*1000U)/dt);
  g_diag.bt_bytes_per_s=(uint32_t)(((uint64_t)(g_diag.bt_tx_bytes-last_bt)*1000U)/dt);
  g_diag.imu_reads_per_s=(uint32_t)(((uint64_t)(reads-last_imu)*1000U)/dt);
  g_diag.imu_fresh_per_s=(uint32_t)(((uint64_t)(fresh-last_fresh)*1000U)/dt);
  last_ms=now;last_lidar=g_diag.lidar_bytes;last_bt=g_diag.bt_tx_bytes;last_imu=reads;last_fresh=fresh;
 }
}
