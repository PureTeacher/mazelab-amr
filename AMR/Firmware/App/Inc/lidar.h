#ifndef LIDAR_LINK_H
#define LIDAR_LINK_H
#include "sensors.h"
extern LidarParser g_lidar;
typedef enum {
    LIDAR_FAULT_NONE, LIDAR_FAULT_UART, LIDAR_FAULT_TX_START,
    LIDAR_FAULT_RX_START, LIDAR_FAULT_HEALTH_TIMEOUT, LIDAR_FAULT_HEALTH_FRAME,
    LIDAR_FAULT_HEALTH_STATUS, LIDAR_FAULT_SCAN_START_TIMEOUT,
    LIDAR_FAULT_STREAM_TIMEOUT, LIDAR_FAULT_STREAM_GAP, LIDAR_FAULT_REINIT
} LidarFaultReason;

/* Local SWD diagnostics. The Bluetooth wire format is independent of this. */
typedef struct {
    uint32_t health_request_ms, health_finish_ms;
    uint32_t health_tx_complete, health_rx_bytes;
    uint32_t failure_state, fault_reason;
} LidarLinkDiagnostics;
extern volatile LidarLinkDiagnostics g_lidar_link_diag;

void LidarLink_Init(void);
void LidarLink_Service(void);
void LidarLink_HalfISR(uint32_t half);
void LidarLink_RxISR(void);
void LidarLink_ErrorISR(void);
void LidarLink_Retry(void);
uint32_t LidarLink_State(void);
#endif
