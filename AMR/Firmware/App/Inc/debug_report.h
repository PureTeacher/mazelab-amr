#ifndef WEEK3_DIAGNOSTICS_H
#define WEEK3_DIAGNOSTICS_H
#include <stdint.h>
typedef struct {
 uint32_t fw_version,uptime_ms,fatal_code;
 uint32_t lidar_state,lidar_bytes,lidar_ht,lidar_tc,lidar_overwrite,lidar_ambiguous;
 uint32_t lidar_copy_max_us,lidar_parse_max_us,lidar_half_min_us,lidar_half_max_us;
 uint32_t lidar_restarts,lidar_faults,lidar_health,lidar_uart_ore,lidar_uart_fe,lidar_uart_ne,lidar_uart_pe;
 uint32_t lidar_dma_te,lidar_dma_dme,lidar_dma_fe;
 uint32_t bt_tx_started,bt_dma_done,bt_uart_done,bt_tx_bytes,bt_tx_error,bt_tx_timeout,bt_queue_drop;
 uint32_t bt_uart_ore,bt_uart_fe,bt_uart_ne,bt_uart_pe,bt_dma_te,bt_dma_dme,bt_dma_fe;
 uint32_t bt_rx_bytes,bt_rx_overflow,bt_rx_crc,bt_rx_format,bt_bad_command,bt_last_ack_ms,bt_pc_frames,bt_pc_crc,bt_pc_last_seq;
 uint32_t bt_restarts,bt_faults,bt_link_ok,scan_coalesced,tx_queue_peak,session,error_flags;
 uint32_t lidar_bytes_per_s,bt_bytes_per_s,imu_reads_per_s,imu_fresh_per_s,loop_max_us;
} Diagnostics;
extern volatile Diagnostics g_diag;
void Diagnostics_Init(void);
void Diagnostics_Service(uint32_t imu_reads,uint32_t imu_fresh);
#endif
