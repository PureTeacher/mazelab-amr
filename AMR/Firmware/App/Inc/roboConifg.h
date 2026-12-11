#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

#define APP_FW_VERSION          0x00030001U
#define APP_SYSCLK_HZ           84000000U
#define APP_TIMER_HZ            84000000U
#define LIDAR_DMA_SIZE          2048U
#define LIDAR_HALF_SIZE         (LIDAR_DMA_SIZE / 2U)
#define SCAN_BINS               180U
#define LIDAR_BAUD              460800U
#define BT_BAUD                 115200U
#define IMU_HZ                  100U
#define APP_IMU_INTERNAL_HZ     200U
#define APP_IMU_ADDRESS_LOW     0x68U
#define APP_IMU_ADDRESS_HIGH    0x69U
#define APP_IMU_WHO_MPU6050     0x68U
#define APP_IMU_WHO_MPU6500     0x70U
#define I2C_HZ                  400000U
#define APP_LIDAR_MIN_MM        50U
#define APP_LIDAR_MAX_MM        12000U
#define APP_LIDAR_MIN_QUALITY   1U
#define APP_LIDAR_RX_TIMEOUT_US 500000U
#define APP_LIDAR_POWER_WAIT_MS 1000U
#define APP_LIDAR_STOP_WAIT_MS   200U
#define APP_LIDAR_HEALTH_TIMEOUT_MS 3000U
#define APP_LIDAR_STARTUP_MS    5000U
/* Bench commissioning: one attempt, then explicit human-reviewed retry only. */
#define APP_LIDAR_AUTO_RETRIES  0U
#define APP_LIDAR_HALF_SAFE_US  ((LIDAR_HALF_SIZE * 10000000UL / LIDAR_BAUD) - 200U)
#define APP_BT_SCAN_INTERVAL_MS 200U
#define APP_BT_IMU_INTERVAL_MS  50U
#define APP_BT_ENCODER_INTERVAL_MS 100U
#define APP_BT_CONTROL_INTERVAL_MS 50U
#define APP_BT_BOOT_INTERVAL_MS 1000U
#define APP_BT_STATUS_INTERVAL_MS 1000U
#define APP_BT_ACK_TIMEOUT_MS   3000U
#define APP_BT_TX_TIMEOUT_MS    200U
#define APP_BT_STARTUP_MS       300U
/* 8N1: scan 5 Hz + IMU 20 Hz + encoder 10 Hz + control 20 Hz
   + STATUS and BOOT 1 Hz = 6204 B/s.
   Acquisition remains 100 Hz. Keep at least 40% UART headroom. */
#define APP_BT_BUDGET_BPS (((28UL + 2UL * SCAN_BINS) * 1000UL / APP_BT_SCAN_INTERVAL_MS) + \
                         (40UL * 1000UL / APP_BT_IMU_INTERVAL_MS) + \
                         (76UL * 1000UL / APP_BT_ENCODER_INTERVAL_MS) + \
                         (80UL * 1000UL / APP_BT_STATUS_INTERVAL_MS) + \
                         (128UL * 1000UL / APP_BT_CONTROL_INTERVAL_MS) + \
                         (64UL * 1000UL / APP_BT_BOOT_INTERVAL_MS))
#if APP_BT_BUDGET_BPS * 10UL > BT_BAUD * 6UL / 10UL
#error "Telemetry exceeds the 60 percent UART budget. Revisit scan bins/rates."
#endif
#define APP_IMU_AXIS_X          0
#define APP_IMU_AXIS_Y          1
#define APP_IMU_AXIS_Z          2
#define APP_IMU_SIGN_X          1
#define APP_IMU_SIGN_Y          1
#define APP_IMU_SIGN_Z          1
#define APP_IMU_CAL_SAMPLES     300U
#define APP_IMU_CAL_GYRO_MAX_DPS 8.0f
#define APP_IMU_CAL_GYRO_VAR_MAX 0.25f
#define APP_IMU_CAL_ACCEL_MIN_G2 0.81f
#define APP_IMU_CAL_ACCEL_MAX_G2 1.21f
#define APP_IMU_MAX_GAP_US      50000U
#define APP_IMU_STALE_US        50000U
#define APP_IMU_TIMEOUT_US      5000U
#define APP_IMU_STARTUP_US      100000U

#if LIDAR_DMA_SIZE != (2U * LIDAR_HALF_SIZE)
#error "LiDAR DMA buffer must contain two equal halves."
#endif
#if LIDAR_DMA_SIZE > 65534U || LIDAR_HALF_SIZE < 64U
#error "LiDAR DMA size outside supported HAL/batch bounds."
#endif
#if SCAN_BINS != 180U && SCAN_BINS != 360U
#error "Protocol V1 supports 180 or 360 scan bins; recalculate bandwidth after changes."
#endif
#if APP_IMU_INTERNAL_HZ == 0 || 1000U % APP_IMU_INTERNAL_HZ != 0 || APP_IMU_INTERNAL_HZ < IMU_HZ
#error "IMU internal ODR must divide 1000 Hz and be at least the host rate."
#endif
#if IMU_HZ == 0 || (10000U % IMU_HZ) != 0
#error "IMU_HZ must divide the TIM6 10 kHz counter clock."
#endif
#endif
