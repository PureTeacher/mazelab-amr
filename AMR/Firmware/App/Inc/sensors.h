#ifndef SENSORS_H
#define SENSORS_H
#include <stdint.h>
#include "roboConifg.h"

#define SENSOR_SCAN_BINS SCAN_BINS
typedef struct {
    uint16_t distance_mm[SENSOR_SCAN_BINS];
    uint16_t scan_id, valid_bins, duration_ms;
    uint32_t generation, timestamp_us;
} ScanSnapshot;

typedef struct {
    ScanSnapshot latest;
    uint16_t working_mm[SENSOR_SCAN_BINS];
    uint8_t candidate[15];
    uint8_t count, descriptor_pos, waiting_descriptor, locked, have_scan;
    uint16_t working_valid, previous_angle;
    uint32_t scan_start_us, generation;
    uint32_t bytes, descriptors, raw_points, valid_points, filtered_points;
    uint32_t resync_bytes, sync_losses, scan_starts, partial_scans;
} LidarParser;

void Lidar_Init(LidarParser *p);
void Lidar_BeginScan(LidarParser *p);
void Lidar_ResetStream(LidarParser *p);
void Lidar_Feed(LidarParser *p, const uint8_t *data, uint32_t len, uint32_t now_us);

#define IMU_STATUS_CALIBRATING 0x0002U
#define IMU_STATUS_CALIBRATED  0x0001U
#define IMU_STATUS_STALE       0x0004U
#define IMU_STATUS_TILTED      0x0008U
#define IMU_STATUS_GAP         0x0010U
#define IMU_STATUS_SATURATED   0x0020U
#define IMU_STATUS_FAULT       0x0040U

typedef struct {
    int16_t accel_mg[3], gyro_dps10[3];
    int32_t heading_mdeg;
    uint32_t sample_seq, timestamp_us;
    uint16_t status, cal_count;
    float accel_g[3], gyro_dps[3], bias_dps[3];
    float cal_mean[3], cal_m2[3], heading_deg, previous_rate;
    uint32_t fresh_samples, duplicates, motion_resets, gaps;
    uint8_t calibrated, have_sample, integrate_ready;
} IMU_Math;

void IMU_MathInit(IMU_Math *m);
void IMU_MathFeed(IMU_Math *m, const uint8_t data[15], uint32_t now_us);
void IMU_MathGap(IMU_Math *m);
void IMU_MathCalibrate(IMU_Math *m);
void IMU_MathZero(IMU_Math *m);
uint16_t IMU_MathStatus(const IMU_Math *m, uint32_t now_us);
#endif
