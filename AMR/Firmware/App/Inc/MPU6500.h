#ifndef IMU_DRIVER_H
#define IMU_DRIVER_H
#include "sensors.h"

typedef struct {
    volatile uint32_t due;
    uint32_t started, completed, fresh, duplicate;
    volatile uint32_t missed_due;
    uint32_t busy;
    uint32_t errors, nack, bus_error, arbitration_lost, timeouts;
    uint32_t recoveries, recovery_failures, identity_failures, readback_failures;
    uint32_t last_error, max_start_delay_us, max_transfer_us;
    volatile uint8_t state;
    uint8_t address, who_am_i, retry_count;
} IMU_DriverCounters;

void IMU_DriverInit(void);
void IMU_DriverService(void);
int IMU_DriverPending(void);
void IMU_DriverTickISR(void);
void IMU_DriverRxISR(void);
void IMU_DriverTxISR(void);
void IMU_DriverErrorISR(void);
void IMU_DriverZero(void);
void IMU_DriverCalibrate(void);
void IMU_DriverRetry(void);
const IMU_Math *IMU_DriverSnapshot(void);
const IMU_DriverCounters *IMU_DriverStats(void);
#endif
