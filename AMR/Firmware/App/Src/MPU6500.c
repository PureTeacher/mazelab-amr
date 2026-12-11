#include "MPU6500.h"
#include "board.h"
#include "roboConifg.h"
#include <string.h>

enum {
    IMU_BOOT_WAIT, IMU_PROBE, IMU_RESET_WRITE, IMU_RESET_WAIT,
    IMU_CONFIG_WRITE, IMU_CONFIG_VERIFY, IMU_SETTLE, IMU_READY,
    IMU_BACKOFF, IMU_FAULT
};
typedef struct { uint8_t reg, value; } RegValue;
static const RegValue config[] = {
    {0x6B,0x01}, {0x6C,0x00}, {0x6A,0x00}, {0x23,0x00},
    {0x19,(1000U / APP_IMU_INTERNAL_HZ - 1U)}, {0x1A,0x04}, {0x1B,0x08}, {0x1C,0x00},
    {0x1D,0x04}, {0x37,0x00}, {0x38,0x01}
};
/* Common +/-2g, +/-500dps profile. 0x1D is ACCEL_CONFIG2 only on MPU6500;
 * MPU6050 uses CONFIG's DLPF for both sensors and must not receive that write.
 * Keep the historical filename/API; identify hardware by WHO_AM_I, not AD0. */
static IMU_Math math;
static IMU_DriverCounters stats;
static uint8_t rx[15], tx, config_index;
static volatile uint8_t pending;
static uint32_t deadline, transfer_start, busy_start;
static uint8_t busy_wait;
static uint8_t sample_nack_retry;
static volatile uint8_t due_pending, events;
static volatile uint32_t due_time, completion_time, irq_error;

static int Reached(uint32_t now, uint32_t when)
{ return (int32_t)(now - when) >= 0; }

static uint32_t Lock(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    return mask;
}
static void Unlock(uint32_t mask) { __set_PRIMASK(mask); }

static void State(uint8_t value)
{ stats.state = value; busy_wait = 0; }

static void ClearEvents(void)
{
    uint32_t mask = Lock();
    events = due_pending = 0;
    irq_error = 0;
    Unlock(mask);
}

static void Failure(uint32_t now, uint32_t error, uint8_t timeout)
{
    pending = 0;
    ++stats.errors;
    stats.last_error = error;
    if (timeout || (error & HAL_I2C_ERROR_TIMEOUT)) ++stats.timeouts;
    if (error & HAL_I2C_ERROR_AF) ++stats.nack;
    if (error & HAL_I2C_ERROR_BERR) ++stats.bus_error;
    if (error & HAL_I2C_ERROR_ARLO) ++stats.arbitration_lost;
    /* One retry of a sample read, not a sensor reset. The old timestamp and
       sequence remain untouched, so the control task's 30 ms freshness gate
       still applies. A second failure or non-AF error uses full recovery. */
    if (!timeout && error == HAL_I2C_ERROR_AF && stats.state == IMU_READY &&
        !sample_nack_retry && math.calibrated && math.have_sample &&
        math.integrate_ready && (uint32_t)(now-math.timestamp_us) <= 20000U) {
        sample_nack_retry = 1;
        if (Board_I2C_Reinit() == HAL_OK) {
            ClearEvents();
            busy_wait = 0;
            return; /* release mutex; retry on the next 10 ms sample wake */
        }
        ++stats.recovery_failures;
    }
    IMU_MathGap(&math);
    math.status |= IMU_STATUS_FAULT;
    State(IMU_BACKOFF);
    if (Board_I2C_Reinit() != HAL_OK) ++stats.recovery_failures;
    ClearEvents();
    ++stats.retry_count;
    if (stats.retry_count >= 3U) State(IMU_FAULT);
    else {
        deadline = now + (uint32_t)stats.retry_count * 100000U;
        State(IMU_BACKOFF);
    }
}

void IMU_DriverInit(void)
{
    memset(&stats, 0, sizeof(stats));
    IMU_MathInit(&math);
    pending = config_index = busy_wait = 0;
    sample_nack_retry = 0;
    ClearEvents();
    stats.address = APP_IMU_ADDRESS_LOW;
    deadline = Board_Micros() + APP_IMU_STARTUP_US;
    State(IMU_BOOT_WAIT);
}

void IMU_DriverTickISR(void)
{
    ++stats.due;
    if (stats.state != IMU_READY || due_pending || pending) {
        ++stats.missed_due;
        return;
    }
    due_time = Board_Micros();
    due_pending = 1;
}
void IMU_DriverRxISR(void)
{ completion_time = Board_Micros(); events |= 1U; }
void IMU_DriverTxISR(void)
{ completion_time = Board_Micros(); events |= 2U; }
void IMU_DriverErrorISR(void)
{ irq_error = hi2c1.ErrorCode; events |= 4U; }

static void Completed(uint32_t now)
{
    uint32_t elapsed = completion_time - transfer_start;
    if (elapsed > stats.max_transfer_us) stats.max_transfer_us = elapsed;
    switch (stats.state) {
    case IMU_PROBE:
        stats.who_am_i = rx[0];
        if (rx[0] == APP_IMU_WHO_MPU6050 || rx[0] == APP_IMU_WHO_MPU6500)
            State(IMU_RESET_WRITE);
        else if (stats.address == APP_IMU_ADDRESS_LOW) {
            ++stats.identity_failures;
            stats.address = APP_IMU_ADDRESS_HIGH;
        } else {
            ++stats.identity_failures;
            Failure(now, 0x10000U, 0);
        }
        break;
    case IMU_RESET_WRITE:
        deadline = now + APP_IMU_STARTUP_US;
        State(IMU_RESET_WAIT);
        break;
    case IMU_CONFIG_WRITE: State(IMU_CONFIG_VERIFY); break;
    case IMU_CONFIG_VERIFY:
        if (rx[0] != config[config_index].value) {
            ++stats.readback_failures;
            Failure(now, 0x20000U, 0);
        } else {
            ++config_index;
            if (config_index < sizeof(config) / sizeof(config[0]) &&
                config[config_index].reg == 0x1D && stats.who_am_i == APP_IMU_WHO_MPU6050)
                ++config_index;
            if (config_index >= sizeof(config) / sizeof(config[0])) {
                deadline = now + APP_IMU_STARTUP_US;
                State(IMU_SETTLE);
            } else State(IMU_CONFIG_WRITE);
        }
        break;
    case IMU_READY:
        ++stats.completed;
        IMU_MathFeed(&math, rx, completion_time);
        stats.fresh = math.fresh_samples;
        stats.duplicate = math.duplicates;
        /* Only an actual fresh sample rearms the single retry budget. */
        if (math.timestamp_us == completion_time && math.integrate_ready)
            sample_nack_retry = 0;
        stats.retry_count = 0;
        math.status &= (uint16_t)~IMU_STATUS_FAULT;
        break;
    default: break;
    }
}

static int BusAvailable(uint32_t now)
{
    if (HAL_I2C_GetState(&hi2c1) == HAL_I2C_STATE_READY &&
        __HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) == RESET) {
        busy_wait = 0;
        return 1;
    }
    if (!busy_wait) { busy_wait = 1; busy_start = now; ++stats.busy; }
    if (now - busy_start >= APP_IMU_TIMEOUT_US)
        Failure(now, HAL_I2C_ERROR_TIMEOUT, 1);
    return 0;
}

void IMU_DriverService(void)
{
    uint32_t now = Board_Micros(), mask, error, planned, delay;
    uint8_t ev, reg = 0, length = 1, read = 1;
    HAL_StatusTypeDef result;
    math.status = IMU_MathStatus(&math, now);
    mask = Lock(); ev = events; events = 0; error = irq_error; Unlock(mask);
    if (pending) {
        if (ev & 4U) {
            if (stats.state == IMU_PROBE && stats.address == APP_IMU_ADDRESS_LOW &&
                error == HAL_I2C_ERROR_AF) {
                ++stats.errors; ++stats.nack; stats.last_error = error;
                pending = 0;
                stats.address = APP_IMU_ADDRESS_HIGH;
                if (Board_I2C_Reinit() != HAL_OK) {
                    ++stats.recovery_failures;
                    Failure(now, error, 0);
                }
                ClearEvents();
            } else Failure(now, error, 0);
            return;
        }
        if ((pending == 1U && (ev & 1U)) || (pending == 2U && (ev & 2U))) {
            if (completion_time - transfer_start >= APP_IMU_TIMEOUT_US) {
                Failure(now, HAL_I2C_ERROR_TIMEOUT, 1);
                return;
            }
            pending = 0;
            Completed(now);
            return; /* RTOS bus owner releases between complete transactions. */
        } else if (now - transfer_start >= APP_IMU_TIMEOUT_US) {
            Failure(now, HAL_I2C_ERROR_TIMEOUT, 1);
            return;
        } else return;
    }
    switch (stats.state) {
    case IMU_BOOT_WAIT:
        if (!Reached(now, deadline)) return;
        State(IMU_PROBE); break;
    case IMU_BACKOFF:
        if (!Reached(now, deadline)) return;
        ++stats.recoveries;
        stats.address = APP_IMU_ADDRESS_LOW;
        State(IMU_PROBE); break;
    case IMU_RESET_WAIT:
        if (!Reached(now, deadline)) return;
        config_index = 0;
        State(IMU_CONFIG_WRITE); break;
    case IMU_SETTLE:
        if (!Reached(now, deadline)) return;
        State(IMU_READY);
        return;
    case IMU_FAULT: return;
    default: break;
    }
    if (stats.state == IMU_READY && !due_pending) return;
    if (!BusAvailable(now)) return;
    switch (stats.state) {
    case IMU_PROBE: reg = 0x75; break;
    case IMU_RESET_WRITE: reg = 0x6B; tx = 0x80; read = 0; break;
    case IMU_CONFIG_WRITE: reg = config[config_index].reg; tx = config[config_index].value; read = 0; break;
    case IMU_CONFIG_VERIFY: reg = config[config_index].reg; break;
    case IMU_READY:
        reg = 0x3A; length = 15;
        mask = Lock(); planned = due_time; due_pending = 0; pending = 1;
        /* TIM6 may have posted due_time after this service captured now. */
        now = Board_Micros(); Unlock(mask);
        delay = now - planned;
        if (delay > stats.max_start_delay_us) stats.max_start_delay_us = delay;
        ++stats.started;
        break;
    default: return;
    }
    transfer_start = Board_Micros();
    pending = read ? 1U : 2U;
    if (read) result = HAL_I2C_Mem_Read_IT(&hi2c1, (uint16_t)(stats.address << 1),
                                         reg, I2C_MEMADD_SIZE_8BIT, rx, length);
    else result = HAL_I2C_Mem_Write_IT(&hi2c1, (uint16_t)(stats.address << 1),
                                     reg, I2C_MEMADD_SIZE_8BIT, &tx, 1);
    if (result != HAL_OK) Failure(Board_Micros(), hi2c1.ErrorCode, result == HAL_TIMEOUT);
}

void IMU_DriverZero(void) { IMU_MathZero(&math); }
void IMU_DriverCalibrate(void) { IMU_MathCalibrate(&math); }
void IMU_DriverRetry(void)
{
    if (stats.state != IMU_FAULT) return;
    stats.retry_count = 0;
    if (Board_I2C_Reinit() != HAL_OK) ++stats.recovery_failures;
    ClearEvents();
    deadline = Board_Micros() + 100000U;
    State(IMU_BACKOFF);
}
const IMU_Math *IMU_DriverSnapshot(void) { return &math; }
const IMU_DriverCounters *IMU_DriverStats(void) { return &stats; }
int IMU_DriverPending(void) { return pending != 0; }
