#ifndef MOTOR_CORE_H
#define MOTOR_CORE_H
#include <stdint.h>

#define MOTOR_PWM_COUNTS 4200U /* 84 MHz / 20 kHz */
#define MOTOR_BENCH_MAX_DUTY 500 /* v0x20009: user-requested 50% single-wheel test */
#define MOTOR_BENCH_MAX_MS 1000U
#define MOTOR_WATCHDOG_MS 50U
#define MOTOR_REVERSE_MS 200U
#define MOTOR_WAKE_MS 2U
#define MOTOR_CLOSED_MAX_MS 3000U
#define MOTOR_CLOSED_MAX_DUTY 800 /* user-requested closed-loop ceiling */
#define MOTOR_NAV_MAX_MS 60000U
typedef enum { MOTOR_COAST=0, MOTOR_WAIT, MOTOR_WAKE, MOTOR_RUN } MotorPhase;
typedef struct {
    MotorPhase phase;
    int32_t direction, last_direction;
    uint32_t duty, stopped_at, phase_at, ramp_at;
} MotorWheel;
typedef struct {
    MotorWheel wheel[2]; /* left/B, right/A; signs are electrical, not calibrated */
    int32_t command[2];
    uint32_t active, started_at, duration_ms, serviced_at;
    uint32_t closed_side; /* 0=fixed pulse; 1=left speed; 2=right speed */
} MotorCore;
void MotorCore_Init(MotorCore *m, uint32_t now);
void MotorCore_Stop(MotorCore *m, uint32_t now);
int MotorCore_Begin(MotorCore *m, int32_t left, int32_t right,
                    uint32_t duration_ms, uint32_t now);
int MotorCore_ClosedBegin(MotorCore *m,unsigned side,uint32_t duration_ms,uint32_t now);
int MotorCore_NavBegin(MotorCore *m,uint32_t duration_ms,uint32_t now);
int MotorCore_ClosedSet(MotorCore *m,int32_t left,int32_t right,uint32_t now);
/* 0=none, 1=duration elapsed, 2=control heartbeat lost. Wrap-safe uint32 ms. */
uint32_t MotorCore_Expired(const MotorCore *m, uint32_t now);
void MotorCore_Tick(MotorCore *m, uint32_t now);
uint32_t MotorCore_Compare(const MotorWheel *wheel);
#endif
