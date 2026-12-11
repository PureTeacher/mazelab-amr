#ifndef MOTOR_BENCH_H
#define MOTOR_BENCH_H
#include <stdint.h>
#define MOTOR_REQUEST_TOKEN 0x4D345031U
/* Debugger producer: commit=0, write payload, DMB/readback on host, commit last.
   One producer only. Sequence nonzero/unique; seal=sequence^TOKEN. Epoch must
   equal current g_rt.epoch; any Bluetooth command cancels an outstanding pulse.
   No released host tool may write this mailbox before physical readiness. */
typedef struct {
    uint32_t commit, token, epoch;
    int32_t left_permille, right_permille;
    uint32_t duration_ms, seal;
} MotorRequest;
typedef struct {
    uint32_t active, accepted, rejected, cancelled, timed_out, heartbeat_stops;
    uint32_t last_sequence, phase_left, phase_right, duty_left, duty_right;
    uint32_t compare_left, compare_right, started_at_ms, duration_ms;
} MotorEvidence;
extern volatile MotorRequest g_motor_request;
extern volatile MotorEvidence g_motor;
void MotorBench_Init(void);
void MotorBench_Service(uint32_t epoch);
void MotorBench_Stop(void);
uint32_t MotorBench_OutputsIdle(void); /* read only; caller holds snapshot lock */
int MotorBench_ClosedBegin(unsigned side,uint32_t duration_ms);
int MotorBench_ClosedSet(int32_t left,int32_t right);
int MotorBench_NavBegin(uint32_t duration_ms);
int MotorBench_NavSet(int32_t left,int32_t right);
void MotorBench_ReadSignedDuty(int32_t *left,int32_t *right);
void MotorBench_GuardISR(void); /* TIM7 1 ms, no RTOS/HAL blocking calls */
#endif
