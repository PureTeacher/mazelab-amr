#ifndef SPEED_BENCH_H
#define SPEED_BENCH_H
#include "drive_control.h"
#define SPEED_REQUEST_TOKEN 0x53345031U
typedef struct {
    uint32_t commit,token,epoch;
    int32_t left_mmps,right_mmps;
    uint32_t duration_ms,seal;
} SpeedRequest;
/* Fixed-width diagnostics only; no debugger writes outside the request. */
typedef struct {
    uint32_t active,accepted,rejected,completed,cancelled,faults,last_sequence,last_fault;
    uint32_t updates,started_ms,duration_ms;
    int32_t target_left_mmps,target_right_mmps,measured_left_mmps,measured_right_mmps;
    int32_t request_left_permille,request_right_permille;
    uint32_t imu_age_ms,imu_sequence,epoch,state;
} SpeedEvidence;
extern volatile SpeedRequest g_speed_request;
extern volatile SpeedEvidence g_speed;
/* Both are called under the RT application snapshot mutex. No blocking I/O. */
void SpeedBench_Service(uint32_t epoch,const DriveInput *in,uint32_t link_ok);
void SpeedBench_Stop(void);
const DriveController *SpeedBench_Controller(void);
#endif
