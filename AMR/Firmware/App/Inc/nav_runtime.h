#ifndef NAV_RUNTIME_H
#define NAV_RUNTIME_H
#include "drive_control.h"

/* All entry points are serialized by the RT snapshot mutex. No RTOS/GPIO in
   this module: the exact state machine is exercised by the host C tests. */
typedef struct {
    int (*begin)(uint32_t duration_ms);
    int (*set)(int32_t left,int32_t right);
    void (*stop)(void);
    uint32_t (*active)(void);
    uint32_t (*idle)(void);
} NavOutputHooks;
typedef struct {
    uint32_t armed,active,pose_valid,state,fault;
    uint32_t accepted,rejected,completed,cancelled,faults;
    uint32_t arm_epoch,epoch,arm_started_ms,started_ms,run_limit_ms;
    uint32_t updates,points_reached,points_taken,stale_points;
    int32_t x_mm,y_mm,heading_mdeg;
    int32_t target_x_mm,target_y_mm;
    int32_t measured_left_mmps,measured_right_mmps;
    int32_t requested_left_mmps,requested_right_mmps;
    int32_t output_left_permille,output_right_permille;
    uint32_t imu_age_ms,imu_sequence;
} NavEvidence;
/* Keep legacy fault 100 for decoding old evidence; accepted autonomous routes
   no longer emit it when telemetry/ACK is lost. */
enum { NAV_RUN_LINK_LOST=100,NAV_RUN_MOTOR_STOPPED,NAV_RUN_CONFLICT,
       NAV_RUN_PLAN_FAILED,NAV_RUN_BAD_ARM,NAV_RUN_BAD_TARGET };
extern volatile NavEvidence g_nav;
int NavRuntime_Init(const DriveConfig *config,const NavOutputHooks *hooks);
/* One-shot preparation, expires after 30 s. Must be idle and have a fresh,
   stationary sensor sample. Caller also validates connection/session/epoch.
   Resets pose only; never enables the motor. */
int NavRuntime_Arm(uint32_t epoch,const NavPose *origin,uint32_t run_ms,uint32_t now_ms);
/* Communication/session invalidation revokes unconsumed permission only.
   An already accepted active job, its epoch, pose and lease are untouched. */
void NavRuntime_RevokeArm(void);
void NavRuntime_OnCommand(const NavCommand *command);
/* Planner reads current pose, publishes every Q_Path point, THEN starts.
   Accepted work is autonomous until completion, explicit cancellation or a
   local fault/lease deadline; reconnecting cannot re-arm or restart it. */
NavPose NavRuntime_Pose(void);
int NavRuntime_Start(const NavCommand *command,uint32_t now_ms);
void NavRuntime_MazeLimit(float forward_limit);
void NavRuntime_HoldForScan(void);
void NavRuntime_CorrectMazePose(NavPose correction);
int NavRuntime_ContinueCell(const NavPoint *point,NavPose correction);
int NavRuntime_WantsPoint(void);
int NavRuntime_SetPoint(const NavPoint *point);
/* link_ok revokes only unconsumed ARM. It does not cancel accepted work. */
void NavRuntime_Service(const DriveInput *input,uint32_t epoch,uint32_t link_ok,uint32_t board_fault);
void NavRuntime_Fail(uint32_t reason);
/* Returns 1 after revoking an armed/active navigation reservation. The RT
   caller must then consume/reject both competing debug mailboxes. */
int NavRuntime_RejectConflict(uint32_t competing_request_or_activity);
uint32_t NavRuntime_Active(void);
#endif
