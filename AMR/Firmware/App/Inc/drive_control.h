#ifndef DRIVE_CONTROL_H
#define DRIVE_CONTROL_H
#include "nav_core.h"

/* Pure 10 ms controller. No GPIO, RTOS, or implicit motor activation.
   The adapter must apply the returned request through the motor watchdog.
   All arrays are [left, right]; physical forward is positive. */
typedef struct {
    float metres_per_count[2];
    int32_t encoder_forward_sign[2], motor_forward_sign[2];
    float track_m, gyro_weight, speed_limit_mps;
    float wheel_kp, wheel_ki, duty_limit_permille;
    uint32_t run_limit_ms;
    /* Candidate feedforward magnitudes: [0]=electrical positive, [1]=negative.
       Offset fades in over 0..20 mm/s. Zero entries retain PI-only behavior. */
    float wheel_ff_offset[2], wheel_ff_slope[2];
} DriveConfig;
typedef enum {
    DRIVE_UNCONFIGURED=0, DRIVE_IDLE, DRIVE_WAIT_POINT,
    DRIVE_TRACKING, DRIVE_DONE, DRIVE_FAULT, DRIVE_SPEED
} DriveState;
typedef enum {
    DRIVE_OK=0, DRIVE_BAD_TIME, DRIVE_BAD_ENCODER, DRIVE_BAD_IMU,
    DRIVE_PATH_TIMEOUT, DRIVE_RUN_TIMEOUT, DRIVE_STALL, DRIVE_WRONG_DIRECTION,
    DRIVE_TERMINAL_LIMIT, DRIVE_REVERSAL_COAST_TIMEOUT
} DriveFault;
typedef struct {
    uint32_t now_ms, imu_sequence, imu_age_ms, imu_ready;
    int32_t delta_count[2];
    /* Bias-corrected, body +Z, rad/s. Never pass uncorrected raw gyro counts. */
    float gyro_z_rps;
    uint32_t now_us; /* encoder sample time; 0 uses legacy millisecond tests */
    int32_t applied_permille[2]; /* signed electrical duty from the motor bridge */
} DriveInput;
typedef struct {
    DriveConfig config;
    NavPose pose;
    NavPid wheel[2], heading;
    NavPoint point;
    DriveState state;
    DriveFault fault;
    uint32_t epoch, initialized, last_ms, fresh_ms, imu_sequence;
    uint32_t run_started_ms, wait_started_ms, updates, points_reached;
    uint32_t stall_ms[2], wrong_direction_ms[2];
    int32_t confirmed_wheel_sign[2];
    uint32_t reversal_coast_ms[2], coast_progress_ms[2];
    float coast_reference_mps[2];
    float measured_mps[2], requested_mps[2];
    float response_mps[2], delayed_response_mps[2];
    int32_t electrical_permille[2];
    float speed_target_mps[2];
    uint32_t speed_duration_ms;
    uint32_t last_us;
    uint32_t terminal_phase,terminal_attempts; /* local transitions, no wire state change */
    float brake_speed,brake_heading;
    float maze_forward_limit; /* Set only by the onboard maze supervisor. */
    uint32_t maze_hold;
    uint32_t rolling_corner_ms; /* remaining control time in ms */
    /* Bounded startup help only during final stationary heading correction.
       Exit codes: 1=encoder-confirmed motion,2=budget,3=direction,4=stop/phase. */
    uint32_t assist_ms[2],assist_still_ms[2],assist_counts[2],assist_active[2],assist_exit[2];
    int32_t assist_direction[2];
} DriveController;

/* Missing/invalid scales or signs leave UNCONFIGURED, with zero requests. */
int Drive_Init(DriveController *d, const DriveConfig *config, NavPose start);
void Drive_DefaultConfig(DriveConfig *config);
/* First sample primes time/IMU; caller starts encoder deltas at zero. */
int Drive_Update(DriveController *d, const DriveInput *input);
/* Start needs a successful fresh sample, an increasing command epoch, and
   IDLE/DONE. FAULT requires explicit reinitialization, never an auto restart. */
int Drive_Start(DriveController *d, uint32_t epoch);
/* Bounded wheel-speed commissioning; physical-forward signed SI setpoints.
   The hardware adapter restricts it to one wheel or equal-speed wheels / 3 seconds. */
int Drive_SpeedStart(DriveController *d, uint32_t epoch, float left_mps,
                     float right_mps, uint32_t duration_ms);
int Drive_SetPoint(DriveController *d, const NavPoint *point);
void Drive_Stop(DriveController *d, uint32_t epoch);
#endif
