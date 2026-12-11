#ifndef NAV_CORE_H
#define NAV_CORE_H
#include <stdint.h>
#define NAV_MAX_POINTS 64U
#define NAV_STEP_M 0.10f
#define NAV_CRUISE_MPS 0.24f /* shared cruise and runtime wheel-speed ceiling */
#define MAZE_CRUISE_MPS .65f
#define MAZE_ACCEL_MPS2 1.2f
#define NAV_POINT_CELL 5U
#define NAV_POINT_STOP 1U /* short-leg fallback: stop at a sharp corner */
#define NAV_POINT_TURN 2U /* corner field: pure rotation, terminal point only */
#define NAV_POINT_ARC 3U
#define NAV_POINT_ARC_ENTRY 4U /* straight approach, decelerate before curvature */
typedef enum { NAV_TARGET=1, NAV_STOP=2, NAV_TURN=3 } NavCommandType;
/* TARGET: x/y metres. TURN: x signed degrees (+90/-90 only), y zero. */
typedef struct { uint32_t epoch; NavCommandType type; float x,y; } NavCommand;
/* Curvature uses the former two padding bytes: ABI size remains 20 bytes.
   Signed 0.01/m; zero for straight/STOP/TURN. ARC/ENTRY share circle radius. */
typedef struct { uint32_t epoch; float x,y,heading; uint8_t last,corner; int16_t curvature_centi; } NavPoint;
typedef struct { float x,y,theta; } NavPose;
typedef struct { float kp,ki,kd,integral,previous,limit; uint8_t initialized; } NavPid;
typedef struct { float left_mps,right_mps; uint8_t reached; } NavDemand;
/* Pure algorithms. No GPIO, no implicit enabling of motors. SI units. */
int Nav_Parse(const char *line, NavCommand *out);
int Nav_Path(NavPose start, const NavCommand *command, NavPoint *out, uint32_t capacity);
float Nav_Wrap(float angle);
int32_t Nav_Delta16(uint16_t now, uint16_t previous);
int Nav_Odometry(NavPose *pose,float dl,float dr,float track,float gyro_delta,float gyro_weight);
float Nav_PID(NavPid *pid,float error,float dt);
NavDemand Nav_Track(NavPose pose,NavPoint point,float track,NavPid *heading,float dt);
#endif
