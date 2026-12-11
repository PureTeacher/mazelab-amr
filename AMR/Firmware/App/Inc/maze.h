#ifndef MAZE_H
#define MAZE_H
#include "sensors.h"
#include "nav_core.h"
#define CELL_M .70f
#define HALF_PI 1.57079632679f
/* Sensor origin relative to the axle midpoint; +forward, +left, CCW. */
#define LASER_FORWARD_M 0.0f
#define LASER_LEFT_M 0.0f
/* The 180-degree mounting profile is shared by map projection and the
   physical forward-clearance window. Verify on a stationary car first. */
#define LASER_YAW_RAD (2.0f * HALF_PI)
typedef struct { int8_t grid[11][11]; } MazeMap; /* rows south to north */
void Maze_Crossed(MazeMap *map,int from,int to);
int Maze_Neighbor(int cell,int direction);
int Maze_Next(const MazeMap *map,int cell,int goal,unsigned open_now);
unsigned Maze_Observe(MazeMap *map,int cell,NavPose *pose,const ScanSnapshot *scan);
int Maze_ForwardClear(const ScanSnapshot *scan);
#endif
