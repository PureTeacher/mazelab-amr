#ifndef MAZE_RUN_H
#define MAZE_RUN_H
#include "maze.h"
#include "drive_control.h"
enum { MAZE_IDLE, MAZE_SCAN, MAZE_MOVE, MAZE_DONE, MAZE_FAULT };
/* CONTROL frame detail for MAZE fault 12. */
enum { MAZE_LIDAR_UNREADY=110, MAZE_LIDAR_STALE, MAZE_LIDAR_SPARSE,
       MAZE_FRONT_SPARSE, MAZE_FRONT_OBSTACLE };
typedef struct {
    MazeMap map;
    uint8_t state,home,goal,cell,next,returning,fault;
    uint32_t outbound_ms,return_ms,run_id;
    MazeVisits visits;
} MazeRun;
extern MazeRun maze;
int Maze_Start(const uint8_t *coords,uint32_t id);
int Maze_Busy(void);
void Maze_Stop(uint8_t fault);
void Maze_Service(uint32_t *epoch,const DriveInput *input);
#endif
