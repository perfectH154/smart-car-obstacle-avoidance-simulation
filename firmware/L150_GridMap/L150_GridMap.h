#ifndef L150_GRID_MAP_H
#define L150_GRID_MAP_H

#include <stdint.h>

/*
 * Fixed-size local occupancy grid for the L150 LD14P firmware.
 * The map frame is centred at the vehicle's pose when mapping starts.
 */
#define L150_MAP_WIDTH_CELLS       80U
#define L150_MAP_HEIGHT_CELLS      60U
#define L150_MAP_RESOLUTION_M      0.10f
#define L150_MAP_MIN_X_M          (-4.0f)
#define L150_MAP_MIN_Y_M          (-3.0f)
#define L150_MAP_MAX_RANGE_MM      4000U
#define L150_MAP_SCAN_BINS         720U

typedef enum
{
	L150_MAP_OUTSIDE = -1,
	L150_MAP_UNKNOWN = 0,
	L150_MAP_FREE = 1,
	L150_MAP_OCCUPIED = 2
} L150_MapCellState;

typedef struct
{
	float x_m;
	float y_m;
	float yaw_rad;
} L150_MapPose;

/* Call before starting TIM7.  The grid is held in RAM and resets at startup. */
void L150_GridMap_Init(void);

/* Call from the 5 ms control tick.  speed_mps is signed; yaw_deg is IMU yaw. */
void L150_GridMap_UpdateOdometry(float speed_mps, float yaw_deg);

/* Call from the foreground loop.  Returns 1 only when a new scan was mapped. */
uint8_t L150_GridMap_Process(void);

/* Optional sensor mounting offsets, in the vehicle frame (forward, left). */
void L150_GridMap_SetSensorOffset(float forward_m, float left_m,
	float yaw_offset_deg);

/* Read cells by grid index or map-frame position. Unknown cells are not free. */
int8_t L150_GridMap_GetCell(uint16_t x_index, uint16_t y_index);
int8_t L150_GridMap_GetCellAt(float x_m, float y_m);
void L150_GridMap_GetPose(L150_MapPose *pose);

#endif
