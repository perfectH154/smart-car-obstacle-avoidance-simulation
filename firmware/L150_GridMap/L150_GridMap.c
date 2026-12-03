#include "L150_GridMap.h"

#include <math.h>
#include <string.h>

#include "Lidar.h"

#define L150_PI_F                    3.14159265358979323846f
#define L150_DEG_TO_RAD              (L150_PI_F / 180.0f)
#define L150_SCAN_STEP_RAD           (0.5f * L150_DEG_TO_RAD)
#define L150_MIN_VALID_RANGE_MM      50U
#define L150_LOG_ODDS_MIN            (-20)
#define L150_LOG_ODDS_MAX            20
#define L150_LOG_ODDS_HIT            3
#define L150_LOG_ODDS_MISS           (-1)
#define L150_LOG_ODDS_OCCUPIED       3
#define L150_LOG_ODDS_FREE           (-3)

static int8_t g_log_odds[L150_MAP_WIDTH_CELLS * L150_MAP_HEIGHT_CELLS];
static uint16_t g_scan_copy[L150_MAP_SCAN_BINS];

static volatile uint32_t g_pose_sequence;
static float g_pose_x_m;
static float g_pose_y_m;
static float g_pose_yaw_rad;
static float g_last_imu_yaw_deg;
static uint8_t g_odometry_ready;
static uint8_t g_consumed_scan_ready;
static uint8_t g_consumed_scan_index;

static float g_sensor_forward_m;
static float g_sensor_left_m;
static float g_sensor_yaw_offset_rad;

static float L150_WrapDegrees(float angle_deg)
{
	while (angle_deg > 180.0f)
		angle_deg -= 360.0f;
	while (angle_deg < -180.0f)
		angle_deg += 360.0f;
	return angle_deg;
}

static void L150_CopyPose(L150_MapPose *pose)
{
	uint32_t sequence_before;
	uint32_t sequence_after;

	if (pose == 0)
		return;

	for (;;)
	{
		sequence_before = g_pose_sequence;
		if ((sequence_before & 1U) != 0U)
			continue;
		pose->x_m = g_pose_x_m;
		pose->y_m = g_pose_y_m;
		pose->yaw_rad = g_pose_yaw_rad;
		sequence_after = g_pose_sequence;
		if (sequence_before == sequence_after
			&& (sequence_after & 1U) == 0U)
			break;
	}
}

static int8_t L150_ClampLogOdds(int16_t value)
{
	if (value < L150_LOG_ODDS_MIN)
		value = L150_LOG_ODDS_MIN;
	if (value > L150_LOG_ODDS_MAX)
		value = L150_LOG_ODDS_MAX;
	return (int8_t)value;
}

static uint8_t L150_WorldToCell(float x_m, float y_m,
	int16_t *x_cell, int16_t *y_cell)
{
	float x_scaled;
	float y_scaled;

	if (x_cell == 0 || y_cell == 0)
		return 0U;

	x_scaled = (x_m - L150_MAP_MIN_X_M) / L150_MAP_RESOLUTION_M;
	y_scaled = (y_m - L150_MAP_MIN_Y_M) / L150_MAP_RESOLUTION_M;
	if (x_scaled < 0.0f || y_scaled < 0.0f
		|| x_scaled >= (float)L150_MAP_WIDTH_CELLS
		|| y_scaled >= (float)L150_MAP_HEIGHT_CELLS)
		return 0U;

	*x_cell = (int16_t)x_scaled;
	*y_cell = (int16_t)y_scaled;
	return 1U;
}

static uint8_t L150_ClipLine(float *x0, float *y0, float *x1, float *y1,
	uint8_t *endpoint_inside)
{
	float original_x0;
	float original_y0;
	float dx;
	float dy;
	float t0;
	float t1;
	float p;
	float q;
	float ratio;
	float max_x;
	float max_y;
	float clipped_x0;
	float clipped_y0;
	float clipped_x1;
	float clipped_y1;
	uint8_t end_was_inside;

	original_x0 = *x0;
	original_y0 = *y0;
	dx = *x1 - *x0;
	dy = *y1 - *y0;
	t0 = 0.0f;
	t1 = 1.0f;
	max_x = L150_MAP_MIN_X_M
		+ ((float)L150_MAP_WIDTH_CELLS * L150_MAP_RESOLUTION_M) - 0.0001f;
	max_y = L150_MAP_MIN_Y_M
		+ ((float)L150_MAP_HEIGHT_CELLS * L150_MAP_RESOLUTION_M) - 0.0001f;
	end_was_inside = (uint8_t)(*x1 >= L150_MAP_MIN_X_M && *x1 <= max_x
		&& *y1 >= L150_MAP_MIN_Y_M && *y1 <= max_y);

	/* Liang-Barsky clipping keeps rays that cross the map edge. */
	p = -dx;
	q = original_x0 - L150_MAP_MIN_X_M;
	if (p == 0.0f)
	{
		if (q < 0.0f)
			return 0U;
	}
	else
	{
		ratio = q / p;
		if (p < 0.0f)
		{
			if (ratio > t1)
				return 0U;
			if (ratio > t0)
				t0 = ratio;
		}
		else
		{
			if (ratio < t0)
				return 0U;
			if (ratio < t1)
				t1 = ratio;
		}
	}

	p = dx;
	q = max_x - original_x0;
	if (p == 0.0f)
	{
		if (q < 0.0f)
			return 0U;
	}
	else
	{
		ratio = q / p;
		if (p < 0.0f)
		{
			if (ratio > t1)
				return 0U;
			if (ratio > t0)
				t0 = ratio;
		}
		else
		{
			if (ratio < t0)
				return 0U;
			if (ratio < t1)
				t1 = ratio;
		}
	}

	p = -dy;
	q = original_y0 - L150_MAP_MIN_Y_M;
	if (p == 0.0f)
	{
		if (q < 0.0f)
			return 0U;
	}
	else
	{
		ratio = q / p;
		if (p < 0.0f)
		{
			if (ratio > t1)
				return 0U;
			if (ratio > t0)
				t0 = ratio;
		}
		else
		{
			if (ratio < t0)
				return 0U;
			if (ratio < t1)
				t1 = ratio;
		}
	}

	p = dy;
	q = max_y - original_y0;
	if (p == 0.0f)
	{
		if (q < 0.0f)
			return 0U;
	}
	else
	{
		ratio = q / p;
		if (p < 0.0f)
		{
			if (ratio > t1)
				return 0U;
			if (ratio > t0)
				t0 = ratio;
		}
		else
		{
			if (ratio < t0)
				return 0U;
			if (ratio < t1)
				t1 = ratio;
		}
	}

	clipped_x0 = original_x0 + t0 * dx;
	clipped_y0 = original_y0 + t0 * dy;
	clipped_x1 = original_x0 + t1 * dx;
	clipped_y1 = original_y0 + t1 * dy;
	*x0 = clipped_x0;
	*y0 = clipped_y0;
	*x1 = clipped_x1;
	*y1 = clipped_y1;
	*endpoint_inside = (uint8_t)(end_was_inside && t1 >= 0.99999f);
	return 1U;
}

static void L150_UpdateRay(float x0_m, float y0_m, float x1_m, float y1_m,
	uint8_t mark_endpoint)
{
	int16_t x0;
	int16_t y0;
	int16_t x1;
	int16_t y1;
	int16_t dx;
	int16_t dy;
	int16_t sx;
	int16_t sy;
	int16_t error;
	int16_t twice_error;
	uint8_t endpoint_inside;
	uint16_t index;
	int16_t updated;

	endpoint_inside = 0U;
	if (!L150_ClipLine(&x0_m, &y0_m, &x1_m, &y1_m, &endpoint_inside))
		return;
	if (!L150_WorldToCell(x0_m, y0_m, &x0, &y0)
		|| !L150_WorldToCell(x1_m, y1_m, &x1, &y1))
		return;

	dx = (int16_t)(x1 >= x0 ? x1 - x0 : x0 - x1);
	sx = (int16_t)(x0 < x1 ? 1 : -1);
	dy = (int16_t)(y1 >= y0 ? y1 - y0 : y0 - y1);
	sy = (int16_t)(y0 < y1 ? 1 : -1);
	error = (int16_t)(dx - dy);

	for (;;)
	{
		uint8_t is_endpoint;

		is_endpoint = (uint8_t)(x0 == x1 && y0 == y1);
		index = (uint16_t)((uint16_t)y0 * L150_MAP_WIDTH_CELLS
			+ (uint16_t)x0);
		if (is_endpoint && mark_endpoint != 0U && endpoint_inside != 0U)
			updated = (int16_t)g_log_odds[index] + L150_LOG_ODDS_HIT;
		else
			updated = (int16_t)g_log_odds[index] + L150_LOG_ODDS_MISS;
		g_log_odds[index] = L150_ClampLogOdds(updated);

		if (is_endpoint)
			break;
		twice_error = (int16_t)(2 * error);
		if (twice_error > (int16_t)(-dy))
		{
			error = (int16_t)(error - dy);
			x0 = (int16_t)(x0 + sx);
		}
		if (twice_error < dx)
		{
			error = (int16_t)(error + dx);
			y0 = (int16_t)(y0 + sy);
		}
	}
}

static void L150_MapScan(const uint16_t *ranges_mm, const L150_MapPose *pose)
{
	uint16_t i;
	uint16_t range_mm;
	float range_m;
	float sensor_x_m;
	float sensor_y_m;
	float sensor_cos;
	float sensor_sin;
	float angle_world_rad;
	float endpoint_x_m;
	float endpoint_y_m;
	uint8_t mark_endpoint;

	sensor_cos = cosf(pose->yaw_rad);
	sensor_sin = sinf(pose->yaw_rad);
	sensor_x_m = pose->x_m + g_sensor_forward_m * sensor_cos
		- g_sensor_left_m * sensor_sin;
	sensor_y_m = pose->y_m + g_sensor_forward_m * sensor_sin
		+ g_sensor_left_m * sensor_cos;

	for (i = 0; i < L150_MAP_SCAN_BINS; i++)
	{
		range_mm = ranges_mm[i];
		if (range_mm < L150_MIN_VALID_RANGE_MM)
			continue;

		mark_endpoint = (uint8_t)(range_mm <= L150_MAP_MAX_RANGE_MM);
		if (range_mm > L150_MAP_MAX_RANGE_MM)
			range_mm = L150_MAP_MAX_RANGE_MM;
		range_m = (float)range_mm * 0.001f;

		/* Bin 0 is forward; increasing LD14P indices point to the right. */
		angle_world_rad = pose->yaw_rad - (float)i * L150_SCAN_STEP_RAD
			+ g_sensor_yaw_offset_rad;
		endpoint_x_m = sensor_x_m + range_m * cosf(angle_world_rad);
		endpoint_y_m = sensor_y_m + range_m * sinf(angle_world_rad);
		L150_UpdateRay(sensor_x_m, sensor_y_m, endpoint_x_m,
			endpoint_y_m, mark_endpoint);
	}
}

void L150_GridMap_Init(void)
{
	memset(g_log_odds, 0, sizeof(g_log_odds));
	g_pose_sequence = 0U;
	g_pose_x_m = 0.0f;
	g_pose_y_m = 0.0f;
	g_pose_yaw_rad = 0.0f;
	g_last_imu_yaw_deg = 0.0f;
	g_odometry_ready = 0U;
	g_consumed_scan_ready = 0U;
	g_consumed_scan_index = 0U;
	g_sensor_forward_m = 0.0f;
	g_sensor_left_m = 0.0f;
	g_sensor_yaw_offset_rad = 0.0f;
}

void L150_GridMap_UpdateOdometry(float speed_mps, float yaw_deg)
{
	float yaw_delta_deg;
	float yaw_delta_rad;
	float midpoint_yaw_rad;
	float safe_speed_mps;

	if (speed_mps != speed_mps || yaw_deg != yaw_deg)
		return;
	safe_speed_mps = speed_mps;
	if (safe_speed_mps > 1.5f)
		safe_speed_mps = 1.5f;
	else if (safe_speed_mps < -1.5f)
		safe_speed_mps = -1.5f;

	g_pose_sequence++;
	if (g_odometry_ready == 0U)
	{
		g_last_imu_yaw_deg = yaw_deg;
		g_odometry_ready = 1U;
	}
	else
	{
		yaw_delta_deg = L150_WrapDegrees(yaw_deg - g_last_imu_yaw_deg);
		g_last_imu_yaw_deg = yaw_deg;
		/* Ignore a single implausible heading jump; retain translation. */
		if (yaw_delta_deg > 45.0f || yaw_delta_deg < -45.0f)
			yaw_delta_deg = 0.0f;
		yaw_delta_rad = yaw_delta_deg * L150_DEG_TO_RAD;
		midpoint_yaw_rad = g_pose_yaw_rad + 0.5f * yaw_delta_rad;
		g_pose_x_m += safe_speed_mps * 0.005f * cosf(midpoint_yaw_rad);
		g_pose_y_m += safe_speed_mps * 0.005f * sinf(midpoint_yaw_rad);
		g_pose_yaw_rad += yaw_delta_rad;
	}
	g_pose_sequence++;
}

uint8_t L150_GridMap_Process(void)
{
	uint8_t scan_index_before;
	uint8_t scan_index_after;
	uint16_t i;
	L150_MapPose pose;

	if (Lidar_Scan_Ready == 0U || g_odometry_ready == 0U)
		return 0U;

	scan_index_before = Lidar_Scan_Index;
	if (scan_index_before > 1U)
		return 0U;
	if (g_consumed_scan_ready != 0U
		&& scan_index_before == g_consumed_scan_index)
		return 0U;

	for (i = 0; i < L150_MAP_SCAN_BINS; i++)
		g_scan_copy[i] = Lidar_Scan[scan_index_before][i].distance;

	scan_index_after = Lidar_Scan_Index;
	if (scan_index_before != scan_index_after)
		return 0U;

	L150_CopyPose(&pose);
	L150_MapScan(g_scan_copy, &pose);
	g_consumed_scan_index = scan_index_before;
	g_consumed_scan_ready = 1U;
	return 1U;
}

void L150_GridMap_SetSensorOffset(float forward_m, float left_m,
	float yaw_offset_deg)
{
	g_sensor_forward_m = forward_m;
	g_sensor_left_m = left_m;
	g_sensor_yaw_offset_rad = yaw_offset_deg * L150_DEG_TO_RAD;
}

int8_t L150_GridMap_GetCell(uint16_t x_index, uint16_t y_index)
{
	uint16_t index;
	int8_t odds;

	if (x_index >= L150_MAP_WIDTH_CELLS || y_index >= L150_MAP_HEIGHT_CELLS)
		return (int8_t)L150_MAP_OUTSIDE;
	index = (uint16_t)(y_index * L150_MAP_WIDTH_CELLS + x_index);
	odds = g_log_odds[index];
	if (odds >= L150_LOG_ODDS_OCCUPIED)
		return (int8_t)L150_MAP_OCCUPIED;
	if (odds <= L150_LOG_ODDS_FREE)
		return (int8_t)L150_MAP_FREE;
	return (int8_t)L150_MAP_UNKNOWN;
}

int8_t L150_GridMap_GetCellAt(float x_m, float y_m)
{
	int16_t x_index;
	int16_t y_index;

	if (!L150_WorldToCell(x_m, y_m, &x_index, &y_index))
		return (int8_t)L150_MAP_OUTSIDE;
	return L150_GridMap_GetCell((uint16_t)x_index, (uint16_t)y_index);
}

void L150_GridMap_GetPose(L150_MapPose *pose)
{
	L150_CopyPose(pose);
}
