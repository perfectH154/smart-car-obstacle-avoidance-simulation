#include "L150_GridMapViz.h"

#include <stdint.h>
#include <string.h>

#include "L150_GridMap.h"
#include "sys.h"

#define L150_VIZ_MAGIC_0       'L'
#define L150_VIZ_MAGIC_1       '1'
#define L150_VIZ_MAGIC_2       '5'
#define L150_VIZ_MAGIC_3       '0'
#define L150_VIZ_VERSION       1U
#define L150_VIZ_HEADER_SIZE   21U
#define L150_VIZ_GRID_BYTES    ((L150_MAP_WIDTH_CELLS * L150_MAP_HEIGHT_CELLS) / 4U)
#define L150_VIZ_FRAME_SIZE    (L150_VIZ_HEADER_SIZE + L150_VIZ_GRID_BYTES + 2U)
#define L150_VIZ_SEND_CHUNK    12U
#define L150_VIZ_FRAME_PERIOD  500U

static uint8_t g_tx_frame[L150_VIZ_FRAME_SIZE];
static uint16_t g_tx_offset;
static uint16_t g_frame_sequence;
static uint16_t g_loop_count;
static uint8_t g_tx_active;

static void L150_WriteU16LE(uint8_t *dst, uint16_t value)
{
	dst[0] = (uint8_t)(value & 0xFFU);
	dst[1] = (uint8_t)((value >> 8) & 0xFFU);
}

static void L150_WriteU32LE(uint8_t *dst, uint32_t value)
{
	dst[0] = (uint8_t)(value & 0xFFU);
	dst[1] = (uint8_t)((value >> 8) & 0xFFU);
	dst[2] = (uint8_t)((value >> 16) & 0xFFU);
	dst[3] = (uint8_t)((value >> 24) & 0xFFU);
}

static uint16_t L150_Crc16Ccitt(const uint8_t *data, uint16_t length)
{
	uint16_t crc;
	uint16_t i;
	uint8_t bit;

	crc = 0xFFFFU;
	for (i = 0U; i < length; i++)
	{
		crc ^= (uint16_t)data[i] << 8;
		for (bit = 0U; bit < 8U; bit++)
		{
			if ((crc & 0x8000U) != 0U)
				crc = (uint16_t)((crc << 1) ^ 0x1021U);
			else
				crc = (uint16_t)(crc << 1);
		}
	}
	return crc;
}

static uint8_t L150_CellToWireState(int8_t state)
{
	if (state == (int8_t)L150_MAP_FREE)
		return 1U;
	if (state == (int8_t)L150_MAP_OCCUPIED)
		return 2U;
	return 0U;
}

static void L150_BuildFrame(void)
{
	L150_MapPose pose;
	uint16_t cell_index;
	uint16_t payload_index;
	uint8_t packed_state;
	uint8_t shift;
	int32_t x_mm;
	int32_t y_mm;
	int16_t yaw_cdeg;
	int32_t yaw_deg;
	uint16_t crc;

	memset(g_tx_frame, 0, sizeof(g_tx_frame));
	L150_GridMap_GetPose(&pose);
	memcpy(&g_tx_frame[0], "L150", 4U);
	g_tx_frame[4] = L150_VIZ_VERSION;
	g_tx_frame[5] = (uint8_t)L150_MAP_WIDTH_CELLS;
	g_tx_frame[6] = (uint8_t)L150_MAP_HEIGHT_CELLS;
	L150_WriteU16LE(&g_tx_frame[7], 100U);
	x_mm = (int32_t)(pose.x_m * 1000.0f);
	y_mm = (int32_t)(pose.y_m * 1000.0f);
	L150_WriteU32LE(&g_tx_frame[9], (uint32_t)x_mm);
	L150_WriteU32LE(&g_tx_frame[13], (uint32_t)y_mm);
	yaw_deg = (int32_t)(pose.yaw_rad * 5729.57795f);
	while (yaw_deg > 18000L)
		yaw_deg -= 36000L;
	while (yaw_deg < -18000L)
		yaw_deg += 36000L;
	yaw_cdeg = (int16_t)yaw_deg;
	L150_WriteU16LE(&g_tx_frame[17], (uint16_t)yaw_cdeg);
	L150_WriteU16LE(&g_tx_frame[19], g_frame_sequence++);

	for (cell_index = 0U;
		cell_index < (L150_MAP_WIDTH_CELLS * L150_MAP_HEIGHT_CELLS);
		cell_index++)
	{
		packed_state = L150_CellToWireState(L150_GridMap_GetCell(
			(uint16_t)(cell_index % L150_MAP_WIDTH_CELLS),
			(uint16_t)(cell_index / L150_MAP_WIDTH_CELLS)));
		payload_index = (uint16_t)(L150_VIZ_HEADER_SIZE + cell_index / 4U);
		shift = (uint8_t)((cell_index % 4U) * 2U);
		g_tx_frame[payload_index] |= (uint8_t)(packed_state << shift);
	}

	crc = L150_Crc16Ccitt(g_tx_frame,
		(uint16_t)(L150_VIZ_HEADER_SIZE + L150_VIZ_GRID_BYTES));
	L150_WriteU16LE(&g_tx_frame[L150_VIZ_FRAME_SIZE - 2U], crc);
	g_tx_offset = 0U;
	g_tx_active = 1U;
}

void L150_GridMapViz_Process(void)
{
	uint8_t sent;

	/* USART1 is the debug UART. Keep it free when printf is switched to it. */
	if (Flag_Show != 0U)
		return;

	if (g_tx_active == 0U)
	{
		if (g_loop_count < L150_VIZ_FRAME_PERIOD)
		{
			g_loop_count++;
			return;
		}
		g_loop_count = 0U;
		L150_BuildFrame();
	}

	sent = 0U;
	while (sent < L150_VIZ_SEND_CHUNK
		&& g_tx_offset < L150_VIZ_FRAME_SIZE
		&& (USART1->SR & USART_SR_TXE) != 0U)
	{
		USART1->DR = g_tx_frame[g_tx_offset++];
		sent++;
	}

	if (g_tx_offset >= L150_VIZ_FRAME_SIZE)
	{
		g_tx_offset = 0U;
		g_tx_active = 0U;
	}
}
