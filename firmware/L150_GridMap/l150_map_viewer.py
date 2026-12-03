#!/usr/bin/env python3
"""Show L150 occupancy-map frames received from the USART1 serial stream."""

from __future__ import annotations

import argparse
import math
import struct
import tkinter as tk
from tkinter import messagebox

try:
    import serial
except ImportError as exc:
    raise SystemExit("Missing pyserial. Install it with: python3 -m pip install pyserial") from exc


MAGIC = b"L150"
HEADER = struct.Struct("<4sBBBHiihH")
WIDTH = 80
HEIGHT = 60
GRID_BYTES = WIDTH * HEIGHT // 4
FRAME_SIZE = HEADER.size + GRID_BYTES + 2
CELL_PX = 9
COLORS = {0: "#aeb7c2", 1: "#f4f6f8", 2: "#18212b"}


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def decode_frame(frame: bytes) -> dict:
    magic, version, width, height, resolution_mm, x_mm, y_mm, yaw_cdeg, sequence = HEADER.unpack_from(frame)
    if magic != MAGIC or version != 1 or width != WIDTH or height != HEIGHT or resolution_mm != 100:
        raise ValueError("Unsupported L150 map frame")
    payload = frame[HEADER.size:-2]
    cells = []
    for value in payload:
        cells.extend((value >> shift) & 0x03 for shift in (0, 2, 4, 6))
    return {
        "cells": cells,
        "x_m": x_mm / 1000.0,
        "y_m": y_mm / 1000.0,
        "yaw_rad": yaw_cdeg / 100.0 * 3.141592653589793 / 180.0,
        "sequence": sequence,
    }


class MapViewer:
    def __init__(self, port: str, baud: int) -> None:
        self.root = tk.Tk()
        self.root.title("WHEELTEC L150 实时建图")
        self.canvas = tk.Canvas(self.root, width=WIDTH * CELL_PX, height=HEIGHT * CELL_PX, bg=COLORS[0], highlightthickness=0)
        self.canvas.pack(padx=12, pady=12)
        self.status = tk.StringVar(value=f"等待串口数据：{port} @ {baud}")
        tk.Label(self.root, textvariable=self.status, anchor="w").pack(fill="x", padx=12, pady=(0, 10))
        self.cell_items = []
        for row in range(HEIGHT):
            for col in range(WIDTH):
                x0, y0 = col * CELL_PX, row * CELL_PX
                self.cell_items.append(self.canvas.create_rectangle(
                    x0, y0, x0 + CELL_PX, y0 + CELL_PX,
                    fill=COLORS[0], outline="",
                ))
        self.robot = self.canvas.create_polygon(0, 0, 0, 0, 0, 0, fill="#e53935", outline="#7f0000")
        try:
            self.serial = serial.Serial(port, baudrate=baud, timeout=0)
        except Exception as exc:
            messagebox.showerror("串口无法打开", str(exc))
            raise
        self.buffer = bytearray()
        self.frames = 0
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.after(10, self.poll)

    def poll(self) -> None:
        incoming = self.serial.read(max(1, min(8192, self.serial.in_waiting or 1)))
        if incoming:
            self.buffer.extend(incoming)
            self.parse_buffer()
        self.root.after(10, self.poll)

    def parse_buffer(self) -> None:
        while True:
            start = self.buffer.find(MAGIC)
            if start < 0:
                if len(self.buffer) > len(MAGIC) - 1:
                    del self.buffer[: -(len(MAGIC) - 1)]
                return
            if start:
                del self.buffer[:start]
            if len(self.buffer) < FRAME_SIZE:
                return
            frame = bytes(self.buffer[:FRAME_SIZE])
            expected = int.from_bytes(frame[-2:], "little")
            if crc16_ccitt(frame[:-2]) != expected:
                del self.buffer[0]
                continue
            del self.buffer[:FRAME_SIZE]
            self.draw(decode_frame(frame))

    def draw(self, data: dict) -> None:
        cells = data["cells"]
        for map_row in range(HEIGHT):
            screen_row = HEIGHT - 1 - map_row
            for col in range(WIDTH):
                map_index = map_row * WIDTH + col
                screen_index = screen_row * WIDTH + col
                self.canvas.itemconfigure(
                    self.cell_items[screen_index], fill=COLORS.get(cells[map_index], COLORS[0])
                )
        # Map y grows leftward in the vehicle frame; screen y grows downward.
        gx = (data["x_m"] + 4.0) / 0.1
        gy = (data["y_m"] + 3.0) / 0.1
        cx = gx * CELL_PX
        cy = (HEIGHT - gy) * CELL_PX
        yaw = data["yaw_rad"]
        nose = (cx + 10 * CELL_PX * math.cos(yaw), cy - 10 * CELL_PX * math.sin(yaw))
        left = (cx - 4 * CELL_PX * math.cos(yaw) - 3 * CELL_PX * math.sin(yaw),
                cy + 4 * CELL_PX * math.sin(yaw) - 3 * CELL_PX * math.cos(yaw))
        right = (cx - 4 * CELL_PX * math.cos(yaw) + 3 * CELL_PX * math.sin(yaw),
                 cy + 4 * CELL_PX * math.sin(yaw) + 3 * CELL_PX * math.cos(yaw))
        self.canvas.coords(self.robot, *nose, *left, *right)
        self.frames += 1
        self.status.set(
            f"帧 {self.frames} | 位姿 x={data['x_m']:.2f} m, y={data['y_m']:.2f} m, "
            f"航向={data['yaw_rad'] * 180 / 3.141592653589793:.1f}° | 灰=未知 白=空闲 黑=障碍"
        )

    def close(self) -> None:
        self.serial.close()
        self.root.destroy()

    def run(self) -> None:
        self.root.mainloop()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="Mac serial device, e.g. /dev/cu.usbserial-XXXX")
    parser.add_argument("--baud", type=int, default=115200)
    args = parser.parse_args()
    MapViewer(args.port, args.baud).run()


if __name__ == "__main__":
    main()
