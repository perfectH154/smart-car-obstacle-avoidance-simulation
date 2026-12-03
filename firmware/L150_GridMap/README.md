# L150 embedded occupancy grid

This folder contains a fixed-memory C occupancy-grid mapper for the WHEELTEC
L150 C30D-SE firmware. It consumes the vendor project's completed LD14P scans,
encoder speed, and ICM45608 yaw. It does not include WHEELTEC drivers, CMSIS,
the STM32 standard peripheral library, or a vendor manual.

## What it builds

- An 8 m × 6 m local grid in RAM at 0.10 m per cell (4,800 signed-byte cells).
- A new map update for each completed 720-bin LD14P scan.
- Free-space ray updates and occupied endpoints from valid distance returns.
- A local pose estimate from average wheel speed and IMU yaw, updated at the
  existing 5 ms TIM7 rate.
- Cell queries for a later path planner. Cells begin as unknown; callers should
  keep unknown space blocked until it has been observed.
- A compact binary map stream on the existing USART1 debug output, plus a Mac
  viewer that paints unknown/free/occupied cells and the current vehicle pose.

The map is centred on the vehicle's start pose and is cleared on startup. It is
odometry-based: no scan matching, loop closure, map persistence, or Hybrid A*
planner is included. The included viewer runs on the Mac rather than the small
onboard OLED. IMU yaw drift and wheel calibration therefore limit map accuracy
over longer runs. A scan is mapped at its completion pose, so rapid motion can
smear walls.

The LD14P parser uses bin 0 as the vehicle front, increases index toward the
right, stores distance in millimetres, and provides 0.5° bins. The mapper
converts that convention into an x-forward/y-left map. The sensor offset starts
at zero; measure the LiDAR position from the rear-axle reference and call
`L150_GridMap_SetSensorOffset()` before mapping for a better alignment.

## Add it to the vendor Keil project

1. Extract the WHEELTEC standard-library ZIP locally.
2. Run this installer, pointing it at the extracted project root. It creates a
   separate `_mapping` copy and leaves the original vendor folder unchanged.

   ```sh
   python3 install_wheeltec_overlay.py \
     "/path/to/WHEELTEC_L150避障巡线小车(C30D_SE+LD14P)_标准库_2026.10.29" \
     --output "/path/to/WHEELTEC_L150_mapping"
   ```

3. Build with the toolchain already present in the copied project:

   - If the project root contains `build_gcc.py` (as in the Mac GCC conversion),
     run `python3 build_gcc.py` from that output folder. It creates
     `build/WHEELTEC-gcc.hex` and does not flash the board.
   - Otherwise, open `USER/WHEELTEC.uvprojx` in Keil MDK and build the
     `WHEELTEC` target to create `OBJ/WHEELTEC.hex`.

The installer copies the four C module files into the private local project
copy, adds both C modules to the Keil project, places the Mac viewer beside the
project, updates pose in the 5 ms control interrupt, and maps completed scans
and sends visualization frames from the foreground loop. It refuses to patch
an unexpected source layout instead of guessing.

## View the map on a Mac

The firmware sends one checksummed `L150` binary frame about once per second
through USART1 at 115200 baud. The stream pauses if the vendor firmware switches
`printf` output to USART1. Install the only extra Python package and run the
viewer with the Mac serial-port name:

```sh
python3 -m pip install pyserial
python3 l150_map_viewer.py /dev/cu.usbserial-XXXX
```

The computer needs access to the board's USART1 transmit data through a suitable
serial connection. Confirm the board pinout and voltage levels before connecting
anything. No hardware was connected or changed as part of this source update.

The GCC build was completed from a separate copy of the user's `L150-GCC`
project. The generated HEX has not been flashed or validated on the vehicle.
Its current linker script defines 512 KiB of flash; confirm that setting and
the complete backup against the exact MCU before any physical flashing.
