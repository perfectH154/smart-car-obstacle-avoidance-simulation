#!/usr/bin/env python3
"""Install the L150 occupancy-grid module into a separate vendor-project copy.

The WHEELTEC source tree remains local to the user and is never copied into
this repository.  This script creates a sibling build folder so the original
vendor project is left untouched.
"""

from __future__ import annotations

import argparse
import re
import shutil
from pathlib import Path


PROJECT_RELATIVE = Path("USER") / "WHEELTEC.uvprojx"
MAPPING_FILES = (
    "L150_GridMap.c",
    "L150_GridMap.h",
    "L150_GridMapViz.c",
    "L150_GridMapViz.h",
)


def locate_project_root(candidate: Path) -> Path:
    candidate = candidate.expanduser().resolve()
    if (candidate / PROJECT_RELATIVE).is_file():
        return candidate
    matches = list(candidate.rglob(str(PROJECT_RELATIVE).replace("/", "\\")))
    if not matches:
        matches = list(candidate.rglob("WHEELTEC.uvprojx"))
    matches = [p for p in matches if p.parent.name == "USER"]
    if len(matches) != 1:
        raise RuntimeError(
            "Could not identify exactly one USER/WHEELTEC.uvprojx under "
            f"{candidate}; extract the vendor ZIP first or pass its project root."
        )
    return matches[0].parent.parent


def insert_once(path: Path, anchor: bytes, addition: bytes, label: str) -> None:
    data = path.read_bytes()
    if addition.strip() in data:
        return
    if data.count(anchor) != 1:
        raise RuntimeError(
            f"Expected one integration point for {label} in {path}; "
            "the vendor source version may have changed."
        )
    newline = b"\r\n" if b"\r\n" in data else b"\n"
    if not addition.endswith(newline):
        addition += newline
    path.write_bytes(data.replace(anchor, anchor + newline + addition, 1))


def add_project_source(project_file: Path) -> None:
    text = project_file.read_text(encoding="utf-8")
    pattern = re.compile(
        r"(<GroupName>CONTROL</GroupName>\s*<Files>)([\s\S]*?)(</Files>)"
    )
    newline = "\r\n" if "\r\n" in text else "\n"
    for filename in ("L150_GridMap.c", "L150_GridMapViz.c"):
        if filename in text:
            continue
        match = pattern.search(text)
        if match is None:
            raise RuntimeError(f"Could not find the CONTROL source group in {project_file}")
        source_entry = newline.join(
            (
                "            <File>",
                f"              <FileName>{filename}</FileName>",
                "              <FileType>1</FileType>",
                f"              <FilePath>..\\CONTROL\\{filename}</FilePath>",
                "            </File>",
            )
        )
        updated_group = match.group(1) + match.group(2) + source_entry + newline + match.group(3)
        text = text[: match.start()] + updated_group + text[match.end() :]
    project_file.write_bytes(text.encode("utf-8"))


def patch_project(project_root: Path, overlay_dir: Path) -> None:
    control_c = project_root / "CONTROL" / "control.c"
    main_c = project_root / "USER" / "main.c"
    project_file = project_root / PROJECT_RELATIVE

    if not control_c.is_file() or not main_c.is_file() or not project_file.is_file():
        raise RuntimeError("The input is missing a required WHEELTEC project file.")

    for filename in MAPPING_FILES:
        shutil.copy2(overlay_dir / filename, project_root / "CONTROL" / filename)
    shutil.copy2(overlay_dir / "l150_map_viewer.py", project_root / "l150_map_viewer.py")

    insert_once(
        control_c,
        b'#include "control.h"',
        b'#include "L150_GridMap.h"',
        "control module include",
    )
    insert_once(
        control_c,
        b"\t\tGet_Velocity_Form_Encoder();",
        b"\t\tL150_GridMap_UpdateOdometry(\n"
        b"\t\t\t(Velocity_Left + Velocity_Right) / 2000.0f, Yaw);",
        "5 ms odometry update",
    )

    insert_once(
        main_c,
        b'#include "vehicle_init.h"',
        b'#include "L150_GridMap.h"',
        "main module include",
    )
    insert_once(
        main_c,
        b"    Encoder_Init_TIM3();",
        b"    L150_GridMap_Init();",
        "mapping initialization before TIM7",
    )
    insert_once(
        main_c,
        b"\t\tVehicle_Select();",
        b"\t\tL150_GridMap_Process();",
        "foreground scan mapping call",
    )
    insert_once(
        main_c,
        b"\t\tL150_GridMap_Process();",
        b"\t\tL150_GridMapViz_Process();",
        "foreground map streaming call",
    )
    insert_once(
        main_c,
        b'#include "L150_GridMap.h"',
        b'#include "L150_GridMapViz.h"',
        "visualizer module include",
    )
    add_project_source(project_file)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "vendor_project",
        type=Path,
        help="Extracted WHEELTEC project root, or a folder containing it",
    )
    parser.add_argument(
        "--output",
        type=Path,
        help="New output folder; defaults to <vendor-folder>_mapping",
    )
    args = parser.parse_args()

    source_root = locate_project_root(args.vendor_project)
    output_root = args.output.expanduser().resolve() if args.output else source_root.with_name(
        source_root.name + "_mapping"
    )
    if output_root.exists():
        raise RuntimeError(f"Output folder already exists: {output_root}")
    if output_root == source_root or source_root in output_root.parents:
        raise RuntimeError("Choose an output folder outside the vendor project folder.")

    shutil.copytree(source_root, output_root)
    try:
        patch_project(output_root, Path(__file__).resolve().parent)
    except Exception:
        shutil.rmtree(output_root, ignore_errors=True)
        raise

    print(f"Created mapped firmware project: {output_root}")
    if (output_root / "build_gcc.py").is_file():
        print(f"GCC build: cd {output_root} && python3 build_gcc.py")
        print(f"Expected output: {output_root / 'build' / 'WHEELTEC-gcc.hex'}")
    else:
        print(f"Keil project: {output_root / PROJECT_RELATIVE}")
        print("Build the WHEELTEC target in Keil MDK to create OBJ/WHEELTEC.hex.")
    print("This script only builds project files; it never flashes a board.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
