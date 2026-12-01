#!/usr/bin/env python3
"""Launch LyoRobotLidar and the ROSMASTER X3 command-line tools."""

from pathlib import Path
import sys

# Support callers that load this launcher by filename as well as direct execution.
source_dir = str(Path(__file__).resolve().parent)
if source_dir not in sys.path:
    sys.path.insert(0, source_dir)

from lyo_robot.cli import main
from lyo_robot.desktop.geometry import grid_to_world, world_to_grid
from lyo_robot.mapping_3d import rtabmap, rtabmap_guard_prefix

__all__ = ["main", "grid_to_world", "world_to_grid", "rtabmap", "rtabmap_guard_prefix"]


if __name__ == "__main__":
    raise SystemExit(main())
