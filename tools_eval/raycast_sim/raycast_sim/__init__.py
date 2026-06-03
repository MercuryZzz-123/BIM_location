"""Mid-360 style raycast simulation utilities."""

from pathlib import Path

from .raycast import simulate_scan
from .rosbag_writer import write_rosbag
from .sensor_model import MID360
from .window import simulate_window

# Keep the directory layout from docs/raycast_sim.md while allowing
# `python -m raycast_sim.scripts.viz_scan` from this tool root.
_TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(_TOOL_ROOT) not in __path__:
    __path__.append(str(_TOOL_ROOT))

__all__ = ["MID360", "simulate_scan", "simulate_window", "write_rosbag"]
