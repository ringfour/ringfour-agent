"""Core SLAM orchestration: map identity, registry, places and grid export.

Native data, mode transitions and localization quality belong to the selected
algorithm plugin. Standard occupancy grids remain ROS infrastructure.
"""

from __future__ import annotations

import asyncio
import logging
import math
import shutil
import struct
import zlib
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from ringfour.enums import SlamMode

from .server import RpcError

log = logging.getLogger("ringfour_agent.slam")

# Map name for places saved before the first save()/load(): they belong
# to the session's scratch map and are migrated into the named directory
# on save().
SCRATCH_MAP = "_unsaved"

QUALITY_LOST_THRESHOLD = 0.2

# map_server's trinary palette and thresholds (nav2 map_io.cpp).
#
# The two free thresholds are NOT a typo, and map_saver_cli writes exactly
# this pair. They answer different questions:
#
#   WRITING, cell -> pixel: a cell of 25 or less is free. That is the 0.25
#   in SaveParameters.
#
#   READING, pixel -> cell: map_server inverts the pixel, occ =
#   (255 - pixel) / 255. Grey is 205, so unknown comes back as 0.19608 -
#   and a free threshold of 0.25 would swallow it and turn every unknown
#   cell into free space. 0.196 sits just under it, which is the whole
#   reason for that odd-looking number.
_PX_FREE = 254
_PX_OCCUPIED = 0
_PX_UNKNOWN = 205
_CELL_FREE_MAX = 25            # writing: cell <= this is free
_CELL_OCCUPIED_MIN = 65        # writing: cell >= this is occupied
_YAML_FREE_THRESH = 0.196      # reading: keeps grey unknown, not free
_YAML_OCCUPIED_THRESH = 0.65

class SlamManager:
    """Public SLAM behavior, with backend-specific operations delegated."""

    def __init__(self, ros: Any, map_dir: str | None, plugin) -> None:
        self._ros = ros
        self.plugin = plugin
        self.map_dir = Path(map_dir or "~/.ringfour/maps").expanduser()
        self.active_map = SCRATCH_MAP
        self.quality = 0.0

    @property
    def mode(self):
        return self.plugin.mode

    def start(self, preserve_graph=False):
        self.plugin.preflight_start(preserve_graph)
        previous = self.mode
        self.plugin.start(preserve_graph)
        if previous is SlamMode.LOCALIZATION:
            source = self.map_dir / self.active_map / "places.yaml"
            if preserve_graph and source.exists():
                target = self.map_dir / SCRATCH_MAP / "places.yaml"
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(source, target)
            self.active_map = SCRATCH_MAP
        return self.mode

    def stop(self):
        self.plugin.require('stop')
        self.plugin.stop()
        return self.mode

    def save(self, name):
        self.plugin.require('save')  # Before creating directories or changing identity.
        self._check_name(name)
        target = self.map_dir / name
        existing = target / 'map_info.yaml'
        if existing.exists() and self.map_info(name).get('backend') != self.plugin.identifier:
            raise RpcError('RingfourError', f'map {name!r} belongs to another SLAM backend')
        target.mkdir(parents=True, exist_ok=True)
        reference = self.plugin.save(target, name)
        grid = self._export_grid(target)
        info = {
            'name': name, 'created_at': datetime.now(timezone.utc).isoformat(),
            'resolution': grid.get('resolution', .05),
            'dimensions': grid.get('dimensions', [0., 0.]),
            'backend': self.plugin.identifier, 'is_3d': False,
        }
        (target / 'native.yaml').write_text(yaml.safe_dump({
            'backend': self.plugin.identifier, 'reference': reference}))
        (target / 'map_info.yaml').write_text(yaml.safe_dump(info))
        places = self.map_dir / self.active_map / 'places.yaml'
        if places.exists() and places != target / 'places.yaml':
            shutil.copyfile(places, target / 'places.yaml')
        self.active_map = name
        return info

    def load(self, name):
        self.plugin.require('load')
        reference = self._reference(name)
        self.plugin.load(reference)
        self.active_map = name

    def localize(self, pose=None, name=None):
        self.plugin.require('localize')  # Never substitute an unnamed backend DB.
        name = name or self.active_map
        if name == SCRATCH_MAP:
            raise RpcError('RingfourError', 'no saved map to localize against — slam.save() first (or slam.load() a saved one)')
        reference = self._reference(name)
        self.plugin.localize(reference, self._initial_pose(pose))
        self.active_map = name

    def relocalize(self):
        self.plugin.require('relocalize')
        if self.active_map == SCRATCH_MAP:
            raise RpcError('RingfourError', 'no saved map to relocalize against')
        self.plugin.relocalize(self._reference(self.active_map), self._initial_pose(None))

    def _initial_pose(self, pose):
        if pose is not None:
            return pose
        try:
            return self._ros.get_state()['pose']
        except Exception:
            return {'x': 0., 'y': 0., 'q': {'w': 1.}}

    def saved_maps(self):
        if 'load' not in self.plugin.operations:
            return []
        names = set(self.plugin.legacy_maps(self.map_dir))
        for path in self.map_dir.glob('*/native.yaml'):
            data = yaml.safe_load(path.read_text()) or {}
            if data.get('backend') == self.plugin.identifier:
                names.add(path.parent.name)
        # Never advertise another backend's map through legacy discovery.
        return sorted(name for name in names if not (self.map_dir / name / 'map_info.yaml').exists()
                      or self.map_info(name).get('backend') == self.plugin.identifier)

    def map_info(self, name):
        self._check_name(name)
        path = self.map_dir / name / 'map_info.yaml'
        if not path.exists():
            raise RpcError('RingfourError', f'no saved map {name!r}')
        return yaml.safe_load(path.read_text())

    def _reference(self, name):
        self._check_name(name)
        target = self.map_dir / name
        if (target / 'map_info.yaml').exists():
            if self.map_info(name).get('backend') != self.plugin.identifier:
                raise RpcError('RingfourError', f'map {name!r} belongs to another SLAM backend')
        manifest = target / 'native.yaml'
        if manifest.exists():
            data = yaml.safe_load(manifest.read_text()) or {}
            if data.get('backend') != self.plugin.identifier:
                raise RpcError('RingfourError', f'map {name!r} belongs to another SLAM backend')
            return data['reference']
        legacy = self.plugin.legacy_maps(self.map_dir)
        if name in legacy:
            return legacy[name]
        raise RpcError('RingfourError', f'no saved map {name!r} (have: {self.saved_maps()})')

    def delete(self, name):
        self.plugin.require('delete')
        self._check_name(name)
        if name == self.active_map:
            raise RpcError('RingfourError', f'map {name!r} is active; switch maps first')
        reference = self._reference(name)
        self.plugin.delete(reference)
        shutil.rmtree(self.map_dir / name)

    @staticmethod
    def _check_name(name: str) -> None:
        if (not name or name.startswith((".", "_"))
                or any(c in name for c in "/\\")):
            raise RpcError("RingfourError",
                           f"bad map name {name!r} (no paths, no leading "
                           "./_; '_unsaved' is reserved)")

    def _export_grid(self, target: Path) -> dict[str, Any]:
        """Write the nav2 map_server pair, grid.png + grid.yaml.

        This used to shell out to `ros2 run nav2_map_server map_saver_cli`,
        which meant 274 MB of Nav2 in the agent's image to re-subscribe to
        /map and render a message this process is already holding. The
        rules below are map_io.cpp's, so the output is the same file the
        CLI wrote and map_server still loads it.

        Best effort, as before: if there is no map yet, the native map is
        still saved and the grid is skipped.
        """
        try:
            grid = self._ros.map_grid(wait=1.0)
        except Exception as exc:
            log.warning("no grid on /map (%s); native map saved, grid "
                        "export skipped", exc)
            return {}

        try:
            resolution = float(grid["resolution"])
            origin = grid["origin"]
            _write_png_gray(target / "grid.png", _trinary(grid["data"]))
            (target / "grid.yaml").write_text(yaml.safe_dump({
                "image": "grid.png",
                "mode": "trinary",
                "resolution": resolution,
                "origin": [float(origin["x"]), float(origin["y"]),
                           _yaw_of(origin)],
                "negate": 0,
                "occupied_thresh": _YAML_OCCUPIED_THRESH,
                "free_thresh": _YAML_FREE_THRESH,
            }, sort_keys=False))
        except (OSError, KeyError, TypeError, ValueError) as exc:
            log.warning("grid export failed (%s); native map saved", exc)
            return {}

        return {
            "resolution": resolution,
            "dimensions": [grid["width"] * resolution,
                           grid["height"] * resolution],
        }

    def sample_quality(self):
        quality = self.plugin.sample_quality()
        # The existing wire requires a number. Zero means no localization
        # evidence, never a successful estimate. Unsupported waits fail early.
        self.quality = 0.0 if quality is None else float(quality)
        if not math.isfinite(self.quality) or not 0 <= self.quality <= 1:
            self.quality = 0.0
            raise ValueError('SLAM plugin returned invalid localization quality')

    @property
    def is_lost(self) -> bool:
        return self.quality < QUALITY_LOST_THRESHOLD

    def state(self) -> dict[str, Any]:
        return {
            "mode": self.mode,
            "backend": self.plugin.identifier,
            "active_map": (None if self.active_map == SCRATCH_MAP
                           else self.active_map),
            "localization_quality": self.quality,
            "is_lost": self.is_lost,
            "saved_maps": self.saved_maps(),
            "supports_preserve_graph": "preserve_graph" in self.plugin.operations,
        }


async def run_quality_monitor(slam: SlamManager,
                              interval: float = 0.5) -> None:
    """2 Hz background sampler updating slam.quality (feeds the
    slam.localization_quality watch path and wait_for_localization)."""
    while True:
        sample = asyncio.create_task(asyncio.to_thread(slam.sample_quality))
        try:
            await asyncio.shield(sample)
        except asyncio.CancelledError:
            # Do not destroy plugin clients while a bounded sample uses them.
            await asyncio.gather(sample, return_exceptions=True)
            raise
        except Exception:
            slam.quality = 0.0
            log.exception("slam quality sample failed")
        await asyncio.sleep(interval)


def _trinary(data: np.ndarray) -> np.ndarray:
    """OccupancyGrid cells -> map_server greyscale, trinary mode.

    nav2_map_server/src/map_io.cpp: <=25 is free, >=65 is occupied, and
    everything else - including the -1 that means unknown - is grey. The
    row flip is not cosmetic: an OccupancyGrid's first row is its bottom
    edge (origin sits at the lower-left corner), an image's first row is
    its top edge, so a map written without it comes out mirrored.
    """
    known = (data >= 0) & (data <= 100)
    px = np.full(data.shape, _PX_UNKNOWN, dtype=np.uint8)
    px[known & (data <= _CELL_FREE_MAX)] = _PX_FREE
    px[known & (data >= _CELL_OCCUPIED_MIN)] = _PX_OCCUPIED
    return px[::-1]


def _write_png_gray(path: Path, pixels: np.ndarray) -> None:
    """Write an 8-bit greyscale PNG. No Pillow: the agent's dependency
    list is three packages long and this is the whole format - a signature,
    IHDR, one zlib-compressed IDAT whose scanlines each carry a leading
    filter byte, IEND."""
    height, width = pixels.shape

    def chunk(tag: bytes, payload: bytes) -> bytes:
        return (struct.pack(">I", len(payload)) + tag + payload
                + struct.pack(">I", zlib.crc32(tag + payload) & 0xFFFFFFFF))

    scanlines = b"".join(b"\x00" + row.tobytes()
                         for row in np.ascontiguousarray(pixels))
    path.write_bytes(
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(scanlines, 9))
        + chunk(b"IEND", b""))


def _yaw_of(pose: dict[str, Any]) -> float:
    q = pose.get("q") or {}
    x, y = float(q.get("x", 0.0)), float(q.get("y", 0.0))
    z, w = float(q.get("z", 0.0)), float(q.get("w", 1.0))
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
