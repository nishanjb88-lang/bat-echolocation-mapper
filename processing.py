"""
Signal processing, temporal filtering, spatial clustering, 2D occupancy grid,
and 3D spatial point-cloud builder for the Bat Echolocation Spatial Mapper.
"""

from collections import deque
from dataclasses import dataclass, field
import math
import time
from typing import Deque, Dict, List, Optional, Tuple

import numpy as np

from config import (
    MAX_PAN_ANGLE,
    MIN_PAN_ANGLE,
    PROXIMITY_CAUTION_CM,
    PROXIMITY_CRITICAL_CM,
)


@dataclass
class EchoPoint:
    pan: int
    tilt: int
    distance: float
    x: float
    y: float
    z: float
    timestamp: float
    hits: int = 1


@dataclass
class DetectedObject:
    obj_id: int
    points: List[EchoPoint]
    centroid_x: float
    centroid_y: float
    centroid_z: float
    min_dist: float
    avg_dist: float
    center_angle: float
    angular_span: float
    width_cm: float
    threat_level: str


def spherical_to_cartesian(pan_deg: float, tilt_deg: float, distance_cm: float) -> Tuple[float, float, float]:
    """
    Convert pan (15..165 deg), tilt (-30..45 deg), and distance (cm) to 3D Cartesian (cm).
    +X = right, +Y = forward, +Z = up.
    """
    pan_rad = math.radians(pan_deg)
    tilt_rad = math.radians(tilt_deg)
    horiz = distance_cm * math.cos(tilt_rad)
    x = horiz * math.cos(pan_rad)
    y = horiz * math.sin(pan_rad)
    z = distance_cm * math.sin(tilt_rad)
    return x, y, z


class OccupancyGrid2D:
    """
    Probabilistic 2D log-odds occupancy grid updated via Bresenham ray-casting.
    Covers X in [-max_range, +max_range], Y in [0, max_range].
    """

    def __init__(self, max_range_cm: float, cell_size_cm: float = 4.0):
        self.cell_size_cm = cell_size_cm
        self.cols = 0
        self.rows = 0
        self.max_range_cm = max_range_cm
        self.grid = np.zeros((1, 1), dtype=np.float32)
        self.resize(max_range_cm)

    def resize(self, max_range_cm: float) -> None:
        self.max_range_cm = max_range_cm
        self.cols = max(32, int(math.ceil((2.0 * max_range_cm) / self.cell_size_cm)))
        self.rows = max(20, int(math.ceil(max_range_cm / self.cell_size_cm)))
        self.grid = np.zeros((self.rows, self.cols), dtype=np.float32)

    def clear(self) -> None:
        self.grid.fill(0.0)

    def world_to_cell(self, x_cm: float, y_cm: float) -> Tuple[int, int]:
        col = int((x_cm + self.max_range_cm) / self.cell_size_cm)
        row = int(y_cm / self.cell_size_cm)
        return col, row

    def update_ray(self, pan_deg: float, distance_cm: Optional[float]) -> None:
        """Trace a sonar ray from sensor origin to hit point (or max_range if no hit)."""
        hit = distance_cm is not None and 0.0 < distance_cm <= self.max_range_cm
        ray_len = distance_cm if hit else self.max_range_cm * 0.96

        rad = math.radians(pan_deg)
        end_x = ray_len * math.cos(rad)
        end_y = ray_len * math.sin(rad)

        c0, r0 = self.world_to_cell(0.0, 0.0)
        c1, r1 = self.world_to_cell(end_x, end_y)

        cells = self._bresenham(c0, r0, c1, r1)
        if not cells:
            return

        # Free cells along the ray
        free_cells = cells[:-1] if hit else cells
        for c, r in free_cells:
            if 0 <= r < self.rows and 0 <= c < self.cols:
                self.grid[r, c] = max(-3.5, self.grid[r, c] - 0.18)

        # Occupied cell at impact
        if hit:
            hc, hr = cells[-1]
            if 0 <= hr < self.rows and 0 <= hc < self.cols:
                self.grid[hr, hc] = min(4.5, self.grid[hr, hc] + 0.95)
                # Slight lateral bloom to reflect ultrasonic beam cone width
                for dc, dr in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                    nc, nr = hc + dc, hr + dr
                    if 0 <= nr < self.rows and 0 <= nc < self.cols:
                        self.grid[nr, nc] = min(3.5, self.grid[nr, nc] + 0.25)

    def decay(self, factor: float = 0.997) -> None:
        self.grid *= factor

    @staticmethod
    def _bresenham(x0: int, y0: int, x1: int, y1: int) -> List[Tuple[int, int]]:
        points: List[Tuple[int, int]] = []
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        x, y = x0, y0

        max_steps = dx + dy + 2
        for _ in range(max_steps):
            points.append((x, y))
            if x == x1 and y == y1:
                break
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x += sx
            if e2 < dx:
                err += dx
                y += sy
        return points


class SonarProcessor:
    """
    Maintains raw & filtered readings, sweep trails, 2D occupancy grid,
    3D point cloud, and discrete obstacle clustering.
    """

    def __init__(self, max_range_cm: float = 150.0):
        self.max_range_cm = max_range_cm
        self.smoothing_enabled = True
        self.persistence_sec = 12.0  # 0 => infinite persistence until cleared

        # Raw per-pan history for median spike rejection
        self.raw_pan_history: Dict[int, Deque[float]] = {}
        # Latest 2D slice (either tilt==0 or latest scan per pan angle)
        self.slice_2d: Dict[int, EchoPoint] = {}
        # Full 3D bins keyed by (pan, tilt)
        self.points_3d: Dict[Tuple[int, int], EchoPoint] = {}

        # Sweep trail for phosphor fade effect: (pan, tilt, timestamp)
        self.sweep_trail: Deque[Tuple[int, int, float]] = deque(maxlen=45)
        # Recent distance waveform for live HUD sparkline
        self.distance_history: Deque[Tuple[float, float]] = deque(maxlen=140)

        self.occupancy = OccupancyGrid2D(max_range_cm=max_range_cm, cell_size_cm=4.0)

        self.latest_pan: int = 90
        self.latest_tilt: int = 0
        self.latest_raw_dist: float = -1.0
        self.latest_filtered_dist: float = -1.0
        self.total_samples: int = 0
        self.has_3d_tilt: bool = False

        self.cached_objects: List[DetectedObject] = []
        self._last_cluster_time: float = 0.0

    def set_max_range(self, max_range_cm: float) -> None:
        if abs(max_range_cm - self.max_range_cm) > 0.1:
            self.max_range_cm = max_range_cm
            self.occupancy.resize(max_range_cm)
            # Prune points beyond new max range
            self.slice_2d = {
                k: v for k, v in self.slice_2d.items() if v.distance <= max_range_cm
            }
            self.points_3d = {
                k: v for k, v in self.points_3d.items() if v.distance <= max_range_cm
            }

    def clear(self) -> None:
        self.raw_pan_history.clear()
        self.slice_2d.clear()
        self.points_3d.clear()
        self.sweep_trail.clear()
        self.distance_history.clear()
        self.occupancy.clear()
        self.cached_objects.clear()
        self.has_3d_tilt = False

    def ingest(self, pan: int, tilt: int, distance_cm: float, now: Optional[float] = None) -> None:
        """Process one incoming sonar measurement."""
        if now is None:
            now = time.monotonic()

        if pan < MIN_PAN_ANGLE or pan > MAX_PAN_ANGLE:
            return

        self.total_samples += 1
        self.latest_pan = pan
        self.latest_tilt = tilt
        self.latest_raw_dist = distance_cm
        if tilt != 0:
            self.has_3d_tilt = True

        self.sweep_trail.append((pan, tilt, now))

        valid = 2.0 <= distance_cm <= self.max_range_cm
        if not valid:
            self.latest_filtered_dist = -1.0
            self.distance_history.append((now, -1.0))
            # Clear stale point at exact bin when beam explicitly sees open space
            self.points_3d.pop((pan, tilt), None)
            if abs(tilt) <= 4:
                self.slice_2d.pop(pan, None)
                self.raw_pan_history.pop(pan, None)
                self.occupancy.update_ray(pan, None)
            return

        # Temporal spike rejection + smoothing
        filtered = distance_cm
        if self.smoothing_enabled:
            hist = self.raw_pan_history.setdefault(pan, deque(maxlen=5))
            hist.append(distance_cm)
            if len(hist) >= 3:
                arr = sorted(hist)
                med = arr[len(arr) // 2]
                # Blend median with latest reading if within reasonable delta
                if abs(distance_cm - med) > 22.0:
                    filtered = med
                else:
                    filtered = 0.6 * distance_cm + 0.4 * med

        self.latest_filtered_dist = filtered
        self.distance_history.append((now, filtered))

        x, y, z = spherical_to_cartesian(pan, tilt, filtered)
        prev = self.points_3d.get((pan, tilt))
        hits = (prev.hits + 1) if prev else 1
        pt = EchoPoint(
            pan=pan,
            tilt=tilt,
            distance=filtered,
            x=x,
            y=y,
            z=z,
            timestamp=now,
            hits=hits,
        )
        self.points_3d[(pan, tilt)] = pt

        # Update 2D slice & occupancy for near-horizontal rays
        if abs(tilt) <= 5 or not self.has_3d_tilt:
            self.slice_2d[pan] = pt
            self.occupancy.update_ray(pan, filtered)

    def prune_stale(self, now: Optional[float] = None) -> None:
        if now is None:
            now = time.monotonic()

        if self.persistence_sec > 0.0:
            cutoff = now - self.persistence_sec
            self.slice_2d = {k: v for k, v in self.slice_2d.items() if v.timestamp >= cutoff}
            self.points_3d = {k: v for k, v in self.points_3d.items() if v.timestamp >= cutoff}

        if now - self._last_cluster_time >= 0.08:
            self.cached_objects = self._compute_clusters()
            self._last_cluster_time = now

    def get_interpolated_2d(self) -> List[EchoPoint]:
        """Return spatially smoothed 2D points ordered by pan angle."""
        if not self.slice_2d:
            return []

        ordered = [self.slice_2d[a] for a in sorted(self.slice_2d.keys())]
        if not self.smoothing_enabled or len(ordered) < 3:
            return ordered

        # Light 3-point angular smoothing without distorting sharp edges
        smoothed: List[EchoPoint] = []
        for i, pt in enumerate(ordered):
            neighbors = [pt.distance]
            if i > 0 and abs(ordered[i - 1].pan - pt.pan) <= 4 and abs(ordered[i - 1].distance - pt.distance) <= 18:
                neighbors.append(ordered[i - 1].distance)
            if i + 1 < len(ordered) and abs(ordered[i + 1].pan - pt.pan) <= 4 and abs(ordered[i + 1].distance - pt.distance) <= 18:
                neighbors.append(ordered[i + 1].distance)
            d = sum(neighbors) / len(neighbors)
            x, y, z = spherical_to_cartesian(pt.pan, pt.tilt, d)
            smoothed.append(
                EchoPoint(
                    pan=pt.pan,
                    tilt=pt.tilt,
                    distance=d,
                    x=x,
                    y=y,
                    z=z,
                    timestamp=pt.timestamp,
                    hits=pt.hits,
                )
            )
        return smoothed

    def _compute_clusters(self) -> List[DetectedObject]:
        """Group contiguous 2D detections into discrete physical objects."""
        pts = self.get_interpolated_2d()
        if not pts:
            return []

        clusters: List[List[EchoPoint]] = [[pts[0]]]
        for pt in pts[1:]:
            prev = clusters[-1][-1]
            angle_gap = abs(pt.pan - prev.pan)
            dist_gap = abs(pt.distance - prev.distance)
            # Euclidean gap in cm
            euclid_gap = math.hypot(pt.x - prev.x, pt.y - prev.y)
            if angle_gap <= 6 and (dist_gap <= 18.0 or euclid_gap <= 16.0):
                clusters[-1].append(pt)
            else:
                clusters.append([pt])

        objects: List[DetectedObject] = []
        obj_idx = 1
        for grp in clusters:
            if len(grp) < 2:
                continue
            cx = sum(p.x for p in grp) / len(grp)
            cy = sum(p.y for p in grp) / len(grp)
            cz = sum(p.z for p in grp) / len(grp)
            min_d = min(p.distance for p in grp)
            avg_d = sum(p.distance for p in grp) / len(grp)
            min_a = grp[0].pan
            max_a = grp[-1].pan
            span = max(1.0, float(max_a - min_a))
            center_a = 0.5 * (min_a + max_a)
            width_cm = max(
                2.0,
                math.hypot(grp[-1].x - grp[0].x, grp[-1].y - grp[0].y),
            )
            if min_d <= PROXIMITY_CRITICAL_CM:
                threat = "CRITICAL"
            elif min_d <= PROXIMITY_CAUTION_CM:
                threat = "CAUTION"
            else:
                threat = "CLEAR"

            objects.append(
                DetectedObject(
                    obj_id=obj_idx,
                    points=grp,
                    centroid_x=cx,
                    centroid_y=cy,
                    centroid_z=cz,
                    min_dist=min_d,
                    avg_dist=avg_d,
                    center_angle=center_a,
                    angular_span=span,
                    width_cm=width_cm,
                    threat_level=threat,
                )
            )
            obj_idx += 1

        objects.sort(key=lambda o: o.min_dist)
        return objects

    def nearest_obstacle(self) -> Optional[DetectedObject]:
        if self.cached_objects:
            return self.cached_objects[0]
        return None
