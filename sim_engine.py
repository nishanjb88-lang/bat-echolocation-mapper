"""
Physics-based virtual echolocation simulator.
Allows testing 2D & 3D spatial mapping, clustering, and proximity alerts
without physical Arduino hardware attached.
"""

import math
import random
import time
from typing import List, Tuple

from config import MAX_PAN_ANGLE, MIN_PAN_ANGLE


class VirtualRoomSimulator:
    """
    Simulates an HC-SR04 mounted on a pan (or pan-tilt) servo scanning a room
    containing angled walls, pillars, an overhead bridge/arch, and a moving target.
    """

    def __init__(self) -> None:
        self.pan: int = MIN_PAN_ANGLE
        self.pan_dir: int = 1
        self.tilt: int = 0
        self.tilt_dir: int = 1
        self.step_deg: int = 2
        self.tilt_enabled: bool = False
        self.max_range_cm: float = 150.0
        self.paused: bool = False

        self._last_step_t: float = time.monotonic()
        self._start_t: float = time.monotonic()

    def set_tilt_enabled(self, enabled: bool) -> None:
        self.tilt_enabled = enabled
        if not enabled:
            self.tilt = 0
        else:
            self.tilt = -12
            self.tilt_dir = 1

    def step(self) -> List[Tuple[int, int, float]]:
        """Advance virtual servo and emit simulated (pan, tilt, distance_cm) packets."""
        if self.paused:
            return []

        now = time.monotonic()
        # ~45 readings/sec in precision mode, faster in 3D mode
        interval = 0.014 if self.tilt_enabled else 0.022
        if now - self._last_step_t < interval:
            return []

        packets: List[Tuple[int, int, float]] = []
        steps_due = min(3, int((now - self._last_step_t) / interval))
        self._last_step_t = now

        for _ in range(steps_due):
            dist = self._sample_cone(self.pan, self.tilt, now - self._start_t)
            packets.append((self.pan, self.tilt, dist))
            self._advance_angles()

        return packets

    def _advance_angles(self) -> None:
        self.pan += self.pan_dir * self.step_deg
        if self.pan >= MAX_PAN_ANGLE:
            self.pan = MAX_PAN_ANGLE
            self.pan_dir = -1
            self._step_tilt()
        elif self.pan <= MIN_PAN_ANGLE:
            self.pan = MIN_PAN_ANGLE
            self.pan_dir = 1
            self._step_tilt()

    def _step_tilt(self) -> None:
        if not self.tilt_enabled:
            self.tilt = 0
            return
        self.tilt += self.tilt_dir * 4
        if self.tilt >= 28:
            self.tilt = 28
            self.tilt_dir = -1
        elif self.tilt <= -12:
            self.tilt = -12
            self.tilt_dir = 1

    def _sample_cone(self, pan_deg: float, tilt_deg: float, elapsed: float) -> float:
        """Simulate ~8° ultrasonic cone by taking the closest echo across sub-rays."""
        best = self.max_range_cm + 50.0
        for d_pan in (-3.0, 0.0, 3.0):
            for d_tilt in ((-2.0, 0.0, 2.0) if self.tilt_enabled else (0.0,)):
                d = self._raycast(pan_deg + d_pan, tilt_deg + d_tilt, elapsed)
                if 0.0 < d < best:
                    best = d

        if best > self.max_range_cm:
            return -1.0

        # Realistic HC-SR04 Gaussian jitter + rare 1.5% multipath spike
        if random.random() < 0.015:
            best += random.uniform(18.0, 42.0)
        else:
            best += random.gauss(0.0, 0.55)

        if best < 2.0 or best > self.max_range_cm:
            return -1.0
        return round(best, 2)

    def _raycast(self, pan_deg: float, tilt_deg: float, elapsed: float) -> float:
        pan_rad = math.radians(pan_deg)
        tilt_rad = math.radians(tilt_deg)
        dx = math.cos(tilt_rad) * math.cos(pan_rad)
        dy = math.cos(tilt_rad) * math.sin(pan_rad)
        dz = math.sin(tilt_rad)

        closest = 9999.0

        # 1. Floor plane at z = -18 cm (sensor mounted 18cm above desk/ground)
        if dz < -0.02:
            t_floor = -18.0 / dz
            if 5.0 < t_floor < closest:
                closest = t_floor

        # 2. Angled back-left wall segment: from (-125, 85) to (-15, 138), height -18..65 cm
        t_wall1 = self._ray_segment_2d(dx, dy, -125.0, 85.0, -15.0, 138.0)
        if t_wall1 and -18.0 <= t_wall1 * dz <= 65.0:
            closest = min(closest, t_wall1)

        # 3. Back-right wall segment: from (25, 135) to (135, 78), height -18..65 cm
        t_wall2 = self._ray_segment_2d(dx, dy, 25.0, 135.0, 135.0, 78.0)
        if t_wall2 and -18.0 <= t_wall2 * dz <= 65.0:
            closest = min(closest, t_wall2)

        # 4. Left cylindrical pillar centered at (-56, 62), radius 11 cm, height -18..55 cm
        t_pil1 = self._ray_circle_2d(dx, dy, -56.0, 62.0, 11.0)
        if t_pil1 and -18.0 <= t_pil1 * dz <= 55.0:
            closest = min(closest, t_pil1)

        # 5. Right angled box front face: (42, 68) to (72, 82), height -18..34 cm
        t_box = self._ray_segment_2d(dx, dy, 42.0, 68.0, 72.0, 82.0)
        if t_box and -18.0 <= t_box * dz <= 34.0:
            closest = min(closest, t_box)
        t_box_side = self._ray_segment_2d(dx, dy, 42.0, 68.0, 35.0, 92.0)
        if t_box_side and -18.0 <= t_box_side * dz <= 34.0:
            closest = min(closest, t_box_side)

        # 6. Overhead arch/beam (visible in 3D Pan-Tilt mode): (-28, 86) to (28, 86), z in [16..38]
        t_arch = self._ray_segment_2d(dx, dy, -28.0, 86.0, 28.0, 86.0)
        if t_arch and 16.0 <= t_arch * dz <= 38.0:
            closest = min(closest, t_arch)

        # 7. Dynamic moving target (e.g., hand/drone patrolling)
        mx = 32.0 * math.sin(elapsed * 0.55)
        my = 42.0 + 18.0 * math.cos(elapsed * 0.42)
        t_mov = self._ray_circle_2d(dx, dy, mx, my, 8.5)
        if t_mov and -12.0 <= t_mov * dz <= 26.0:
            closest = min(closest, t_mov)

        return closest

    @staticmethod
    def _ray_segment_2d(
        dx: float, dy: float, x1: float, y1: float, x2: float, y2: float
    ) -> float | None:
        sx = x2 - x1
        sy = y2 - y1
        denom = dx * sy - dy * sx
        if abs(denom) < 1e-6:
            return None
        t = (x1 * sy - y1 * sx) / denom
        u = (x1 * dy - y1 * dx) / denom
        if t > 2.0 and 0.0 <= u <= 1.0:
            return t
        return None

    @staticmethod
    def _ray_circle_2d(
        dx: float, dy: float, cx: float, cy: float, r: float
    ) -> float | None:
        a = dx * dx + dy * dy
        if a < 1e-8:
            return None
        b = -2.0 * (dx * cx + dy * cy)
        c = cx * cx + cy * cy - r * r
        disc = b * b - 4.0 * a * c
        if disc < 0.0:
            return None
        sq = math.sqrt(disc)
        t1 = (-b - sq) / (2.0 * a)
        t2 = (-b + sq) / (2.0 * a)
        if t1 > 2.0:
            return t1
        if t2 > 2.0:
            return t2
        return None
