"""
Interactive 3D Perspective Spatial Renderer using NumPy + Pygame.
Supports:
  - Orbit (left-drag), Pan (right-drag), Zoom (mouse wheel)
  - Extruded 3D obstacle wall ribbons for 2D pan scans
  - True 3D multi-elevation point cloud + floor drop-lines for 3D pan-tilt scans
  - Volumetric sonar scan cone, 3D floor grid, range rings, and axis gizmo
"""

import math
import time
from typing import Dict, List, Optional, Tuple

import numpy as np
import pygame

from config import (
    MAX_PAN_ANGLE,
    MIN_PAN_ANGLE,
    Theme,
    distance_to_color,
    lerp_color,
)
from processing import EchoPoint, SonarProcessor


SENSOR_MOUNT_Z_CM = 18.0


class Camera3D:
    """Orbiting 3D perspective camera."""

    def __init__(self, max_range_cm: float = 150.0) -> None:
        self.yaw_deg: float = -34.0
        self.pitch_deg: float = 29.0
        self.distance: float = max_range_cm * 1.48
        self.target: np.ndarray = np.array([0.0, max_range_cm * 0.48, 12.0], dtype=np.float64)
        self.fov_factor: float = 1.05
        self.preset_name: str = "Isometric"

    def reset(self, max_range_cm: float, preset: str = "Isometric") -> None:
        self.preset_name = preset
        if preset == "Top":
            self.yaw_deg = 0.0
            self.pitch_deg = 78.0
            self.distance = max_range_cm * 1.55
            self.target = np.array([0.0, max_range_cm * 0.48, 0.0], dtype=np.float64)
        elif preset == "Bat POV":
            self.yaw_deg = 0.0
            self.pitch_deg = 9.0
            self.distance = max_range_cm * 0.72
            self.target = np.array([0.0, max_range_cm * 0.42, 18.0], dtype=np.float64)
        else:  # Isometric
            self.yaw_deg = -34.0
            self.pitch_deg = 29.0
            self.distance = max_range_cm * 1.48
            self.target = np.array([0.0, max_range_cm * 0.48, 12.0], dtype=np.float64)

    def orbit(self, dx_px: float, dy_px: float) -> None:
        self.yaw_deg = (self.yaw_deg + dx_px * 0.42) % 360.0
        self.pitch_deg = max(4.0, min(86.0, self.pitch_deg + dy_px * 0.35))

    def pan(self, dx_px: float, dy_px: float) -> None:
        yaw = math.radians(self.yaw_deg)
        right = np.array([math.cos(yaw), math.sin(yaw), 0.0], dtype=np.float64)
        forward = np.array([-math.sin(yaw), math.cos(yaw), 0.0], dtype=np.float64)
        scale = self.distance * 0.0018
        self.target -= right * (dx_px * scale)
        self.target += forward * (dy_px * scale)

    def zoom(self, wheel_delta: float) -> None:
        factor = 0.88 if wheel_delta > 0 else 1.13
        self.distance = max(35.0, min(700.0, self.distance * factor))

    def build_basis(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        yaw = math.radians(self.yaw_deg)
        pitch = math.radians(self.pitch_deg)
        cam_offset = np.array(
            [
                self.distance * math.cos(pitch) * math.sin(yaw),
                -self.distance * math.cos(pitch) * math.cos(yaw),
                self.distance * math.sin(pitch),
            ],
            dtype=np.float64,
        )
        cam_pos = self.target + cam_offset
        forward = self.target - cam_pos
        forward /= max(1e-9, float(np.linalg.norm(forward)))

        world_up = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        right = np.cross(forward, world_up)
        r_norm = float(np.linalg.norm(right))
        if r_norm < 1e-6:
            right = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        else:
            right /= r_norm
        up = np.cross(right, forward)
        return cam_pos, right, up, forward


def _project_batch(
    pts: np.ndarray,
    cam_pos: np.ndarray,
    right: np.ndarray,
    up: np.ndarray,
    forward: np.ndarray,
    cx_screen: float,
    cy_screen: float,
    focal_px: float,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Vectorized perspective projection of (N, 3) points.
    Returns (sx, sy, depth) arrays. Points behind near-plane have depth <= 4.0.
    """
    rel = pts - cam_pos
    x_cam = rel @ right
    y_cam = rel @ up
    z_cam = rel @ forward

    safe_z = np.maximum(z_cam, 4.0)
    sx = cx_screen + (x_cam / safe_z) * focal_px
    sy = cy_screen - (y_cam / safe_z) * focal_px
    return sx, sy, z_cam


def _project_one(
    pt: Tuple[float, float, float],
    cam_pos: np.ndarray,
    right: np.ndarray,
    up: np.ndarray,
    forward: np.ndarray,
    cx_screen: float,
    cy_screen: float,
    focal_px: float,
) -> Optional[Tuple[int, int, float]]:
    rel = np.array(pt, dtype=np.float64) - cam_pos
    z_cam = float(np.dot(rel, forward))
    if z_cam <= 4.0:
        return None
    x_cam = float(np.dot(rel, right))
    y_cam = float(np.dot(rel, up))
    sx = int(cx_screen + (x_cam / z_cam) * focal_px)
    sy = int(cy_screen - (y_cam / z_cam) * focal_px)
    return sx, sy, z_cam


def draw_3d_view(
    surface: pygame.Surface,
    rect: pygame.Rect,
    processor: SonarProcessor,
    camera: Camera3D,
    theme: Theme,
    fonts: Dict[str, pygame.font.Font],
    show_grid: bool = True,
    show_extrusion: bool = True,
) -> None:
    """Render interactive 3D spatial echolocation scene."""
    prev_clip = surface.get_clip()
    surface.set_clip(rect)
    pygame.draw.rect(surface, theme.bg, rect)

    max_range = processor.max_range_cm
    now = time.monotonic()
    cam_pos, right, up, forward = camera.build_basis()
    cx_scr = rect.centerx
    cy_scr = rect.centery + int(rect.height * 0.04)
    focal_px = min(rect.width, rect.height) * camera.fov_factor

    def proj(p: Tuple[float, float, float]) -> Optional[Tuple[int, int, float]]:
        return _project_one(p, cam_pos, right, up, forward, cx_scr, cy_scr, focal_px)

    # 1. 3D Floor Cartesian Grid (z = 0)
    if show_grid:
        grid_step = 25.0 if max_range <= 160 else 40.0
        extent = max_range * 1.05
        gx = -extent
        while gx <= extent + 0.1:
            p1 = proj((gx, 0.0, 0.0))
            p2 = proj((gx, extent, 0.0))
            if p1 and p2:
                pygame.draw.line(surface, theme.grid, p1[:2], p2[:2], 1)
            gx += grid_step
        gy = 0.0
        while gy <= extent + 0.1:
            p1 = proj((-extent, gy, 0.0))
            p2 = proj((extent, gy, 0.0))
            if p1 and p2:
                pygame.draw.line(surface, theme.grid, p1[:2], p2[:2], 1)
            gy += grid_step

    # 2. 3D Polar Range Arcs & Sector Spokes on Floor (z = 0)
    ring_count = 4 if max_range <= 120 else 5
    for ri in range(1, ring_count + 1):
        r = (max_range / ring_count) * ri
        arc_pts: List[Tuple[int, int]] = []
        for ang in range(MIN_PAN_ANGLE, MAX_PAN_ANGLE + 1, 5):
            rad = math.radians(ang)
            p = proj((r * math.cos(rad), r * math.sin(rad), 0.0))
            if p:
                arc_pts.append(p[:2])
        if len(arc_pts) >= 2:
            pygame.draw.lines(surface, theme.ring, False, arc_pts, 1)

    for ang in (15, 45, 90, 135, 165):
        rad = math.radians(ang)
        p0 = proj((0.0, 0.0, 0.0))
        p1 = proj((max_range * math.cos(rad), max_range * math.sin(rad), 0.0))
        if p0 and p1:
            pygame.draw.line(surface, theme.ring, p0[:2], p1[:2], 1)

    # 3. 3D Volumetric Sonar Beam Cone (origin at sensor mount z = SENSOR_MOUNT_Z_CM)
    overlay = pygame.Surface((rect.width, rect.height), pygame.SRCALPHA)
    pan_rad = math.radians(processor.latest_pan)
    tilt_rad = math.radians(processor.latest_tilt)
    beam_r = (
        processor.latest_filtered_dist
        if 0 < processor.latest_filtered_dist <= max_range
        else max_range
    )
    p_orig = proj((0.0, 0.0, SENSOR_MOUNT_Z_CM))
    cone_tips = []
    for dp in (-4.0, 4.0):
        pr = math.radians(processor.latest_pan + dp)
        tr = math.radians(processor.latest_tilt)
        hx = beam_r * math.cos(tr) * math.cos(pr)
        hy = beam_r * math.cos(tr) * math.sin(pr)
        hz = max(0.0, SENSOR_MOUNT_Z_CM + beam_r * math.sin(tr))
        pt_s = proj((hx, hy, hz))
        if pt_s:
            cone_tips.append((pt_s[0] - rect.left, pt_s[1] - rect.top))
    if p_orig and len(cone_tips) == 2:
        ox_l, oy_l = p_orig[0] - rect.left, p_orig[1] - rect.top
        pygame.draw.polygon(
            overlay,
            (*theme.beam, 48),
            [(ox_l, oy_l), cone_tips[0], cone_tips[1]],
        )

    # 4. 3D Obstacle Rendering
    if processor.has_3d_tilt:
        # True 3D multi-elevation point cloud mode
        pts_3d = list(processor.points_3d.values())
        if pts_3d:
            arr = np.array(
                [[p.x, p.y, max(0.0, SENSOR_MOUNT_Z_CM + p.z)] for p in pts_3d],
                dtype=np.float64,
            )
            floor_arr = arr.copy()
            floor_arr[:, 2] = 0.0

            sx, sy, depths = _project_batch(
                arr, cam_pos, right, up, forward, cx_scr, cy_scr, focal_px
            )
            fsx, fsy, fdepths = _project_batch(
                floor_arr, cam_pos, right, up, forward, cx_scr, cy_scr, focal_px
            )

            order = np.argsort(-depths)  # back-to-front
            for idx in order:
                if depths[idx] <= 4.0:
                    continue
                pt = pts_3d[idx]
                col = distance_to_color(pt.distance, max_range, theme)
                px_x, px_y = int(sx[idx]), int(sy[idx])
                if not rect.inflate(40, 40).collidepoint(px_x, px_y):
                    continue

                # Vertical drop-line to floor shadow for crystal-clear 3D elevation perception
                if fdepths[idx] > 4.0:
                    fx, fy = int(fsx[idx]), int(fsy[idx])
                    shadow_col = lerp_color(theme.bg, col, 0.32)
                    pygame.draw.line(surface, shadow_col, (fx, fy), (px_x, px_y), 1)
                    pygame.draw.circle(surface, shadow_col, (fx, fy), 2)

                radius = max(2, min(6, int(650.0 / max(40.0, depths[idx]))))
                pygame.draw.circle(surface, col, (px_x, px_y), radius)
                pygame.draw.circle(surface, theme.text, (px_x, px_y), max(1, radius // 3))
    else:
        # 2.5D Extruded Obstacle Walls & Columns from 2D sweep
        pts_2d = processor.get_interpolated_2d()
        if pts_2d:
            # Build wall quad strips for contiguous neighbors, plus point pillars
            draw_items = []  # (avg_depth, kind, data)
            wall_h = 36.0

            for i, pt in enumerate(pts_2d):
                col = distance_to_color(pt.distance, max_range, theme)
                age_fade = 1.0
                if processor.persistence_sec > 0:
                    age_fade = max(0.3, 1.0 - (now - pt.timestamp) / processor.persistence_sec)
                col = lerp_color(theme.bg, col, age_fade)

                p_bot = proj((pt.x, pt.y, 0.0))
                p_top = proj((pt.x, pt.y, wall_h))
                if p_bot and p_top:
                    draw_items.append((0.5 * (p_bot[2] + p_top[2]), "pillar", (p_bot, p_top, col)))

                if show_extrusion and i + 1 < len(pts_2d):
                    nxt = pts_2d[i + 1]
                    if abs(nxt.pan - pt.pan) <= 6 and abs(nxt.distance - pt.distance) <= 20.0:
                        q0 = p_bot
                        q1 = p_top
                        q2 = proj((nxt.x, nxt.y, wall_h))
                        q3 = proj((nxt.x, nxt.y, 0.0))
                        if q0 and q1 and q2 and q3:
                            avg_d = 0.25 * (q0[2] + q1[2] + q2[2] + q3[2])
                            col2 = distance_to_color(nxt.distance, max_range, theme)
                            wcol = lerp_color(col, col2, 0.5)
                            draw_items.append((avg_d, "quad", (q0, q1, q2, q3, wcol)))

            draw_items.sort(key=lambda item: -item[0])

            for _, kind, data in draw_items:
                if kind == "quad":
                    q0, q1, q2, q3, wcol = data
                    poly_local = [
                        (q0[0] - rect.left, q0[1] - rect.top),
                        (q1[0] - rect.left, q1[1] - rect.top),
                        (q2[0] - rect.left, q2[1] - rect.top),
                        (q3[0] - rect.left, q3[1] - rect.top),
                    ]
                    pygame.draw.polygon(overlay, (*wcol, 95), poly_local)
                    # Glowing top & bottom ridges
                    pygame.draw.line(surface, wcol, q1[:2], q2[:2], 2)
                    pygame.draw.line(surface, lerp_color(theme.bg, wcol, 0.5), q0[:2], q3[:2], 1)
                elif kind == "pillar":
                    p_bot, p_top, col = data
                    pygame.draw.line(surface, lerp_color(theme.bg, col, 0.7), p_bot[:2], p_top[:2], 2)
                    pygame.draw.circle(surface, col, p_top[:2], 3)

    surface.blit(overlay, rect.topleft)

    # 5. Sensor Head Beacon + Active Beam Line
    p_base = proj((0.0, 0.0, 0.0))
    if p_base and p_orig:
        pygame.draw.line(surface, theme.muted, p_base[:2], p_orig[:2], 2)
        pygame.draw.circle(surface, theme.primary, p_orig[:2], 6)
        pygame.draw.circle(surface, theme.text, p_orig[:2], 2)

        tx = beam_r * math.cos(tilt_rad) * math.cos(pan_rad)
        ty = beam_r * math.cos(tilt_rad) * math.sin(pan_rad)
        tz = max(0.0, SENSOR_MOUNT_Z_CM + beam_r * math.sin(tilt_rad))
        p_tip = proj((tx, ty, tz))
        if p_tip:
            pygame.draw.line(surface, theme.beam, p_orig[:2], p_tip[:2], 2)

    # 6. 3D Axis Triad Gizmo (bottom-left)
    gx0, gy0 = rect.left + 44, rect.bottom - 44
    axis_len = 22.0
    axes = [
        ("X", np.array([1.0, 0.0, 0.0]), theme.danger),
        ("Y", np.array([0.0, 1.0, 0.0]), theme.safe),
        ("Z", np.array([0.0, 0.0, 1.0]), theme.secondary),
    ]
    for label, vec, acol in axes:
        vx = float(np.dot(vec, right)) * axis_len
        vy = -float(np.dot(vec, up)) * axis_len
        ex, ey = int(gx0 + vx), int(gy0 + vy)
        pygame.draw.line(surface, acol, (gx0, gy0), (ex, ey), 2)
        t_surf = fonts["xs"].render(label, True, acol)
        surface.blit(t_surf, (ex - 4, ey - 8))

    # Corner badges
    mode_tag = "3D PAN-TILT POINT CLOUD" if processor.has_3d_tilt else "3D EXTRUDED SPATIAL VIEW"
    badge = fonts["xs"].render(
        f"{mode_tag}  |  Yaw {camera.yaw_deg:.0f}°  Pitch {camera.pitch_deg:.0f}°",
        True,
        theme.muted,
    )
    surface.blit(badge, (rect.left + 12, rect.top + 8))

    hint = fonts["xs"].render(
        "Drag: Orbit  |  Right-Drag: Pan  |  Scroll: Zoom  |  R: Reset Cam",
        True,
        theme.muted,
    )
    surface.blit(hint, (rect.right - hint.get_width() - 12, rect.bottom - 22))

    surface.set_clip(prev_clip)
