"""
2D Radar Sweep and 2D Probabilistic Occupancy Grid renderers.
"""

import math
import time
from typing import Dict, Optional, Tuple

import numpy as np
import pygame

from config import (
    MAX_PAN_ANGLE,
    MIN_PAN_ANGLE,
    Theme,
    distance_to_color,
    lerp_color,
)
from processing import SonarProcessor


def _polar_to_screen(
    angle_deg: float,
    dist_cm: float,
    origin_x: int,
    origin_y: int,
    scale: float,
) -> Tuple[int, int]:
    rad = math.radians(angle_deg)
    x = dist_cm * math.cos(rad)
    y = dist_cm * math.sin(rad)
    return int(origin_x + x * scale), int(origin_y - y * scale)


def _compute_radar_geometry(rect: pygame.Rect, max_range_cm: float) -> Tuple[int, int, float]:
    pad_bottom = 42
    pad_top = 34
    pad_side = 28
    avail_w = max(120, rect.width - 2 * pad_side)
    avail_h = max(120, rect.height - pad_top - pad_bottom)
    # Semicircle spans 2*R wide and R tall
    scale = min(avail_w / (2.0 * max_range_cm), avail_h / max_range_cm)
    origin_x = rect.centerx
    origin_y = rect.bottom - pad_bottom
    return origin_x, origin_y, scale


def draw_radar_view(
    surface: pygame.Surface,
    rect: pygame.Rect,
    processor: SonarProcessor,
    theme: Theme,
    fonts: Dict[str, pygame.font.Font],
    show_grid: bool = True,
    show_contours: bool = True,
    show_clusters: bool = True,
    mouse_pos: Optional[Tuple[int, int]] = None,
) -> None:
    """Render 2D echolocation radar with phosphor trail, contours, and object brackets."""
    prev_clip = surface.get_clip()
    surface.set_clip(rect)
    pygame.draw.rect(surface, theme.bg, rect)

    max_range = processor.max_range_cm
    ox, oy, scale = _compute_radar_geometry(rect, max_range)
    now = time.monotonic()

    # 1. Optional world-aligned Cartesian grid
    if show_grid:
        step_cm = 20.0 if max_range <= 160 else 30.0
        px_step = step_cm * scale
        if px_step >= 14:
            x = ox
            while x <= rect.right:
                pygame.draw.line(surface, theme.grid, (int(x), rect.top), (int(x), rect.bottom), 1)
                x += px_step
            x = ox - px_step
            while x >= rect.left:
                pygame.draw.line(surface, theme.grid, (int(x), rect.top), (int(x), rect.bottom), 1)
                x -= px_step
            y = oy
            while y >= rect.top:
                pygame.draw.line(surface, theme.grid, (rect.left, int(y)), (rect.right, int(y)), 1)
                y -= px_step

    # 2. Concentric range rings
    ring_count = 4 if max_range <= 120 else 5
    ring_step = max_range / ring_count
    for i in range(1, ring_count + 1):
        d = ring_step * i
        r = max(2, int(d * scale))
        arc_rect = pygame.Rect(ox - r, oy - r, r * 2, r * 2)
        pygame.draw.arc(
            surface,
            theme.ring,
            arc_rect,
            math.radians(MIN_PAN_ANGLE),
            math.radians(MAX_PAN_ANGLE),
            1,
        )
        lx, ly = _polar_to_screen(90, d, ox, oy, scale)
        lbl = fonts["xs"].render(f"{int(round(d))} cm", True, theme.ring_text)
        surface.blit(lbl, (lx - lbl.get_width() // 2, ly - 15))

    # 3. Radial angle lines & outer degree labels
    for ang in (15, 30, 45, 60, 75, 90, 105, 120, 135, 150, 165):
        end = _polar_to_screen(ang, max_range, ox, oy, scale)
        is_major = ang in (15, 45, 90, 135, 165)
        col = theme.ring if is_major else theme.grid
        pygame.draw.line(surface, col, (ox, oy), end, 1)
        if is_major or max_range >= 80:
            tx, ty = _polar_to_screen(ang, max_range + 8 / max(0.5, scale), ox, oy, scale)
            deg_lbl = fonts["xs"].render(f"{ang}°", True, theme.ring_text)
            surface.blit(
                deg_lbl,
                (tx - deg_lbl.get_width() // 2, ty - deg_lbl.get_height() // 2),
            )

    # 4. Phosphor sweep trail (translucent wedge)
    overlay = pygame.Surface((rect.width, rect.height), pygame.SRCALPHA)
    loc_ox = ox - rect.left
    loc_oy = oy - rect.top
    trail = list(processor.sweep_trail)
    if len(trail) >= 2:
        for i in range(len(trail) - 1):
            a1, _, t1 = trail[i]
            a2, _, _ = trail[i + 1]
            if abs(a2 - a1) > 12:
                continue
            age = now - t1
            if age > 1.2:
                continue
            alpha = int(max(0.0, min(1.0, (i + 1) / len(trail))) * 68 * (1.0 - age / 1.2))
            if alpha <= 2:
                continue
            p1 = _polar_to_screen(a1, max_range, loc_ox, loc_oy, scale)
            p2 = _polar_to_screen(a2, max_range, loc_ox, loc_oy, scale)
            pygame.draw.polygon(overlay, (*theme.beam, alpha), [(loc_ox, loc_oy), p1, p2])

    # Active beam cone (±3 deg ultrasonic cone)
    cur_pan = processor.latest_pan
    c_left = _polar_to_screen(cur_pan - 3.5, max_range, loc_ox, loc_oy, scale)
    c_right = _polar_to_screen(cur_pan + 3.5, max_range, loc_ox, loc_oy, scale)
    pygame.draw.polygon(overlay, (*theme.beam, 42), [(loc_ox, loc_oy), c_left, c_right])
    surface.blit(overlay, rect.topleft)

    # Active center beam line
    beam_len = (
        processor.latest_filtered_dist
        if 0 < processor.latest_filtered_dist <= max_range
        else max_range
    )
    beam_tip = _polar_to_screen(cur_pan, beam_len, ox, oy, scale)
    pygame.draw.line(surface, theme.beam, (ox, oy), beam_tip, 2)
    if beam_len < max_range:
        # Faint extension beyond hit
        far_tip = _polar_to_screen(cur_pan, max_range, ox, oy, scale)
        pygame.draw.line(surface, theme.grid, beam_tip, far_tip, 1)
        pygame.draw.circle(surface, theme.beam, beam_tip, 5, 2)

    # 5. Detected obstacle contour & points
    pts = processor.get_interpolated_2d()
    screen_pts = []
    for pt in pts:
        sx, sy = _polar_to_screen(pt.pan, pt.distance, ox, oy, scale)
        col = distance_to_color(pt.distance, max_range, theme)
        age_fade = 1.0
        if processor.persistence_sec > 0:
            age_fade = max(0.25, 1.0 - (now - pt.timestamp) / processor.persistence_sec)
        faded_col = lerp_color(theme.bg, col, age_fade)
        screen_pts.append((pt, (sx, sy), faded_col))

    if show_contours and len(screen_pts) >= 2:
        for i in range(len(screen_pts) - 1):
            p1, pos1, col1 = screen_pts[i]
            p2, pos2, col2 = screen_pts[i + 1]
            # Only connect adjacent points that belong to a continuous surface
            if abs(p2.pan - p1.pan) <= 6 and abs(p2.distance - p1.distance) <= 20.0:
                seg_col = lerp_color(col1, col2, 0.5)
                pygame.draw.line(surface, seg_col, pos1, pos2, 3)

    for _, pos, col in screen_pts:
        pygame.draw.circle(surface, col, pos, 4)
        pygame.draw.circle(surface, theme.text, pos, 1)

    # 6. Clustered Object Callouts & Threat Indicator
    if show_clusters:
        for obj in processor.cached_objects[:6]:
            cx = int(ox + obj.centroid_x * scale)
            cy = int(oy - obj.centroid_y * scale)
            if obj.threat_level == "CRITICAL":
                ocol = theme.danger
            elif obj.threat_level == "CAUTION":
                ocol = theme.caution
            else:
                ocol = theme.secondary

            # Subtle bracket circle around object centroid
            rad_px = max(10, min(32, int(obj.width_cm * scale * 0.55)))
            pygame.draw.circle(surface, ocol, (cx, cy), rad_px, 1)

            if obj.obj_id == 1 and obj.threat_level != "CLEAR":
                # Nearest threat rangefinder vector
                pygame.draw.line(surface, ocol, (ox, oy), (cx, cy), 1)

            tag = fonts["xs"].render(
                f"#{obj.obj_id} {obj.min_dist:.0f}cm", True, ocol
            )
            tag_bg = pygame.Rect(cx - tag.get_width() // 2 - 4, cy - rad_px - 18, tag.get_width() + 8, 15)
            pygame.draw.rect(surface, theme.panel_bg, tag_bg, border_radius=3)
            pygame.draw.rect(surface, ocol, tag_bg, 1, border_radius=3)
            surface.blit(tag, (tag_bg.x + 4, tag_bg.y + 1))

    # 7. Sensor emitter origin
    pygame.draw.circle(surface, theme.primary, (ox, oy), 7)
    pygame.draw.circle(surface, theme.text, (ox, oy), 3)

    # 8. Mouse hover crosshair & world coordinate probe
    if mouse_pos and rect.collidepoint(mouse_pos):
        mx, my = mouse_pos
        dx_cm = (mx - ox) / scale
        dy_cm = (oy - my) / scale
        r_cm = math.hypot(dx_cm, dy_cm)
        ang_deg = math.degrees(math.atan2(dy_cm, dx_cm))
        if dy_cm >= 0 and r_cm <= max_range * 1.15:
            pygame.draw.line(surface, theme.ring, (mx - 10, my), (mx + 10, my), 1)
            pygame.draw.line(surface, theme.ring, (mx, my - 10), (mx, my + 10), 1)
            probe_txt = f"R {r_cm:.1f} cm  |  {ang_deg:.1f}°  |  ({dx_cm:+.0f}, {dy_cm:.0f}) cm"
            lbl = fonts["xs"].render(probe_txt, True, theme.text)
            pill = pygame.Rect(rect.left + 12, rect.bottom - 26, lbl.get_width() + 14, 20)
            pygame.draw.rect(surface, theme.panel_bg, pill, border_radius=4)
            pygame.draw.rect(surface, theme.panel_border, pill, 1, border_radius=4)
            surface.blit(lbl, (pill.x + 7, pill.y + 3))

    # Viewport corner badge
    badge = fonts["xs"].render("2D POLAR ECHOLOCATION RADAR", True, theme.muted)
    surface.blit(badge, (rect.left + 12, rect.top + 8))

    surface.set_clip(prev_clip)


def draw_occupancy_view(
    surface: pygame.Surface,
    rect: pygame.Rect,
    processor: SonarProcessor,
    theme: Theme,
    fonts: Dict[str, pygame.font.Font],
) -> None:
    """Render the SLAM-style 2D probabilistic occupancy grid."""
    prev_clip = surface.get_clip()
    surface.set_clip(rect)
    pygame.draw.rect(surface, theme.bg, rect)

    grid = processor.occupancy.grid  # shape (rows, cols), row 0 at sensor Y=0
    rows, cols = grid.shape
    if rows < 2 or cols < 2:
        surface.set_clip(prev_clip)
        return

    # Vectorized colorization: flip vertically so Y=0 is at bottom
    flipped = np.flipud(grid)
    rgb = np.empty((rows, cols, 3), dtype=np.uint8)
    rgb[:, :] = theme.bg

    # Free space (< -0.15)
    free_mask = flipped < -0.15
    if np.any(free_mask):
        strength = np.clip(-flipped[free_mask] / 3.5, 0.0, 1.0)
        free_col = lerp_color(theme.bg, theme.ring, 0.55)
        for ch in range(3):
            rgb[free_mask, ch] = (
                theme.bg[ch] + (free_col[ch] - theme.bg[ch]) * strength
            ).astype(np.uint8)

    # Occupied cells (> 0.2)
    occ_mask = flipped > 0.2
    if np.any(occ_mask):
        strength = np.clip(flipped[occ_mask] / 3.0, 0.15, 1.0)
        for ch in range(3):
            rgb[occ_mask, ch] = (
                theme.caution[ch] * (1.0 - strength) + theme.danger[ch] * strength
            ).astype(np.uint8)

    # Pygame surfarray expects (W, H, 3) -> transpose (1, 0, 2)
    grid_surf = pygame.surfarray.make_surface(np.transpose(rgb, (1, 0, 2)))

    ox, oy, scale = _compute_radar_geometry(rect, processor.max_range_cm)
    map_w = max(10, int(2.0 * processor.max_range_cm * scale))
    map_h = max(10, int(processor.max_range_cm * scale))
    scaled = pygame.transform.scale(grid_surf, (map_w, map_h))
    surface.blit(scaled, (ox - map_w // 2, oy - map_h))

    # Overlay subtle range rings & live beam
    for frac in (0.25, 0.5, 0.75, 1.0):
        d = processor.max_range_cm * frac
        r = max(2, int(d * scale))
        arc_rect = pygame.Rect(ox - r, oy - r, r * 2, r * 2)
        pygame.draw.arc(
            surface,
            theme.panel_border,
            arc_rect,
            math.radians(MIN_PAN_ANGLE),
            math.radians(MAX_PAN_ANGLE),
            1,
        )

    beam_tip = _polar_to_screen(processor.latest_pan, processor.max_range_cm, ox, oy, scale)
    pygame.draw.line(surface, theme.beam, (ox, oy), beam_tip, 2)
    pygame.draw.circle(surface, theme.primary, (ox, oy), 6)

    # Legend
    badge = fonts["xs"].render("2D PROBABILISTIC OCCUPANCY MAP (FREE / OCCUPIED)", True, theme.muted)
    surface.blit(badge, (rect.left + 12, rect.top + 8))

    surface.set_clip(prev_clip)
