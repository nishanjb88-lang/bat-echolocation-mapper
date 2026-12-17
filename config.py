"""
Shared configuration, color themes, and color-mapping helpers
for the Bat Echolocation Spatial Mapper.
"""

from dataclasses import dataclass
from typing import Tuple

Color = Tuple[int, int, int]

# ---------------- WINDOW & GEOMETRY ----------------

DEFAULT_WINDOW_W = 1380
DEFAULT_WINDOW_H = 840
MIN_WINDOW_W = 1060
MIN_WINDOW_H = 680

SIDEBAR_W = 320
TOPBAR_H = 54
STATUSBAR_H = 30

# ---------------- SCANNER DEFAULTS ----------------

DEFAULT_SERIAL_PORT = "COM5"
DEFAULT_BAUD_RATE = 115200

MIN_PAN_ANGLE = 15
MAX_PAN_ANGLE = 165
DEFAULT_STEP_DEG = 2

DEFAULT_MAX_RANGE_CM = 150.0
RANGE_PRESETS_CM = [80.0, 120.0, 150.0, 200.0, 300.0]

PROXIMITY_CRITICAL_CM = 25.0
PROXIMITY_CAUTION_CM = 55.0

# ---------------- VIEW MODES ----------------

VIEW_RADAR_2D = "2D Radar"
VIEW_OCCUPANCY_2D = "2D Occupancy"
VIEW_SPATIAL_3D = "3D Spatial"
VIEW_SPLIT = "Split 2D+3D"

VIEW_MODES = [VIEW_RADAR_2D, VIEW_OCCUPANCY_2D, VIEW_SPATIAL_3D, VIEW_SPLIT]


# ---------------- VISUAL THEMES ----------------

@dataclass(frozen=True)
class Theme:
    name: str
    bg: Color
    panel_bg: Color
    panel_border: Color
    card_bg: Color
    grid: Color
    ring: Color
    ring_text: Color
    primary: Color
    secondary: Color
    text: Color
    muted: Color
    danger: Color
    caution: Color
    safe: Color
    beam: Color
    wall_fill: Color


THEMES = {
    "Bio-Sonar": Theme(
        name="Bio-Sonar",
        bg=(7, 11, 17),
        panel_bg=(12, 18, 28),
        panel_border=(32, 54, 76),
        card_bg=(17, 26, 40),
        grid=(18, 30, 44),
        ring=(30, 56, 78),
        ring_text=(112, 148, 175),
        primary=(0, 240, 175),
        secondary=(56, 189, 248),
        text=(226, 238, 248),
        muted=(125, 152, 176),
        danger=(255, 72, 96),
        caution=(255, 190, 64),
        safe=(0, 235, 165),
        beam=(0, 245, 180),
        wall_fill=(0, 170, 145),
    ),
    "Tactical Amber": Theme(
        name="Tactical Amber",
        bg=(12, 10, 8),
        panel_bg=(20, 16, 13),
        panel_border=(74, 52, 30),
        card_bg=(28, 22, 17),
        grid=(38, 28, 18),
        ring=(72, 52, 30),
        ring_text=(175, 142, 104),
        primary=(255, 176, 46),
        secondary=(255, 116, 56),
        text=(245, 232, 214),
        muted=(168, 142, 115),
        danger=(255, 68, 68),
        caution=(255, 206, 72),
        safe=(120, 224, 128),
        beam=(255, 180, 55),
        wall_fill=(204, 128, 38),
    ),
    "Night Thermal": Theme(
        name="Night Thermal",
        bg=(9, 8, 18),
        panel_bg=(16, 14, 30),
        panel_border=(56, 46, 92),
        card_bg=(23, 20, 42),
        grid=(28, 24, 50),
        ring=(54, 46, 88),
        ring_text=(146, 136, 188),
        primary=(192, 108, 255),
        secondary=(56, 225, 255),
        text=(236, 232, 250),
        muted=(145, 138, 176),
        danger=(255, 76, 130),
        caution=(255, 178, 72),
        safe=(72, 228, 238),
        beam=(180, 115, 255),
        wall_fill=(136, 80, 210),
    ),
}

THEME_NAMES = list(THEMES.keys())


def lerp_color(c1: Color, c2: Color, t: float) -> Color:
    """Linearly interpolate between two RGB colors with t clamped to [0, 1]."""
    t = max(0.0, min(1.0, t))
    return (
        int(c1[0] + (c2[0] - c1[0]) * t),
        int(c1[1] + (c2[1] - c1[1]) * t),
        int(c1[2] + (c2[2] - c1[2]) * t),
    )


def distance_to_color(distance_cm: float, max_range_cm: float, theme: Theme) -> Color:
    """Map distance to a danger -> caution -> safe/primary color gradient."""
    if distance_cm <= PROXIMITY_CRITICAL_CM:
        return theme.danger
    if distance_cm <= PROXIMITY_CAUTION_CM:
        t = (distance_cm - PROXIMITY_CRITICAL_CM) / max(
            1.0, PROXIMITY_CAUTION_CM - PROXIMITY_CRITICAL_CM
        )
        return lerp_color(theme.danger, theme.caution, t)
    t = (distance_cm - PROXIMITY_CAUTION_CM) / max(
        1.0, max_range_cm - PROXIMITY_CAUTION_CM
    )
    return lerp_color(theme.caution, theme.primary, t)
