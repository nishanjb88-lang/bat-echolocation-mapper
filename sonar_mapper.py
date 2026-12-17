"""
Bat Echolocation Spatial Mapper v2.0
===================================
Interactive 2D Radar, 2D Occupancy Grid, and 3D Spatial Echolocation interface
supporting both live Arduino ultrasonic scanners (2D pan & 3D pan-tilt) and a
built-in virtual room physics simulator.
"""

from dataclasses import dataclass
import os
import sys
import time
from typing import Callable, Dict, List, Optional, Tuple

import pygame

# Ensure sibling imports work regardless of current working directory
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
if BASE_DIR not in sys.path:
    sys.path.insert(0, BASE_DIR)

from audio_fx import SonarAudio
from config import (
    DEFAULT_MAX_RANGE_CM,
    DEFAULT_WINDOW_H,
    DEFAULT_WINDOW_W,
    MIN_WINDOW_H,
    MIN_WINDOW_W,
    PROXIMITY_CAUTION_CM,
    PROXIMITY_CRITICAL_CM,
    RANGE_PRESETS_CM,
    SIDEBAR_W,
    STATUSBAR_H,
    THEME_NAMES,
    THEMES,
    TOPBAR_H,
    VIEW_MODES,
    VIEW_OCCUPANCY_2D,
    VIEW_RADAR_2D,
    VIEW_SPATIAL_3D,
    VIEW_SPLIT,
    Color,
    Theme,
    distance_to_color,
)
from exporter import export_csv, export_ply, save_screenshot
from processing import SonarProcessor
from renderer_2d import draw_occupancy_view, draw_radar_view
from renderer_3d import Camera3D, draw_3d_view
from serial_manager import SerialScanner, list_available_ports
from sim_engine import VirtualRoomSimulator


PERSISTENCE_PRESETS = [6.0, 12.0, 25.0, 0.0]  # 0.0 = infinite hold


@dataclass
class Button:
    rect: pygame.Rect
    label: str
    on_click: Callable[[], None]
    active: bool = False
    accent: Optional[Color] = None


class BatMapperApp:
    """Main application controller and Pygame UI loop."""

    def __init__(self) -> None:
        pygame.init()
        pygame.display.set_caption("Bat Echolocation Spatial Mapper v2.0")

        self.win_w = DEFAULT_WINDOW_W
        self.win_h = DEFAULT_WINDOW_H
        self.screen = pygame.display.set_mode(
            (self.win_w, self.win_h), pygame.RESIZABLE
        )
        self.clock = pygame.time.Clock()

        self.fonts: Dict[str, pygame.font.Font] = {
            "title": pygame.font.SysFont("consolas", 18, bold=True),
            "md": pygame.font.SysFont("consolas", 14, bold=True),
            "sm": pygame.font.SysFont("consolas", 13),
            "xs": pygame.font.SysFont("consolas", 11),
            "big": pygame.font.SysFont("consolas", 22, bold=True),
        }

        self.theme_idx = 0
        self.view_idx = 3  # Start in Split 2D+3D so user sees both immediately!
        self.range_idx = RANGE_PRESETS_CM.index(DEFAULT_MAX_RANGE_CM)
        self.persist_idx = 1  # 12s

        self.processor = SonarProcessor(max_range_cm=RANGE_PRESETS_CM[self.range_idx])
        self.camera = Camera3D(max_range_cm=self.processor.max_range_cm)
        self.simulator = VirtualRoomSimulator()
        self.serial = SerialScanner()
        self.audio = SonarAudio()

        self.show_grid = True
        self.show_contours = True
        self.show_clusters = True
        self.show_extrusion = True
        self.paused = False
        self.tilt_3d_mode = False

        # Auto-detect Arduino at startup; fall back cleanly to Simulator if absent
        self.use_simulator = True
        self.available_ports = list_available_ports()
        self.port_idx = 0
        detected = self.serial.auto_detect_port()
        if detected:
            if self.serial.connect(detected):
                self.use_simulator = False
                self.status_toast = f"Connected to Arduino on {detected}"
            else:
                self.use_simulator = True
                self.status_toast = (
                    f"{self.serial.status_msg} — running DEMO Simulator"
                )
        else:
            self.use_simulator = True
            self.status_toast = (
                "No Arduino found — running DEMO Simulator (plug USB & click Switch -> Serial)"
            )
        self.toast_until = time.monotonic() + 10.0

        # Performance & telemetry metrics
        self._pkt_counter = 0
        self._pkt_rate_hz = 0.0
        self._last_rate_t = time.monotonic()

        # Mouse interaction state for 3D camera
        self._dragging_orbit = False
        self._dragging_pan = False
        self._last_mouse = (0, 0)
        self._buttons: List[Button] = []

    @property
    def theme(self) -> Theme:
        return THEMES[THEME_NAMES[self.theme_idx]]

    @property
    def view_mode(self) -> str:
        return VIEW_MODES[self.view_idx]

    def notify(self, msg: str, duration: float = 4.0) -> None:
        self.status_toast = msg
        self.toast_until = time.monotonic() + duration

    # ---------------- ACTIONS ----------------

    def set_view(self, idx: int) -> None:
        self.view_idx = idx % len(VIEW_MODES)

    def toggle_source(self) -> None:
        if self.use_simulator:
            self.available_ports = list_available_ports()
            target = (
                self.available_ports[self.port_idx % len(self.available_ports)].device
                if self.available_ports
                else self.serial.port_name
            )
            if self.serial.connect(target):
                self.use_simulator = False
                self.processor.clear()
                self._sync_arduino_settings()
                self.notify(f"Live Arduino connected on {target}")
            else:
                self.notify(f"Serial failed ({self.serial.status_msg}) — staying in Sim")
        else:
            self.serial.disconnect()
            self.use_simulator = True
            self.processor.clear()
            self.simulator.set_tilt_enabled(self.tilt_3d_mode)
            self.notify("Switched to Virtual Room Simulator")

    def cycle_port(self) -> None:
        self.available_ports = list_available_ports()
        if not self.available_ports:
            self.notify("No COM ports detected on system")
            return
        self.port_idx = (self.port_idx + 1) % len(self.available_ports)
        dev = self.available_ports[self.port_idx].device
        if not self.use_simulator:
            if self.serial.connect(dev):
                self.processor.clear()
                self._sync_arduino_settings()
                self.notify(f"Switched port to {dev}")
            else:
                self.notify(self.serial.status_msg)
        else:
            self.serial.port_name = dev
            self.notify(f"Selected {dev} (click Source to connect)")

    def toggle_pause(self) -> None:
        self.paused = not self.paused
        self.simulator.paused = self.paused
        if not self.use_simulator:
            self.serial.send_command("PAUSE" if self.paused else "RESUME")
        self.notify("Scan PAUSED" if self.paused else "Scan RESUMED")

    def clear_map(self) -> None:
        self.processor.clear()
        self.notify("Spatial map cleared")

    def toggle_tilt_3d(self) -> None:
        self.tilt_3d_mode = not self.tilt_3d_mode
        self.processor.clear()
        self.simulator.set_tilt_enabled(self.tilt_3d_mode)
        if not self.use_simulator:
            self.serial.send_command("TILT:ON" if self.tilt_3d_mode else "TILT:OFF")
        self.notify(
            "3D Pan-Tilt Scan ENABLED" if self.tilt_3d_mode else "2D Horizontal Scan mode"
        )

    def cycle_range(self) -> None:
        self.range_idx = (self.range_idx + 1) % len(RANGE_PRESETS_CM)
        new_r = RANGE_PRESETS_CM[self.range_idx]
        self.processor.set_max_range(new_r)
        self.simulator.max_range_cm = new_r
        self.camera.reset(new_r, self.camera.preset_name)
        if not self.use_simulator:
            self.serial.send_command(f"RANGE:{int(new_r)}")
        self.notify(f"Max range set to {int(new_r)} cm")

    def cycle_persistence(self) -> None:
        self.persist_idx = (self.persist_idx + 1) % len(PERSISTENCE_PRESETS)
        val = PERSISTENCE_PRESETS[self.persist_idx]
        self.processor.persistence_sec = val
        label = "HOLD" if val == 0.0 else f"{int(val)}s"
        self.notify(f"Echo persistence: {label}")

    def cycle_theme(self) -> None:
        self.theme_idx = (self.theme_idx + 1) % len(THEME_NAMES)
        self.notify(f"Theme: {self.theme.name}")

    def toggle_grid(self) -> None:
        self.show_grid = not self.show_grid

    def toggle_filter(self) -> None:
        self.processor.smoothing_enabled = not self.processor.smoothing_enabled
        self.notify(
            f"Noise Filter {'ON' if self.processor.smoothing_enabled else 'OFF'}"
        )

    def toggle_clusters(self) -> None:
        self.show_clusters = not self.show_clusters

    def toggle_audio(self) -> None:
        if not self.audio.available:
            self.notify("Audio device unavailable")
            return
        on = self.audio.toggle()
        self.notify(f"Bat Bio-Sonar Audio {'ON' if on else 'OFF'}")

    def do_screenshot(self) -> None:
        path = save_screenshot(self.screen, BASE_DIR)
        self.notify(f"Saved PNG: {os.path.basename(path)}")

    def do_export_csv(self) -> None:
        path = export_csv(self.processor, BASE_DIR)
        self.notify(f"Exported CSV: {os.path.basename(path)}")

    def do_export_ply(self) -> None:
        path = export_ply(self.processor, self.theme, BASE_DIR)
        self.notify(f"Exported 3D PLY: {os.path.basename(path)}")

    def _sync_arduino_settings(self) -> None:
        self.serial.send_command(f"RANGE:{int(self.processor.max_range_cm)}")
        self.serial.send_command("TILT:ON" if self.tilt_3d_mode else "TILT:OFF")
        self.serial.send_command("PAUSE" if self.paused else "RESUME")

    # ---------------- LAYOUT GEOMETRY ----------------

    def _compute_layout(self) -> Tuple[pygame.Rect, pygame.Rect, Optional[pygame.Rect], Optional[pygame.Rect]]:
        """Return (viewport_rect, sidebar_rect, rect_2d_in_split_or_main, rect_3d_in_split_or_main)."""
        vp_w = max(400, self.win_w - SIDEBAR_W)
        vp_h = max(300, self.win_h - TOPBAR_H - STATUSBAR_H)
        vp = pygame.Rect(0, TOPBAR_H, vp_w, vp_h)
        sidebar = pygame.Rect(vp_w, TOPBAR_H, SIDEBAR_W, vp_h)

        if self.view_mode == VIEW_SPLIT:
            half_w = vp.width // 2
            r2d = pygame.Rect(vp.x, vp.y, half_w - 1, vp.height)
            r3d = pygame.Rect(vp.x + half_w + 1, vp.y, vp.width - half_w - 1, vp.height)
            return vp, sidebar, r2d, r3d
        if self.view_mode == VIEW_SPATIAL_3D:
            return vp, sidebar, None, vp
        return vp, sidebar, vp, None

    # ---------------- DATA INGESTION ----------------

    def _poll_sensor_data(self) -> None:
        now = time.monotonic()
        if self.use_simulator:
            packets = self.simulator.step()
        else:
            packets = self.serial.poll_packets()
            if not self.serial.connected:
                self.use_simulator = True
                self.notify(f"{self.serial.status_msg} — fallback to Simulator")

        if packets:
            for pan, tilt, dist in packets:
                self.processor.ingest(pan, tilt, dist, now=now)
            self._pkt_counter += len(packets)

        self.processor.prune_stale(now=now)
        if not self.paused:
            self.processor.occupancy.decay(0.9992)

        if now - self._last_rate_t >= 0.5:
            dt = now - self._last_rate_t
            self._pkt_rate_hz = self._pkt_counter / max(0.01, dt)
            self._pkt_counter = 0
            self._last_rate_t = now

        nearest = self.processor.nearest_obstacle()
        self.audio.update(nearest.min_dist if nearest else None, now=now)

    # ---------------- UI RENDERING ----------------

    def _draw_button(self, btn: Button, mouse_pos: Tuple[int, int]) -> None:
        t = self.theme
        hovered = btn.rect.collidepoint(mouse_pos)
        if btn.active:
            bg = btn.accent or t.primary
            fg = t.bg
            border = bg
        else:
            bg = (
                (min(255, t.card_bg[0] + 12), min(255, t.card_bg[1] + 14), min(255, t.card_bg[2] + 18))
                if hovered
                else t.card_bg
            )
            fg = t.text
            border = t.primary if hovered else t.panel_border

        pygame.draw.rect(self.screen, bg, btn.rect, border_radius=5)
        pygame.draw.rect(self.screen, border, btn.rect, 1, border_radius=5)
        lbl = self.fonts["xs"].render(btn.label, True, fg)
        self.screen.blit(
            lbl,
            (
                btn.rect.centerx - lbl.get_width() // 2,
                btn.rect.centery - lbl.get_height() // 2,
            ),
        )

    def _render_topbar(self, r3d: Optional[pygame.Rect]) -> None:
        t = self.theme
        bar = pygame.Rect(0, 0, self.win_w, TOPBAR_H)
        pygame.draw.rect(self.screen, t.panel_bg, bar)
        pygame.draw.line(self.screen, t.panel_border, (0, TOPBAR_H - 1), (self.win_w, TOPBAR_H - 1), 1)

        title = self.fonts["title"].render("BAT ECHOLOCATION MAPPER", True, t.primary)
        self.screen.blit(title, (16, 10))
        sub = self.fonts["xs"].render("2D/3D ULTRASONIC SPATIAL INTELLIGENCE", True, t.muted)
        self.screen.blit(sub, (16, 32))

        # View Mode Tabs
        tab_x = 305
        tab_w = 112
        for i, mode in enumerate(VIEW_MODES):
            r = pygame.Rect(tab_x + i * (tab_w + 6), 11, tab_w, 32)
            self._buttons.append(
                Button(
                    rect=r,
                    label=f"[{i + 1}] {mode}",
                    on_click=lambda idx=i: self.set_view(idx),
                    active=(self.view_idx == i),
                )
            )

        # 3D Camera Preset pills inside 3D pane top-right
        if r3d is not None:
            presets = ["Isometric", "Top", "Bat POV"]
            px = r3d.right - 10
            for pname in reversed(presets):
                bw = 74
                px -= bw
                pr = pygame.Rect(px, r3d.top + 8, bw, 22)
                self._buttons.append(
                    Button(
                        rect=pr,
                        label=pname,
                        on_click=lambda p=pname: self.camera.reset(self.processor.max_range_cm, p),
                        active=(self.camera.preset_name == pname),
                        accent=t.secondary,
                    )
                )
                px -= 6

        # Live / Sim status pill at top right
        if self.use_simulator:
            src_txt = "DEMO SIM"
            src_col = t.caution
        elif self.serial.last_rx_time > 0 and (time.monotonic() - self.serial.last_rx_time) < 2.0:
            src_txt = f"LIVE {self.serial.port_name}"
            src_col = t.safe
        else:
            src_txt = f"{self.serial.port_name} WAIT"
            src_col = t.danger
        pill_w = 148
        pill = pygame.Rect(self.win_w - pill_w - 14, 12, pill_w, 30)
        pygame.draw.rect(self.screen, t.card_bg, pill, border_radius=15)
        pygame.draw.rect(self.screen, src_col, pill, 1, border_radius=15)
        pygame.draw.circle(self.screen, src_col, (pill.x + 15, pill.centery), 4)
        plbl = self.fonts["xs"].render(src_txt, True, src_col)
        self.screen.blit(plbl, (pill.x + 26, pill.centery - plbl.get_height() // 2))

    def _render_sidebar(self, sidebar: pygame.Rect) -> None:
        t = self.theme
        pygame.draw.rect(self.screen, t.panel_bg, sidebar)
        pygame.draw.line(self.screen, t.panel_border, sidebar.topleft, sidebar.bottomleft, 1)

        x = sidebar.x + 12
        w = sidebar.width - 24
        y = sidebar.y + 10

        def card_header(label: str, cy: int) -> int:
            lbl = self.fonts["xs"].render(label, True, t.muted)
            self.screen.blit(lbl, (x, cy))
            return cy + 16

        # ---- 1. SOURCE & SCANNER CONTROL ----
        y = card_header("SOURCE & HARDWARE", y)
        hw = (w - 6) // 2
        self._buttons.append(
            Button(
                rect=pygame.Rect(x, y, hw, 28),
                label="Switch -> Serial" if self.use_simulator else "Switch -> Sim",
                on_click=self.toggle_source,
                active=not self.use_simulator,
                accent=t.safe,
            )
        )
        port_lbl = (
            self.available_ports[self.port_idx % len(self.available_ports)].device
            if self.available_ports
            else self.serial.port_name
        )
        self._buttons.append(
            Button(
                rect=pygame.Rect(x + hw + 6, y, hw, 28),
                label=f"Port: {port_lbl}",
                on_click=self.cycle_port,
            )
        )
        y += 34

        tw = (w - 12) // 3
        self._buttons.append(
            Button(
                rect=pygame.Rect(x, y, tw, 28),
                label="Resume" if self.paused else "Pause",
                on_click=self.toggle_pause,
                active=self.paused,
                accent=t.caution,
            )
        )
        self._buttons.append(
            Button(
                rect=pygame.Rect(x + tw + 6, y, tw, 28),
                label="3D Tilt",
                on_click=self.toggle_tilt_3d,
                active=self.tilt_3d_mode,
                accent=t.secondary,
            )
        )
        self._buttons.append(
            Button(
                rect=pygame.Rect(x + 2 * (tw + 6), y, tw, 28),
                label="Clear [C]",
                on_click=self.clear_map,
            )
        )
        y += 38

        # ---- 2. TELEMETRY & LIVE SPARKLINE ----
        y = card_header("LIVE TELEMETRY", y)
        tele_card = pygame.Rect(x, y, w, 148)
        pygame.draw.rect(self.screen, t.card_bg, tele_card, border_radius=6)
        pygame.draw.rect(self.screen, t.panel_border, tele_card, 1, border_radius=6)

        dist_val = self.processor.latest_filtered_dist
        dist_str = f"{dist_val:.1f} cm" if dist_val > 0 else "OUT OF RANGE"
        dist_col = (
            distance_to_color(dist_val, self.processor.max_range_cm, t)
            if dist_val > 0
            else t.muted
        )

        # Big distance readout
        d_lbl = self.fonts["big"].render(dist_str, True, dist_col)
        self.screen.blit(d_lbl, (tele_card.x + 10, tele_card.y + 8))

        ang_lbl = self.fonts["sm"].render(
            f"Pan: {self.processor.latest_pan:3d}°   Tilt: {self.processor.latest_tilt:+3d}°",
            True,
            t.text,
        )
        self.screen.blit(ang_lbl, (tele_card.x + 10, tele_card.y + 36))

        stats_lbl = self.fonts["xs"].render(
            f"Pts: {len(self.processor.points_3d)}   Objs: {len(self.processor.cached_objects)}   {self._pkt_rate_hz:.0f} Hz",
            True,
            t.muted,
        )
        self.screen.blit(stats_lbl, (tele_card.x + 10, tele_card.y + 56))

        # Mini waveform sparkline
        spark = pygame.Rect(tele_card.x + 10, tele_card.y + 78, w - 20, 58)
        pygame.draw.rect(self.screen, t.bg, spark, border_radius=4)
        pygame.draw.rect(self.screen, t.grid, spark, 1, border_radius=4)

        # Critical/Caution threshold lines on sparkline
        for thr, tcol in ((PROXIMITY_CRITICAL_CM, t.danger), (PROXIMITY_CAUTION_CM, t.caution)):
            if thr < self.processor.max_range_cm:
                ty = spark.bottom - int((thr / self.processor.max_range_cm) * spark.height)
                pygame.draw.line(self.screen, tcol, (spark.x + 1, ty), (spark.right - 1, ty), 1)

        hist = list(self.processor.distance_history)
        if len(hist) >= 2:
            pts_line = []
            max_n = len(hist)
            for i, (_, d) in enumerate(hist):
                sx = spark.x + int((i / max(1, max_n - 1)) * (spark.width - 4)) + 2
                if d > 0:
                    norm = min(1.0, d / self.processor.max_range_cm)
                    sy = spark.bottom - 2 - int(norm * (spark.height - 4))
                    pts_line.append((sx, sy))
                else:
                    if len(pts_line) >= 2:
                        pygame.draw.lines(self.screen, t.primary, False, pts_line, 2)
                    pts_line = []
            if len(pts_line) >= 2:
                pygame.draw.lines(self.screen, t.primary, False, pts_line, 2)

        y += 158

        # ---- 3. DETECTED OBSTACLES ----
        y = card_header("DETECTED OBSTACLES (NEAREST)", y)
        obj_card_h = 114
        obj_card = pygame.Rect(x, y, w, obj_card_h)
        pygame.draw.rect(self.screen, t.card_bg, obj_card, border_radius=6)
        pygame.draw.rect(self.screen, t.panel_border, obj_card, 1, border_radius=6)

        objs = self.processor.cached_objects[:4]
        if not objs:
            none_lbl = self.fonts["xs"].render("Scanning sector — no objects locked", True, t.muted)
            self.screen.blit(none_lbl, (obj_card.x + 10, obj_card.y + 12))
        else:
            oy = obj_card.y + 9
            for obj in objs:
                if obj.threat_level == "CRITICAL":
                    ocol = t.danger
                elif obj.threat_level == "CAUTION":
                    ocol = t.caution
                else:
                    ocol = t.safe
                pygame.draw.circle(self.screen, ocol, (obj_card.x + 14, oy + 7), 4)
                txt = (
                    f"#{obj.obj_id}  {obj.min_dist:5.1f}cm @ {obj.center_angle:5.1f}°  "
                    f"W:{obj.width_cm:4.0f}cm"
                )
                olbl = self.fonts["xs"].render(txt, True, t.text)
                self.screen.blit(olbl, (obj_card.x + 24, oy))
                oy += 25
        y += obj_card_h + 10

        # ---- 4. VIEW SETTINGS & AUDIO ----
        y = card_header("SETTINGS & EXPORTS", y)
        bw = (w - 6) // 2
        persist_val = PERSISTENCE_PRESETS[self.persist_idx]
        persist_str = "Hold" if persist_val == 0.0 else f"{int(persist_val)}s"

        settings_grid = [
            ("Grid [G]", self.toggle_grid, self.show_grid, None),
            ("Filter [F]", self.toggle_filter, self.processor.smoothing_enabled, None),
            ("Clusters [O]", self.toggle_clusters, self.show_clusters, None),
            ("Audio [M]", self.toggle_audio, self.audio.enabled, t.secondary),
            (f"Range: {int(self.processor.max_range_cm)}cm", self.cycle_range, False, None),
            (f"Trail: {persist_str}", self.cycle_persistence, False, None),
            (f"Theme: {self.theme.name.split()[0]}", self.cycle_theme, False, None),
            ("Reset 3D [R]", lambda: self.camera.reset(self.processor.max_range_cm, "Isometric"), False, None),
        ]
        for idx, (label, fn, active, acc) in enumerate(settings_grid):
            col_i = idx % 2
            row_i = idx // 2
            bx = x + col_i * (bw + 6)
            by = y + row_i * 32
            self._buttons.append(
                Button(rect=pygame.Rect(bx, by, bw, 26), label=label, on_click=fn, active=active, accent=acc)
            )
        y += 4 * 32 + 6

        # Export buttons row
        ew = (w - 12) // 3
        self._buttons.append(
            Button(rect=pygame.Rect(x, y, ew, 28), label="PNG [P]", on_click=self.do_screenshot)
        )
        self._buttons.append(
            Button(rect=pygame.Rect(x + ew + 6, y, ew, 28), label="Save CSV", on_click=self.do_export_csv)
        )
        self._buttons.append(
            Button(rect=pygame.Rect(x + 2 * (ew + 6), y, ew, 28), label="3D PLY", on_click=self.do_export_ply)
        )

    def _render_statusbar(self) -> None:
        t = self.theme
        bar = pygame.Rect(0, self.win_h - STATUSBAR_H, self.win_w, STATUSBAR_H)
        pygame.draw.rect(self.screen, t.panel_bg, bar)
        pygame.draw.line(self.screen, t.panel_border, bar.topleft, bar.topright, 1)

        now = time.monotonic()
        msg = (
            self.status_toast
            if now < self.toast_until
            else "1-4: Views | Space: Pause | G: Grid | F: Filter | M: Audio | P: PNG | R: Reset 3D | Esc: Quit"
        )
        col = t.primary if now < self.toast_until else t.muted
        lbl = self.fonts["xs"].render(msg, True, col)
        self.screen.blit(lbl, (14, bar.y + 8))

    # ---------------- MAIN LOOP ----------------

    def run(self) -> None:
        running = True
        try:
            while running:
                mouse_pos = pygame.mouse.get_pos()
                _, sidebar, r2d, r3d = self._compute_layout()

                for event in pygame.event.get():
                    if event.type == pygame.QUIT:
                        running = False

                    elif event.type == pygame.VIDEORESIZE:
                        self.win_w = max(MIN_WINDOW_W, event.w)
                        self.win_h = max(MIN_WINDOW_H, event.h)
                        self.screen = pygame.display.set_mode(
                            (self.win_w, self.win_h), pygame.RESIZABLE
                        )

                    elif event.type == pygame.KEYDOWN:
                        k = event.key
                        if k == pygame.K_ESCAPE:
                            running = False
                        elif k == pygame.K_1:
                            self.set_view(0)
                        elif k == pygame.K_2:
                            self.set_view(1)
                        elif k == pygame.K_3:
                            self.set_view(2)
                        elif k == pygame.K_4:
                            self.set_view(3)
                        elif k == pygame.K_SPACE:
                            self.toggle_pause()
                        elif k == pygame.K_g:
                            self.toggle_grid()
                        elif k == pygame.K_f:
                            self.toggle_filter()
                        elif k == pygame.K_o:
                            self.toggle_clusters()
                        elif k == pygame.K_m:
                            self.toggle_audio()
                        elif k == pygame.K_c:
                            self.clear_map()
                        elif k == pygame.K_p:
                            self.do_screenshot()
                        elif k == pygame.K_r:
                            self.camera.reset(self.processor.max_range_cm, "Isometric")
                            self.notify("3D camera reset")
                        elif k == pygame.K_t:
                            self.cycle_theme()

                    elif event.type == pygame.MOUSEBUTTONDOWN:
                        if event.button == 1:
                            clicked_ui = False
                            for btn in self._buttons:
                                if btn.rect.collidepoint(event.pos):
                                    btn.on_click()
                                    clicked_ui = True
                                    break
                            if not clicked_ui and r3d and r3d.collidepoint(event.pos):
                                self._dragging_orbit = True
                                self._last_mouse = event.pos
                        elif event.button == 3:
                            if r3d and r3d.collidepoint(event.pos):
                                self._dragging_pan = True
                                self._last_mouse = event.pos
                        elif event.button in (4, 5):
                            if r3d and r3d.collidepoint(event.pos):
                                self.camera.zoom(1.0 if event.button == 4 else -1.0)

                    elif event.type == pygame.MOUSEWHEEL:
                        if r3d and r3d.collidepoint(mouse_pos):
                            self.camera.zoom(float(event.y))

                    elif event.type == pygame.MOUSEBUTTONUP:
                        if event.button == 1:
                            self._dragging_orbit = False
                        elif event.button == 3:
                            self._dragging_pan = False

                    elif event.type == pygame.MOUSEMOTION:
                        dx = event.pos[0] - self._last_mouse[0]
                        dy = event.pos[1] - self._last_mouse[1]
                        self._last_mouse = event.pos
                        if self._dragging_orbit:
                            self.camera.orbit(dx, dy)
                        elif self._dragging_pan:
                            self.camera.pan(dx, dy)

                self._poll_sensor_data()

                # Render frame
                self._buttons.clear()
                self.screen.fill(self.theme.bg)

                if self.view_mode == VIEW_RADAR_2D and r2d:
                    draw_radar_view(
                        self.screen,
                        r2d,
                        self.processor,
                        self.theme,
                        self.fonts,
                        show_grid=self.show_grid,
                        show_contours=self.show_contours,
                        show_clusters=self.show_clusters,
                        mouse_pos=mouse_pos,
                    )
                elif self.view_mode == VIEW_OCCUPANCY_2D and r2d:
                    draw_occupancy_view(
                        self.screen, r2d, self.processor, self.theme, self.fonts
                    )
                elif self.view_mode == VIEW_SPATIAL_3D and r3d:
                    draw_3d_view(
                        self.screen,
                        r3d,
                        self.processor,
                        self.camera,
                        self.theme,
                        self.fonts,
                        show_grid=self.show_grid,
                        show_extrusion=self.show_extrusion,
                    )
                elif self.view_mode == VIEW_SPLIT and r2d and r3d:
                    draw_radar_view(
                        self.screen,
                        r2d,
                        self.processor,
                        self.theme,
                        self.fonts,
                        show_grid=self.show_grid,
                        show_contours=self.show_contours,
                        show_clusters=self.show_clusters,
                        mouse_pos=mouse_pos,
                    )
                    draw_3d_view(
                        self.screen,
                        r3d,
                        self.processor,
                        self.camera,
                        self.theme,
                        self.fonts,
                        show_grid=self.show_grid,
                        show_extrusion=self.show_extrusion,
                    )
                    pygame.draw.line(
                        self.screen,
                        self.theme.panel_border,
                        (r2d.right + 1, r2d.top),
                        (r2d.right + 1, r2d.bottom),
                        2,
                    )

                self._render_topbar(r3d)
                self._render_sidebar(sidebar)
                self._render_statusbar()

                for btn in self._buttons:
                    self._draw_button(btn, mouse_pos)

                pygame.display.flip()
                self.clock.tick(60)

        finally:
            self.serial.disconnect()
            pygame.quit()


def main() -> None:
    app = BatMapperApp()
    app.run()


if __name__ == "__main__":
    main()
