"""
Synthesized bat echolocation bio-sonar audio feedback using NumPy + Pygame mixer.
Generates subtle ultrasonic-inspired sonar clicks and proximity warning chirps
without requiring any external audio files.
"""

import time
from typing import Optional

import numpy as np
import pygame

from config import PROXIMITY_CAUTION_CM, PROXIMITY_CRITICAL_CM


class SonarAudio:
    """Failsafe synthesized sonar audio engine."""

    def __init__(self) -> None:
        self.available: bool = False
        self.enabled: bool = False
        self._ping_sound: Optional[pygame.mixer.Sound] = None
        self._alert_sound: Optional[pygame.mixer.Sound] = None
        self._last_ping_t: float = 0.0
        self._last_alert_t: float = 0.0

        try:
            if not pygame.mixer.get_init():
                pygame.mixer.init(frequency=22050, size=-16, channels=1, buffer=512)
            self._ping_sound = self._synth_chirp(f_start=1950.0, f_end=1150.0, dur_s=0.045, vol=0.14)
            self._alert_sound = self._synth_chirp(f_start=2600.0, f_end=1650.0, dur_s=0.075, vol=0.28)
            self.available = True
        except Exception:
            self.available = False
            self.enabled = False

    @staticmethod
    def _synth_chirp(f_start: float, f_end: float, dur_s: float, vol: float) -> pygame.mixer.Sound:
        sr = 22050
        n = int(sr * dur_s)
        t = np.linspace(0.0, dur_s, n, endpoint=False)
        # Exponential frequency sweep (like a bat FM downward chirp)
        freq = f_start * ((f_end / f_start) ** (t / dur_s))
        phase = 2.0 * np.pi * np.cumsum(freq) / sr
        env = np.sin(np.pi * (t / dur_s)) ** 1.4
        wave = (np.sin(phase) * env * vol * 32767.0).astype(np.int16)
        # Match mixer channel format (1D or 2D depending on init)
        init_info = pygame.mixer.get_init()
        if init_info and init_info[2] == 2:
            wave = np.column_stack((wave, wave))
        return pygame.sndarray.make_sound(wave)

    def toggle(self) -> bool:
        if self.available:
            self.enabled = not self.enabled
        return self.enabled

    def update(self, nearest_dist_cm: Optional[float], now: Optional[float] = None) -> None:
        if not self.available or not self.enabled:
            return
        if now is None:
            now = time.monotonic()

        if nearest_dist_cm is not None and 0.0 < nearest_dist_cm <= PROXIMITY_CRITICAL_CM:
            interval = max(0.18, 0.45 * (nearest_dist_cm / PROXIMITY_CRITICAL_CM))
            if now - self._last_alert_t >= interval and self._alert_sound is not None:
                self._alert_sound.play()
                self._last_alert_t = now
        elif nearest_dist_cm is not None and nearest_dist_cm <= PROXIMITY_CAUTION_CM:
            if now - self._last_ping_t >= 0.75 and self._ping_sound is not None:
                self._ping_sound.play()
                self._last_ping_t = now
