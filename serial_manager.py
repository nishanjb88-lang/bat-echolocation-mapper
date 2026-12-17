"""
Non-blocking Arduino Serial port manager with auto-discovery,
2D/3D telemetry parsing, and bidirectional command support.
"""

from dataclasses import dataclass
import time
from typing import List, Optional, Tuple

import serial
import serial.tools.list_ports

from config import DEFAULT_BAUD_RATE, DEFAULT_SERIAL_PORT


@dataclass
class PortInfo:
    device: str
    description: str
    is_likely_arduino: bool


def list_available_ports() -> List[PortInfo]:
    """Enumerate available serial ports, prioritizing Arduino/USB-UART adapters."""
    ports: List[PortInfo] = []
    keywords = ("arduino", "ch340", "cp210", "ftdi", "usb serial", "usb-serial", "uno", "nano", "mega", "esp32")
    for p in serial.tools.list_ports.comports():
        desc = f"{p.description or ''} {p.manufacturer or ''}".strip()
        likely = any(k in desc.lower() for k in keywords)
        ports.append(PortInfo(device=p.device, description=desc or p.device, is_likely_arduino=likely))

    ports.sort(key=lambda item: (not item.is_likely_arduino, item.device))
    return ports


class SerialScanner:
    """Manages connection, reading, and command sending to the Arduino scanner."""

    def __init__(self, baud_rate: int = DEFAULT_BAUD_RATE) -> None:
        self.baud_rate = baud_rate
        self.port_name: str = DEFAULT_SERIAL_PORT
        self.conn: Optional[serial.Serial] = None
        self.connected: bool = False
        self.status_msg: str = "Disconnected"
        self.last_ack: str = ""
        self.last_raw_line: str = ""
        self.last_rx_time: float = 0.0
        self._rx_buffer: str = ""
        self._connect_time: float = 0.0

    def auto_detect_port(self) -> Optional[str]:
        ports = list_available_ports()
        for p in ports:
            if p.is_likely_arduino:
                return p.device
        if ports:
            return ports[0].device
        return None

    def connect(self, port_name: Optional[str] = None) -> bool:
        self.disconnect()
        target = port_name or self.auto_detect_port() or self.port_name
        self.port_name = target
        try:
            self.conn = serial.Serial(target, self.baud_rate, timeout=0.01)
            self.connected = True
            self._connect_time = time.monotonic()
            self._rx_buffer = ""
            self.status_msg = f"Connected: {target}"
            return True
        except Exception as exc:
            self.conn = None
            self.connected = False
            msg = str(exc)
            if "PermissionError" in msg or "Access is denied" in msg:
                self.status_msg = f"{target} busy (close Arduino Serial Monitor)"
            else:
                self.status_msg = f"Port error ({target}): {msg}"
            return False

    def disconnect(self) -> None:
        if self.conn is not None:
            try:
                self.conn.close()
            except Exception:
                pass
        self.conn = None
        self.connected = False
        self.status_msg = "Disconnected"

    def send_command(self, cmd: str) -> bool:
        if not self.connected or self.conn is None:
            return False
        try:
            payload = (cmd.strip() + "\n").encode("utf-8")
            self.conn.write(payload)
            return True
        except Exception as exc:
            self.status_msg = f"Write failed: {exc}"
            self.disconnect()
            return False

    def poll_packets(self) -> List[Tuple[int, int, float]]:
        """
        Read available serial lines and return list of (pan, tilt, distance_cm).
        Supports both 'pan,dist' and 'pan,tilt,dist' formats.
        """
        if not self.connected or self.conn is None:
            return []

        # Allow Arduino auto-reset 1.5s settle before clearing boot garbage
        if time.monotonic() - self._connect_time < 1.2:
            try:
                if self.conn.in_waiting:
                    self.conn.read(self.conn.in_waiting)
            except Exception:
                pass
            return []

        packets: List[Tuple[int, int, float]] = []
        try:
            waiting = self.conn.in_waiting
            if waiting <= 0:
                return packets
            chunk = self.conn.read(waiting).decode("utf-8", errors="ignore")
            self._rx_buffer += chunk

            while "\n" in self._rx_buffer:
                line, self._rx_buffer = self._rx_buffer.split("\n", 1)
                line = line.strip()
                if not line:
                    continue
                self.last_raw_line = line
                self.last_rx_time = time.monotonic()
                if line.startswith("ACK:") or line.startswith("READY:"):
                    self.last_ack = line
                    continue
                if "," not in line:
                    continue

                parts = line.split(",")
                try:
                    if len(parts) == 2:
                        pan = int(float(parts[0]))
                        dist = float(parts[1])
                        packets.append((pan, 0, dist))
                    elif len(parts) >= 3:
                        pan = int(float(parts[0]))
                        tilt = int(float(parts[1]))
                        dist = float(parts[2])
                        packets.append((pan, tilt, dist))
                except ValueError:
                    continue
        except Exception as exc:
            self.status_msg = f"Connection lost: {exc}"
            self.disconnect()

        return packets
