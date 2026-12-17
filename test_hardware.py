"""
Standalone Hardware Connection & Sensor Diagnostic Tool
-------------------------------------------------------
Run this script to verify:
  1. Your Arduino COM port can be opened (not locked by Serial Monitor).
  2. arduino_scanner.ino is uploaded and streaming pan,distance telemetry.
  3. HC-SR04 (TRIG=D10, ECHO=D11) and SG90 Servo (Signal=D9) respond properly.

Usage:
    python test_hardware.py
"""

import sys
import time

import serial
import serial.tools.list_ports


def main() -> None:
    print("=== BAT ECHOLOCATION HARDWARE DIAGNOSTIC ===\n")
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("[FAIL] No COM ports found. Check your Arduino USB cable.")
        return

    print("Detected COM ports:")
    target = None
    for p in ports:
        desc = f"{p.description or ''} {p.manufacturer or ''}".strip()
        print(f"  - {p.device}: {desc}")
        if target is None and any(
            k in desc.lower()
            for k in ("arduino", "ch340", "cp210", "ftdi", "usb serial", "uno", "nano")
        ):
            target = p.device

    if target is None:
        target = ports[0].device

    print(f"\nOpening {target} at 115200 baud...")
    try:
        ser = serial.Serial(target, 115200, timeout=0.5)
    except Exception as exc:
        print(f"\n[FAIL] Could not open {target}: {exc}")
        if "Access is denied" in str(exc) or "PermissionError" in str(exc):
            print("  -> Another program is using this port!")
            print("  -> Close Arduino IDE Serial Monitor / Plotter or any running sonar_mapper.py, then try again.")
        return

    print("Waiting 2s for Arduino reset...")
    time.sleep(2.0)
    ser.reset_input_buffer()

    print("\nReading live sensor packets for 8 seconds (wave your hand ~20 cm in front of HC-SR04)...\n")
    start = time.monotonic()
    total_lines = 0
    valid_hits = 0
    out_of_range = 0
    angles_seen = set()
    distances = []

    try:
        while time.monotonic() - start < 8.0:
            raw = ser.readline().decode("utf-8", errors="ignore").strip()
            if not raw:
                continue
            total_lines += 1
            if raw.startswith("READY:") or raw.startswith("ACK:"):
                print(f"  [MSG] {raw}")
                continue
            if "," not in raw:
                print(f"  [RAW] {raw}")
                continue

            parts = raw.split(",")
            try:
                pan = int(float(parts[0]))
                dist = float(parts[-1])
            except ValueError:
                print(f"  [BAD] {raw}")
                continue

            angles_seen.add(pan)
            if dist > 0:
                valid_hits += 1
                distances.append(dist)
                bar = "#" * min(30, max(1, int(dist / 5)))
                print(f"  Pan {pan:3d} deg | Dist {dist:6.2f} cm | {bar}")
            else:
                out_of_range += 1
                print(f"  Pan {pan:3d} deg | OUT OF RANGE (-1.00)")
    finally:
        ser.close()

    print("\n=== SUMMARY ===")
    print(f"Total lines received : {total_lines}")
    print(f"Distinct servo angles: {len(angles_seen)}")
    print(f"Valid echo hits      : {valid_hits}")
    print(f"Out-of-range (-1)    : {out_of_range}")

    if total_lines == 0:
        print("\n[ISSUE] Arduino opened, but sent 0 lines.")
        print("  -> Upload D:\\Bat_Echolocation_Mapper\\arduino_scanner\\arduino_scanner.ino in Arduino IDE.")
    elif valid_hits == 0:
        print("\n[ISSUE] Arduino is running, but HC-SR04 reported NO valid echoes.")
        print("  -> Check HC-SR04 wiring: VCC=5V, GND=GND, TRIG=D10, ECHO=D11.")
        print("  -> Make sure TRIG and ECHO are not swapped, and aim at a flat object 10-80 cm away.")
    elif len(angles_seen) <= 1:
        print("\n[ISSUE] Echoes arrived, but pan angle is not changing.")
    else:
        spread = max(distances) - min(distances) if distances else 0.0
        print(f"\n[OK] Sensor & serial stream working! (Distance min={min(distances):.1f} cm, max={max(distances):.1f} cm, spread={spread:.1f} cm)")
        print("  -> Check visually that the SG90 horn is physically sweeping 15..165 deg (Orange=D9, Red=5V, Brown=GND).")


if __name__ == "__main__":
    main()
