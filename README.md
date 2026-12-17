# Bat Echolocation Spatial Mapper v2.0

An interactive **2D & 3D Ultrasonic Echolocation Spatial Mapper** built with Python (`pygame`, `numpy`, `pyserial`) and Arduino (`HC-SR04` + Servo).

---

## Folder Contents

| File / Folder | Purpose |
|---|---|
| `sonar_mapper.py` | Main desktop application (2D Radar, 2D Occupancy Map, 3D Spatial View, Split 2D+3D) |
| `arduino_scanner/arduino_scanner.ino` | Complete Arduino sketch (supports 2D pan and optional 3D pan-tilt + two-way commands) |
| `config.py` | Geometry, thresholds, and 3 color themes (`Bio-Sonar`, `Tactical Amber`, `Night Thermal`) |
| `processing.py` | Median spike filter, spatial smoothing, obstacle clustering, 2D log-odds occupancy grid, 3D coordinates |
| `renderer_2d.py` | 2D polar radar with phosphor sweep trail + 2D probabilistic occupancy grid renderer |
| `renderer_3d.py` | Interactive 3D perspective engine (orbit/pan/zoom camera, extruded 3D walls, 3D pan-tilt point cloud) |
| `sim_engine.py` | Built-in virtual room physics simulator (test everything without hardware plugged in) |
| `serial_manager.py` | Auto-detecting Arduino serial reader & command sender |
| `audio_fx.py` | Synthesized bat-like FM sonar & proximity alert chirps |
| `exporter.py` | Save PNG screenshots (`captures/`), CSV logs (`scans/`), and 3D `.ply` point clouds (`exports/`) |

---

## Arduino Wiring Guide

### Standard 2D Setup (1 Servo + HC-SR04)

| Component Pin | Arduino Uno / Nano Pin | Notes |
|---|---|---|
| SG90 Pan Servo `Brown` (GND) | `GND` | Share GND with Arduino & HC-SR04 |
| SG90 Pan Servo `Red` (VCC) | `5V` | Arduino 5V pin (USB-powered setup) |
| SG90 Pan Servo `Orange` (Signal) | `D9` | Servo control signal |
| HC-SR04 `VCC` | `5V` | Arduino 5V pin |
| HC-SR04 `GND` | `GND` | Arduino GND pin |
| HC-SR04 `TRIG` | `D10` | Ultrasonic trigger pulse |
| HC-SR04 `ECHO` | `D11` | Ultrasonic echo pulse |

### Optional 3D Pan-Tilt & Audio Hardware

| Component Pin | Arduino Pin | Notes |
|---|---|---|
| Tilt Servo `Signal` (Optional) | `D5` | Enables true multi-elevation **3D Pan-Tilt** scanning |
| Passive Piezo Buzzer `+` (Optional) | `D8` | Onboard proximity alert chirps |

> **Power Tip:** Servos draw high peak current when reversing direction. If your Arduino resets or readings jitter while the servo moves, power the servo from an external 5V supply (keeping `GND` connected to Arduino `GND`) and add a 470 µF capacitor across the servo power rails.

---

## Uploading the Arduino Firmware

1. Open **Arduino IDE**.
2. Open `D:\Bat_Echolocation_Mapper\arduino_scanner\arduino_scanner.ino`.
3. Select your board (`Tools -> Board -> Arduino Uno` or `Nano`) and COM port (`Tools -> Port`).
4. Click **Upload**.
5. **Important:** Close the Arduino Serial Monitor before starting `sonar_mapper.py` (only one program can open a COM port at a time).

---

## Running the Python Mapper

```bash
cd D:\Bat_Echolocation_Mapper
python sonar_mapper.py
```

- If an Arduino is detected, it connects automatically in **Live Serial** mode.
- If no Arduino is connected, it automatically starts in **Virtual Room Simulator** mode so you can test the 2D/3D interfaces immediately.

### Controls & Shortcuts

- **`1` / `2` / `3` / `4`**: Switch between `2D Radar`, `2D Occupancy`, `3D Spatial`, and `Split 2D+3D`
- **3D Mouse Controls**: Left-drag to **Orbit**, Right-drag to **Pan**, Scroll wheel to **Zoom**, **`R`** to reset camera
- **`Space`**: Pause / Resume scan
- **`G`**: Toggle grid | **`F`**: Toggle spike/noise filter | **`O`**: Toggle object cluster callouts
- **`M`**: Toggle synthesized Bat Bio-Sonar audio | **`T`**: Cycle color themes
- **`C`**: Clear spatial map | **`P`**: Save PNG screenshot | **`Esc`**: Quit
