# Zumo 2040 Waypoint Follower with Local Camera Positioning

A Pololu Zumo 2040 robot drives a closed 14-point track (P14 -> P1 ... P13 -> P14) using only the pose `(x, y, angle)` measured by a ceiling camera. A Raspberry Pi Pico 2W receives the pose over Wi-Fi (UDP/JSON) and forwards it to the robot over a CAN bus. The robot plans lines and arcs between the waypoints, compensates the camera latency, and steers itself in a 10 ms control loop. Nothing needs a computer connected at runtime.

Course challenge TE2004B, second delivery.

```
Ceiling camera --UDP/JSON:5000--> Pico 2W (LocalPositioning) --CAN 500 kbps, ID 0x100--> Zumo 2040 (zumo)
```

**Current scope:** one-way data path (camera -> Pico -> Zumo), four Zumo firmware images (parts A, B, C/D and E of the challenge), and one Pico 2W gateway firmware. The camera software that sends the JSON is not part of this repository.

---

## Tech Stack

| Layer | What is used |
|---|---|
| Language | C11 (CMake also enables C++17 and ASM, no C++ sources) |
| SDK | Raspberry Pi Pico SDK 2.3.1 |
| Toolchain | Arm GNU Toolchain 15_2_Rel1, CMake (>= 3.13, 4.3.4 used), Ninja |
| Boards | Pololu Zumo 2040 (RP2040, `PICO_BOARD=pololu_zumo_2040_robot`), Raspberry Pi Pico 2W (RP2350, `PICO_BOARD=pico2_w`) |
| Pico SDK libraries | `pico_stdlib`, `hardware_spi`, `pico_cyw43_arch_lwip_threadsafe_background` (Wi-Fi + lwIP) |
| Networking | lwIP raw UDP API, `NO_SYS=1` (config in `lwipopts.h`) |
| CAN | MCP2515 controller over SPI, 8 MHz crystal, 500 kbps, own driver (`mcp2515.c`) |
| Robot library | Vendored Pololu Zumo 2040 C library (`pololu_zumo_2040_robot/`) |
| Editor setup | VS Code with the Raspberry Pi Pico extension (`.vscode/`) |

---

## Project Structure

```
repoZumo/
├── LocalPositioning/              # Pico 2W firmware: Wi-Fi UDP -> CAN gateway
│   ├── CMakeLists.txt             # target LocalPositioning, board pico2_w
│   ├── LocalPositioning.c         # Wi-Fi join, UDP listener on port 5000, JSON parse, sends LPdata every 100 ms
│   ├── lwipopts.h                 # lwIP options (NO_SYS, UDP, DHCP)
│   ├── mcp2515.c / mcp2515.h      # MCP2515 driver, Pico 2W pins (SPI0: GP16-19, INT GP20)
│   └── pico_sdk_import.cmake
│
└── zumo/                          # Zumo 2040 firmware (4 build targets)
    ├── CMakeLists.txt             # targets zumo_waypoints, zumo_parte_a, zumo_capturar, alpha_angle
    ├── main.c                     # 10 ms control loop: auto start, stop logic, TRAJ logs (parts A, C, D)
    ├── route.c / route.h          # lines/arcs, steering, speed profile, latency compensation (hist_predecir)
    ├── camera.c / camera.h        # CAN reception of LPdata, jump filter, MCP2515 auto-recovery
    ├── mcp2515.c / mcp2515.h      # MCP2515 driver, Zumo pins (SPI0: GP0-3, INT GP28, GP6 held low)
    ├── config.h                   # gains, speed profile PERFIL, limits, latency, timeouts
    ├── waypoints.h                # waypoint table (P14 first) and camera angle convention
    ├── capturar.c                 # part B: prints waypoint rows to paste into waypoints.h (motors off)
    ├── alpha_angle.c              # part E: line-sensor calibration and angle alpha
    ├── alpha_math.h               # interpolation and least-squares fit for alpha
    ├── pololu_zumo_2040_robot/    # vendored Pololu library and licenses (do not edit)
    ├── CLAUDE.md                  # project notes and hardware facts
    └── pico_sdk_import.cmake
```

---

## Setup and Installation

### 1. Prerequisites

- VS Code with the **Raspberry Pi Pico** extension. It installs the SDK 2.3.1, toolchain 15_2_Rel1, CMake and Ninja under `~/.pico-sdk`.
- Or the same tools installed by hand, with the paths below adjusted.

### 2. Configuration

There is no `.env` file and no environment variable is read by the firmware. All settings are compile-time `#define`s or constants:

| Where | Name | Meaning |
|---|---|---|
| `LocalPositioning/LocalPositioning.c` | `WIFI_SSID`, `WIFI_PASSWORD` | Network the Pico 2W joins (WPA2) |
| `LocalPositioning/LocalPositioning.c` | `TELEMETRY_PORT` | UDP port for camera JSON (5000) |
| `LocalPositioning/LocalPositioning.c` | `LPDATA_PERIOD_MS` | CAN send period (100 ms) |
| `zumo/config.h` | `MMS_POR_UNIDAD`, `ANCHO_ORUGAS_MM`, `V_MAX_RUEDA` | Robot geometry and speed scale |
| `zumo/config.h` | `LATENCIA_S`, `TIMEOUT_CAM_MS`, `SALTO_MAX_MM` | Camera delay, timeout, jump filter |
| `zumo/config.h` | `K_ANGULO`, `K_LATERAL`, `PERFIL`, ... | Controller gains and speed profile |
| `zumo/waypoints.h` | `WAYPOINTS`, `CAM_ANGLE_OFFSET_DEG` | Track points and angle convention |

The only environment variables involved are the build ones: `PICO_SDK_PATH` and the toolchain on `PATH` (set by the VS Code extension, or by hand as below).

> Note: the Wi-Fi credentials are currently hard-coded. `zumo/.gitignore` already ignores `secrets.h`; moving them there is planned.

### 3. Build (Git Bash on Windows)

```sh
export PICO_SDK_PATH=$USERPROFILE/.pico-sdk/sdk/2.3.1
export PATH="$USERPROFILE/.pico-sdk/cmake/v4.3.4/bin:$USERPROFILE/.pico-sdk/ninja/v1.13.2:$USERPROFILE/.pico-sdk/toolchain/15_2_Rel1/bin:$PATH"

# Zumo firmware (4 .uf2 files)
cd zumo
cmake -G Ninja -S . -B build
cmake --build build
cd ..

# Pico 2W gateway firmware
cd LocalPositioning
cmake -G Ninja -S . -B build
cmake --build build
```

Or open each folder in VS Code and use the Pico extension's **Compile** button.

### 4. Flash

| Board | File | How |
|---|---|---|
| Pico 2W | `LocalPositioning/build/LocalPositioning.uf2` | Hold BOOTSEL while plugging in, copy the file to the drive that appears |
| Zumo 2040 | `zumo/build/<target>.uf2` | Put the Zumo in BOOTSEL mode, copy the file to the `RPI-RP2` drive |

Zumo targets:

| Target | Challenge part | What it does |
|---|---|---|
| `zumo_parte_a` | A | Drives 50 cm straight in +y from where it starts |
| `zumo_capturar` | B | Button A prints the next main point, button B an intermediate point; paste the rows into `waypoints.h` |
| `zumo_waypoints` | C, D | Full lap P14 -> P14 |
| `alpha_angle` | E | Calibrates the line sensors, then prints angle alpha |

### 5. Run a lap

1. Power the camera system and the Pico 2W. Its USB serial log shows `Connected` and then `CAN TX OK ...` lines.
2. Place the Zumo on P14 pointing toward P1 (within 120 mm of P14).
3. Power the Zumo with `zumo_waypoints` loaded. The yellow LED turns on while camera data arrives, and the robot starts by itself.
4. Button A or B stops it. It runs once per power-on.
5. Optional: read the Zumo USB serial log. `TRAJ` lines (every 100 ms) can be plotted against the waypoints.

Fast blinking yellow LED at boot means the Zumo's MCP2515 is not responding.

> Check before connecting USB to the Pico 2W while it sits on the PCB: it is powered from the Zumo 3V3 rail through VSYS, and it is not confirmed whether a series diode is fitted.

### CAN message (LPdata)

| Field | Bytes | Type | Unit |
|---|---|---|---|
| ID | | `0x100`, standard 11-bit | |
| x | 0-1 | int16, little-endian | mm |
| y | 2-3 | int16, little-endian | mm |
| angle | 4-5 | int16, little-endian | 0.1 deg |

DLC 6, about every 100 ms. Both `LocalPositioning.c` and `zumo/camera.c` define it; change both together.

---

## Current Features and Roadmap

### Working now

- Pico 2W joins Wi-Fi, listens on UDP 5000, parses the first marker's `x`, `y`, `angle`, and sends the latest pose on CAN every 100 ms, with error-register diagnostics if a send fails.
- MCP2515 CAN at 500 kbps on both boards; the Zumo re-initialises the chip if it loses its configuration.
- Zumo full lap (`zumo_waypoints`) with line and arc segments, curvature feedforward, braking before curves, and latency compensation from the command history. The 14-point lap has run successfully on the robot.
- Safety: start only near P14, stop on button A/B, stop after 500 ms without camera data, stop when off track, jump filter on camera readings.
- Waypoint capture tool (`zumo_capturar`) and 50 cm straight test (`zumo_parte_a`).
- Line-sensor angle measurement (`alpha_angle`) with per-sensor calibration and a least-squares fit.

### Not yet verified

- The latest waypoint table layout (P14 as row 0) and intermediate-point capture build but have not been run on hardware.
- `MMS_POR_UNIDAD`, `ANCHO_ORUGAS_MM` and the sensor positions in `alpha_angle.c` are starting values, not measured.

### Next steps

- [ ] Measure and set `MMS_POR_UNIDAD`, `ANCHO_ORUGAS_MM` and `POS_MM`.
- [ ] Test the new waypoint table and intermediate points on the track.
- [ ] Raise `PERFIL` speeds step by step for part D until the robot leaves the track.
- [ ] Move the Wi-Fi credentials into a git-ignored `secrets.h`.
- [ ] Share the LPdata definition between both firmwares in one header.
- [ ] Protect the Pico's shared `lpdata` copy with `cyw43_arch_lwip_begin()` / `cyw43_arch_lwip_end()`.

---

## Licenses

`zumo/pololu_zumo_2040_robot/` is Pololu's library and keeps its own licenses (`LICENSE.txt`, `LICENSE_sh1106.txt`, `LICENSE_pio_quadrature_counter.txt`).
