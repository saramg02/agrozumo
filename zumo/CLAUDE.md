# CLAUDE.md

Firmware in C for a Pololu Zumo 2040 robot that follows a waypoint track using the
pose `(x, y, angle)` from a ceiling camera. Course challenge TE2004B, "Second delivery".

Data path: camera -> Wi-Fi UDP (JSON) -> Pico 2W -> CAN bus (custom PCB) -> Zumo 2040.

## Working with the user

- The user usually writes in Spanish; reply in the language of their message.
- Code comments are in Spanish (no accents); serial output strings are in English.
- No selectable modes and no buzzer. The robot starts on its own as soon as camera
  data arrives and runs once per power-on. Button A or B stops it.
- The robot and the Pico must work with no computer connected.

## Build

Pico SDK 2.3.1, toolchain 15_2_Rel1, CMake + Ninja, all under `~/.pico-sdk`.
From Git Bash in the project root:

```sh
export PICO_SDK_PATH=$USERPROFILE/.pico-sdk/sdk/2.3.1
export PATH="$USERPROFILE/.pico-sdk/cmake/v4.3.4/bin:$USERPROFILE/.pico-sdk/ninja/v1.13.2:$USERPROFILE/.pico-sdk/toolchain/15_2_Rel1/bin:$PATH"
cmake -G Ninja -S . -B build
cmake --build build
```

There are no automated tests. A clean build does not show that the robot behaves
correctly; say when a change has not been run on the hardware.

Flash: Zumo in BOOTSEL mode, copy the `.uf2` from `build/` to the `RPI-RP2` drive.

| Target | Sources | Purpose |
|---|---|---|
| `zumo_waypoints` | `main.c` | Full lap, P14 to P14 (parts C, D) |
| `zumo_parte_a` | `main.c` with `SOLO_PARTE_A` | Straight 50 cm in +y (part A) |
| `zumo_capturar` | `capturar.c` | Prints waypoint rows, motors off (part B) |
| `alpha_angle` | `alpha_angle.c`, `alpha_math.h` | Line-sensor angle alpha (part E) |

The first three also compile `route.c`, `camera.c` and `mcp2515.c`.

## Code map

- `main.c`: 10 ms control loop, start/stop logic, `TRAJ` log lines for plotting.
- `route.c`: segments (lines and arcs), steering, speed profile, camera-latency
  compensation from the command history (`hist_predecir`).
- `camera.c`: CAN reception, outlier filter, reconfigures the MCP2515 if it resets.
  Fast blinking yellow LED at boot means the MCP2515 is not responding.
- `config.h`: gains, speed profile `PERFIL`, distance limits.
- `waypoints.h`: waypoint table and camera angle convention.
- `pololu_zumo_2040_robot/`: vendored Pololu library with its licenses. Do not edit.

## Hardware facts

- CAN (MCP2515, 8 MHz crystal, 500 kbps) uses SPI0 on GP0 (MISO), GP1 (CS), GP2 (SCK),
  GP3 (MOSI), INT on GP28. Those pins are shared with the display, RGB LEDs and
  button C, so none of them can be used. GP6 is held low so the RGB LEDs ignore SPI.
- Button A shares GP25 with the yellow LED.
- Motor speed range is -6000 to 6000.
- The Zumo has no regulated 5 V rail on battery power, and RP2040 pins are not
  5 V tolerant.
- The Pico 2W is powered from a 3V3 header on the PCB, wired to its VSYS (pin 39).
  Whether a series diode was fitted is unconfirmed, so check before connecting USB
  to the Pico: without one, USB 5 V can back-feed the Zumo 3V3 rail.

## CAN message (LPdata)

ID `0x100`, DLC 6, little-endian: `x` int16 mm, `y` int16 mm, angle int16 in 0.1 deg.
Sent about every 100 ms. Both ends must agree if this changes.

## Waypoints and angle

- Row 0 of `WAYPOINTS` is P14, both start and finish. Then P1 to P13 in driving order.
- `giro` is the turn that starts at that row: + left, - right, 0 straight. It comes
  from the track shape, not from measurement.
- Intermediate rows (`giro` 0) may be added on straights with button B in
  `zumo_capturar`. Collinear interpolated points change nothing; only measured
  ones can improve tracking. `MAX_SEG` limits the table to 64 rows.
- Heading in code: radians, 0 = +x, 90 deg = +y, counterclockwise positive.
- `CAM_ANGLE_OFFSET_DEG` is 0. The marker was once rotated 180 degrees, which made
  the robot spin in place. Offset = 90 - camera angle read while pointing up (+y).
  The `ang` column predates that rotation and is unused by the route.

## Status (2026-11-29)

- The 14-point lap ran well on the robot with offset 0. The later change that moved
  P14 to row 0 and added intermediate-point capture builds but is untested on hardware.
- `MMS_POR_UNIDAD`, `ANCHO_ORUGAS_MM` and the sensor positions in `alpha_angle.c`
  started as example values and have not been confirmed by measurement.
- The Pico 2W firmware (`LocalPositioning.c`) is not in this directory yet. The plan
  is to copy its project, without `build/`, into `pico/`. Its MCP2515 pins differ
  from the Zumo's, so keep its driver separate. Move the Wi-Fi credentials into a
  git-ignored `secrets.h` before committing.
- Git is initialized on `main` with no commits: `user.name` is not set. GitHub CLI
  is not installed. A private GitHub repository was recommended, not yet created.
