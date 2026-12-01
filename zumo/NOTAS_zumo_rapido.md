# zumo_rapido: faster lap for part D

New build target `zumo_rapido` in the `zumo` folder. `main.c`, `route.c`, `config.h`, `camera.c` and `waypoints.h` are untouched, and `zumo_waypoints` still builds the same. `CMakeLists.txt` only gained the new target (the original is saved as `CMakeLists.orig.txt`).

It is C on the Pico SDK, not MicroPython, so there is no garbage collector. All buffers in the new code are static and nothing in the control loop allocates.

## New files

| File | What it does |
|---|---|
| `main_rapido.c` | 500 Hz loop timed with `time_us_64()` and a busy-wait (no `sleep`), no `printf` while running; the `TRAJ` log goes to RAM and prints after the run, in the same format as before |
| `sensores.c/.h` | Quadrature encoders on GPIO interrupts (x4), LSM6DSO gyro Z over i2c0 at 1 MHz (~60 us per read), gyro bias calibrated at power-on |
| `estimador.c/.h` | Pose from encoders (distance) + gyro (heading) at 500 Hz. Each camera frame is compared with the odometry pose from 150 ms earlier, and the difference corrects the current pose |
| `pista.c/.h` | Pure pursuit over the same lines and arcs from `route.c`, plus a speed profile built once at start (curvature limit, then backward braking pass, then forward acceleration pass) |
| `config_rapido.h` | All new constants |
| `sim/sim.c` | Desktop simulator used to check the timing (not part of the firmware) |

## Where the current code loses time

Desktop sim of the current controller on the real waypoint table: **35.1 s**. The track is 6.56 m long.

1. **Speed caps (most of the lost time, ~18 s).** `config.h:35` `PERFIL { 220, 150, 130, 400, 350 }`. The 5.15 m of straights at 220 mm/s take 23.4 s on their own, and the 1.4 m of arcs at 130 to 150 mm/s take about 10 s. Even with perfect steering the lap can't go below ~33 s with these numbers.
2. **Why the caps had to stay low: the 10 Hz camera is the only position source.** `main.c:137` predicts the pose with `hist_predecir()`, which replays the *commanded* v and w (`route.c:192-193`, saved in `main.c:29`). At higher speed the real motion falls behind the command (motor lag, tracks slipping in the hairpins), so the prediction drifts and the robot weaves. The new code uses encoders and gyro instead, which measure what the robot really did.
3. **Stop and pivot.** `route.c:130-131`: if the heading error is over 60 deg, `r->v = 0` and it turns in place, then accelerates again from 0 at only 400 mm/s^2. With a 150 ms camera delay this fires easily at the entry of the 75 mm radius hairpins.
4. **Speed penalties during normal tracking.** `route.c:143-144` multiplies the speed by up to 0.5 for lateral error and by `cos(err)`.
5. **Braking to a crawl at the finish.** `route.c:140`: on the last segment `v_sig = V_MIN` (80 mm/s), so it brakes for the last ~150 mm.
6. **Small ones:** `main.c:95` `sleep_ms(500)` before starting, and float `printf` every 100 ms (`main.c:181`). The loop itself (10 ms, `sleep_until` at `main.c:82`) is not what costs seconds; it's fine for a 10 Hz sensor, but too slow to use the encoders and gyro well.

## What the new version does (desktop sim)

| | Current (`zumo_waypoints`) | New (`zumo_rapido`) |
|---|---|---|
| Lap time, sim | 35.1 s | 15.9 s (profile alone says 15.35 s) |
| Max lateral error | 15 mm | 15 to 17 mm |
| Hairpin speed | 130 to 150 mm/s | ~315 mm/s |
| Straight speed | 220 mm/s | 520 mm/s |

Stress cases in the sim: 20% track slip gives 16.1 s, slower motors 15.8 s, and 220 ms real latency with 8 mm camera noise 17.6 s with up to 31 mm lateral error. So **measure `LATENCIA_S`**, because a wrong value is the thing that hurt the most.

The sim has no tire grip limit, so it can't tell you the real `A_LAT` or `A_FRENO`. That's what the track tests are for.

## Before the first run (robot on the bench, USB connected)

`zumo_rapido` prints a status line every second while waiting:

```
cam=OK x=.. y=.. ang=.. enc=L,R mm gz=.. dps gyro=OK profile=15.35 s last_time=..
```

1. `gyro=OK`. If it says `MISSING` the robot still runs, using the encoders for heading, but slower to correct slip. Check that i2c0 is on GP4/GP5 and the address is 0x6B.
2. Push the robot forward by hand: both `enc` numbers go up. If one goes down, flip `ENC_SIGNO_IZQ` / `ENC_SIGNO_DER`. If both stay at 0, check the encoder pins (`ENC_*_A/B`, GP12/13 left, GP8/9 right).
3. Push it exactly 500 mm: both should read ~500. If not, fix `RELACION_MOTOR` (your gear ratio) or `DIAM_RUEDA_MM`.
4. Rotate it to the left by hand: `gz` positive. If negative, `GIRO_SIGNO -1.0f`.
5. Leave it still at power-on for 1 s (gyro bias calibration).

## Tuning on the track (in this order)

| # | Constant (`config_rapido.h`) | Default | What to watch | Change |
|---|---|---|---|---|
| 1 | `A_LAT` (hairpin speed, v = sqrt(A_LAT * r)) | 1500 | Robot sliding wide at the exit of P1-P2, P3-P4 etc., `e=` in TRAJ above ~30 mm inside arcs, or tracks squealing / chattering | Slides or wide: -200. Clean and tight: +200 until it starts sliding, then back off one step |
| 2 | `A_FRENO` (how late it brakes before a curve) | 1100 | Overshoot at the entry of a hairpin: it arrives too fast and runs wide in the first half of the arc, or nose dips / tracks lock | Overshoot: -200. If it's clearly slow well before every curve: +200 |
| 3 | `LOOK_MIN_MM` / `LOOK_K_S` (pure pursuit lookahead) | 55 / 0.16 | Weaving / zigzag on the straights = too short. Cutting inside the curves, or `OFF TRACK` near a waypoint = too long | Weaving: +10 mm on `LOOK_MIN_MM` or +0.03 on `LOOK_K_S`. Cutting: the other way |

After those three, raise `V_RECTA` (520) in steps of 40 until the wheel PI saturates (the straights stop getting faster). `KP_W` / `KI_W` (gyro loop) only need touching if the robot oscillates in yaw (lower `KP_W`) or turns less than asked in the hairpins (raise `KI_W`).

## Not checked yet

- Nothing has been run on the robot. It builds cleanly with Pico SDK 2.3.1 (no warnings with `-Wall -Wextra`), and the timing numbers come from the desktop sim.
- Encoder pins (GP8/9, GP12/13), IMU pins and address (GP4/5, 0x6B), gear ratio and sprocket diameter are from the Zumo 2040 docs, not measured on your robot. Steps 1 to 4 above check all of them.
- `MMS_POR_UNIDAD` is still the unmeasured 0.10. The wheel PI corrects for it, but if the real top speed is below 520 mm/s the straights just saturate and the lap will be slower than the sim.
