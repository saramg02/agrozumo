# Zumo tractor telemetry dashboard

PySide6 + PyQtGraph. Shows the robot on the track photo, its state, lateral error,
speeds, link health and the detected tones.

## Run

```powershell
cd telemetry_app
python -m venv .venv
.venv\Scripts\python -m pip install -r requirements.txt
.venv\Scripts\python main.py
```

It opens in **Simulation mode**. Untick the checkbox, choose UDP or Serial and press Connect,
or start directly with `main.py --source UDP` or `main.py --source Serial --serial-port COM5`.

Tests without hardware: `.venv\Scripts\python test_app.py`

## Wireless (no cables on the robot)

```
Zumo --CAN 0x300--> Pico 2W --Wi-Fi UDP broadcast, port 5001--> laptop
```

1. Flash `build/uf2/zumo_mision.uf2` to the Zumo and `build/uf2/LocalPositioning.uf2` to the Pico 2W.
   Turn the Zumo off before connecting USB to the Pico.
2. Connect the laptop to the Pico's Wi-Fi network (`WIFI_SSID` in `LocalPositioning.c`).
3. Run the app, untick Simulation mode, choose UDP, port 5001, Connect. If Windows asks, allow
   Python on that network.

The packet is the JSON of "Full packet" below, plus `field` (`A`/`B`) and `irr`, ten times a second.
During the fast lap the Zumo sends nothing, so position stays live (camera) and the state stays
`WORK`; `v` and `w` are calculated by the app.

## Irrigation level (track B)

1 = lightest gray, 4 = darkest. It is the same zone as the buzzer beeps (`zumo/zumbador.c`): the
nearest labeled point to the camera position, not the line sensor reading. It is only sent while
`zumo_mision` is working field B. The simulated fertilizer dose in `fertilizar.c` is separate and
has 3 zones.

## Files

| File | Content |
|---|---|
| `main.py` | Window, cards and plots |
| `telemetry_worker.py` | Serial, UDP and simulation adapters, packet parser, reader `QThread` |
| `map_widget.py` | Track photo, calibration, robot, trail, waypoints |
| `route.py` | Waypoints (read from `../zumo/waypoints.h`) and the lap geometry of `zumo/route.c` |
| `assets/track.png` | Track photo |

## What each source gives

| Source | Live position | e, v, w | State | Tones |
|---|---|---|---|---|
| UDP 5001, Pico telemetry (wireless) | yes | from the Zumo | yes | accepted ones and irrigation level |
| UDP 5000, camera JSON | yes | calculated by the app | guessed | no |
| Serial, Zumo USB | yes, see the fast lap note | from the firmware | yes | accepted ones |
| Serial, Pico 2W USB | yes | calculated by the app | guessed | yes |

Only one source at a time. Values calculated by the app are named under the live values.

**Fast lap:** over Zumo USB the `TRAJ` lines print only when the lap ends.

## Formats that already exist in the repo (nothing to change)

```
{"markers":[{"id":4,"x":-0.375,"y":0.159,"angle":90.0}]}      camera, m and degrees, marker 4
TRAJ WORK t=1.20 x=-375 y=300 ang=90.5 e=-4 v=220 w=0.10      Zumo, every 100 ms
PHASE GO (field A)   WORK point 3/14 done   OFF TRACK ...     Zumo, state changes
TONE field A received (mag=50.0, snr=14 dB)                   Zumo
LPdata x=-0.375 m y=0.159 m angle=90.0 deg                    Pico 2W
TONE CAN TX OK field=1 seq=3 mag=50.0 snr=14 dB               Pico 2W
G,ms,A900,A1200,900HZ,snr_db,FIR                              Microfono test bench
```

In `TRAJ`, `v` and `w` are the commanded values, not measured ones. Without `vl` and `vr` the
wheel speeds are calculated with the formula of `ruedas()` (98 mm track width).

## Full packet (optional)

One packet per line, over Serial or UDP, as JSON or CSV. Every field is optional in JSON, but
`x` and `y` must come together. In CSV leave unknown fields empty.

| Field | Unit | Meaning |
|---|---|---|
| `seq` | | Counter, +1 per packet. Needed to count dropped packets |
| `t` | s | Robot time |
| `state` | | `WAIT GO WORK RETURN ALIGN SETTLE`, or `IDLE FOLLOWING_WAYPOINT AUDIO_PAUSE STOPPED ERROR` |
| `x`, `y` | mm | Camera frame, same as `waypoints.h` |
| `ang` | deg | 0 = +x, 90 = +y, counterclockwise |
| `e` | mm | Lateral error, + = left of the path |
| `v` | mm/s | Linear speed |
| `w` | rad/s | Turn rate, + = left |
| `vl`, `vr` | mm/s | Left and right wheel |
| `tone` | | 0 none, 1 = 900 Hz (field A), 2 = 1200 Hz (field B) |
| `field` | | `A` or `B` (JSON only) |
| `irr` | | Irrigation level 1 to 4, 0 = none (JSON only) |
| `mag`, `snr` | , dB | Goertzel amplitude and SNR. The bar shows the SNR, 0 to 30 dB |

```
{"seq":12,"t":1.2,"state":"WORK","x":-375,"y":300,"ang":90.5,"e":-4,"v":220,"w":0.1,"vl":215,"vr":225}
ZT,12,1.2,WORK,-375,300,90.5,-4,220,0.1,215,225,0,,
```

CSV order: `ZT,seq,t,state,x,y,ang,e,v,w,vl,vr,tone,mag,snr`. An optional `*HH` at the end is the
XOR (hex) of everything before the `*`; if it does not match, the packet counts as corrupted.

For any other format, add a case in `Parser.parse()`. For another transport, add an adapter with
`open()`, `read_lines()` and `close()` in `telemetry_worker.py` and register it in `make_adapter()`.

## Map calibration

The default comes from fitting the 14 labeled points of the photo to `waypoints.h`. To change it,
press **Calibrate map** and click 2 to 4 points (choose the waypoint or type x, y), or type the
coordinates of the photo edges, in mm, cm or m. Save writes `calibration.json`; delete that file
to go back to the default. Use 3 or 4 points not in one line: x and y have slightly different
scales in this photo, and 2 points assume one scale.

## Link status

- **Connected**: packets arriving at their usual pace.
- **Stale**: nothing for 3 usual periods (0.5 s minimum, 3 s maximum).
- **Disconnected**: nothing for 5 s, or the port is closed. It retries every second.

"Since last packet" is the age of the last packet, not the camera latency: the clocks are not
synchronized.
