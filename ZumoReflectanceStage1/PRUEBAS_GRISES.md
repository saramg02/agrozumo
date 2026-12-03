# Gray-level section tests: radius and alpha angle

Two programs built on the reflectance activity (`ZumoReflectanceStage1.c`). They use the same RC timing read of the five line sensors (GP18 to GP22, emitter on GP26). Motors stay off.

| Target | Test | What it prints |
|---|---|---|
| `test_radio` | Test 1, radius | Distance from S3 to the white corner, the reference, and the error |
| `test_alfa` | Test 2, alpha angle | Angle between the sensor bar and the tangent to the arc, the reference, and the error |

Each run takes 20 samples (each one an average of 10 reads) and prints every sample with its absolute and percent error, then a summary: mean, standard deviation, bias, mean absolute error (mm or deg and %), RMSE and max error.

## How the estimate works

The gray section darkens with the distance to the white corner, so the sensor time (us) maps to a radius.

1. **Calibration.** The robot sits on the ruler line facing straight away from the white corner, with S3 at 20, 60, 90, 120 and 140 mm. In that pose every sensor is at `sqrt(R^2 + s_i^2)` from the corner (s = -30, -15, 0, 15, 30 mm), almost the same radius, so every sensor gets a time-to-radius table over the same range. Near the corner the surface is still white and the time doesn't change (it can even drop a bit), so those first points are skipped automatically and shown in parentheses.
2. **Radius (Test 1).** S3's time is interpolated in its table, giving `r_S3`. A second estimate, `r_fit`, comes from the least-squares fit of the five sensors and works in any orientation.
3. **Alpha (Test 2).** With the five radii, `r_i^2 - s_i^2 = r^2 + 2 r s_i sin(alpha)` is a line in `s_i`. The least-squares fit gives `r` and `alpha` (same math as `alpha_math.h` from part E).

### Alpha convention

- `alpha = 0`: robot facing straight away from the white corner (bar tangent to the arc).
- `alpha = +phi`: robot turned `phi` degrees to its **left** from there, rotating about S3.
- `alpha = +90`: robot moving along the arc with the corner on its left.
- Range is -90 to +90. Facing toward the corner reads the same as facing away.

## Before going to the track

1. Measure the sensor spacing on your Zumo with a ruler and fix `POS_SENSORES_MM` in `config_pruebas.h` if it is not 15 mm. This matters most for alpha.
2. Mark the white corner on the gray section. On a sheet of paper or tape, mark the points at 20, 60, 90, 120 and 140 mm from it along one radial line, and draw the radial and tangent lines through the Test 2 point (100 mm) with a protractor at 0, 30, 45 and 60 deg.
3. Build and flash (Git Bash in the project folder, same setup as the `zumo` repo):

```sh
cmake --build build --target test_radio test_alfa
picotool load build/test_radio.elf -fx
```

Use `picotool load <target>.elf`, because the VS Code run button may load `ZumoReflectanceStage1` instead. `-fx` reboots the Zumo into BOOTSEL and runs the program after loading. If it is not detected, hold B while pressing reset and run it without `-f`.

4. Open the serial monitor (any baud works on USB). After every flash, stop and start it again on the Zumo's COM port. The calibration prompt repeats every 2 s.

## Calibration (both programs, at power-on)

1. The program asks `[cal 1/5] Place S3 at 20 mm from the white corner`.
2. Put the robot on the ruler line, facing straight **away** from the white corner, with the sensor bar across the line and S3 over the mark.
3. Press **A** (or Enter). Wait for the line of five readings. Repeat for 60, 90, 120 and 140 mm.
4. Check that every row of the printed table ends with `ok, uses X to Y mm`. Points in parentheses are skipped because the gray hadn't started changing there yet. `ONLY n USEFUL POINTS` means a sensor didn't change steadily with the radius: type `c` and calibrate again, more carefully.
5. Optional: the program prints a `#define CAL_FIJA_US` block. Paste it into `config_pruebas.h` and set `USAR_CAL_FIJA 1`, so both tests use the same calibration without calibrating again. The fixed table is loaded at power-on; `c` runs a new calibration, which lasts until the next reset. Recalibrate if the lighting changes.

Valid range: whatever the `ok, uses X to Y mm` lines say, normally about 60 to 140 mm. Between 60 and 90 mm the time changes only a few us, so expect more error there than from 90 to 140 mm. For Test 2, put S3 at about 100 mm: then every sensor stays between 70 and 130 mm at any angle.

## Test 1: radius

1. Flash `test_radio` and calibrate.
2. Place S3 over the known point. Use points between the calibration marks, for example 75, 105 and 130 mm, so the test shows the interpolation and not just the calibration itself. Measure it with the ruler from the white corner to S3.
3. Type `r 75` and Enter (or whatever you measured).
4. Press **A** or type `m`. Do not touch the robot during the 20 samples.
5. Record the summary. Repeat at the other radii. `r_fit` is a second estimate from all 5 sensors; it shows `---` if a sensor is outside its range.

Example line:

```
   5 |      76.3 |     +1.3 | +1.73 % |       74.8 |     -0.2 | -0.27 %
```

## Test 2: alpha angle

1. Flash `test_alfa` and calibrate (or use the fixed table).
2. Keep S3 on the 120 mm mark. Turn the robot about S3 from facing straight away from the white corner (left is positive).
3. Type the real angle from the protractor, for example `a 30` or `a -20`. It measures right away and prints the result box.
4. **A** or `m` repeats the measurement with the same angle.
5. Type `s` for the table of all angles and the mean absolute error (`x` clears it, `v` shows every sample).

Near +/-90 the fit loses sensitivity because sin(alpha) is flat there.

At `alpha = 0` the percent error is shown as `n/a`, because it would divide by zero. Report the absolute error in degrees instead.

## Other commands

| Command | Does |
|---|---|
| `l` | Live readout every second, useful to find the point before measuring |
| `t` | Print the calibration table again |
| `c` | Calibrate again |
| `h` | Help |

## Files added

- `test_radio.c`, `test_alfa.c`: the two tests.
- `pruebas_comun.c`, `pruebas_comun.h`: sensor read (copied from the activity), button A, serial commands, calibration and statistics.
- `config_pruebas.h`: sensor positions, calibration radii, samples per run, default references, fixed calibration.
- `alpha_math.h`: copied from the `zumo` repo, unchanged.
- `CMakeLists.txt`: two targets added at the end. The `ZumoReflectanceStage1` target is unchanged.

Both programs build with no warnings but have not been run on the robot yet.
