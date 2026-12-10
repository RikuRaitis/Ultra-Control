# Robot tests to run

Tests that need the real robot (RC7M controller, RobSlave running). Each one says why it
matters, which drawing to load, the settings to tick off, what to record and what we
expect to do with the result. Run the **Must** tests at the next session, then
**Should** and **Could** as time allows. When a test is done, note the date and result
under it, and move the finding into [PenPlotterPlan.md](PenPlotterPlan.md) or
[Curves.md](Curves.md).

The "What we do with the result" lines are plans and guesses made before the test, not
findings.

## Recording and tools

- **Every plot on the real robot is recorded** (since 2026-12-08), with nothing to switch
  on: the controller's feedback (time, joints, pose, pen tip from the app's model) and
  the planned path with its planned times go to
  `logs/plots/<date-time>_<drawing>/` (`feedback.csv`, `plan.csv`,
  `run.json` with the settings, moves and estimate). Simulate and Go to start are not
  recorded.
- **Report:** `py -3 -m denso_robot_ui.tools.plot_report` summarises the newest recording
  (or a given folder): sampling interval, measured time against the estimate, deviation
  from the planned pen-down path (median, 95%, max) and pen speed while drawing. It also
  writes `analysis.csv` (per sample: deviation and speed) for a closer look at one spot.
- **The app's feedback is not the real pen track (user, 2026-12-08).** The actual pen
  track in the UI and in plot recordings comes from the app's 20 Hz polling (in practice
  ~70 ms between samples, with gaps of 0.5 s while moves are sent). Points are missing,
  the track lags, and it does not look like what the pen draws. **Do not judge path
  accuracy, corner rounding or join dips from it.** Use it only for timing, stops and
  rough speed. For accuracy, judge the ink on paper (photo from straight above with a
  ruler), or the probe's `record` / `chain` feedback (a read every ~2 ms, the
  controller's pose changes every 8 ms). Even that is the controller's pose computed from
  the joints, not the pen tip on the paper (pen holder play is not in it).
- **Sampling:** the app reads feedback at most 20 times a second, and not while it is
  busy sending a move, so there can be gaps (the recording shows them). 20 Hz is 4 mm
  between samples at 80 mm/s: enough for shape and time, coarse for short dips.
- **Probe** for what the app's tabs can't send (T10, T11, T13), run with the app
  disconnected: `py -3 -m denso_robot_ui.tools.robot_probe` with `info`, `chain`
  (linear moves by offsets from the current pose, with any pass option, pose suffix or
  move option), `rbs` (one RobSlave `T0` command) or `record` (feedback only, as fast as
  the link allows). Moves and writes are a dry run unless `--go` is given; speed is
  limited to 25% and each move to 60 mm; Ctrl+C sends MotionSkip. It saves the feedback
  under `logs/probes/` and prints the closest approach to each corner.
- Not tried on the robot yet (built and tested offline against the mock and with
  synthetic data).
- Before the session: check that every drawing below generates without red waypoints at
  the chosen placement (Generate toolpath works offline).

## Before any test

- Someone at the pendant, ready to stop. The person running the test chooses the spot
  and the height.
- Start at 10% speed. Raise the speed only after the 10% run looks right.
- Pen lifted (about 5 mm above the paper: raise the paper height by 5 mm) for speed and
  path tests, unless the test needs ink on paper.
- In the Plot box set **Units** to **%**: the tests give speeds and accelerations in %,
  the controller's own unit.
- After each run, note the recording folder name (or run `plot_report` straight away)
  next to the test. `app.log` (Open log folder, in the status bar) has every move sent,
  with times.

## Test drawings

All in [testdata/robot_tests/](testdata/robot_tests/),
drawn in millimetres (scale 100%). With the default settings they become these moves
(checked offline with the app's own track builder, 2026-12-08):

| File | Shape | Moves |
|---|---|---|
| `T1_joins.svg` | Line → S-bend → line, and line → two arcs → line, all tangent | L, S, L and L, C, C, L |
| `T2_free_curves.svg` | Bézier S-curve 40 × 20 mm, ellipse 30 × 20 mm | Move S (9 and 17 points) |
| `T5_T6_lines.svg` | Three 40 mm lines, 15 mm apart | Move L, with pen down, pen up and travel |
| `T7_long_curve_and_chain.svg` | 240 mm wave; 36-sided polygon, radius 30 mm | Two Move S (181 + 181 points); 36 blended Move L |
| `T8_circle_30mm.svg` | Circle, 30 mm diameter | Four Move C; one Move S with Arcs off |
| `T9_circle_r10.svg`, `_r30`, `_r100` | Circles, radius 10, 30, 100 mm | Four Move C each (r100 is 200 mm wide: check reach) |
| `T12_tight_bends.svg` | One curve with half turns of radius 20, 5 and 2 mm | One Move S (34 points) |
| `T14_corners.svg` | Four 30 mm lines with turns of 90°, 135° and 170° | Four Move L |
| `T15_line_200mm.svg` | Straight line, 200 mm | One Move L |
| `T15_wave_200mm.svg` | Gentle wave, 200 mm long, 10 mm high | One Move S (31 points) |

**Default test settings** (unless the test says otherwise): Move types Free curves (S),
Arcs (C) and Lines (L) all on; Blend moves on; Sharp corner 40°; Stop at sharp corners
off; Travel at draw speed on; acceleration 50%; Return to start after plot on.

## Summary

| ID | Test | Priority | Drawing | Why now |
|---|---|---|---|---|
| T1 | Blended joins between move types (L ↔ S, L ↔ C) | Must | `T1_joins.svg` | New since 2026-12-07: lines and arcs inside smooth curves are now their own moves |
| T2 | Free curve against the drawing | Must | `T2_free_curves.svg` | The app's 0.05 mm check uses a stand-in; the real curve is unknown |
| T3 | Command list against the real run | Must | Suunto logo | New Command list, checked only against a simulated controller |
| T4 | Suunto logo plot, free curves, 10% and 100% | Must | Suunto logo | Several fixes and features not yet run on the robot |
| T14 | Sharp corners passed through (`@P`) | Must | `T14_corners.svg` | New default since 2026-12-08: no stops at sharp corners |
| T5 | Speed share per move (draw 20%, travel 100%) | Should | `T5_T6_lines.svg` | Unverified whether a queued move keeps its own speed |
| T6 | Queued `@0` Move L stops exactly | Should | `T5_T6_lines.svg` | The app sends stopping moves ahead and assumes they stop |
| T7 | Dips at S → S and L → L joins at several accelerations | Should | `T7_long_curve_and_chain.svg` | The time estimate assumes half speed at every join |
| T8 | Circle: Move C against one Move S (Arcs off) | Should | `T8_circle_30mm.svg` | Decides the default of the Arcs (C) checkbox |
| T12 | Speed in tight bends of a Move S | Should | `T12_tight_bends.svg` | Whether the controller slows down itself, or the app has to |
| T13 | High path accuracy mode (`SetHighPathAccuracy`) | Should | `T8_circle_30mm.svg`, `T12_tight_bends.svg` | Could cut the inward error at speed without slowing down |
| T15 | mm/s ↔ % conversion at other speeds | Should | `T15_line_200mm.svg`, `T15_wave_200mm.svg` | Plot speeds are now set in mm/s; the conversion is from one calibration at 10% |
| T9 | Arc accuracy at larger radii and higher speed | Could | `T9_circle_r*.svg` | Only a 10 mm circle at 10% is measured |
| T10 | Pass option with a distance (`@E`, numeric) | Could | Probe `chain` | Would limit corner rounding |
| T11 | Speed option inside a move | Could | Probe `chain` | Would give pen speed in mm/s per move |

## Must

### T1 Blended joins between move types

- **Why:** since 2026-12-07, a straight line or circular arc that joins a curve smoothly
  is its own Move L or Move C, not part of the Move S. So a plot now has blended
  (`@P`) joins such as Move L → Move S → Move L inside one smooth stretch. Only S → S,
  C → C and L → L joins have been measured. A mixed join may slow down, round the
  corner or stop, which would show as a mark in the drawing. All moves end up in the
  same RobSlave queue on the controller (Robot_Move is translated into the same `T0`
  command), so blending should work, but it has never been measured.
- **Drawing:** `T1_joins.svg` (top: L → S → L; bottom: L → C → C → L).
- **Settings:**
  - [ ] Default test settings, pen lifted
  - [ ] Speed 10%, acceleration 50%; then speed 50%
  - [ ] Open the Command list once and check the moves are L, S, L and L, C, C, L
- **Record:** pen speed through each join (any dip, how deep), distance from the join
  point, whether the arm stops.
- **What we do with the result:**
  - Joins flow with a dip no deeper than at S → S (about half speed): keep the current
    split into L, C and S moves; set the time model's join factor from the measurement.
  - Mixed joins stop or round badly: turn Lines (L) and Arcs (C) off inside smooth
    stretches, so the whole stretch is one Move S. Since 2026-12-08 that keeps lines
    within 0.05 mm too (in the app's curve model), so it would cost little accuracy.
    Alternatively, treat a line–curve join as a stop point.
- **Result 2026-12-08 (app, pen lifted, acceleration 50%):** with all move types on, the
  moves sent were L, S, L and L, C, C, L, all blended (`@P`, path −1). No controller
  error, no stop, and the run looked and sounded smooth at 10% and 50% (user). At 10% the
  pen speed stayed 70–90 mm/s (planned 80), with three samples near 50 mm/s that can't
  be placed at a join: the app recorded every ~70 ms with one 0.5 s gap, too coarse to
  measure a dip. The recorded deviation (0.20 mm median) is not a measure of accuracy (see Recording and tools). At 50% the segments
  are too short to reach the planned 400 mm/s (median 115 mm/s). An earlier 10% run with
  Lines (L) off (one Move S for the top line; S, C, C, S for the bottom) was smooth too.
  **Decision for now:** keep the split into L, C and S moves. Join dip depth still to
  measure with faster sampling. Recordings: `logs/plots/20261208-1248*`, `-1250*`, `-1252*`.

### T2 Free curve against the drawing

- **Why:** the app places free-curve pass points so that a cubic spline through them
  stays within 0.05 mm of the drawing. DENSO does not document its free curve: not its
  maths and not whether it interpolates in joint space (the app sends joint poses) or
  along the pen tip. If the controller's curve differs, the real error can be larger
  than 0.05 mm while the check passes. See [Curves.md](Curves.md).
- **Drawing:** `T2_free_curves.svg` (S-curve and ellipse).
- **Settings:**
  - [ ] Default test settings
  - [ ] Pen on paper if possible (otherwise lifted and measured from feedback)
  - [ ] Speed 10%; then 100%
- **Record:** the pen track from feedback; compare it with the SVG and with the app's
  preview curve. Where the error is largest (between points, at the ends, at tight
  bends).
- **What we do with the result:**
  - Within about 0.1 mm at 10%: keep the stand-in spline; note the measured error in
    Curves.md.
  - Larger, and the same at both speeds (a shape difference): change the stand-in to
    match, for example other end conditions if the error is at the ends, or joint-space
    interpolation if the curve bulges between points. Until then, tighten the free-curve
    tolerance (more pass points).
  - Larger only at 100% (the arm can't follow): a speed problem, see T12 and T13.

### T3 Command list against the real run

- **Why:** the Command list (Plotter, next to Generate toolpath) shows every request a
  plot sends. It is built with the client's own rules and checked against a simulated
  b-CAP connection, not the controller.
- **Drawing:** the Suunto logo (`testdata/Suunto-Logo.svg`).
- **Settings:**
  - [ ] Default test settings, speed 10%, pen lifted
  - [ ] Generate, open the Command list, copy or photograph it, then plot
- **Record:** compare the list with the moves in `app.log` (order, move types, pass point
  counts, speed values). Note any moves skipped because the arm was already there.
- **What we do with the result:** matches: note it as verified. Differences: fix the
  Command list builder (`robot/command_list.py`) so it shows what is really sent.

### T4 Suunto logo plot with free curves

- **Why:** many changes have only run offline or in the mock: the pen-angle choice from
  fixed start postures, exact free-curve tracks, fewer pass points, pen changes sent
  ahead, the actual pen track and Top view, the fixes for "Target is already at the
  current position" and "Controller stayed busy for 3 s", (2026-12-07) lines and arcs
  kept as Move L and Move C inside free curves, and (2026-12-08) no stops at sharp
  corners.
- **Drawing:** the Suunto logo.
- **Settings:**
  - [ ] Default test settings
  - [ ] Speed 10%, acceleration 50%; then speed 100%
  - [ ] Pen on paper for one run
  - [ ] Note the estimated plot time shown before each run
- **Record:** total time against the estimate; any stops or waits (for example at the
  start of a letter, when curve definitions fall behind); actual track against the plan
  (corner cutting, lag); any controller error.
- **What we do with the result:**
  - Time within about 5% of the estimate: the time model holds with the new defaults.
  - Waits at 100% before curves: free-curve definitions don't keep up; define curves
    further ahead, or allow a larger tolerance (fewer pass points) at high speed.
  - Controller errors: fix them before the Should tests.

### T14 Sharp corners passed through

- **Why:** since 2026-12-08 *Stop at sharp corners* is off by default: at every join on the
  paper, including 90° corners and hairpins, the arm gets `@P` and passes through instead
  of stopping. The aim is an even pen speed. The cost is corner rounding, measured at
  1–3 mm on coarse curves at 25–50%; how much at a clean 90° corner or a near-reversal
  (hairpin) is not measured.
- **Drawing:** `T14_corners.svg` (turns of 90°, 135° and 170°).
- **Settings:**
  - [ ] Default test settings, pen on paper
  - [ ] Stop at sharp corners off; then on
  - [ ] Speed 10%; then 50%
- **Record:** corner rounding (distance from the true corner), speed through each corner,
  time saved against the run with stops.
- **What we do with the result:**
  - Rounding under about 0.3 mm at 10%: keep off as the default.
  - Hairpins (170°) round badly but 90° is fine: stop automatically above a turn angle
    (for example 150°) even when the checkbox is off.
  - All corners round badly: turn the default back on, or limit rounding with a pass
    distance if T10 shows the RC7 supports one.

## Should

### T5 Speed share per move

- **Why:** when draw and travel speeds differ, the external speed is set to the faster
  one and each move gets a share of it through RobSlave (`T0` Az). RobSlave restores the
  previous speed right after issuing a move. It is unverified whether a move sent with
  NEXT keeps its own speed when it runs after that restore. If not, pen-down moves
  could run at travel speed.
- **Drawing:** `T5_T6_lines.svg`.
- **Settings:**
  - [ ] Travel at draw speed off
  - [ ] Draw speed 20%, travel speed 100%, pen lifted
- **Record:** measured pen speed on drawing moves and on travel moves; pass motion
  between RobSlave Move L moves.
- **What we do with the result:** speeds kept: different draw and travel speeds are safe
  to use. Not kept: keep Travel at draw speed on (the default) and grey out a separate
  travel speed, or change the external speed only where the arm stops anyway (pen up).

### T6 Queued `@0` Move L stops exactly

- **Why:** at the approach, the landing and the end of a line, the app sends the next
  move ahead while the arm still stops (`@0`), so the arm doesn't wait for the app. A
  queued `@0` free curve was measured passing its join 0.33 mm off instead of stopping.
  If a queued `@0` Move L also rounds, the pen could land sideways. Also check whether
  MotionComp briefly reports complete between a stop and the queued move.
- **Drawing:** `T5_T6_lines.svg` (pen down and pen up at each line).
- **Settings:**
  - [ ] Default test settings, pen lifted
  - [ ] Speed 10%; then 100%
- **Record:** whether the arm reaches the stop point and stops to zero; MotionComp
  readings around the stop.
- **What we do with the result:** stops exactly: keep sending ahead. Rounds: wait for
  the stop before sending the next move at pen down and pen up (slower, about 0.14 s per
  stop), and add that wait to the time model.

### T7 Dips at S → S and L → L joins

- **Why:** the time estimate uses half speed at every blended join (measured for S → S at
  10% only). Free curves over 200 points are split into S → S joins; long Move L chains
  blend L → L. The depth at other accelerations is unknown.
- **Drawing:** `T7_long_curve_and_chain.svg` (wave as two Move S; polygon as 36 Move L).
- **Settings:**
  - [ ] Default test settings, pen lifted, speed 25%
  - [ ] Acceleration 10%, 50% and 100%
- **Record:** speed dip and corner rounding at each join.
- **What we do with the result:** put the measured dip per acceleration into the time
  model (`BLEND_SPEED_FACTOR` in `plotter/timing.py`, today one fixed 0.5). If L → L
  chains dip much more than one Move S, draw polylines with gentle turns as free curves.

### T8 Circle: Move C against one Move S

- **Why:** with the Arcs (C) checkbox off, a circle becomes one free curve (no stops)
  instead of arcs. Move C measured 0.3–0.5 mm inside a 10 mm circle at 75 mm/s with no
  dip at the arc joint; Move S was "about as accurate as Move C". Which one should be
  the default?
- **Drawing:** `T8_circle_30mm.svg`.
- **Settings:**
  - [ ] Default test settings, pen on paper
  - [ ] Arcs (C) on; then off
  - [ ] Speed 10%; then 100%
- **Record:** radial error, speed evenness, time.
- **What we do with the result:** the more accurate, even one becomes the default for the
  Arcs (C) checkbox. If they are equal, keep Move C (no pass points to define, so nothing
  to wait for at high speed).

### T12 Speed in tight bends of a Move S

- **Why:** a Move S has one speed for the whole curve (the speed share in `T0`);
  `SetSplinePoint` takes no speed per pass point. Measured at 10%: no slow-down inside a
  free curve, and on tight curves the arm keeps its speed and cuts inside instead (Move C
  ran 0.3–0.5 mm inside a 10 mm circle at 75 mm/s; at 25–50% it cut in by 1–5 mm). It is
  not known whether the controller limits speed in tight bends at higher speeds.
- **Drawing:** `T12_tight_bends.svg` (half turns of radius 20, 5 and 2 mm in one Move S).
- **Settings:**
  - [ ] Default test settings, pen lifted
  - [ ] Speed 10%, 50% and 100%
  - [ ] Look at the Acceleration layer (View panel) first: it shows where the model
    expects the highest sideways acceleration
- **Record:** speed and path error at each radius.
- **What we do with the result:**
  - The controller slows down in tight bends itself: nothing to do; the time model
    should then include it.
  - It doesn't (it keeps speed and cuts inside): the app has to limit speed. Either one
    plot speed from the tightest bend (v ≤ √(a × r)), or split the curve at tight bends
    and send the tight part as its own Move S with a lower speed share. A follow-up run
    would compare the split curve (rounding at each S → S join, about 0.3 mm at 10%)
    with the single curve.

### T13 High path accuracy mode

- **Why:** DENSO's `SetHighPathAccuracy` (RobSlave extension command 10086, in
  `userextension.pac`) is meant to reduce path error at higher speed. At 25% and above
  the arm cuts inside curves by millimetres. If this mode fixes that, plots could run
  faster without slowing in bends. Never tried.
- **Care:** it may need a controller option. Slave mode needed one, and trying it raised
  error 30718 "System extension is invalid", which stopped RobSlave and switched the
  motors off. So: arm still first, with someone at the pendant to clear an error.
- **Arguments (from `userextension.pac` in the WINCAPS backup, 2026-12-08):** none.
  10086 (`RBS_CMD_SETHIGHPATHACC`) runs `LETENV 6,307,63` on a vertical robot (15 on
  others); 10087 (`RBS_CMD_RESETHIGHPATHACC`) runs `LETENV 6,307,0`. So it sets controller
  parameter 307 of table 6, which probably stays set until reset, also after the probe
  disconnects. Whether this RC7M allows it is the test.
- **Send:** with the app disconnected, `py -3 -m denso_robot_ui.tools.robot_probe rbs
  --t0 "10086"` (dry run), then the same with `--go`. Then reconnect the app and plot.
  `--t0 "10087"` switches it off again; do that at the end of the test.
- **Drawing:** `T8_circle_30mm.svg` and `T12_tight_bends.svg`.
- **Settings:**
  - [ ] The command alone with the arm still
  - [ ] If accepted: both drawings at 25% and 50%, with the mode on and off
- **Record:** whether it is accepted, any controller error, path error and lap time with
  and without it.
- **What we do with the result:** accepted and it helps: add a *High path accuracy*
  checkbox to Advanced settings, sent once at the start of a plot. Refused: note it and
  don't try again; the speed limit from T12 is the way instead.
- **Result 2026-12-08 (probe, 90° corner with `@P`, 30 mm legs, 25%):** 10086 and 10087
  are both accepted with no controller error; motors and RobSlave stay on. With the mode
  on, the corner passed 5.31 mm from the true corner (off: 5.79 mm) and the arm ended
  0.03–0.07 mm from the target (off: 0.5–0.8 mm when the probe stopped recording). A small
  gain on a blended corner; the curve tests (circle, tight bends in the app) are still to
  run with the mode on. Left off after the test.

### T15 mm/s ↔ % conversion at other speeds

- **Why:** plot speeds and acceleration are now set in mm/s and mm/s² (or %), and the app
  converts them to the controller's % with 8 mm/s and 50 mm/s² per %. Those figures come
  from one calibration at 10% speed (the logo timing). Treat values at other speeds as
  estimates until they are measured on the robot.
- **Drawing:** `T15_line_200mm.svg`; then `T15_wave_200mm.svg`.
- **Settings:**
  - [ ] Default test settings, pen lifted
  - [ ] Line: speed 10%, 25%, 50% and 100%, each at acceleration 20% and 50%
  - [ ] Wave: speed 25% at acceleration 50%
  - [ ] Note the estimated plot time before each run
- **Record:** move time from `app.log` and the track feedback, the cruise speed and the
  speed-up and slow-down distances; compare with the app's estimate.
- **What we do with the result:** adjust `SPEED_MM_S_PER_PERCENT` and
  `ACCEL_MM_S2_PER_PERCENT` in `plotter/timing.py`. If the speed or the acceleration is
  not proportional to % (for example capped at high %), replace the constant with a
  table measured at these points, and say in the tooltips where it was measured.

## Could

### T9 Arc accuracy at larger radii and higher speed

- **Why:** only a 10 mm circle at 10% is measured. The inward offset is expected to
  shrink at larger radii and grow with speed, which decides how fast the pen can draw
  curves.
- **Drawing:** `T9_circle_r10.svg`, `T9_circle_r30.svg`, `T9_circle_r100.svg` (the 200 mm
  circle may be out of reach at some placements: Generate first).
- **Settings:**
  - [ ] Default test settings, pen on paper
  - [ ] Speed 10%, 50% and 100%
- **Record:** radial error per radius and speed.
- **What we do with the result:** a table of the highest speed per radius for a given
  error. That feeds the speed limit in T12, and the Draw speed tooltip.

### T10 Pass option with a distance

- **Why:** `@P` lets the controller round a corner as much as it likes (1–3 mm measured on
  coarse curves). DENSO PAC has variants such as `@E` and numeric pass distances;
  unverified for the RC7. A limited pass distance would cap corner rounding.
- **Run** (app disconnected, arm in free air, pen lifted), a 90° corner at 10%:
  - [ ] `robot_probe chain --moves "30,0,0;0,30,0" --pass "@P"` (the baseline), then
    with `--go`
  - [ ] the same with `--pass "@E"`, then with numeric options such as `--pass "@10"`
    and `--pass "@50"`
- **Record:** the probe prints the closest approach to the corner and the lowest speed
  near it; a refused option shows as a controller error (the move is not sent).
- **What we do with the result:** if one works, add a *Corner rounding* limit (mm) to
  Advanced settings, sent instead of plain `@P`, so corners can blend without rounding
  more than the limit.
- **Result 2026-12-08 (probe, 90° corner, 30 mm legs, 10%, Auto acceleration): numeric
  pass works.** `@n` starts the blend n mm before the corner: the closest approach is
  about 0.354 × n, as for a parabolic blend between n mm before and n mm after.

  | Pass | Closest to corner | Expected 0.354 × n | Speed at corner | Both legs |
  |---|---|---|---|---|
  | `@P` | 5.39 mm | (like `@15`) | — | 1.98 s |
  | `@50` | 5.03 mm | capped, like `@P` | — | 2.04 s |
  | `@10` | 3.62 mm | 3.54 mm | 26 mm/s | 2.05 s |
  | `@5` | 1.85 mm | 1.77 mm | 21 mm/s | 2.41 s |
  | `@2` | 0.78 mm | 0.71 mm | 12 mm/s | 2.44 s |
  | `@E` | 0.00 mm (stops, encoder check) | — | 0 | 2.76 s |

  Cruise about 40–45 mm/s on these short legs. The probe read every ~2 ms and the pose
  changed every 8 ms (0.2–0.7 mm apart near the corner), so the distances hold to about
  0.1 mm. Recordings: `logs/probes/20261208-1238*` to `-1240*`.

### T11 Speed option inside a move

- **Why:** a speed per move (for example `S=` or `SPEED=` in the pose text) would allow a
  pen speed in mm/s instead of shares of the external speed.
- **Run** (app disconnected, arm in free air), one 40 mm move at 10% external speed:
  - [ ] `robot_probe chain --moves "40,0,0"` (the baseline, full speed of 10%)
  - [ ] `--suffix ", S=50"`, `--suffix ", SPEED=50"`, `--option "NEXT, S=50"` and
    `--option "S=50"` (each a dry run first, then `--go`)
- **Record:** the probe prints the median speed; a working option halves it against
  the baseline. A refused syntax shows as a controller error.
- **What we do with the result:** if one works, send speeds per move in mm/s and drop
  the external-speed shares and the % conversion (T15).
- **Result 2026-12-08: no speed option works.** `, S=50` and `, SPEED=50` after the pose,
  and `NEXT, S=50`, `S=50` and `NEXT, SPEED=50` as the move option, were all refused
  with `0x80070057` (invalid argument) by the b-CAP server before any motion; no
  controller error. Per-move speed stays the RobSlave speed share (`T0` Az).

## Not a robot test yet

- **b-CAP slave mode (streaming): blocked.** Tried on 2026-12-02 with the arm still:
  `slvChangeMode 0x101` was refused and the controller raised error 30718 "System
  extension is invalid" (RobSlave stopped, motors off). Slave mode is a controller option
  that isn't enabled on this RC7. Next step is a question to DENSO: what enabling the
  b-CAP slave extension on this RC7M takes (option, licence, cost). Don't try it again
  on the robot before then. Details: [PenPlotterPlan.md](PenPlotterPlan.md), "b-CAP
  slave mode on the RC7".
- **Own PAC program (WINCAPS III):** whether a new program can be added and started
  over b-CAP. Probably not needed while RobSlave's Move C and Move S work.

## Possibly no longer needed

- **Logo as a Move L chain (0.2 mm pieces) at 10% and 25%** (PenPlotterPlan "Still to
  check"): planned before arcs and free curves. Run it only if the Lines-only mode
  matters again.
