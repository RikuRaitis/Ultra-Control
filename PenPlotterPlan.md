# Pen plotter plan

Living document: updated whenever a test or check teaches us something new.
Last updated: 2026-12-03.

## Goal

- Draw SVG/DXF drawings (for example the Suunto logo) with a pen held by the DENSO VP-6242E on the RC7M controller.
- The pen moves at a **constant speed** along every line. It slows down only at corners too sharp to follow at that speed; a lower overall speed is acceptable if that is what keeps the speed even.
- The drawing is as fast as the arm can physically manage, not limited by how the app sends moves.
- Safety stays as it is today: every path is checked before it is sent, Stop works during a plot, and the controller keeps the final say on limits and safety inputs.

## How plotting works today

- **Geometry:** `svgelements` (SVG) and `ezdxf` (DXF) read the drawing. Curves become straight pieces: SVG curves are sampled every 0.5 mm, DXF curves flattened to 0.02 mm, and both are simplified to 0.2 mm (`PLOTTER_SIMPLIFY_MM`).
- **Track:** every waypoint is solved at one fixed pen orientation, then checked for reach, joint limits and joint jumps.
- **Robot:** each straight piece is one `Move L` sent through RobSlave (the b-CAP program on the controller) as a joint target, comp 2. Continuous mode blends pieces with pass motion (`@P`) at bends up to 40°.
- **Controller queue:** RobSlave accepts one move waiting behind the running one, and replies busy (`0x80010004`) to anything more. The app retries while busy. Polling runs at 20 Hz during runs.
- **Speed:** the app sets only the external speed (`ExtSpeed` with one value). It never sets a pen speed in mm/s.

## What we have learned

### Hardware labels (photos, 2026-12-08)

| Item | Value | Source |
|---|---|---|
| Controller model | RC7M-VPG5/6CA-BP | Controller type plate |
| Controller part no. | 410200-0590 | Controller type plate |
| **Controller serial no.** | **06N094** | Controller type plate |
| Year of production | 2011 | Controller type plate |
| Controller software | 3.300M | SETPRM list on the controller (matches `@VERSION`) |
| Robot type | VP-6242G | SETPRM list (WINCAPS III shows `VP-6242 A`, model file `VP-6242G.x`) |
| Battery renewed | 2013.06 | SETPRM list |
| Mini pendant model | MP7/8E3P4 | Pendant label |
| Mini pendant part no. | 410100-1633, revision 10 (printed `410100-1633 10`) | Pendant label |
| Mini pendant codes | `28A0010B`, `11P 947` | Pendant label; probably lot / serial, meaning not confirmed |

The pendant label shows no software version. If DENSO needs it, read it from the pendant's
version screen.

### Controller facts (Test tab, 2026-12-02)

| Item | Value | Meaning |
|---|---|---|
| Firmware `@VERSION` | `3.300M 05/06/2011` | RC7M version 3.3. An RC7 command page shows `Move S` (free curve) from version 2.3. Whether the option is licensed is unknown. |
| Robot `@TYPE` | 262208 | Model code; not decoded yet. |
| `@SPEED`, `@ACCEL`, `@DECEL` | 100, 100, 100 | Internal speed and acceleration are at maximum. |
| `@EXTSPEED` | 10.0 | Set by the app. |
| **`@EXTACCEL`, `@EXTDECEL`** | **1.0, 1.0** | **External acceleration and deceleration were 1%.** See below. |
| `Robot_Execute slvGetMode` | **0** (answered) | RobSlave knows the b-CAP slave-mode commands; mode 0 presumably means slave mode is off. Streaming may be possible. |
| `@CURRENT_TOOL`, `@CURRENT_WORK` | 0, 0 | No tool or work frame on the controller; P poses are flange poses in the base frame. |
| Tasks on the controller | about 40 PAC programs | For example `HOME_POSITION`, `GRIPPER`, `ROB_SPEED`, `ROBSLAVE`. Custom programs run on this controller, and the app can already start one (RobSlave) with `Task_Start`. |
| Name lists, help, attributes | not implemented (`0x80004001`) | The controller does not describe itself over b-CAP, except the task list. |

### What RobSlave accepts

| Test | Result | Meaning |
|---|---|---|
| `Robot_Move` comp 2 with `@P P(...)` / `@0 P(...)` | works | Straight moves to Cartesian poses, with pass motion. |
| `Robot_Execute ClrSplinePoint` | `0x80004001` not implemented | The b-CAP server does not translate it. RobSlave itself has it (command 10007, see "RobSlave source" below). |
| `Robot_Move` comp 4 (guess for `Move S`) with path number `1` or text `"@0 1"` | `0x80070057` invalid argument | The b-CAP server does not translate it. RobSlave itself has `Move S` (command 1003). |
| `Robot_Move` comp 3 (guess for `Move C`), 7 pose formats: two-element arrays and single texts, with and without `@0`/`@P` | all `0x80070057` invalid argument | The b-CAP server does not translate it. **RobSlave itself has `Move C` (command 1002)**, reachable by writing its variables directly. |
| `ExtSpeed` with three values `[speed, accel, decel]` | works | Acceleration and deceleration can be set explicitly. |

### Measurements

| Run | External speed | Path | Time | Average |
|---|---|---|---|---|
| Move L chain, 8 moves on a 40 mm S-curve | 10% (accel 1%) | 54.3 mm | 2.98 s | 18.2 mm/s |
| Same, 2nd and 3rd runs | 10% (accel 1%) | 54.3–57.8 mm | 2.98–3.09 s | 18.2–18.7 mm/s |
| Single Move L back to start | 10% (accel 1%) | 40 mm | 1.43–1.55 s | about 26 mm/s |
| **Move L chain, 8 moves, same curve** (Claude, script) | 10%, accel 1% | 57.8 mm | 3.05 s | 19.0 mm/s |
| same | 10%, **accel 25%** | 57.8 mm | 0.81 s | 71.1 mm/s |
| same | 10%, **accel 50%** | 57.8 mm | 0.78 s | 74.0 mm/s |
| same | 10%, **accel 100%** | 57.8 mm | 0.77 s | 75.5 mm/s |
| Single Move L back to start, 40 mm | 10%, accel 25–100% | 40 mm | 0.56 s | about 71 mm/s |

### Biggest finding so far: acceleration, not the move type, made plotting slow

- **Confirmed rule:** `ExtSpeed` with only the speed value sets external acceleration and deceleration to speed² / 100. Measured: 10% → 1%, 25% → 6.25%, 50% → 25%. The app has always sent only the speed, so at the 10% test speed the arm accelerated at 1%.
- **Confirmed fix:** `ExtSpeed [10, 50, 50]` sets 50% acceleration and deceleration. Sending only the speed again resets them to speed² / 100.
- **Effect:** the same 8-move chain at the same 10% speed went from 3.05 s to 0.77 s, about four times faster. Already at 25% acceleration the arm is mostly limited by the speed, not by speeding up and slowing down: 25%, 50% and 100% give almost the same time.
- **What this means:** a large part of the "slow at corners and segment changes" problem goes away by setting acceleration explicitly, with no change of move type or architecture.
- **Done in the app (2026-12-02):** an **Acceleration** setting next to Speed (default 50%, 0 = Auto). Every move and run sends `ExtSpeed [speed, accel, accel]` and verifies `@EXTACCEL`/`@EXTDECEL` before moving. Saved as `ACCELERATION_PERCENT`.

### Speed evenness and accuracy of the Move L chain (pose sampled during motion)

Same 8-move S-curve, through the app's client code. Pose updates arrive every 15 ms. Time is from the first movement to arrival within 0.1 mm of the last point.

| Speed / accel | Time | Average | Pen speed, middle 60% (min / mean / max) | Max deviation from the planned lines |
|---|---|---|---|---|
| 10% / 50% | 0.84 s | 65 mm/s | 58 / 77 / 84 mm/s | 1.1 mm |
| 25% / 50% | 0.55 s | 95 mm/s | 59 / 121 / 162 mm/s | 2.2 mm |
| 25% / 100% | 0.44 s | 114 mm/s | 12 / 147 / 229 mm/s | 3.0 mm |
| 50% / 100% | 0.44 s | 113 mm/s | 61 / 148 / 201 mm/s | 2.9 mm |

- **Speed:** at 10% the pen speed is fairly even (dips to about 60 mm/s at blends, otherwise 70–85 mm/s). At 25–50% it varies a lot (60–230 mm/s): moves this short (about 7 mm) never reach a steady speed.
- **Accuracy:** pass motion (`@P`) starts the next move before the current one ends, which rounds every bend. On this coarse curve (bends of tens of degrees) the pen left the planned lines by 1–3 mm, more at higher speed and acceleration. The real plotter track has much smaller bends (0.2 mm tolerance), so the rounding there is smaller, but it grows with speed.
- **Speed above 25%** gave nothing on this curve: 50% with 100% acceleration took as long as 25%. Short moves are limited by acceleration, not by top speed.
- **Feedback timing:** `MotionComp` reports complete about 70 ms before the reported pose arrives, and the pose then creeps by hundredths of a millimetre for about a second. Timings based on `MotionComp` are slightly short.
- **Conclusion so far:** the Move L chain with explicit acceleration is a big, cheap improvement, but it cannot give a constant pen speed together with accurate corners. That still needs fewer, longer, smooth moves (free curve or arcs in our own controller program) or streaming.

### First real plot with the acceleration setting (user, 2026-12-02 14:09)

- Suunto logo, 247 moves, 100% speed, 50% acceleration, continuous mode. It stopped after about 13 s at line 2 of 8: **the self-collision guard rejected a move (link4 / link6 overlap at the target)**. The message only reached the status bar and the Plotter status line, so it looked like a freeze.
- **The guard's limit:** at this pose the model reports link4 / link6 overlap from J5 = −110° (the joint limit is ±120°). The logo needed about −106° and beyond. This is probably a false alarm from the padded convex link envelopes (link 5 sits between them), but that is not verified on the arm.
- **Where the time goes:** each move itself took 0.1–0.25 s, but after every full stop (pen down/up, corners over 40°) the app waited **0.5–0.7 s** before sending the next move. Two causes:
  - The worker re-runs the self-collision check for every move: 85 ms for a 5 mm move, 190 ms for 12 mm (measured offline with the app's model).
  - After `MotionComp` the run waits until the reported pose is on target and still between two polls, plus the ~70 ms feedback lag.
- **Fixes done (2026-12-02, not yet tested on the robot):**
  - The whole track is checked for self-collision once at Generate (every waypoint and 1° joint steps between them); problem lines show in red before plotting.
  - Plot moves of a checked track skip the per-move check (the first move from the live pose is still checked).
  - Plot moves advance as soon as `MotionComp` reports complete, without the pose-settle wait.
  - A plot stopped by a problem shows a red status and a warning dialog.
  - Tests log to a separate file, no longer into `app.log`.
- **User feedback after the acceleration change (before these fixes):** faster than before, but still a long wait in sharp corners, and arcs are not smooth. The log of that run: median **390 ms** between "motion complete" and the next move after each full stop.
- **Expected after the fixes:** the settle wait (≥ 100–250 ms) and the collision check (85–190 ms) disappear; about 50–100 ms of b-CAP reads before each move remain, on top of the physical stop.

### After fixes 1–5 (user, 2026-12-02)

- Plotting is much faster. Arcs are still drawn as line segments and are not smooth: RobSlave only takes straight and joint moves, so every curve is a chain of short `Move L` pieces. Faster sending cannot change that.

### b-CAP slave mode on the RC7 (documentation found so far)

Source: a third-party copy of DENSO's b-CAP sample documentation (shoheikobata.github.io, "b-cap slave move") and DENSO's `05_00_slvMove.py` sample (RC8). Not yet confirmed in the RC7 guide.

| Mode | Behaviour | RC7 |
|---|---|---|
| 0 (`0x0..`) | synchronous, 3 buffers, returns at once | not available on RC7 |
| 1 (`0x1..`) | asynchronous, 1 buffer, each pose overwrites the last | "RC7 asynchronous" |
| 2 (`0x2..`) | synchronous, waits for a free buffer | "RC7 synchronous", 1 buffer on RC7 |

- Commands: `slvChangeMode` (for example `0x101` = P poses, mode 1; `0x102` = J poses, mode 1; `0x000` = leave slave mode), `slvMove` with a pose every cycle (it returns the time and current pose), `slvGetMode`, `slvRecvFormat`. Only `slvGetMode`/`slvMove` work while in slave mode.
- Cycle: 8 ms on RC8; RC7 not documented. The sent poses must already respect speed and acceleration limits: the app plans the motion, not the controller.
- **Late pose (buffer empty):** mode 1 holds the current position without an error and stays in slave mode; mode 2 while moving raises error `0x84201482` (command generation delay) and leaves slave mode.
- Licence: a free licence is needed on RC8; RC7 not documented. RobSlave answering `slvGetMode` suggests the commands exist here.
- b-CAP round trips on this network are fast: about 1.4 ms per read in the speed tests, well inside an 8 ms cycle, but Windows and Python timing jitter is the risk.
- **Tested 2026-12-02 14:34 (Claude, step 1, arm still): not available.** `slvChangeMode 0x101` was refused with `0x80004005`. The controller raised **error 30718 "System extension is invalid"**, which stopped RobSlave (`@STATUS=1`) and switched the motors off. No motion. Slave mode is a controller extension (option) that is not enabled on this RC7. Recovery: acknowledge the error on the pendant, then Start RobSlave and Motors ON in the app.
- **Consequence:** slave mode needs the extension enabled first (DENSO: extension / function ID for b-CAP slave on this controller, possibly a licence). Until then the route to real arcs is our own PAC program.

### RobSlave source from the controller backup (2026-12-03)

The user's WINCAPS III backup (`Documents\Backup`, made 2026-12-03 09:21) contains the PAC sources, including `robslave.pac` (version `ROBSLAVE 1.300`), `robslave.h` and `userextension.pac`.

- **How b-CAP moves reach the arm:** the b-CAP server on the controller does not move the arm itself. It writes the target into `P2` and a command into `T0`. RobSlave polls `T0`, runs the PAC motion, clears `T0` and sets its state in `I0`. Read over b-CAP on 2026-12-03: `S0` = `ROBSLAVE 1.300`, `I1`/`I2` = the CRC codes from `robslave.h`, `T0` cleared, `P2` = the last target sent (our test start). The protocol matches the source exactly.
- **RobSlave supports far more than the b-CAP server translates:** `Move P/L/C/S` (1000–1003), with `EX`/`EXA` variants, `Speed`/`Accel`/`Decel` per command, `Tool`/`Work`, `Area`, `Drive`, `Rotate`, and in `userextension.pac` (10000+) spline points (`ClrSplinePoint`/`SetSplinePoint`), `Approach`/`Depart`, `Draw`, servo data and more. `Robot_Move` comp 3/4 and `ClrSplinePoint` were refused by the server's translation, not by RobSlave.
- **Command layout in `T0`** (T variable = X, Y, Z, Ox, Oy, Oz, Ax, Ay, Az, fig):
  - X = command, Y = pose type (0 = P), Z = path for single-pose moves (0 = `@0`, −1 = `@P` pass, −2 = `@E`, n = `@n`).
  - `Move C` (1002): via pose `P[Ox]`, end path `Oz`, end pose `P[Ax]`.
  - Ay = completion: 0 = RobSlave waits until the motion ends, otherwise it returns at once (like `NEXT`).
  - Az = speed for this move (0 = keep the current one).
  - State `I0`: 1 = doing, 2 = done, 3 = value in `T1`, −1 = error.
- **Move C directly:** the app writes the via point to `P2`, the end point to `P3`, then `T0` = `(1002, 0, 0, 2, 0, path, 3, 1, 0, -1)`, and waits until `T0` is cleared and `I0` is not 1. RobSlave holds one move behind the running one, as with Move L, so arcs and lines chain with pass motion on the controller. This needs **no WINCAPS change and no new PAC program**, if it works.
- **Move S directly** (later): spline points with command 10008 (`SetSplinePoint`, needs the free-curve function), then 1003. Unverified; the free-curve option may not be enabled.
- **Variables in use:** RobSlave reserves `I0`–`I2`, `F0`–`F1`, `S0`, `T0`, `T1`, `T6`–`T9`, `P2`–`P5` (also `J`/`T`/`V` 2–5). The site's own programs (`var_tab.h` and all `.pac` files) name `P1`–`P91`, `I0`–`I53` and `F1`–`F80`; `P100` and above are not named anywhere in the sources, **but they do not exist on this controller**: `P100` gives `0x80070057` invalid argument (2026-12-03). Use RobSlave's own `P2`–`P5` / `J2`–`J5` as scratch variables. Note: the site's programs also use `I0`–`I4`, `S0` and `F1`, which RobSlave overwrites; that only matters if both run at the same time.
- **Feedback is not the real pen track (user, 2026-12-08):** the UI's actual track and the plot recordings come from 20 Hz polling (about 70 ms apart, with gaps), so points are missing and it doesn't look like the real drawing. Judge accuracy from the ink on paper or from the probe's fast feedback (about 2 ms reads), never from the app's track. See RobotTest.md, "Recording and tools".
- **Robot findings 2026-12-08 (probe, RobotTest T10, T11, T13):**
  - Numeric pass `@n` works through Robot_Move: the blend starts n mm before the corner, closest approach about 0.354 × n (`@2` 0.78 mm, `@5` 1.85 mm, `@10` 3.62 mm). `@P` rounds a 90° corner by about 5.4 mm at 10% (like `@15`); `@E` stops exactly. A corner rounding limit is possible.
  - No speed option inside a move (`S=`, `SPEED=` in pose or option text): refused with `0x80070057`.
  - High path accuracy (10086 / 10087) is accepted with no error; at 25% it cut the `@P` corner rounding from 5.79 to 5.31 mm. Effect on curves not measured yet.
  - The probe's timestamps used `time.monotonic` (15.6 ms ticks on Windows); now `time.perf_counter`.
- **High path accuracy (backup, 2026-12-08):** RobSlave command 10086 takes no arguments and runs `LETENV 6,307,63` (vertical robot); 10087 resets it with `LETENV 6,307,0`. Tried with the probe on 2026-12-08 (see above).
- **High path accuracy in the app (2026-12-10):** a *High path accuracy* checkbox in the Motion box (saved as `HIGH_PATH_ACCURACY`, off by default). Before a move or run, with the arm still, the app sends 10086 or 10087 when the mode differs from what it sent on this connection (the controller keeps the mode but it can't be read back, so it is sent once after each connect). A refusal stops the move before anything moves. Applies to plots too. Not measured yet: effect on curves and plot time; the time estimate ignores it.
- **Backup format:** WINCAPS III project version 3.50, robot type `VP-6242 A` (ID 262208), controller at `192.168.1.101`, WINCAPS port 4112. The extension list (`@DAT_OPTION`, `@LST_PACOPTION`) is binary and not decoded.

## Next steps (2026-12-03)

0. ~~Move C through RobSlave's variables~~: **works** (test below). The PAC-program route below is not needed for arcs.
1. **Done in the app (2026-12-03, mock-tested, not yet run on the robot):** *Draw curves as arcs (Move C)* in the Plotter (default on, `PLOTTER_ARCS`).
   - Each drawing line is fitted greedily with lines and circular arcs, every drawing point within the line tolerance; arcs are at most 180°, at least 0.5 mm radius, and may not bulge over sparse straight sides. Test shapes: a circle becomes 2 arcs (was 32 pieces), a Bézier S 5 arcs (was 15 pieces).
   - Arc waypoints are solved like all others; the waypoint at mid sweep is the via point. Arc moves send joint poses (`J2` via, `J3` end, pose type 2), so no new coordinate conversion is involved.
   - Sending works like a queued Robot_Move: wait while `T0` holds a command, write, wait until RobSlave has taken it, check `I0`. Stop withdraws an arc RobSlave has not taken yet.
   - Continuous mode blends between arcs and lines by the angle of their tangents.
   - With the self-collision guard on, arcs run only in a track checked at Generate.
2. ~~Plot a real drawing with arcs~~: done 2026-12-03, see "Suunto logo with arcs" below.
3. ~~Start-pose problem~~: **fixed, then replaced (2026-12-03, offline-tested, not yet run on the robot):** Generate no longer uses the arm's current pose at all. It compares pen angles about the pen's own axis (`pen_orientation`: 0° has the next tool axis along robot X): every 30° first, then the 15° neighbours of angles that work, each from a fixed start posture (J1 towards the first waypoint, J2 45°, J3 90°, J5 ±60°). Each is screened on the move targets plus every 8th waypoint and scored by wrist travel (J4 + J5 + J6); the best is solved in full and collision-checked, then the next best if it fails. The summary shows the chosen angle and its wrist travel. Logo at the current placement: only 195–285° can reach the far end (y ≈ 260–280 mm, J3 near its 19° limit); 240° is chosen (wrist travel 749°); about 30 s of CPU time against 18 s for the old single solve (the collision check comes on top in both).
4. **Next:** plot the logo with free curves on the robot at 10% and compare the real time with the estimate (offline: 61 moves instead of 121: 27 free curves, 33 lines, the rest pen down/up and travel; it stops only at sharp corners, pen down/up and travel; estimate 42.2 s). Also check drawing 20% / travel 100% (speed shares through RobSlave). Later: `SetHighPathAccuracy` and higher speeds, with fewer points per curve so defining keeps up.
5. **Plotter settings redesigned (2026-12-03, offline-tested, not yet run on the robot):**
   - Plot speeds of their own: *Drawing speed* (lines, arcs, pen down) and *Travel speed* (pen up), plus *Acceleration* for plots only. The main window's Speed limit and Acceleration no longer apply to plots; the main acceleration is restored when the plot ends.
   - How: `ExtSpeed` = the faster speed, set once per run. When the two differ, each line and arc move goes through RobSlave's variables (`Move L` 1001 or `Move C` 1002) with `T0` Az = its share of that speed. RobSlave's source (`*SetSpeed` / `*RestoreSpeed`): a positive Az sets `SPEED` for that move and restores the previous `SPEED` right after issuing it (Az 0 keeps it). Equal speeds keep the proven `Robot_Move` path for lines.
   - **To check on the robot:** (a) whether a move issued with `NEXT` keeps its own `SPEED` after RobSlave restores the old one before the move runs; (b) pass motion between RobSlave `Move L` moves; (c) measured pen speed at, for example, drawing 20% and travel 100%.
   - Removed from the main view: Simulation speed (preview only, now fixed 100 mm/s). Moved to *Advanced settings*: paper Z, pen axis, tilt X/Y, corner angle, arcs and continuous (both on by default; continuous was off by default before).
   - Move S (free curve) **works** through RobSlave's variables (test below): about as accurate as Move C, not more.
6. **Free curves in the Plotter (2026-12-03, mock-tested, not yet run on the robot):** *Curves* in Advanced settings, default **Free curves (Move S)** (`PLOTTER_CURVES` = `spline`; `arc` and `line` remain).
   - The track is built as straight pieces within the Accuracy (waypoints 2 mm apart). Consecutive line moves whose bends are at most the corner angle (40°) become one free curve through every waypoint from the previous target to the end; sharp corners, pen down and pen up end it. A single straight side between two sharp corners stays a line. Curves over 200 points are split evenly and flow into each other.
   - Sending: J points through `J4`, curves 1–3 in rotation. After each move is sent, the window asks the worker to define the next free curve (at most one ahead), so it is ready when the arm gets there. A curve must start where the arm is and end at the move target; a closed curve (ending on its start) is allowed, other zero-length moves are still refused.
   - With the self-collision guard on, free curves run only in a track checked at Generate (like arcs).
   - **Corners from the drawing, not the simplified track:** grouping moves of the simplified track made tight curves look like corners (a 2 mm radius simplified to 0.2 mm becomes chords meeting at about 50°): 63 stops on the logo. Now corners are found on the drawing: a turn over the corner angle within 1 mm on either side, counted once at its sharpest vertex. Free-curve tracks have move targets only at those corners, pen down and pen up. Logo: 29 corners, 61 moves (27 free curves of 6–100 points, 33 lines), 60 full stops.
8. **How closely the track follows the SVG (Claude, 2026-12-03, offline, the logo at 300%):** libraries only read the file (`svgelements` for SVG, `ezdxf` for DXF) and turn curves into points; corners, simplifying, arcs and free curves are the app's own code. Distance from a 0.015 mm reference sampling of the same SVG paths:

   | Stage | Median | 95% | Max |
   |---|---|---|---|
   | File reading (curves sampled every 0.5 mm of drawing = 1.5 mm on paper) | 0.003 mm | 0.010 mm | 0.036 mm |
   | Track, Accuracy 0.2 mm (default) | 0.028 mm | 0.155 mm | 0.203 mm |
   | Smooth curve through the waypoints, Accuracy 0.2 mm | 0.022 mm | 0.156 mm | 0.220 mm |
   | Track, Accuracy 0.05 mm | 0.006 mm | 0.037 mm | 0.054 mm |
   | Smooth curve through the waypoints, Accuracy 0.05 mm | 0.004 mm | 0.037 mm | 0.133 mm |

   - The smooth curve is a cubic spline through the waypoints, a stand-in: DENSO does not document its free-curve maths. Not measured on the robot yet.
   - For comparison, the robot's own following error at 10%: 0.3–0.7 mm on a 10 mm circle, median 0.08 mm and 95% 0.47 mm on the logo with arcs. So the software adds at most about 0.2 mm at the default Accuracy, less than the robot itself.

9. **Exact free-curve tracks (2026-12-03, offline-tested, not yet run on the robot):** the reader keeps each line's segments (`Drawing.paths`: lines, circular arcs, other curves sampled every 0.02 mm of drawing; DXF ARC/CIRCLE read as arcs, other DXF curves through ezdxf paths). Free-curve tracks are built from them:
   - Corners: where two segments meet at more than the corner angle (exact). Logo: 33 full stops instead of 60 with the 1 mm search (that search took tight smooth bends for corners).
   - Single straight line → Move L; single circular arc → Move C (≤ 170° each); everything else → one Move S through points on the curves: at least every 2 mm and every 10° of turn, gaps graded so neighbours differ at most 3× (without grading the curve overshot by up to 0.08 mm where a straight part met a tight bend).
   - Logo vs the SVG (cubic spline through the points as a stand-in for the controller's curve): median 0.002 mm, 95% 0.004 mm, max 0.03 mm (at a 27° corner under the 40° corner angle, which a smooth curve rounds). Before (simplified track, Accuracy 0.2 mm): 95% 0.16 mm, max 0.22 mm.
   - Logo: 38 moves (11 free curves of 68–199 points, 1,515 points in all, 26 lines); estimate 35.9 s at 10%, 18.7 s at 100%.
   - To check on the robot: plot a known Bézier and compare the pen path with the SVG, to see how DENSO's free curve bends between points.

7. **Simulation with the robot's timing (2026-12-03):** `plotter/timing.py` turns the robot moves into a timeline (trapezoidal speed per move, cruise at the drawing or travel speed, a pause after every full stop, half speed through blended joins, waits for free curves not yet defined). Simulate plays it in real time and the Plotter shows the estimated plot time.
   - Calibration from the user's and Claude's logo plots with arcs at 50% acceleration (same track): cruise 8 mm/s per % of speed (80 mm/s at 10%, measured); acceleration 50 mm/s² per % of the acceleration setting (fitted: 2,540 mm/s² at 50%; a fit with acceleration growing with speed was worse); pause after a full stop 0.14 s (fitted; the 10% run's per-stop cost was also 0.145 s). Model vs measured: 40.0 s vs 40.0 s at 10%, 22.3 s vs 22.0 s at 100%.
   - Model estimates for the logo with free curves: 42.2 s at 10% (arcs: 40.0 s; more full stops, since every sharp corner stops) and 22.8 s at 100%. To be checked on the robot.
8. **Faster pen changes and fewer curve points (2026-12-03, simulation only, not yet on the robot):**
   - User report: at 100% / 100% / 100% acceleration with free curves, a 1–2 s stop at the start of each letter; none at 10%. Cause: defining curve points (about 10 ms each) took longer than drawing the previous letter; the logo had 1,511 points (about 16 s of defining in a 16.5 s plot).
   - Free-curve points now start at most 40 mm and 45° apart (gaps still graded) and are added only where a cubic spline through them leaves the drawing by more than 0.05 mm. Logo: 562 points, error max 0.048 mm (was 0.032 mm). Model at 100%: 7.7 s with waits of 0.2, 0.2 and 0.5 s (was 16.5 s with six waits up to 2.9 s).
   - Pen changes: lift and travel pass through in the air (`@P`); the pen stops 1 mm above the paper and goes straight down. At the approach, the landing and the end of a line the next move is sent ahead (still `@0`), so the arm does not wait for the app. Sharp corners on the paper still wait, since a queued `@0` free curve rounded its join by 0.33 mm.
   - To check on the robot: whether a queued `@0` Move L stops exactly, and whether MotionComp briefly reports complete between a stop and the queued move.
   - 3D view: drawing moves coloured by command (L yellow, C pink, S blue, each alternating bright and light from move to move), pen down/up, on-paper full stops (white) and moves that change without stopping (grey dots) marked; a draggable splitter between the 3D view and the panel.
10. **Show search in 3D (2026-12-04, offline-tested):** an option next to Generate track (`PLOTTER_SHOW_SEARCH`) plays the pen-angle search in the 3D view: each angle's start pose on the target robot, the solved waypoints as a turquoise line, the first unreachable waypoint in red, and a list of quick checks (✓ wrist travel / ✗) and full solves under the status. Logo: 28 quick checks (about 9,700 move targets), 10 start postures skipped (first waypoint out of reach, or the same posture as the other wrist seed), 1 full solve of 1,170 waypoints; the pauses add about 1 minute.
11. **Actual pen track and top view (2026-12-04, mock-tested, not yet on the robot):** during a plot every feedback sample (polling, about 20 Hz) is turned into the pen tip position and drawn as an orange line in the 3D view and in a separate *Top view* window (drawing, planned moves, actual track; camera straight down, robot X up). Next on the robot: plot the logo at 10% and 100% and compare the actual track with the plan, to see corner cutting and lag at speed. The Plotter's *Paper Z* row moves the pen in Live mode, so the paper height can be found by lowering the pen onto it.
13. **Plot stopped at line 2/8 (2026-12-04 11:38, user, Suunto logo, Free curves):** "Target is already at the current position". The app's own check, not the controller: the 131-point free curve had two pass points 0.039 mm apart (a drawing segment ended just after a chosen point), under 0.01° in every joint, and the check of each pass point against the one before refused the curve. Fixed: curve points are at least 0.05 mm apart, and pass points less than 0.02° (every joint) from the one before are dropped; the message now names the curve point. To check: re-plot the logo.
14. **Plot stopped at the pen-up after line 6/8 (2026-12-04 11:47, user, logo at 10%):** "Controller stayed busy for 3 s". The travel move from line 6 to line 7 (J1 −18.5° → 36.8°) took longer than 3 s at 10%, and the next move, sent ahead, gave up waiting for RobSlave after 3 s. Earlier travel moves took 2.3–3.0 s, just under the limit. Fixed: while a command waits (queued moves and free-curve definitions), the app asks MotionComp every 0.1 s; while the arm is still moving it keeps waiting, and the 3 s limit counts only after the arm has stopped. Stop still cancels at once. To check: re-plot the logo at 10%.
15. **Plot stopped at line 2/32 (2026-12-10 12:24, user, frog laser-cutter SVG at 5%, Free curves):** "Continuous move to line 2/32 was rejected"; the log says "Move withdrawn before RobSlave took it". The app wrote the Move S for curve 1 into `T0` while curve 2 ran and the long curve 3 (87 points) waited behind it. RobSlave takes a new command only when its waiting pass move has started, so the command stayed in `T0`. Fix 14 covered the wait *before* writing but not the wait for RobSlave to take a written command: that wait still had a fixed 3 s limit, and the app withdrew the command after 3 s. Fixed: that wait also keeps going while MotionComp says the arm is moving, and the 3 s limit counts only after the arm has stopped. Stop still withdraws at once. To check: re-plot the frog at 5%.
16. **Plot hung at line 2/32 without a message (2026-12-10 12:32, user, frog at 5%, with fix 15):** the pendant showed error **0x685B** (meaning not recorded yet; the same group as 0x685A "Free curve pass point overflow"). The arm stopped at the end of free curve 2; the Move S for curve 3 was written to `T0` and RobSlave, halted by the error, never took it. MotionComp kept answering "moving", so with fix 15 the app waited without a limit. The worker thread was blocked: no poll reported the error, and Stop (12:34, pressed ten times) never reached the controller; the app had to be closed. Fixed: every wait for RobSlave (queued moves, free-curve definitions, written moves) also reads RobSlave's `@STATUS` every 0.1 s and stops the run with "RobSlave stopped, probably on a controller error; check the pendant"; after a withdraw that does not clear `T0`, the wait ends after 2 s. Open: what 0x685B means and which command caused it (curve 3 was defined with 45 points while curve 2's pass move was running).
17. **Frog plot complete at 6% (2026-12-10 12:44–12:47, user):** 346 moves, the run that stopped in findings 15 and 16; fixes 15 and 16 held on the robot.
18. **Logo plot stopped, pendant error 607D (2026-12-10 12:53, user, Suunto logo at 50% = 400 mm/s, scale 2×, pen angle 195°):** the app showed "controller feedback lost": the next status read's MotionComp was refused with HRESULT 0x80004005 (E_FAIL), which the app does not tell apart from a lost connection. The arm stopped about 0.4 s into a closed free curve (Move S, start = end), pen on the paper, moving about 140 mm/s; every joint was inside the app's limits (J4 77–109°, J5 89–94°, J6 172–198°). This pen angle gives a new wrist posture (J4 ≈ +100°, J6 ≈ 180°); the logo at 50% completed at 12:14 with J4 ≈ −88°. Before it (12:51) a manual linear move at 10% across a wrist change (J4 −88° → +83°, J6 → 178°) also stopped RobSlave (@STATUS=1). Fixed (message only): a status read refused with an error code now stops the run with "controller error (HRESULT …); check the pendant", and a stopped RobSlave says so; "controller feedback lost" is left for timeouts and lost connections. Open: the meaning of 607D (pendant text), and whether the free curve, the speed or the posture causes it.
19. **Plot stopped at line 4/4 by the app, not the robot (2026-12-10 13:22, user, TestVectorImage_v1.dxf at 5%):** "The self-collision guard checks arc and free-curve moves only as part of a track checked in advance". The same toolpath had plotted twice at 13:15–13:17. The toolpath was generated with the guard off, so it was never collision-checked; with the guard on at Plot, line moves were checked one by one and the first free curve was refused after part of the drawing. Most likely the guard was turned on in between (not logged then; can't be confirmed). Fixed: turning the guard on drops a toolpath that was not checked ("generate the toolpath again to check it"), and guard changes are logged.
20. **Pen lifted along a straight line although Blend moves was on (2026-12-10, user, TestVectorImage_v1.dxf):** the file keeps one closed outline as four LWPOLYLINEs meeting end to end (gaps 0.000 mm); three of them are pieces of one straight line. Each entity was its own line, and every line starts with pen down and ends with pen up; Blend moves only blends joins inside a line. Fixed: when a drawing is read, lines whose ends meet within 0.01 mm are joined into one line (turned round where needed), for SVG and DXF alike; the test file is now 1 line with no stop inside it. The frog (32 lines) and the logo (8) are unchanged. To check: re-plot the test file.
21. **Pen went below the paper on Move to start position (user, several times; modelled 2026-12-10):** the move to the start was one joint move (PTP) from wherever the arm was. Joints turn at a steady rate, so the pen tip follows a curve that can sag below both ends: in the 13:22 case the model puts the tip 1.2 mm below the paper. Fix (`plotter/start_path.py`): the pen first rises straight up along the paper normal (Move L, orientation kept), crosses with a joint move between two poses at the same height, then comes straight down onto the start pose. The crossing is sampled with the robot model and raised in 10 mm steps (up to 150 mm, or the arm's own height if higher) until the pen stays above the safe height. Used for Move to start position, the move to the start at the beginning of a plot, and Return to start. In the 13:22 case: lift to 20 mm, crossing lowest point 16.1 mm, down to 10 mm. Offline-tested, not yet on the robot. The simulation does not include these moves.
22. **Feedback rate up to 50 Hz (2026-12-10, not yet on the robot):** the feedback rate was capped at 20 Hz in the UI field and in the worker; recordings at 20 Hz showed samples about 70 ms apart (about 14 Hz), with b-CAP reads at about 1.4 ms each. The cap is now 50 Hz (`MAX_POLL_HZ`). To test: set 50 Hz, plot, and read the real sample spacing in the recording (`plot_report`); if it stays near 70 ms, the limit is the worker thread, not the timer.
23. **Worker no longer blocks feedback and Stop (2026-12-10, mock-tested, not yet on the robot):** free-curve definition and queued sends ran on the worker thread without polls, and Stop (queued behind them) waited for the loop to end; this probably explains the ~70 ms sample gaps in finding 22. Now the definition loop checks Stop between points (the GUI's Stop sets the client's stop flag at once, from its own thread) and emits a feedback snapshot between points and during busy-retries of a queued send, at the feedback rate. Not changed: the waits for RobSlave to take a command already written to `T0` (`_send_arc`, `_rbs_run`) still do no polls, because the existing design keeps status reads away from a pending `T0` command; if the recordings still show gaps there, test on the robot whether polls are safe in that wait. The feedback poll also reads RobSlave `@STATUS`, `@MODE`, `@AUTO_ENABLE` and `@PROTECTIVE_STOP` at most every 0.25 s (motors, pose, joints and MotionComp every poll); commands still read everything fresh. A lost prerequisite during motion is therefore seen up to 0.25 s later. After a b-CAP timeout, disconnect now closes the socket without releasing handles one by one (it waited the full timeout per handle). To check: plot at 50 Hz and read the sample spacing (`plot_report`); watch for a lost-prerequisite stop timing.
    - **MotionComp race (unverified):** whether MotionComp briefly reports complete between a move that ended and a queued one that has not started is still open (same question as in the Queue the stopping moves item); nothing in the logs shows it. Probe it with 1 ms MotionComp reads across a queued `@0` move.
12. **Speed at move joins: when the pen slows down or stops (reference, 2026-12-04):**

    | Join | What happens | Source |
    |---|---|---|
    | Inside one free curve (Move S) | No slow-down: one smooth move through all its points. | Measured (S-curve test). |
    | Move S → Move S (queued) | Slows to about half (75 → 37–40 mm/s at 10%), passes 0.33 mm from the joint point; no stop. | Measured. |
    | Move C → Move C (`@P`) | No slow-down (73–82 mm/s through the joint at 10%). | Measured (circle as two arcs). |
    | Move L → Move L (`@P`) | Slows at every blend (58–84 mm/s at 10%; very uneven at 25–50%). | Measured (Move L chain). |
    | Move S ↔ Move L | In Free curves mode they only meet at a sharp corner: full stop. | From how the toolpath is built. |
    | Sharp corner (over the corner stop angle), pen down, pen up | Full stop to zero, then about 0.14 s before the next move. | Measured (timing calibration). |

    - Acceleration sets how fast the pen gets to zero and back at full stops, and the slow-down and speed-up around the S → S and L → L dips. It has no effect inside a free curve or at C → C joins. How deep the dips are at other acceleration values is not measured.
    - In Free curves mode S → S joins only appear when a smooth stretch needs more than 200 points and is split; the Suunto logo has none.
    - The time model (`plotter/timing.py`, `BLEND_SPEED_FACTOR` 0.5) uses half speed at every blended join: right for S → S, pessimistic for C → C.
    - To measure: the dip depth at S → S and L → L joins at 10%, 50% and 100% acceleration; whether a blended L → S or S → L join (not used today) dips.

### User's arc plots at 100% (2026-12-03, from `app.log`): the slow run was CPU load, not the wrist pose

| Run | Moves | Time | Full stops | Median gap between sends | Wrist range (J4 / J5) | Wrist travel J4 / J5 / J6 |
|---|---|---|---|---|---|---|
| 2026-12-02 14:25, straight pieces | 281 | 33.8 s | 139 | 0.09 s | −4…60° / −103…−68° | 278° / 301° / – |
| 10:05, arcs | 121 (54 arcs) | 22.4 s | 75 | 0.15 s | 39…94° / −92…−70° | 240° / 173° / 310° |
| 10:07, arcs | 122 | 21.6 s | 78 | 0.14 s | same as 10:05 | same |
| 10:37, arcs | 121 (54 arcs) | 33.4 s | 85 | 0.24 s | −42…23° / −105…−70° | 291° / 326° / 136° |
| 13:11, arcs (after the user's question) | 121 | 22.9 s | – | – | −26…38° / −100…−58° | 308° / 327° / 120° |

- First explanation (wrist pose, J5 travel 321° vs 170°) was **wrong**: the 13:11 run has the same wrist configuration and travel as the slow 10:37 run and was as fast as 10:05. Total wrist travel J4 + J5 + J6 is about the same in all arc runs (723–755°): J5 and J6 trade off.
- More likely cause: at 08:35:49–08:38:40 UTC (10:35–10:38 local) Claude ran a CPU-heavy solver timing script on the same PC, overlapping the 10:37 plot (10:37:04–10:37:39). The app's move sending was slower (median gap 0.24 s vs 0.15 s). The other runs did not overlap heavy jobs. Not proven, but it fits every run.
- Practical: avoid heavy jobs on the PC while plotting (including Generate in another app window). Wrist travel at this placement does not measurably change the plot time; Generate still picks the least wrist travel, mainly so the result does not depend on the arm's pose.

### Suunto logo with arcs (Claude, 2026-12-03 10:18–10:21, through the app's own window code)

Logo at 3× (337 × 108 mm), 8 lines, line tolerance 0.2 mm, continuous motion, 10% speed, 50% acceleration, self-collision guard on. Track: **121 moves, 54 of them arcs**, 1.72 m drawn + 0.69 m pen-up.

| Run | Time | Pen speed at paper level (median, 10–90%) | Distance from the track (median / 95% / max) | Stops > 0.15 s |
|---|---|---|---|---|
| 5 mm above the paper (Z 114.2) | 38.9 s | 66 mm/s, 10–101 | 0.07 / 0.40 / 1.3 mm | none |
| **On paper (Z 109.2)** | **40.3 s** | 65 mm/s, 7–96 | 0.08 / 0.47 / 1.0 mm | none while drawing |

- Measured from the app's pose feedback (one pose per 65 ms, so short pauses and the worst deviation are approximate). The pen-tip offset was fitted to the track (50 mm below the flange, 10 mm to the side).
- No errors, no rejected moves; every arc was taken by RobSlave.
- For comparison, yesterday's logo plot (100% speed, straight pieces, before fixes 1–5) stopped for 0.5–0.7 s after every full stop.
- **Start-pose problem found:** the track keeps one pen orientation, taken from the arm's live pose. From the live pose this morning (wrist J4 91°, J6 −21°) the far corner of the logo (X 375, Y 70) was **not reachable**; from the circle-test pose (J4 56°, J6 −9°) the whole logo was. The runs above were solved from the circle-test pose; the first joint move (up to 37°) brought the wrist there, with the pen tip at least 139 mm high on the way (checked in the model before sending).

### Move S free curve through RobSlave's variables (Claude, 2026-12-03 14:01–14:02, user asked for the test)

- Spot: flange at X 282.6, Y 240.1, Z 192.1 (where the arm was; pen tip about 33 mm above the paper). 10 mm radius circle toward the base (centre 10 mm in −X), starting and ending at that pose, 50% acceleration. Scripts: `robot_moves.py`, `robot_moves_speed.py` and `robot_movec_here.py` in Claude's scratchpad.
- Commands, from `userextension.pac` / `robslave.pac`: `ClrSplinePoint` `T0` = [10007, curve no, 0 …, −1]; `SetSplinePoint` [10008, curve no, pose type (0 = P), P index, 0 …, −1], one call per point, appending; `Move S` [1003, 0, path (0 = @0), curve no, 0, 0, 0, completion (1 = NEXT), speed, −1]. The pose is copied when `SetSplinePoint` runs, so `P2` is reused for every point. All were taken with `I0` = 2. 9 points (every 45°, first = last = start).
- `P100` does not exist (invalid argument); the first try stopped there before anything moved.

| Same circle, same spot | Speed | Time for 62.8 mm | Radial error max / mean | Speed along the curve | Missed the far point by |
|---|---|---|---|---|---|
| Move S, 9 points | 10% | 0.95 s | 0.70 / 0.34 mm | 71–83 mm/s | 0.56 mm |
| Move C, 2 arcs | 10% | 0.96 s | 0.58 / 0.29 mm | 41–93 mm/s (dip at the arc joint) | 0.57 mm |
| Move S, 9 points | 50% | 0.55 s | 5.39 / 0.54 mm | up to 251 mm/s | 4.75 mm |
| Move C, 2 arcs | 50% | 0.55 s | 5.07 / 0.54 mm | up to 220 mm/s | 4.87 mm |

- **Move S works and behaves like Move C:** the same time, the same steady inward offset at 10% (servo lag), and the same shrinking at 50% (the pen ran about 5 mm inside a 10 mm radius at 200–250 mm/s). Here Move C at 50% cut 5 mm, against 2.5 mm at the earlier spot (X 326, Y 97): the arm pose matters at speed.
- Move S has no speed dip at the joint (one curve), Move C dips at the arc joint at 10%.
- **What Move S could add:** one command per smooth stretch of a line through points, without fitting arcs; curvature-continuous. Corners must still split the curve. **What it does not add:** accuracy at speed; tight curves at high speed shrink either way. Open: maximum points per curve and number of curves (not checked), how evenly it follows a long irregular curve, and whether a curve can start with pass motion from the previous move.

### Move S probes for the plotter (Claude, 2026-12-03 14:09–14:12, user approved)

Same spot and circle as above, 10% speed, 50% acceleration. Script: `robot_moves_probe.py` / `robot_moves_probe3.py` in Claude's scratchpad.

- **Joint (J) spline points work:** `SetSplinePoint` [10008, curve, 2 (J), 2 (`J2`), …] with poses solved by the app's own arm model. 9-point circle: 0.96 s, radial error 0.70 mm max, 0.45 mm mean, as with P points.
- **At most 200 points per curve.** Point 201 raised controller error **26714 (0x685A) "Free curve pass point overflow"**: RobSlave stopped and the motors went off (the arm was still; it only stores points). The user cleared it on the pendant; the app restarted RobSlave and the motors. Defining points takes **7.5–10.6 ms each** (200 points ≈ 1.5–2 s).
- **The next curve can be defined while one runs:** curve 2 (51 points) was cleared and defined during curve 1's motion (RobSlave takes commands while a `Move S` issued with NEXT runs), and `Move S` 2 was queued behind it.
- **Queued Move S curves join without stopping, even with `@0`:** between curve 1 and curve 2 the pen slowed to about 37–40 mm/s (from 75) and passed 0.33 mm from the joint point, then carried on. Radial error over both laps 0.71 mm max, 0.49 mm mean. So a stop at a sharp corner needs the app to wait for the motion to end before sending the next curve; a queued curve rounds the joint a little.
- **Curve numbers 1, 2 and 3 exist** (`ClrSplinePoint` 3 accepted). Higher numbers were not tried: an invalid one would likely raise a controller error.
- Controller left with motors ON, RobSlave running, external speed 100%, acceleration 50%, arm at its start.

### Move C through RobSlave's variables: circle test (Claude, 2026-12-03 09:30, user approved)

- 10 mm-radius circle as two half arcs (`Move C` with `@P` pass, then `Move C` with `@0` back to the start), at X 326.4, Y 96.8, Z 189.2 (where the arm was; the user chose this spot and height). 10% speed, 50% acceleration. Script: `robot_movec.py` in Claude's scratchpad.
- **RobSlave took both arcs** (`I0` = 2). The first was taken in 5 ms; the second waited 0.37 s in RobSlave until there was room behind the first, as with Move L.
- **Constant speed:** 73–82 mm/s along the whole circle, **with no dip at the joint between the two arcs**. The only slow parts are the start and the stop. 62.8 mm in 0.96 s.
- **Shape:** smooth. The measured path runs 0.3–0.5 mm inside the true circle (max 0.54 mm, mean 0.29 mm), evenly all round, and passed the arc joint 0.47 mm off. Z stayed within 0.09 mm. A steady inward offset like this is typical servo following lag on a tight curve (75 mm/s on a 10 mm radius); it should shrink at larger radii or lower speed (not measured yet).
- Back at the start within 0.003 mm.
- **Compared with the Move L chain** at the same 10% / 50%: speed 58–84 mm/s with dips at every blend, and 1.1 mm corner rounding on the S-curve. Arcs are both more even and more accurate.
- User: the drawn circle looked OK on paper.

### Arc accuracy against speed (Claude, 2026-12-03 09:34, same spot, 50% acceleration)

Two half arcs per circle as above. "Inward" = how far the measured pen path runs inside the true circle.

| Radius | Speed | Lap time | Steady inward error | Worst inward error | Height error |
|---|---|---|---|---|---|
| 10 mm | 10% | 0.96 s | 0.3–0.5 mm | 0.54 mm | 0.09 mm |
| 10 mm | 25% | 0.53 s | 1.95 mm | 2.4 mm | 0.12 mm |
| 10 mm | 50% | 0.48 s | 2.5 mm | 4.7 mm | 0.13 mm |
| 20 mm | 10% | 1.74 s | 0.24 mm | 0.32 mm | 0.09 mm |
| 20 mm | 25% | 0.86 s | 1.35 mm | 1.7 mm | 0.12 mm |
| 20 mm | 50% | 0.60 s | 3.6 mm | 5.0 mm | 0.20 mm |

- **10% is the accurate setting:** about 80 mm/s with under 0.5 mm error. At 25% and above the arm cuts inside curves by millimetres (servo lag; the same effect rounded the Move L corners by 2–3 mm at 25–50%).
- Speed above 25% hardly shortens the lap on circles this small: acceleration limits it.
- A joint variable (`J2`) holds 6 values on this controller.
- **To try later:** `SetHighPathAccuracy` (RobSlave extension command 10086, `userextension.pac`), DENSO's high-path-accuracy mode, which should reduce the inward error at higher speed. May need its own option.

## Earlier next steps (2026-12-02)

1. ~~Test the fixes on the robot~~: done, much faster; arcs still segmented.
2. **Slave mode: blocked** (error 30718, extension not enabled; see above). Ask DENSO what enabling the b-CAP slave extension on this RC7M takes. If it gets enabled, continue with the steps below.
   **Meanwhile the main route is our own PAC plotter program** (WINCAPS III): `Move C` arcs are standard PAC (no extension expected) and run back to back on the controller with pass motion, so arcs are true arcs instead of line pieces. The app fits arcs and lines to the drawing, writes them into global variables, and starts the program like RobSlave. Check in WINCAPS III or the pendant's extension list which extensions are enabled (free curve `Move S`, b-CAP slave).

   Original slave-mode steps (on hold):
   - a. Enter mode 1 (`0x101`) with the arm still and send its own current pose for 2 s (no motion). Shows whether the licence and mode exist, the cycle time, and what `slvMove` returns. Leave with `0x000`.
   - b. Stream the 40 mm test S-curve at about 20 mm/s with a constant-speed profile and gentle acceleration, in mode 1 (a late pose only holds the arm). Measure smoothness from the poses `slvMove` returns.
   - c. Then mode 2 for steady pacing, faster speeds, and finally the plotter: curves sampled finely along their true shape (not 0.2 mm line pieces), constant pen speed, slowing only in sharp corners. The sender runs in its own thread or process, outside the UI.
3. **Queue the stopping moves too** (only useful if we stay with RobSlave moves). Today only blended moves are sent ahead; after every full stop the app waits for `MotionComp`, then reads state and sends the next move. RobSlave can hold one move behind the running one whether it blends or not, so an `@0` move can wait in the queue: the arm stops exactly at the corner and starts the next line immediately, with no PC round trip. Small change, removes the remaining corner overhead.
3. **For smooth arcs and constant speed: b-CAP slave mode (streaming).** RobSlave answered `slvGetMode`, so it exists on this controller. The app would compute the whole pen path with a constant speed (slowing only in sharp corners) and send a pose every controller cycle. This is the only option that gives full control of the speed without a controller program. Before any test: read the RC7 b-CAP guide's slave-mode section (modes, cycle time, what happens on a late pose, licence), then a read-only and then a tiny low-speed test from the Test tab.
4. **Fallback for smooth arcs: our own PAC program** with `Move S` or `Move C` (WINCAPS III), if slave mode is not usable.
5. **Meanwhile, settings that help arcs today:** lower speed (at 10% the speed along a chain was fairly even), or a larger line tolerance (fewer, longer moves) at some accuracy cost.

## Still to check

- [x] **Acceleration rule:** confirmed, speed² / 100 when only the speed is sent.
- [x] **Chain with full acceleration:** 4× faster at the same speed (table above).
- [x] **Move C formats through RobSlave:** 7 formats refused. Arcs need another route.
- [x] **Move S pose as text:** refused through the b-CAP server. **Move S through RobSlave's variables works** (2026-12-03, see "Move S free curve" below).
- [x] **Streaming mode probe:** `slvGetMode` answered 0, so slave-mode commands exist in RobSlave.
- [x] **Higher speeds and speed evenness on the test curve:** measured (table above). Even at 10%, uneven at 25–50%; 1–3 mm corner rounding.
- [ ] **Real track:** plot the Suunto logo track (fine 0.2 mm segments) with 50% acceleration at 10% and 25% speed, pen lifted, and measure speed and deviation the same way. This shows whether the quick win is good enough for real drawings.
- [ ] **Pass distance option:** does RobSlave accept a pass option with a distance (DENSO PAC has variants beyond `@P`/`@0`, such as `@E` and numeric values; unverified for the RC7)? A limited blend distance would cap the corner rounding.
- [ ] **Slave mode (b-CAP streaming):** RC7 b-CAP guide section on `slvChangeMode` / `slvMove`: modes, cycle time, licence. Do not switch modes before reading it: in slave mode the controller expects a new pose every cycle.
- [x] **Free-curve option:** available. `ClrSplinePoint`, `SetSplinePoint` and `Move S` all run through RobSlave's variables.
- [ ] **Own controller program (WINCAPS III):** can a new PAC program be added next to the existing ones and started over b-CAP? Probably not needed if Move C through RobSlave's variables works. No free `P100+` variables exist (see "RobSlave source").
- [x] **Controller variables over b-CAP:** reading and writing work (`P2`, `P3`, `T0` written with `c_float` arrays, 2026-12-03).
- [x] **Move C through RobSlave's variables:** works; even speed, 0.3–0.5 mm inside a 10 mm circle at 75 mm/s.
- [ ] **Arc accuracy at larger radii and higher speed**, and a line-to-arc pass.
- [ ] **Pen speed in mm/s:** does RobSlave accept a speed option per move (for example `S=` or `SPEED=` in the pose text)?

## Planned architecture (current best guess)

The app keeps doing what only it can do well: reading drawings, planning, checking and simulating. The controller does the motion with as few, as long moves as possible, at a constant speed.

### 1. Geometry: keep curves as curves (needed in every option)

- Read lines, arcs and Béziers from `svgelements` and `ezdxf` without sampling them into 0.5 mm pieces.
- Split each line only at sharp corners. The pen stops there, still down, and continues.
- Represent each section in the form the controller runs best: arcs and lines (biarc fitting of Béziers within about 0.05 mm) or free-curve points spaced by curvature.

### 2. Speed planning

- One pen speed for the whole drawing, chosen from the tightest smooth curve: v ≤ √(a × r). Example: at an assumed 5 m/s², 100 mm/s follows curves down to about 2 mm radius (calculation, not measured on this arm).
- **External acceleration and deceleration set explicitly** (`ExtSpeed [speed, accel, decel]`), never left at speed² / 100. This is the first change to make in the app (step 0 below).
- If RobSlave or the controller program accepts a speed per move in mm/s, use it so the pen speed stays the same whatever the move length.

### 3. Motion on the controller: decision tree

0. **Now (quick win, done):** the app sends `ExtSpeed` with acceleration and deceleration (Acceleration setting, default 50%) and keeps the RobSlave Move L chain with pass motion. 4× faster on the test curve; fairly even speed at 10%, uneven above; 1–3 mm corner rounding on coarse curves. Next: measure on the real logo track.
1. **Move C through RobSlave's own variables (works, 2026-12-03; chosen route):** `Robot_Move` comp 3 is refused by the b-CAP server, but RobSlave runs `Move C` when the app writes `P2`, `P3` and `T0` directly. The app would fit lines and arcs to the drawing and send them as Move L / Move C with pass motion, one waiting behind the running one.
2. **If the Move L chain is still too uneven: our own plotter program on the controller** (WINCAPS III):
   - The app writes the sections into global P/I/F variables over b-CAP and starts the program with `Task_Start`, as it does for RobSlave.
   - The program runs `Move S` per section if the free-curve option is enabled, otherwise `Move L` and `Move C` with pass motion.
   - Moves run back to back on the controller, without network delay between them.
   - Stop: `Task_Stop` of the program plus the controller's own stop; the safety inputs stay authoritative.
3. **Real-time streaming (b-CAP slave mode):** RobSlave answers `slvGetMode`, so it may be supported. It gives full control of the speed profile, but the timing-critical sender would have to run outside the Python UI and the RC7 specifics (cycle time, licence, behaviour on a late pose) must come from the RC7 b-CAP guide first.

### 4. App side stays

- Track check (reach, joint limits, self-collision), simulation in the 3D view, Plot / Stop buttons and settings in `settings.json`.
- The Test tab remains the place to try controller features before the Plotter uses them.

## Log of tests

- 2026-12-02 13:22–13:24 (user, robot PC): Move S and spline commands refused through the b-CAP server; Move L chain 18.2 mm/s at 10%.
- 2026-12-03 14:09–14:12 (Claude, user approved): Move S probes: J points work, 200 points per curve (error 26714 at 201, cleared by the user), next curve definable while one runs, queued curves join without a stop, curves 1–3 exist.
- 2026-12-03 14:01–14:02 (Claude, robot connected, user asked): Move S free curve through RobSlave's variables works; 10 mm circle compared with Move C at 10% and 50% at the same spot. External speed left at 100%, acceleration 50%, motors ON, arm back at its start.
- 2026-12-02 13:51–13:52 (user, this PC): controller info including `@EXTACCEL`/`@EXTDECEL` = 1.0; Move C with `["P(via)", "@P P(end)"]` refused; Move L chain 18.7 mm/s at 10%.
- 2026-12-02 13:55 (Claude, probe script, same start and curve): acceleration rule confirmed; `slvGetMode` = 0; Move L chain 3.05 s → 0.77 s with acceleration 1% → 100%; 6 more Move C formats and Move S `"@0 1"` refused. External speed/acceleration restored to 10/1/1 afterwards; robot left at the start with motors ON.
- 2026-12-02 14:34 (Claude, slave mode step 1, no motion): `slvChangeMode 0x101` refused (`0x80004005`); controller error 30718 "System extension is invalid"; RobSlave stopped and motors off. Step 2 not run.
- 2026-12-02 14:09 (user, logo plot, 100% / 50% accel, continuous): stopped at line 2/8 by the self-collision guard (link4 / link6, J5 beyond −110°); 0.5–0.7 s pauses after every full stop.
- 2026-12-03 (Claude, backup and read-only b-CAP): read the RobSlave sources from the backup; read `S0`, `F0`, `I0`–`I2`, `T0`, `T1`, `T6`–`T9`, `P2`–`P5` over b-CAP (all as the source predicts). Robot state: motors OFF, RobSlave stopped (`@STATUS=1`) since the slave-mode error. The Move C circle test was first blocked by Claude's permission check before anything was sent.
- 2026-12-03 09:29–09:30 (Claude, user approved): started RobSlave and motors ON; the first run stopped before any motion because the arm was 112 mm from the old start. The user chose to run at the current spot. 10 mm Move C circle: works, 73–82 mm/s, 0.3–0.5 mm inside the circle. Afterwards external speed 10% with automatic acceleration; robot at the start of the circle, motors ON, RobSlave running.
- 2026-12-03 10:12–10:21 (Claude, user approved, `robot_plot.py` driving the app window offscreen): first attempt refused (the user's app held the connection); second: track not reachable from the live pose (nothing sent); then the logo with arcs 5 mm above the paper (38.9 s) and on paper (40.3 s), both complete. Robot left at the logo's end lift, motors ON, RobSlave running.
- 2026-12-02 14:00–14:01 (Claude, speed script through the app's new acceleration code): pose sampled during the chain at 10/50, 25/50, 25/100 and 50/100 (speed/accel %); results in the evenness table. Restored 10/1/1; robot at the start, motors ON.
