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
- **Variables in use:** RobSlave reserves `I0`–`I2`, `F0`–`F1`, `S0`, `T0`, `T1`, `T6`–`T9`, `P2`–`P5` (also `J`/`T`/`V` 2–5). The site's own programs (`var_tab.h` and all `.pac` files) name `P1`–`P91`, `I0`–`I53` and `F1`–`F80`; `P100` and above are not named anywhere in the sources. Note: the site's programs also use `I0`–`I4`, `S0` and `F1`, which RobSlave overwrites; that only matters if both run at the same time.
- **Backup format:** WINCAPS III project version 3.50, robot type `VP-6242 A` (ID 262208), controller at `192.168.1.101`, WINCAPS port 4112. The extension list (`@DAT_OPTION`, `@LST_PACOPTION`) is binary and not decoded.

## Next steps (2026-12-03)

0. ~~Move C through RobSlave's variables~~: **works** (test below). The PAC-program route below is not needed for arcs.
1. **Done in the app (2026-12-03, mock-tested, not yet run on the robot):** *Draw curves as arcs (Move C)* in the Plotter (default on, `PLOTTER_ARCS`).
   - Each drawing line is fitted greedily with lines and circular arcs, every drawing point within the line tolerance; arcs are at most 180°, at least 0.5 mm radius, and may not bulge over sparse straight sides. Test shapes: a circle becomes 2 arcs (was 32 pieces), a Bézier S 5 arcs (was 15 pieces).
   - Arc waypoints are solved like all others; the waypoint at mid sweep is the via point. Arc moves send joint poses (`J2` via, `J3` end, pose type 2), so no new coordinate conversion is involved.
   - Sending works like a queued Robot_Move: wait while `T0` holds a command, write, wait until RobSlave has taken it, check `I0`. Stop withdraws an arc RobSlave has not taken yet.
   - Continuous mode blends between arcs and lines by the angle of their tangents.
   - With the self-collision guard on, arcs run only in a track checked at Generate.
2. **Next:** plot a real drawing with arcs at 10% speed, pen lifted first, then on paper. Then try `SetHighPathAccuracy` for higher speeds.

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
- [x] **Move S pose as text:** refused. Closed: no `Move S` through RobSlave.
- [x] **Streaming mode probe:** `slvGetMode` answered 0, so slave-mode commands exist in RobSlave.
- [x] **Higher speeds and speed evenness on the test curve:** measured (table above). Even at 10%, uneven at 25–50%; 1–3 mm corner rounding.
- [ ] **Real track:** plot the Suunto logo track (fine 0.2 mm segments) with 50% acceleration at 10% and 25% speed, pen lifted, and measure speed and deviation the same way. This shows whether the quick win is good enough for real drawings.
- [ ] **Pass distance option:** does RobSlave accept a pass option with a distance (DENSO PAC has variants beyond `@P`/`@0`, such as `@E` and numeric values; unverified for the RC7)? A limited blend distance would cap the corner rounding.
- [ ] **Slave mode (b-CAP streaming):** RC7 b-CAP guide section on `slvChangeMode` / `slvMove`: modes, cycle time, licence. Do not switch modes before reading it: in slave mode the controller expects a new pose every cycle.
- [ ] **Free-curve option (WINCAPS III):** a 3–4 point test program with `Move S`. Compiles and runs: available. "Option not enabled" or "unsupported": DENSO must enable it.
- [ ] **Own controller program (WINCAPS III):** can a new PAC program be added next to the existing ones and started over b-CAP? Probably not needed if Move C through RobSlave's variables works. Free variables: `P100` and above (see "RobSlave source").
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

- 2026-12-02 13:22–13:24 (user, robot PC): Move S and spline commands refused through RobSlave; Move L chain 18.2 mm/s at 10%.
- 2026-12-02 13:51–13:52 (user, this PC): controller info including `@EXTACCEL`/`@EXTDECEL` = 1.0; Move C with `["P(via)", "@P P(end)"]` refused; Move L chain 18.7 mm/s at 10%.
- 2026-12-02 13:55 (Claude, probe script, same start and curve): acceleration rule confirmed; `slvGetMode` = 0; Move L chain 3.05 s → 0.77 s with acceleration 1% → 100%; 6 more Move C formats and Move S `"@0 1"` refused. External speed/acceleration restored to 10/1/1 afterwards; robot left at the start with motors ON.
- 2026-12-02 14:34 (Claude, slave mode step 1, no motion): `slvChangeMode 0x101` refused (`0x80004005`); controller error 30718 "System extension is invalid"; RobSlave stopped and motors off. Step 2 not run.
- 2026-12-02 14:09 (user, logo plot, 100% / 50% accel, continuous): stopped at line 2/8 by the self-collision guard (link4 / link6, J5 beyond −110°); 0.5–0.7 s pauses after every full stop.
- 2026-12-03 (Claude, backup and read-only b-CAP): read the RobSlave sources from the backup; read `S0`, `F0`, `I0`–`I2`, `T0`, `T1`, `T6`–`T9`, `P2`–`P5` over b-CAP (all as the source predicts). Robot state: motors OFF, RobSlave stopped (`@STATUS=1`) since the slave-mode error. The Move C circle test was first blocked by Claude's permission check before anything was sent.
- 2026-12-03 09:29–09:30 (Claude, user approved): started RobSlave and motors ON; the first run stopped before any motion because the arm was 112 mm from the old start. The user chose to run at the current spot. 10 mm Move C circle: works, 73–82 mm/s, 0.3–0.5 mm inside the circle. Afterwards external speed 10% with automatic acceleration; robot at the start of the circle, motors ON, RobSlave running.
- 2026-12-02 14:00–14:01 (Claude, speed script through the app's new acceleration code): pose sampled during the chain at 10/50, 25/50, 25/100 and 50/100 (speed/accel %); results in the evenness table. Restored 10/1/1; robot at the start, motors ON.
