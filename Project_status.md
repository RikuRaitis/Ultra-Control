# Ultra Control: project status


## 1. Questions & ToDo (user only, Claude does not edit)

Next robot session - Check if we can feed the "tool" coordinates directly controller? Are we already doing this? Would it make the reverse kinematics faster? Would it have some other benfits. If we don´t have test for this, please add it.

Should we discard b-cap library? We are feeding points on the side anyway? Is there enough resons to keep it?

Lets add real tool support to app
- Tool is a folder that have 3d files and json file for configuration
- Changing and modifying tool happens in tool tab, all settings in tab are stored to tool spesific json file
- Change UI so that tool can be "Loaded" from the disk
- Every tool can have (but doesn´t need to have) 3D model that will be used in 3D view and collision detection
- Every tool 3D model can consist one or more 3D files. If 3D model is given, it can be used directly in collision detection, if not allow user to edit bounding box in UI numerically.
- There must be way in UI to rotate and move the tool correct place in relation of flange face. Combined setting for all 3D models in that tool, but there needs to be option to move, rotate and scale (separately for each axis) single 3D file. In this case the pen model is generic and we might use longer or wider pens.
- Create two tools for testing PenPloter and TestTool
  - C:\Users\rikut\Desktop\käsivarsi robotti\Ultra Control\tools\PenPlotter
  - C:\Users\rikut\Desktop\käsivarsi robotti\Ultra Control\tools\TestTool


Plan first



## 2. Issues (user only, Claude does not edit)

- Sharp corners, not sharp. More info in this document.

- General target, we should try to match simulation and real life as accurately as possible. Not only the speed, but also the stops / pauses (those are not currently perfectly matching)

- Generally speaking the improvements needed in pen plotting is not speed (anything between 2-10% is enough), but accuracy (cutting cornerss), non-constant speed (cannot be fully avouided) and especially unwanted stops/pauses during plotting are the areas we should improve

- Can we improve the live feedback accuracy? Updating the polling itnervall to 50Hz helped a bit. But thera are sometime long gaps (like 1 sec) in feedback. It would be really usefull if we get this working.

- Currently we try to keep pen angle (around it own axis) fixed to keep curves smooth. Could we allow free movement of pen angle and still keep movement smooth? Would b-Cap Slave help with this one? If we ever implement/try this we need to implement it as a setting, sometimes it´s beneficial to keep angle fixed. Other related improvement is to add setting to keep pen angle perpendicular with drawing. This is usefull is the pen tip is not round.

## 3. Notes (user only, Claude does not edit)

## 4. Bigger Tasks (user only, Claude does not edit)
- Plotter allow user to input text (with parameters like speed / acceleration, moves, ..)
- Plotter improvement. How to avoid overshooting or cutting corners when plotting (especially with higher speeds). Could we adjust speed dynamically (inside moves or between moves). Find algorithm to define how "sharp" the curves are. How much direction changes in fucntion of time? Split "tight moves / corners" to own Move commands and control speed move by move? Define by testing what is maximum speed for each kind of curve? Give user new options to define speed "Dynamic - full speed in lines, slow down for bends, super slow on tight bends" or "Maximum accurate - Use the speed of lowest move in all moves". Both options can have then manual controls 1-100% to adjust, default program value could be 50% (and user can finetune it up and down).

- Plasma cutter
- Add suport for defining planes (to allow plotting to any plane, not just constant Z-plane). We need to figure out how to release motors & brakes for this

## 5. About this file

- This is the one living document of the project: plan, findings, open work and test results. 
- [README.md](README.md) stays separate: it is the user guide for the app (to be rewritten at the end).
- Sections 1 (Questions & ToDo), 2 (Issues), 3 (Notes) and 4 (Bigger Tasks) are the user's own. Claude reads them but never edits them.
- Claude keeps the other sections up to date while we work, removes items that are done or out of date, and commits this file with the normal commits.
- ✅ = done, passed or confirmed. ❌ = failed or refused. ⏳ = open or not yet on the robot.
- Results from before 2026-12-08 were measured with coarse feedback (20 Hz polling, in practice about 14 Hz) or a single run, so treat them as indicative. Where a later measurement exists, it wins.


## 6. Project target

Study what a second-hand industrial robot arm can do when driven from our own PC app, and build useful demos on it:

- ✅ **Control and simulation:** connect, jog, move, simulate in 3D and check every path before it is sent.
- ⏳ **Pen plotter:** draw SVG/DXF drawings at an even pen speed, as fast as the arm allows, with Stop working during a plot. In use; timing and accuracy still being measured.
  - **End goal: b-CAP slave mode** (the app streams a pose every controller cycle, so it controls the pen speed fully). It needs a controller licence (extension) that we haven't received, and it's unclear whether we can ever get one. Until then the plotter uses RobSlave's Move L, C and S.
- ⏳ **Self-motion:** joints move while the pen tip stays in place. Works on the robot.
- **Later ideas:** CNC-style work (milling or engraving light materials), sensors connected to the arm (for example bouncing a ping-pong ball on a paddle), and other demos.

Safety stays as it is today: every path is checked before it is sent, Stop works, and the controller keeps the final say on limits and safety inputs.

## 7. Project info

### 7.1 Hardware

| Item | Value | Source |
|---|---|---|
| Robot | DENSO VP-6242 (SETPRM: VP-6242G; WINCAPS III: `VP-6242 A`, ID 262208) | SETPRM list, backup |
| Controller | RC7M-VPG5/6CA-BP, part no. 410200-0590, serial **06N094**, built 2011 | Type plate |
| Controller software | 3.300M (`@VERSION` `3.300M 05/06/2011`) | SETPRM, b-CAP |
| Battery renewed | 2013.06 | SETPRM |
| Mini pendant | MP7/8E3P4, part no. 410100-1633 rev. 10, codes `28A0010B`, `11P 947` (meaning not confirmed); no software version on the label | Pendant label |
| Network | Controller at 192.168.1.101, b-CAP port 5007, WINCAPS port 4112 | App settings, backup |
| Pen | Held on the J6 flange; tool offset in the app 87 / 0 / 23 mm (2026-12-11) | Tool tab |

### 7.2 Controller and RobSlave

- **How b-CAP moves reach the arm:** the b-CAP server on the controller does not move the arm itself. It writes the target into `P2` and a command into `T0`. The PAC task **RobSlave** (`ROBSLAVE 1.300`) polls `T0`, runs the motion, clears `T0` and sets its state in `I0` (1 doing, 2 done, 3 value in `T1`, −1 error). Read from the WINCAPS III backup (2026-12-03) and confirmed over b-CAP.
- **The app writes RobSlave's variables directly** for what the b-CAP server does not translate. ✅ Works on the robot:
  - Move C (1002): via `J2`, end `J3`.
  - Move S (1003) with `ClrSplinePoint` 10007 and `SetSplinePoint` 10008 (joint points through `J4`).
  - Move L (1001) with a speed share per move (`T0` Az).
  - High path accuracy 10086 (`LETENV 6,307,63`) / 10087 (reset).
- **`T0` layout:** X command, Y pose type (0 P, 2 J), Z path (0 `@0`, −1 `@P`, −2 `@E`, n `@n`), Ox via index, Oz end path, Ax end index, Ay completion (0 wait, else NEXT), Az speed (0 keep).
- **Queue:** RobSlave holds one move waiting behind the running one and replies busy (`0x80010004`) to more. A new command is taken only when the waiting pass move has started.
- **Free variables:** use RobSlave's own `P2`–`P5` / `J2`–`J5`. `P100` and up do not exist on this controller. The site's own programs also use `I0`–`I4`, `S0`, `F1`; that only matters if they run at the same time.
- **Controller facts:** `@SPEED/@ACCEL/@DECEL` 100; `@CURRENT_TOOL` and `@CURRENT_WORK` 0 (poses are flange poses in the base frame); about 40 PAC tasks on the controller (`HOME_POSITION`, `GRIPPER`, `ROB_SPEED`, `ROBSLAVE`, ...). Name lists, help and attributes are not implemented over b-CAP (`0x80004001`).
- **Not available:**
  - b-CAP slave mode (streaming): `slvChangeMode 0x101` raised error 30718 "System extension is invalid" (2026-12-02). It is a controller option that isn't enabled. Ask DENSO before trying again.
  - Move C or Move S through `Robot_Move` (comp 3/4, 7 pose formats): refused by the b-CAP server, `0x80070057`.
  - A speed option inside a move (`S=`, `SPEED=`): refused, `0x80070057` (2026-12-08).
- ✅ **Numeric pass `@n` works** (2026-12-08): the blend starts n mm before the corner; closest approach about 0.354 × n. `@P` rounds a 90° corner by about 5.4 mm at 10% (like `@15`); `@E` stops exactly.
- **Speed and acceleration:**
  - `ExtSpeed` with one value sets acceleration and deceleration to speed² / 100 (10% → 1%), which made early plots slow. ✅ The app always sends `ExtSpeed [speed, accel, accel]` and verifies `@EXTACCEL`/`@EXTDECEL`.
  - ✅ Conversion: 8 mm/s per % of speed, confirmed within about 1% at 10–50% (T15, 2026-12-11).
  - ⏳ Acceleration 50 mm/s² per %: fitted at 50%; at 20% the arm speeds up faster than this (T15).
- **Feedback:** `MotionComp` reports complete about 70 ms before the reported pose arrives. b-CAP reads take about 1.4 ms. At the 50 Hz setting the app gets a median of 31 ms between samples (about 32 Hz), with gaps up to 0.25–1.9 s (2026-12-11).
- **Connecting starts RobSlave** on the controller; motors are unchanged. Execute connects, starts RobSlave and turns the motors on; Simulate turns the motors off and stops RobSlave.

### 7.3 Pen plotter

**How it works today**

- `svgelements` (SVG) and `ezdxf` (DXF) read the drawing. The app keeps each line's own segments (lines, circular arcs, other curves sampled every 0.02 mm). Lines whose ends meet within 0.01 mm are joined into one line.
- Each smooth stretch is split into moves by type:
  - straight line → Move L;
  - circular arc → Move C;
  - other curves → Move S (free curve) through points placed so the app's stand-in spline stays within 0.05 mm of the drawing (section 8).
- Moves on the paper split at sharp corners (default 40°). *Stop at sharp corners* is off by default, so the arm passes corners with `@P`.
- Every waypoint is solved with the app's arm model and checked for reach, joint limits and joint jumps. Generate compares pen angles about the pen's own axis and picks the one with the least wrist travel. *Let the pen angle change* (Advanced) lets the pen turn where no single angle reaches; that toolpath uses lines only.
- *Skip unreachable lines* (Advanced, off by default): when no full toolpath is found, every line with a failed waypoint is dropped and the rest is solved again in full (up to 5 rounds). Only a fully checked toolpath is plotted; the skipped lines show red in the 3D view (*Skipped lines*) and the status says "N of M lines skipped". A saved toolpath keeps its skipped lines.
- The whole toolpath is checked for self-collision at Generate; plot moves of a checked toolpath skip the per-move check.
- Pen changes: lift and travel pass through in the air (`@P`); the pen stops 1 mm above the paper and goes straight down. The move to the start rises straight up, crosses at a safe height and comes straight down (`plotter/start_path.py`), so the pen does not drag across the paper.
- Free curves are defined in the background from the start of the plot (since 2026-12-11; before, one ahead): the first three when the run starts, then each one as soon as the curve three before it has finished, because the controller keeps only curves 1–3 (used in turn, at most 200 points per curve). The worker defines in parts of about 30 ms and sends waiting moves in between, so a long definition no longer holds back the lines after a curve.
- The plot time estimate (`plotter/timing.py`) models trapezoidal speed per move, 0.14 s after each full stop, half speed through blended joins, and waits for free curves not yet defined (10.5 ms per point, defined as above).

**Measured on the robot**

| What | Result | When |
|---|---|---|
| Move C vs Move L chain | Move C: 73–82 mm/s with no dip at the arc joint, 0.3–0.5 mm inside a 10 mm circle at 10%. Move L chain: dips at every blend, 1–3 mm corner rounding. | 2026-12-03 |
| Move S | As accurate as Move C, not more; no dip inside a curve. Queued S → S join: slows to about half, passes 0.33 mm off. | 2026-12-03 |
| Arc accuracy vs speed (r 10 / 20 mm) | 10%: 0.24–0.54 mm inside. 25%: 1.35–2.4 mm. 50%: 2.5–5.0 mm. Above 25% acceleration limits small circles. | 2026-12-03 |
| Logo with arcs, 10% | 40.3 s on paper, 65 mm/s median; 0.08 / 0.47 / 1.0 mm from the track (median / 95% / max, 65 ms feedback). User: looks OK. | 2026-12-03 |
| Blended L ↔ S ↔ C joins (T1) | ⏳ On the short T1 drawing: no stop or error at 10% and 50% (user, by eye and sound). In the logo the user sees long pauses at L → S joins; `app.log` shows the arm idle 0.5–2 s there while the next free curve was being defined (2026-12-11). To re-test after the definition fixes. | 2026-12-08, 2026-12-11 |
| Speed conversion (T15) | ✅ Cruise 80 / 200 / 400 mm/s at 10 / 25 / 50%, within about 1%. | 2026-12-11 |
| Plot time vs estimate | Lines 5–19% shorter than estimated (lift modelled too slow); TestVectorImage −1%; logo +20% (80 mm/s) and +57% (240 mm/s). | 2026-12-11 |

**Known issue: pauses at joins before and after free curves (2026-12-11).** `app.log` of the logo plots: the arm stood still 0.5–2 s at several joins, 5–7 s per plot, which explains the logo's shortfall against the estimate. Two causes:
1. Defining points slowed from 9–11 ms to 23 ms per point after the feedback poll between points was added (2026-12-10) at 50 Hz. ✅ Fixed in code: feedback between points at most every 0.25 s (`SPLINE_FEEDBACK_S`).
2. A curve was defined only one ahead, in one go, on the worker thread: the lines after the running curve could not be sent until the next curve was fully defined (a 93-point curve held them back 1.25 s). ✅ Fixed in code: definitions start at the beginning of the plot, up to two ahead, in 30 ms parts with waiting moves sent in between.

Robot check 2026-12-11 13:04–13:06 (logo 175%, 10%/10%, three plots): better (the 16–20 s waits are gone, 28.7 s against 23.5 s estimated), but the arm still stops 0.2–1.2 s before 8 of the 12 free curves (user: in N and U, at some blend points). Third cause, found in `app.log`: **every curve point needs RobSlave's single command slot T0, and a move queued ahead sits in T0 until the running move ends**, so a definition advances only between moves: 46 ms per point instead of 10 (5 points took 1.06 s). RobSlave has no command that defines several points at once (`userextension.pac`: ClrSplinePoint, SetSplinePoint, one point each). The feedback has gaps up to 2 s during these waits (median 31 ms), so the Actual pen track cannot show them. ✅ Fixed in code (`run_engine.py` `QUEUE_HOLD_MARGIN_S`, 0.15 s since the 13:16 re-check: 0.4 s held almost nothing, most logo moves take 0.1–0.4 s at 10%; every hold is logged): while a curve is still being defined, the next move is queued only that long before the running move's planned end (timeline durations), so the points go in while the arm moves. A margin too short loses that join's blend (a short stop); tune on the robot. Re-checked at 13:20: holds too short (most moves 0.1–0.4 s), pauses stayed. **Replaced 13:27:** the RC7 keeps 20 curves (T19), so a plot defines its first 20 curves before the first move, with the arm still (logo: 490 points, about 5 s), and later ones as before; the hold stays as a fallback for drawings with more than 20 curves. First robot run 13:30 still paused: the app checked for pending definitions before the worker had the requests (queued signal); now counted. **Robot 13:34, logo 175%, 10%/10%, pen lifted: 0 pauses**; curves defined before the first move in 7.2 s (13.4 ms per point), plot 22.0 s against 23.5 s modelled (28.6 s with the definitions). Possible next step: define during the move to the start to shorten the 7 s wait.

**When a plot can still pause before a free curve (after the 20-curve fix):**
- The limit is 20 *free curves* (Move S), not 20 moves: lines (Move L) and arcs (Move C) need no definition.
- A drawing with up to 20 free curves defines them all before the first move: no pause during the plot.
- With more than 20, curve 21 is defined in the background once curve 1 has been drawn (its number is free again), curve 22 after curve 2, and so on. These definitions run during the plot, when RobSlave's command slot T0 is often held by a queued move: about 46 ms per point instead of 10 (the queue hold, 0.15 s margin, gives them some room).
- Curve 21 has the time the arm spends on curves 2–20 and the moves between them, usually several seconds, enough for a full 200-point curve. **A pause remains possible where many short curves come in quick succession and a long one follows** (the arm reaches it before its points are in).
- The time estimate (`plotter/timing.py`) models these waits. Not checked on the robot: no drawing with more than 20 free curves has been plotted yet. Calibrate (Pen Z) checked by the user on the same day: works well.

**Sharp corners come out rounded (user, 2026-12-11).** Cause: with Blend moves on, every move is sent with DENSO pass motion `@P`, so the arm starts the next move before it reaches the corner and cuts it; Stop at sharp corners is off by default (a stop leaves the pen still on the paper: possible ink dot). Measured: 1–3 mm rounding on a Move L chain at 10% (2026-12-03); a 90° corner cut by 5.79 mm at 25%, 5.31 mm with high path accuracy (T13). The rounding grows with speed. A loose pen holder may add wobble, not the cut corner.
- **Settings now (Plotter tab):** Stop at sharp corners with Sharp corner (default 40°): turns above that angle stop exactly and stay sharp, gentler bends still blend; Blend moves off: every move stops (slow, jerky); High path accuracy: a little; lower speed: less rounding. ⏳ User to try Stop at sharp corners with the logo.
- **Proposed feature, Corner rounding (mm):** DENSO numeric pass `@n` blends but keeps the arm within a set distance of the corner (T10: closest approach ≈ 0.354 × n mm). A setting in mm, converted to n, would give nearly sharp corners without a full stop or an ink dot. The app sends only `@P` (blend) or `@0` (stop) today (`denso_client.py` `RBS_PATH`). Not started; needs a decision.

**Speed at move joins (reference)**

| Join | What happens | Source |
|---|---|---|
| Inside one Move S | No slow-down | Measured |
| Move S → Move S (queued) | About half speed, 0.33 mm off the joint point | Measured at 10% |
| Move C → Move C (`@P`) | No slow-down | Measured at 10% |
| Move L → Move L (`@P`) | Slows at every blend, uneven at 25–50% | Measured |
| Sharp corner with stop, pen down, pen up | Full stop, then about 0.14 s | Timing calibration |

**Practical:** avoid CPU-heavy jobs on the PC while plotting (one slow run on 2026-12-03 matched a heavy script running at the same time).

### 7.4 Self-motion

- The Self-motion tab moves the joints at random while the pen tip (TCP) stays in place, until Stop. Each step turns the tool to a random orientation inside a cone around "down" (Tilt limit), or with Orientation Free by a random turn about any axis.
- Each step is a chain of short Move L moves: a controller Move L keeps the flange, not the pen tip, on a straight line.
- Start refuses when |J5| < 10° (the wrist singularity: J4 and J6 turn about the same axis there, and the tool cannot turn about the pen tip).
- ✅ On the robot (2026-12-11, 10%): 4 steps in 10 s, pen tip at most 0.09 mm from its point (from feedback and the app's model). Stop needed MotionSkip twice (the queued move), then the arm stopped; the app handles that.

### 7.5 Jogging, poses and moves

- In Execute, only the jog step buttons (+10 / +1 / −1 / −10) move the robot straight away. Target edits wait for the Motion box button. The Jog checkbox was removed on 2026-12-11.
- Pose buttons (Poses tab) always use a PTP (joint) move, in Simulate and Execute: a linear move cannot change the arm configuration (for example flip the wrist).
- ✅ On the robot (2026-12-11): Z +10 mm gave 9.34 mm up and 0.3 mm sideways (Orientation Free solves position only); J1 ±1° exact; the Tool change pose reached in 6.1 s from a flipped wrist. The move was sent 1.25 s after the press (the path check of a long joint move).
- Interpolation (Motion box): PTP (joint) or Linear. Speed and Acceleration in %. High path accuracy is a checkbox, sent once per connection when it changes.
- The self-collision guard checks every path before it is sent. Arc and free-curve moves run only as part of a toolpath checked at Generate.

### 7.6 Simulation, recordings and tools

- Simulate plays moves on the target robot in the 3D view with the plot timing model. Every change to real plotting is mirrored in the simulation and 3D view.
- **Every robot plot is recorded** to `logs/plots/<time>_<drawing>/`: `feedback.csv`, `plan.csv`, `run.json`, `analysis.csv`.
- `python -m denso_robot_ui.tools.plot_report [folder]` summarises one: sampling, measured time against the estimate (plan start to plan end; `to_start_s` and `return_s` apart), deviation and pen speed.
- **The app's feedback is not the real pen track.** Use it for timing, stops and rough speed only. Judge accuracy from the ink on paper (photo from straight above with a ruler) or from the probe's `record` (a read every ~2 ms).
- `python -m denso_robot_ui.tools.robot_probe` (app disconnected): `info`, `chain`, `rbs`, `record`. Dry run unless `--go`; speed limited to 25%, moves to 60 mm; Ctrl+C sends MotionSkip.
- `app.log` has every move sent, with times.
- **Tools** (2026-12-11): a tool is a folder under `tools/` with `tool.json` (TCP, mounting, parts, tool box; format in `robot/tool.py`) and optional 3D files in mm (STL, OBJ or PLY). The Tool tab loads one (**Load…**; a folder without `tool.json` gets one with every 3D file as a part) and saves every edit to its `tool.json` 0.5 s after the change and on exit. Each part with *Collision* on is one convex envelope for the self-collision guard and the way to the start; a tool without parts, or with a part that cannot be read, is its tool box. The TCP is set on its own; the parts do not move it.
  - `tools/PenPlotter`: QuickAdapter, PenHolder and Pen (Fusion 360 STL exports; origin at the centre of the adapter's mounting face, parts stacked along file −X, pen along file +Y). Mounting rotation X 90°, Y 90° turns file −X into flange +Z and file +Y into flange +X. With no other mounting offset the model's pen tip is at (98.5, 0, 32.4) mm, against the old TCP (76.9, 0, 23) mm; the user is adjusting the TCP and mounting (`tool.json` holds the current values) and will explain the difference. ⏳
  - `tools/TestTool`: no 3D files; a 40 × 40 × 100 mm tool box, TCP (0, 0, 100) mm.
- `python -X utf8 -m denso_robot_ui.tools.robot_plot_check [--drawing FILE] [--scale %] [--runs 10/10,30/50] [--go]`: plots a drawing with the pen lifted through the app's window code (no UI use) and reports, from `app.log` send times, the free-curve definition time per point and every pause where the arm waited for the app. Dry run unless `--go`.
- `python -X utf8 -m denso_robot_ui.tools.robot_tool_check [--tool N] [--static | --go] [--offline J1,…,J6]`: robot test T16, the pen as the controller's tool (11.4 #3). Dry run reads and plans only; `--offline` plans from given joints without the controller.

### 7.7 Kinematics: where the arm's joint angles are computed

- **The app does inverse kinematics on the PC, in Python** (`ArmKinematics` in `ui/robot_model.py`, numerical, from the VP-6242 model). Every waypoint of a toolpath, every jog step in X/Y/Z, every pose target and every Self-motion step is solved to joint angles there. The app needs the joint angles itself anyway: for reach, joint limits, joint jumps, the self-collision check and the 3D view.
- **The app sends joint poses** (`J(...)`) for every move, also linear moves, arcs and free-curve points. The controller does not solve any target the app sends.
- **The controller does its own kinematics only between the points:** for Move L and Move C it keeps the flange on the straight line or arc between the joint poses, solving the joints along the way itself (with its own tool, which is 0 = the flange: `@CURRENT_TOOL` 0). How it interpolates a free curve (joint space or Cartesian) is unknown (section 8.2).
- **Speed:** IK was made 11–12× faster on 2026-12-10 (one forward-kinematics table, batched): Generate of four test drawings 491 s → 62 s. Most Generate time is the pen-angle search, which solves the drawing for many angles.
- **Tool on the controller (not used):** setting the pen as the controller's tool would make Move L and Move C keep the *pen tip*, not the flange, on the line, and would allow Cartesian (P) points. It would not make the app's IK faster, because the app still needs joint angles for its checks. Unknowns before using it: whether RobSlave's moves use the controller tool, how the readings change, and how Move S behaves with it. How much it matters: today the pen tip leaves the straight line only while the pen angle changes during a Move L (about 1.5 mm for a 30 mm move with a 30° tilt, from the model); with a constant pen angle the flange line and the tip line are the same. Test ready: 11.4 #3 (T16).

## 8. Curves

The plot legend shows two kinds of curve that look alike but are different:

- **Drawing: curve**: geometry from the SVG / DXF file, usually Bézier curves.
- **Free curve (Move S)**: a robot motion; the RC7 draws its own smooth curve through up to 200 pass points the app sends.

A drawing curve can only be approximated with Move S, not converted exactly.

### 8.1 Drawing curves (from the file)

- **SVG cubic Bézier** (`C` / `S`): B(t) = (1−t)³·P₀ + 3(1−t)²t·P₁ + 3(1−t)t²·P₂ + t³·P₃, t ∈ [0, 1]. The curve passes through P₀ and P₃; P₁ and P₂ only pull it into shape.
- **SVG quadratic Bézier** (`Q` / `T`): B(t) = (1−t)²·P₀ + 2(1−t)t·P₁ + t²·P₂.
- **SVG elliptical arc** (`A`) with unequal radii; equal radii make it a circular arc. Source: W3C SVG, "Paths".
- **DXF SPLINE** (NURBS), **ELLIPSE** and polyline bulges; ezdxf converts them to cubic Béziers (exact for ordinary cubic splines, approximate for others; not checked in the ezdxf source). DXF ARC / CIRCLE are read as arcs. Source: Autodesk DXF Reference.
- After reading, the app samples every curve every 0.02 mm (`EXACT_STEP_MM`), so it counts as exact.

### 8.2 Free curve (Move S, on the robot)

- **Sent:** 2–200 pass points per curve as joint poses (point 201 raises controller error 26714). The curve passes through every point.
- **Unknown:** how the controller fills in the curve between points: joint space or along the pen tip, end conditions, parameterisation. It takes no control points or tangents.
- **The app's stand-in** (`smooth_points` in `plotter/track.py`), used for the preview, the simulation and choosing points: a cubic spline by chord length, "not-a-knot" ends (periodic for a closed curve), C² continuous.

### 8.3 Bézier or spline?

| | Bézier chain (file) | Interpolating spline (Move S stand-in) |
|---|---|---|
| Passes through | only each segment's end points | every point |
| Shape set by | 2 free control points per segment | the neighbouring points (global) |
| Smoothness at joins | whatever the designer drew (C⁰, G¹/C¹, ...) | always C² |
| Circles and ellipses | exact if rational (weighted) | never exact |

### 8.4 Why the conversion cannot be lossless

1. **Spline → Bézier is exact; Bézier → spline is not.** A Bézier chain has more freedom (own control points per segment, corners allowed) than a C² spline through a limited number of points.
2. **Different parameters.** A Bézier advances by its own t, the spline by chord length.
3. **Circles and ellipses are not polynomials.** That is why circular arcs use Move C.
4. **The controller is a black box.** Undocumented formula, pass points only (at most 200), joint poses: the kinematics bend any curve between joint space and the paper.

### 8.5 What the app does

- Only drawing curves become Move S; straight lines stay Move L and circular arcs Move C, also where they join a curve smoothly. A circle is drawn with arcs; an ellipse is a free curve.
- Points go on the drawing curve itself, at least every 40 mm and 45° of turn, plus more wherever the stand-in and the drawing differ by more than 0.05 mm (`SPLINE_TOLERANCE_MM`), checked both ways. Neighbouring gaps differ at most 3×, so the spline does not overshoot at tight bends. Curves over 200 points are split as the robot moves are, and each piece is checked as its own curve.
- Suunto logo at 300%: 514 pass points, stand-in against the SVG max 0.048 mm, 99th percentile 0.041 mm.
- The gap between the stand-in and the real controller curve cannot be computed; T2 measures it.

## 9. UI terms

Terms follow industrial-robot (DENSO) and CNC / plotter usage. **Rule:** use these terms in every UI text. When a requested text uses a term that is not the usual one in robotics, CNC or plotting, propose the usual term and say why before using it; add agreed terms here.

### 9.1 Glossary

| Term | Meaning |
|---|---|
| Joint (J1–J6) | One robot axis; its position is an angle in degrees. |
| Flange | The J6 mounting face where the tool is attached. |
| TCP (tool center point) | The working point of the tool: here the pen tip. Set on the Tool tab as an offset from the flange. |
| Tool | What is mounted on the flange: a folder under `tools/` with `tool.json` and optional 3D files (Tool tab: **Load…**), or **No tool** (the TCP is the flange, DENSO tool 0; nothing drawn or checked; saved as `TOOL_PATH` ""). Holds the TCP, the mounting, the parts and the tool box. The self-collision guard checks it against the arm, the way to the start keeps it above the paper, and the 3D view draws it (View panel: Tool). Added 2026-12-11. |
| Mounting | Position and rotation of the whole tool on the flange (flange frame; rotations X, then Y, then Z). Added 2026-12-11. |
| Part | One 3D file of a tool, with its own position, rotation, scale per axis and *Collision* (checked by the guard as its convex envelope). Added 2026-12-11. |
| Settings (tab) | App settings that belong to no other tab. *Full-detail robot model in the 3D view*: the robot's full meshes (about 55,000 triangles) instead of the simplified ones (about 19,000, the default); saved as `VIEW_FULL_DETAIL_ROBOT`. The self-collision guard always uses the full meshes. *Check the tool against the wrist (link 5)*: off by default (`COLLISION_TOOL_WRIST_CHECK`), because link5's convex envelope reaches the flange face and any tool mounted on it seemed to collide in every pose (every toolpath then failed the guard, 2026-12-11). The tool is always checked against the base and links 1–4; a tool wholly in front of the flange face (0.5 mm tolerance) is never checked against link5. Added 2026-12-11. |
| Tool box | A tool without 3D parts, as a box on the flange (Tool tab: X up, X down, Y, Z and position). Also stands in when a part file cannot be read. |
| Target | The pose the robot is asked to move to. |
| Actual | The pose the controller reports (feedback). |
| Pose | A set of joint angles (Poses tab: preset positions). |
| Jog | Moving the robot interactively, step by step; jog step buttons +10 / +1 / −1 / −10 (mm or °). |
| PTP (joint move) | Every joint moves at once; the tool path is not a straight line. DENSO: Move P. |
| Linear move | The TCP moves in a straight line. DENSO: Move L. |
| Arc move | The TCP moves on a circle through a via point. DENSO: Move C. |
| Free curve | A smooth curve through points. DENSO: Move S. |
| Blending | A move flows into the next without stopping. DENSO: pass motion (@P). |
| Blend point | 3D view legend: where one move flows into the next without stopping (was "Move change without stopping" until 2026-12-11). |
| Interpolation | How the path between points is made: PTP (joint) or Linear. |
| Speed (%) | DENSO external speed: a share of the robot's maximum. |
| Speed (mm/s) | Pen (TCP) speed along the path; plot speeds are shown in mm/s or %. |
| High path accuracy | DENSO's mode (SetHighPathAccuracy) that reduces path error. |
| Toolpath | The planned path of the pen: drawing moves plus pen-up travel. |
| Travel move | A pen-up move between lines. |
| Safe height | The pen height above the paper at the start and end. |
| Pen-up height | Height of travel moves above the paper. |
| Paper height | The Z of the paper surface (pen tip touching), given by hand; default 0 mm. |
| Pen Z | The pen tip's Z target on the Plotter tab, with jog steps (the Cartesian Z of the pen tip). |
| Calibrate (Plotter) | With the pen touching the paper: sets the tool offset along the pen axis so that the pen tip is at the paper height, and the pen axis. Replaced Touch off (which set the paper height) on 2026-12-11. |
| Tolerance | How far a simplified toolpath may deviate from the drawing. |
| Sharp corner | The turn angle where moves split; *Stop at sharp corners* decides whether the arm stops there. |
| Pen angle | The pen's turn about its own axis. *Let the pen angle change*: the pen may turn where it must. |
| Skip unreachable lines | Plotter option: plot only the lines that can be reached; the rest are *Skipped lines* (red in the 3D view) and are not plotted. |
| Command list | Every request a plot sends to the controller (b-CAP), in order, with its values. |
| Self-motion | Joint motion that keeps the tool point in place (null-space motion). |
| Orientation | Free / Tool Z down / Tool X down / Tool Y down: locks the tool orientation. |
| Tilt limit | The largest angle the tool axis may lean from straight down. |
| Time remaining | Plot / simulation progress from the plot time estimate. |
| Simulate / Execute | The mode: only the target moves, or the robot moves. |
| Motion (box) | Speed, acceleration, interpolation and the Simulate / Execute / Stop button. |
| Layout (Plotter box) | The drawing, its placement, tolerance, pen axis, paper height, Pen Z and Calibrate. |
| Units | mm/s (CNC feed) or % (DENSO external speed). |

### 9.2 Changes worth remembering

- Spelling: "center" (US, as in the code). "Arcs", not "arches".
- Renamed on 2026-12-04: Restrictions → Orientation; Path type → Interpolation; Speed limit → Speed; Track → Toolpath; Accuracy → Tolerance; Continuous motion → Blend moves; Set Z zero from pen tip → Touch off; Polling → Feedback rate.
- 2026-12-07: Curves (one choice) → Move types: ☑ Free curves (S) ☑ Arcs (C) ☑ Lines (L).
- 2026-12-10: Motors / RobSlave / Safety controls → Simulate / Execute with a yellow status text. Calibrate and Plot boxes removed.
- 2026-12-11: Jog checkbox removed.

### 9.3 Translations

UI texts are English in the code, marked with `self.tr("…")` (or `QT_TRANSLATE_NOOP` outside a class).

1. `pyside6-lupdate denso_robot_ui/ui/*.py -ts denso_robot_ui/translations/ultra_control_fi.ts`
2. Translate the `.ts` file in Qt Linguist (`pyside6-linguist`) or a text editor.
3. `pyside6-lrelease denso_robot_ui/translations/ultra_control_fi.ts` makes `ultra_control_fi.qm`.
4. The app loads the `.qm` for the system language at start-up (`main.py`).

Marked so far: Motion, Connection and status, Angles & target, View settings and the Plotter tab (not yet translated). The other tabs and tooltips still need marking.

## 10. Code review

Open items only. Fixed items are removed once they are committed; git history has the details. Full code review on 2026-12-10 (robot, plotter, UI, startup, tests); its fixes were committed in `bc62c48`.

### 10.1 Open

| # | Item | Status |
|---|---|---|
| 1 | **MotionComp race (unverified):** MotionComp might briefly report complete between a move that ended and a queued one that has not started. Comment in `motion_status`. | ⏳ Needs the robot (probe test, section 11.4) |
| 2 | **Feedback polls while `T0` holds a written command** (`_send_arc`, `_rbs_run`): still none, because status reads are kept away from a pending command. Likely source of the remaining feedback gaps (up to 1.9 s). | ⏳ Needs the robot |
| 3 | **`plot_report` maximum speed:** absurd values (up to about 1.9 million mm/s) when two samples have almost the same time stamp. Skip pairs closer than a few ms. Median speeds are fine. | ⏳ Offline fix, not done |
| 4 | **`timing.py` tuning:** lift after a line modelled too slow (0.27–0.40 s against 0.19–0.28 s); at 20% acceleration the arm speeds up faster than `ACCEL_MM_S2_PER_PERCENT` assumes. | ⏳ After the free-curve fix is checked on the robot |
| 5 | **Free-curve definition time:** `SPLINE_POINT_DEFINE_S` (10.5 ms) to be confirmed after the fix below. | ⏳ Needs one robot plot |
| 6 | **Cheaper screening in `solve_track_best`:** not done on purpose; it would change which toolpath is chosen. | Decided, no change |
| 7 | `trimesh` and `pyqtgraph` imports at startup (~1–2 s): needed for the 3D view. | Decided, no change |
| 8 | **Safety: wrist flip low on the way to the start (near-collision 2026-12-11 13:45).** The joint move to the start pose flipped the wrist (J4 −149 → −7°, J5 −95 → +87°, J6 3 → −180°): the pen tip stayed 15 mm or more above the paper, but the pen holder swung low and nearly hit the table. **Fixed in code (2026-12-11), not yet tested on the robot:** the pen holder is now a *tool box* on the flange (Tool tab). The way to the start checks the box's lowest corner along the joint move, as well as the pen tip, and raises the crossing (now up to 250 mm) until the box stays above the safe height. The box may hang below the pen tip only as much as it does at the start pose. Replaying the 13:45 move with the default box shows the holder going 24 mm below the table; the new check raises the crossing instead. `robot_plot_check` reports the box's lowest height. Still open: prefer a start pose with the current wrist configuration, so the wrist need not flip. | ⏳ Fixed in code, robot check needed |

### 10.2 Fixed, not yet committed

- Settings tab (2026-12-12): full-detail robot model; *Check the tool against the wrist (link 5)*, off by default, because the link 5 envelope reaches the flange face and the tool always collided with it.
- No tool (2026-12-12): the Tool tab can select no tool; the TCP is then the J6 flange.
- Skip unreachable lines (2026-12-12): Plotter option, section 7.3.

### 10.3 Watch

- App exit: a rare freeze on close was fixed on 2026-12-10 (the worker was destroyed on its own thread). Not proven with a native stack; watch for it.

## 11. Robot tests

Prepared in advance so a session with the controller can start straight away. Drawings are in [testdata/robot_tests/](testdata/robot_tests/), in mm at scale 100%. ✅ All 12 generate without unreachable waypoints at the current placement (checked offline 2026-12-11); at the logo's saved scale (220%) T7 and T9 r100 don't reach, so set Scale to 100%.

### 11.1 Before any robot test

- Someone at the pendant, ready to stop. The person running the test chooses the spot and the height.
- Claude runs anything on the robot only after the user's explicit yes to the exact action shown.
- Start at 10% speed; raise it only after the 10% run looks right.
- Pen lifted about 5 mm (raise Paper height by 5 mm) for speed and path tests, unless ink is needed.
- Plot box Units to %. Note the estimate before each run and the recording folder after it.
- **Default test settings:** Move types S, C and L on; Blend moves on; Sharp corner 40°; Stop at sharp corners off; acceleration 50%; Return to start on.
- End of session: motors off, RobSlave stopped, disconnect.

| File | Shape | Moves |
|---|---|---|
| `T1_joins.svg` | Line → S-bend → line; line → two arcs → line, all tangent | L, S, L and L, C, C, L |
| `T2_free_curves.svg` | Bézier S-curve 40 × 20 mm, ellipse 30 × 20 mm | Move S (9 and 17 points) |
| `T5_T6_lines.svg` | Three 40 mm lines, 15 mm apart | Move L, pen down / up and travel |
| `T7_long_curve_and_chain.svg` | 240 mm wave; 36-sided polygon r 30 mm | Two Move S; 36 blended Move L |
| `T8_circle_30mm.svg` | Circle, 30 mm diameter | Four Move C; one Move S with Arcs off |
| `T9_circle_r10/_r30/_r100.svg` | Circles r 10, 30, 100 mm | Four Move C each |
| `T12_tight_bends.svg` | Half turns of r 20, 5 and 2 mm | One Move S (34 points) |
| `T14_corners.svg` | Four 30 mm lines, turns of 90°, 135°, 170° | Four Move L |
| `T15_line_200mm.svg`, `T15_wave_200mm.svg` | 200 mm line; gentle 200 mm wave | One Move L; one Move S (31 points) |
| `T17_line_arc_radii.svg` | 7 strokes: 20 mm line → tangent arc → 20 mm line, r 1000, 300, 100, 30, 10, 3, 1 mm (arc 30 mm long, turn at most 90°) | L, C, L each; 14 L→C / C→L joins |
| `T18_line_curve_radii.svg` | The same shapes as T17 drawn as Bézier curves | L, S, L each; 14 L→S / S→L joins |

### 11.2 Important results so far

| Test | Result | Date |
|---|---|---|
| Acceleration rule | ✅ Single-value `ExtSpeed` gives speed²/100 acceleration; explicit acceleration made the same chain 4× faster | 2026-12-02 |
| Slave mode (streaming) | ❌ Option not enabled (error 30718) | 2026-12-02 |
| Move C, Move S through RobSlave's variables | ✅ Both work; 200 points per curve max; next curve definable while one runs | 2026-12-03 |
| Logo with arcs, 10% | ✅ Complete, 40.3 s, looks OK on paper | 2026-12-03 |
| T1 blended joins between move types | ⏳ No stop on the short T1 drawing, but pauses at L → S joins in the logo (waiting for the free-curve definition). Re-test | 2026-12-08, 2026-12-11 |
| T10 numeric pass `@n` | ✅ Works; closest approach ≈ 0.354 × n | 2026-12-08 |
| T11 speed option inside a move | ❌ Refused; per-move speed stays the RobSlave speed share | 2026-12-08 |
| T13 high path accuracy | ✅ Accepted, no error; 90° `@P` corner 5.79 → 5.31 mm. Curves not measured with it | 2026-12-08 |
| Frog plot at 6%, 346 moves | ✅ Complete after the RobSlave-wait fixes | 2026-12-10 |
| Run 1: jog steps, Tool change pose, Self-motion, Stop | ✅ All passed (sections 7.4, 7.5) | 2026-12-11 |
| T15 runs 1–6, 9: mm/s ↔ % | ✅ 8 mm/s per % holds within 1%; estimate 5–19% long for lines. Runs 7–8 (100%) not run | 2026-12-11 |
| T19 free curves the RC7 keeps (`robot_curve_check`, no motion) | ✅ Curves 1–20 accepted; 200 points in each, 4000 in all, no error; 9.4 ms per point with RobSlave idle | 2026-12-11 |
| Pauses before free curves, after the 20-curve fix | ✅ Logo 175%, 10%/10%, pen lifted: 0 pauses (was 7, 2.9 s); 7.2 s of definitions before the first move; plot 22.0 s | 2026-12-11 |
| T17 L→C / C→L joins against the arc radius (pen 100 mm up) | ✅ No stop at any join. r 1000–30 mm: no slowdown (time through ±5 mm as planned). r 10 mm: slows to about 20–25% for about 0.04 s extra, at 10% and 30%. r 3 and 1 mm: no slowdown measured, but the arcs (4.7 and 1.6 mm long) are shorter than the feedback can resolve (2–8 mm per sample). Plot 11.1 s vs 11.3 s estimated (10%), 5.3 s vs 5.7 s (30%). User's eye check pending | 2026-12-11 |
| T18 L→S / S→L joins against the curve radius (pen 100 mm up) | ✅ No stop at any join; same pattern as T17. r 1000–30 mm: no slowdown. r 10 mm: about 25–35% for +0.02–0.03 s. r 3 mm at 30%: about 25% for +0.1 s per join. r 3 / 1 mm at 10%: not resolved (curves 2–5 mm long, about one feedback sample). The controller slows a little in tight turns by itself, never stops. User: looked smooth, hard to judge by eye. Small radii need longer tight curves (e.g. full r 3 mm circles) to measure | 2026-12-11 |
| T12 speed in tight bends inside one free curve (pen 100 mm up) | ✅ No slowdown seen. 10%: r 5 mm half turn 81 mm/s (plan 81), r 2 mm 86 mm/s (plan 77), straights 76–78 mm/s. 30%: r 5 mm 281 mm/s (plan 242). r 20 mm and the last straight not covered by the samples (mapping onto the plan approximate); r 2 mm at 30% not resolved (23 ms feedback). Whole curve faster than estimated: 1.8 s vs 2.3 s (10%), 0.82 s vs 1.35 s (30%) | 2026-12-11 |
| Logo plot time (user's plots) | ❌ +20% / +57% over the estimate; cause found (free-curve definition), fix ⏳ | 2026-12-11 |

### 11.3 Needed, no controller

- ⏳ Fix the `plot_report` maximum speed (10.1 #3).
- ⏳ Re-check the test drawings generate after any placement change (Generate, offline).

### 11.4 Needed on the robot, no photo

Pen lifted unless said. Each can run from Claude's scripts with the user's yes.

1. ⏳ **Pauses at free curves (7.3 known issue):** logo with the pen lifted, at 10%/10% and 30%/50% (the 2026-12-11 logo plots, scale 220%). Ready: `python -X utf8 -m denso_robot_ui.tools.robot_plot_check --scale 220` (dry run), then with `--go`. Expect about 10 ms per point, no pause over 0.15 s caused by a curve definition, and the measured time near the estimate (10.4 s at 30%). Decides 10.1 #5 and then #4.
2. ⏳ **Blending at L/C/S joins against the radius (T1, T17, T18; with T7):** does the controller slow the pen at a join, and does it depend on the arc or curve radius? Pen lifted, 10%/50% then 30%/50%: `python -X utf8 -m denso_robot_ui.tools.robot_plot_check --drawing testdata/robot_tests/T17_line_arc_radii.svg --scale 100 --runs 10/50,30/50` (dry run), then `--go`; the same for `T18_line_curve_radii.svg` and `T1_joins.svg`. Per join it reports the lowest speed within ±2 mm against the cruise speed before it, and the time through ±5 mm against the plan. The feedback is unreliable at speed: the user also judges the joins by eye.
3. ⏳ **T16 the pen as the controller's tool (7.7):** stage A defines tool 9 (not the site's 1 and 2; check on the pendant that 9 is free) with RobSlave TOOL 1151 from the settings' pen offset, selects it with CHANGETOOL 1150 and checks the controller's pose against the app's pen tip (within 1 mm), no motion. Stage B: Move L 30 mm with a 30° pen tilt and back, 5% speed, pen ≥ 30 mm above the paper, with tool 0 and then tool 9; pen tip off the line predicted 1.5 mm and 0 mm. Also checks that @CURRENT_TOOL stays as set after RobSlave moves. Ready: `python -X utf8 -m denso_robot_ui.tools.robot_tool_check` (dry run from the arm's pose), `--static` (stage A), `--go` (A and B). Leaves tool 9 defined on the controller, tool 0 selected.
4. ⏳ **T15 runs 7–8:** the 200 mm line at 100% speed, acceleration 20% and 50%. On hold until error 600C is understood.
5. ⏳ **T3 Command list vs the real run:** logo at 10%; compare the Command list with the moves in `app.log`.
6. ⏳ **T5 speed share per move:** draw 20%, travel 100%; does a queued move keep its own speed after RobSlave restores the old one?
7. ⏳ **T6 queued `@0` Move L stops exactly**, and MotionComp around the stop (with 10.1 #1, probe `record`).
8. ⏳ **T7 dips at S → S and L → L joins** at acceleration 10 / 50 / 100%, 25% speed (probe `record` for the dip depth). Sets `BLEND_SPEED_FACTOR`.
9. ⏳ **T12 speed in tight bends** at 10 / 50 / 100%: does the controller slow down in a tight Move S bend by itself?
10. ⏳ **Feedback polls during the `T0` wait** (10.1 #2): are they safe?
11. ⏳ **T19 PenPlotter 3D model against the real holder:** after the user confirms the model's placement (7.6). Ready: `python -X utf8 -m denso_robot_ui.tools.robot_plot_check --lift 100` (dry run) reports the lowest pen tip, flange and tool (now the model) heights; at the start pose, measure the holder's lowest point above the paper with a ruler and compare. Decides whether the 100 mm lift (section 13) can go.

### 11.5 Needed on the robot, with a photo of the drawing

Pen on paper; photo from straight above with a ruler.

1. ⏳ **T2 free curve against the drawing:** S-curve and ellipse at 10% and 100%. Decides whether the stand-in spline (section 8) matches the controller.
2. ⏳ **T4 Suunto logo with free curves:** 10% and 100%, after 11.4 #1.
3. ⏳ **T14 sharp corners passed through:** rounding at 90°, 135°, 170° at 10% and 50%, with and without stops. Decides the *Stop at sharp corners* default.
4. ⏳ **T8 circle: Move C vs one Move S:** decides the Arcs (C) default.
5. ⏳ **T9 arc accuracy at r 10 / 30 / 100 mm** at 10 / 50 / 100%: the highest speed per radius for a given error.
6. ⏳ **T13 on curves:** T8 and T12 drawings at 25% and 50% with High path accuracy on and off.

## 12. Agents

Working rules for Claude (and other coding agents). AGENTS.md points here.

- **At the start of a session** read this file. **While working** keep sections 5–11 and 13–16 up to date: add findings with the date and source, mark results ✅ / ❌ / ⏳, and remove items that are fixed and committed or out of date. **Never edit sections 1 (Questions & ToDo), 2 (Issues), 3 (Notes) and 4 (Bigger Tasks):** they are the user's; read them only.
- **Robot tests:**
  - When adding a test that needs the controller or robot (section 11), also write its script or test case right away, with a dry run, so a session with the controller is spent on testing only.
  - Run controller and robot tests directly from scripts, so the user doesn't need to press buttons or use the UI. The user helps only where a photo or a human action is needed. Before anything that connects or moves the arm, show the exact action and get the user's yes (Suunto AI policy).
  - Record every robot finding here.
- **Robot feedback can't be trusted.** It is sometimes reliable at low speed but not always, and often misleading at higher speed (coarse, jittery samples with gaps). Use it for timing, stops and rough speed only; judge path accuracy from the ink on paper or the probe's fast `record`, and say so when a conclusion rests on feedback.
- **Code review** (when asked), check at least:
  - dead code and files;
  - possible bugs;
  - refactoring needs;
  - where startup or execution can be made faster (performance).

  Fix trivial bugs straight away; write the other findings to section 10 (Code review).
- **Fixing a bug listed here:** after it is fixed and verified, update this file (move it to 10.2, then out when committed). Ask the user to verify non-trivial fixes.
- **Commit** this file with the normal commits, and update 10.2 when committing: committed items leave 10.2. When asked to commit and push, commit on `main` and push to `origin/main`; no feature branch unless asked.
- **Settings:** every persistent setting goes in the repository-root `settings.json`, loaded at startup and saved on exit through `denso_robot_ui/config.py`. Wire new UI settings into both loading and saving; no other preferences file or registry. Keep transient robot state (connection, motors, commanded targets) out of it. Preserve unrelated settings and replace the file atomically. Scripts that drive the app exit with `os._exit` so they don't save settings. **Exception (user, 2026-12-11):** a tool's own settings (TCP, mounting, parts, tool box) are tool data and go in its folder's `tool.json` (`robot/tool.py`, atomic replace); `settings.json` keeps only which tool was loaded (`TOOL_PATH`). Tests turn the Tool tab's autosave off (`tests/__init__.py`) and use their own temporary tools.
- **UI text:** use the terms in section 9; propose the usual robotics / CNC / plotter term before using a non-standard one, and add agreed terms to section 9.
- **Simulation:** mirror every change to real plotting in the simulation and the 3D view.
- **Tests:** `python -X utf8 -m unittest discover -s denso_robot_ui/tests -t .` (plain unittest; about 6–10 minutes).

## 13. Safety and operating rules

- Someone at the pendant whenever the arm can move. The pendant's emergency stop and the controller's safety inputs are the real stop; the app's Stop (MotionSkip) is a software request.
- Start new things at 10% speed with the pen lifted.
- Every path is checked (reach, joint limits, self-collision) before it is sent; don't turn the guard off for plots on paper.
- Keep J5 away from 0° (wrist singularity) for linear moves and Self-motion.
- Don't try b-CAP slave mode again before DENSO says how to enable it (it stops RobSlave and the motors).
- Never send more than 200 free-curve points per curve (error 26714 stops RobSlave and the motors).
- Avoid heavy jobs on the PC while plotting.
- End of session: motors off, RobSlave stopped, disconnect.
- The PenPlotter tool has a 3D model (since 2026-12-11), but its placement on the flange and the TCP are not yet confirmed (being adjusted; user to explain, 7.6). The collision check is only as good as the model's placement. A joint move that flips the wrist can swing the holder low (near-collision 2026-12-11, 10.1 #8). Until the tool check is verified on the robot, robot tests lift the pen 100 mm (`robot_plot_check --lift 100`), and the dry run's lowest pen tip, flange and tool heights are read before `--go`.

## 14. Controller errors seen

| Code | Text | When | Cause | Cleared by |
|---|---|---|---|---|
| 30718 | System extension is invalid | 2026-12-02, `slvChangeMode` | b-CAP slave mode not enabled | Pendant; then Start RobSlave and Motors ON |
| 26714 (0x685A) | Free curve pass point overflow | 2026-12-03, point 201 | More than 200 points per curve | Pendant (user); app restarted RobSlave and motors |
| 0x685B | Not recorded | 2026-12-10 12:32, frog at 5% | Unknown; curve 3 (45 points) defined while curve 2's pass move ran | Pendant |
| 607D | "607D", level 4 (no other text on the pendant) | 2026-12-10 12:53, logo at 50%, scale 2×; 2026-12-11 14:12, frog at 10% | Unknown. 12-10: arm stopped 0.4 s into a closed free curve, new wrist posture (J4 ≈ +100°). 12-11: stopped 16.6 s in (move 45 of 351, pen down, J5 ≈ 104°), just after the move on curve 20 was sent, while curve 5 was being redefined (the first reuse of curve numbers; curves 1–4 were redefined without trouble). The app then saw the curve definition fail. The user reset it and plotted again at a lower speed. | Pendant (reset) |
| 600C | "Error 600C", level 0 | 2026-12-11, after T15 | Unknown; no b-CAP error; probably at motors off / RobSlave stop / disconnect (guess) | Not recorded |

The app shows a status read refused with an error code as "controller error (HRESULT …); check the pendant", and a stopped RobSlave as such.

## 15. Open questions

| Question | How to settle it |
|---|---|
| What do 600C, 607D and 0x685B mean? | RC7M error list in the controller manual, or the pendant's help screen |
| Does MotionComp briefly report complete between a move and a queued one? | Probe `record` with 1 ms MotionComp reads across a queued `@0` move (11.4 #7) |
| How does the controller's free curve bend between points? | T2 with a photo (11.5 #1) |
| Does High path accuracy help on curves at speed? | T13 on curves (11.5 #6) |
| What does enabling b-CAP slave mode take (option, licence, cost)? | Ask DENSO |
| Change J5 of the saved Logo pose (J5 = 0°, so Self-motion refuses from it)? | User's choice |

## 16. Decisions

| Date | Decision |
|---|---|
| 2026-12-02 | Always send acceleration explicitly (`ExtSpeed [speed, accel, accel]`, default 50%). |
| 2026-12-03 | Arcs and free curves through RobSlave's own variables; no own PAC program needed for now. |
| 2026-12-03 | Free-curve tracks from the drawing's own segments, points placed within 0.05 mm. |
| 2026-12-08 | Keep the split into Move L, C and S (T1 smooth). |
| 2026-12-08 | *Stop at sharp corners* off by default (until T14 says otherwise). |
| 2026-12-10 | Reachability overlay removed. Feedback rate up to 50 Hz. |
| 2026-12-11 | Jog checkbox removed; pose buttons always PTP; Self-motion needs \|J5\| ≥ 10°. |
| 2026-12-11 | Keep 8 mm/s per % speed conversion (T15). |
| 2026-12-11 | One project document (this file); AGENTS.md points here. |
