# Ultra Control: project status


## 1. Questions & ToDo (user only, Claude does not edit)


## 2. Issues (user only, Claude does not edit)

- Generally speaking the improvements needed in pen plotting is not speed (anything between 2-10% is enough), but accuracy (cutting cornerss), non-constant speed (cannot be fully avouided) and especially unwanted stops/pauses during plotting are the areas we should improve

- Currently we try to keep pen angle (around it own axis) fixed to keep curves smooth. Could we allow free movement of pen angle and still keep movement smooth? Would b-Cap Slave help with this one? If we ever implement/try this we need to implement it as a setting, sometimes it´s beneficial to keep angle fixed. Other related improvement is to add setting to keep pen angle perpendicular with drawing. This is usefull is the pen tip is not round.

## 3. Notes (user only, Claude does not edit)

## 4. Bigger Tasks (user only, Claude does not edit)

# Plotter
- Tool support: Tool needs to defined from pendant....
- Plotter allow user to input text (with parameters like speed / acceleration, moves, ..)
- Plotter improvement. How to avoid overshooting or cutting corners when plotting (especially with higher speeds). Could we adjust speed dynamically (inside moves or between moves). Find algorithm to define how "sharp" the curves are. How much direction changes in fucntion of time? Split "tight moves / corners" to own Move commands and control speed move by move? Define by testing what is maximum speed for each kind of curve? Give user new options to define speed "Dynamic - full speed in lines, slow down for bends, super slow on tight bends" or "Maximum accurate - Use the speed of lowest move in all moves". Both options can have then manual controls 1-100% to adjust, default program value could be 50% (and user can finetune it up and down).

# Plasma cutter
- Add suport for defining planes (to allow plotting to any plane, not just constant Z-plane). We need to figure out how to release motors & brakes for this

## 5. About this file

- This is the one living document of the project: how things work, what we know, what is open. Not a diary: git history has the details.
- [README.md](README.md) stays separate: it is the user guide for the app (to be rewritten at the end).
- Sections 1–4 are the user's own. Claude reads them but never edits them.
- Claude keeps the other sections current, removes what is done or out of date, and commits this file with the normal commits.
- ✅ = done or confirmed. ❌ = failed or refused. ⏳ = open or not yet on the robot.
- Exact measurements are kept only where Claude uses them (model constants, test reference values).

## 6. Project target

Study what a second-hand industrial robot arm can do when driven from our own PC app, and build useful demos on it:

- ✅ **Control and simulation:** connect, jog, move, simulate in 3D and check every path before it is sent.
- ⏳ **Pen plotter:** draw SVG/DXF drawings accurately, at an even pen speed and without pauses, with Stop working during a plot. In use; accuracy and timing still being tuned.
  - **End goal: b-CAP slave mode** (the app streams a pose every controller cycle). It needs a controller option we don't have, and it's unclear whether we can get it. Until then the plotter uses RobSlave's Move L, C and S.
- ✅ **Self-motion:** joints move while the pen tip stays in place.
- **Later ideas:** CNC-style work (milling or engraving light materials), sensors on the arm (for example bouncing a ping-pong ball on a paddle), other demos.

Safety stays as it is today: every path is checked before it is sent, Stop works, and the controller keeps the final say on limits and safety inputs.

## 7. Project info

### 7.1 Hardware

| Item | Value |
|---|---|
| Robot | DENSO VP-6242 (SETPRM: VP-6242G; WINCAPS III: `VP-6242 A`, ID 262208) |
| Controller | RC7M-VPG5/6CA-BP, part no. 410200-0590, serial 06N094, built 2011; software 3.300M |
| Mini pendant | MP7/8E3P4, part no. 410100-1633 rev. 10; shows only an error code and level, no text |
| Network | Controller at 192.168.1.101, b-CAP port 5007, WINCAPS port 4112 |
| Pen | PenPlotter tool on the J6 flange; TCP and parts in `tools/PenPlotter/tool.json` |

### 7.2 Controller and RobSlave

- **How b-CAP moves reach the arm:** the b-CAP server writes the target into `P2` and a command into `T0`. The PAC task **RobSlave** (`ROBSLAVE 1.300`) polls `T0`, runs the motion, clears `T0` and sets its state in `I0` (1 doing, 2 done, 3 value in `T1`, −1 error).
- **The app writes RobSlave's variables directly** for what the b-CAP server doesn't translate: Move C (1002, via `J2`, end `J3`), Move S (1003, with `ClrSplinePoint` 10007 and `SetSplinePoint` 10008, points through `J4`), Move L (1001) with a speed share per move, High path accuracy 10086 / 10087.
- **`T0` layout:** X command, Y pose type (0 P, 2 J), Z path (0 `@0`, −1 `@P`, −2 `@E`, n `@n`), Ox via index, Oz end path, Ax end index, Ay completion (0 wait, else NEXT), Az speed (0 keep).
- **Queue:** RobSlave holds one move waiting behind the running one and replies busy (`0x80010004`) to more. Every free-curve point also needs `T0`, so definitions are slow (about 46 ms per point) while a queued move holds it.
- **Free curves:** the RC7 keeps curves 1–20, at most 200 points each. A plot defines its first 20 curves before the first move (arm still), later ones in the background when a number is free again.
- **Free variables:** RobSlave's own `P2`–`P5` / `J2`–`J5`. `P100` and up don't exist. The site's own programs also use `I0`–`I4`, `S0`, `F1`.
- **Controller facts:** `@CURRENT_TOOL` and `@CURRENT_WORK` 0 (poses are flange poses in the base frame); about 40 PAC tasks. Name lists and help aren't available over b-CAP (`0x80004001`).
- **One b-CAP client at a time:** a second connection, even read-only, times out at Service_Start, and the pendant then shows 601F (level 1). So feedback must stay on the moving connection, and the app must be closed while Claude's scripts run.
- **Not available:** b-CAP slave mode (error 30718, option not enabled; ask DENSO before trying again); Move C / S through `Robot_Move` (`0x80070057`); a speed option inside a move (`0x80070057`); fractional numeric pass such as `@0.5` (`0x80070057`).
- **Speed and acceleration:** the app always sends `ExtSpeed [speed, accel, accel]` (one value alone gives speed² / 100 acceleration). Speed: 8 mm/s per % (confirmed). Acceleration about 55 mm/s² per % (fitted, 10.1 #4).
- **Feedback:** reads take about 1.4 ms; at the 50 Hz setting the app gets about 32 Hz. Feedback is also read while RobSlave waits, so gaps are now short (longest about 0.16 s). `MotionComp` reports complete about 70 ms before the final pose arrives.
- **Connecting starts RobSlave;** motors are unchanged. Execute connects, starts RobSlave and turns the motors on; Simulate turns the motors off and stops RobSlave.

### 7.3 Pen plotter

**How it works**

- `svgelements` (SVG) and `ezdxf` (DXF) read the drawing. Each line keeps its own segments (lines, circular arcs, other curves sampled every 0.02 mm). Lines whose ends meet within 0.01 mm are joined.
- Each smooth stretch becomes moves by type: straight line → Move L; circular arc → Move C; other curves → Move S (free curve) through points placed so the app's stand-in spline stays within 0.05 mm of the drawing (section 8).
- Moves split at sharp corners (default 40°). With Blend moves on, joins are passed with `@P`.
- Every waypoint is solved with the app's arm model and checked for reach, joint limits and joint jumps. Generate picks the pen angle (about the pen's axis) with the least wrist travel. *Let the pen angle change* (Advanced) lets the pen turn where no single angle reaches (lines only).
- *Skip unreachable lines* (Advanced, off by default): drops lines with unreachable waypoints and solves the rest again; skipped lines show red in the 3D view.
- The whole toolpath is checked for self-collision at Generate.
- Pen changes: lift and travel in the air (`@P`); the pen stops 1 mm above the paper and goes straight down. The way to the start rises straight up, crosses at a safe height and comes straight down (`plotter/start_path.py`).
- **Corners:** plain blending (`@P`) cuts a 90° corner by about 1.4 mm at 10%, more at higher speed. Options:
  - *Stop at sharp corners*: turns above Sharp corner stop exactly (sharp, no visible ink dot).
  - *Corner rounding* (Advanced, needs Blend moves): DENSO numeric pass `@n`; *Corner distance* in mm (0.354 mm per n, `@1`–`@100`, the `@n` shown beside it); *Apply at* Sharp corners or Every join. Confirmed on paper: `@3` ≈ 1.0 mm, `@10` ≈ 3.5 mm from a 90° corner, so `@1`–`@3` are sharper than plain blending without stopping. `@1` (0.35 mm) is the smallest. Works on Robot_Move J poses and RobSlave Move L/C/S.
  - Settings: `PLOTTER_CORNER_ROUNDING`, `PLOTTER_CORNER_PASS_N` (saved as n), `PLOTTER_CORNER_PASS_ALL`.
- **Plot time estimate** (`plotter/timing.py`): trapezoidal speed per move, reduced speed through blended joins, and waits for free curves not yet defined. Constants fitted to robot runs (10.1 #4).
- **Pauses:** with up to 20 free curves a plot has no definition pauses. With more, a pause is still possible where many short curves come in quick succession and a long one follows (not yet seen on the robot; T24, 11.2 #2).

**Speed at move joins (what the controller does)**

| Join | What happens |
|---|---|
| Inside one Move S | No slowdown, also in tight bends (r 2–5 mm) |
| L → L (`@P`), turns 5–40° | No slowdown |
| L → C / C → L, L → S / S → L, tangent | No stop; slows briefly only at radii around 10 mm or less |
| S → S (queued) | About half speed |
| L → S at a 15–19° turn (logo) | ⏳ Nearly stops (seen once in feedback; not explained) |
| Full stop (sharp corner, pen down / up) | Stop, then the next move |

**Practical:** avoid CPU-heavy jobs on the PC while plotting.

### 7.4 Self-motion

- The Self-motion tab moves the joints at random while the pen tip (TCP) stays in place, until Stop. Each step turns the tool inside a cone around "down" (Tilt limit), or freely with Orientation Free.
- Each step is a chain of short Move L moves (a controller Move L keeps the flange, not the pen tip, on a straight line).
- Start refuses when |J5| < 10° (wrist singularity).
- ✅ On the robot: pen tip within 0.1 mm of its point.

### 7.5 Jogging, poses and moves

- In Execute, only the jog step buttons (+10 / +1 / −1 / −10) move the robot straight away. Target edits wait for the move button (Simulate / Execute / Stop) under the tabs.
- Pose buttons (Settings tab, Poses box) always use a PTP (joint) move: a linear move can't change the arm configuration.
- Settings tab: Interpolation (PTP / Linear), Speed and Acceleration in % (always editable; for targets, Points, poses and Self-motion; the Plotter has its own), High path accuracy (sent once per connection when it changes).
- The self-collision guard checks every path before it is sent. Arc and free-curve moves run only as part of a toolpath checked at Generate.

### 7.6 Simulation, recordings and tools

- Simulate plays moves on the target robot in the 3D view with the plot timing model. Stop leaves the target where it stopped. A completed plot simulation stays at the plot's end and, with Return to start, travels back on the robot's moves at Travel speed. Every change to real plotting is mirrored in the simulation and the 3D view.
- **Every robot plot is recorded** to `logs/plots/<time>_<drawing>/`: `feedback.csv`, `plan.csv`, `run.json`, `analysis.csv`. `python -m denso_robot_ui.tools.plot_report [folder]` summarises one (measured time is plan start to plan end; `to_start_s` and `return_s` apart).
- **The app's feedback is not the real pen track.** Use it for timing, stops and rough speed only. Judge accuracy from ink on paper (photo from straight above with a ruler) or the probe's `record` (a read every ~2 ms).
- `app.log` has every move sent, with times.
- **Scripts** (app closed; dry run unless `--go`; each needs the user's yes):
  - `python -X utf8 -m denso_robot_ui.tools.robot_plot_check [--drawing FILE] [--scale %] [--runs 10/10,30/50] [--lift MM] [--lines-only] [--corner-rounding N] [--go]`: plots through the app's window code with the pen lifted; reports estimate vs measured, pauses, joins, way to the start and return vs Simulate. Results in `logs/plots/plot_check_*.json`.
  - `python -m denso_robot_ui.tools.robot_probe` `info`, `chain`, `rbs`, `record`: speed limited to 25%, moves to 60 mm; Ctrl+C sends MotionSkip.
  - `python -X utf8 -m denso_robot_ui.tools.robot_tool_check [--tool N] [--static | --go] [--offline J1,…,J6]`: T16, the pen as the controller's tool.
  - `robot_feedback_check`: second-connection test; answered (❌, 7.2).
- **Tools:** a tool is a folder under `tools/` with `tool.json` (TCP, mounting, parts, tool box, parameters, formulas; format in `robot/tool.py`) and optional 3D files in mm (STL, OBJ, PLY). The Tool tab loads one and saves every edit to its `tool.json`. Each part with *Collision* on is a convex envelope for the self-collision guard and the way to the start; a tool without parts is its tool box. Formulas are plain arithmetic, never run as Python (`robot/tool.py` `evaluate`).
  - `tools/PenPlotter`: QuickAdapter, PenHolder and Pen (Fusion 360 STL). The Pen part follows `pen_length` and `pen_diameter` by formulas (resting in the holder's 90° V-slot), the TCP is on the Pen.stl tip, and Calibrate moves the Pen part along the flange X. Current values: `tool.json`.
  - `tools/TestTool`: no 3D files; a 40 × 40 × 100 mm tool box, TCP (0, 0, 100) mm.

### 7.7 Kinematics: where the arm's joint angles are computed

- **The app does inverse kinematics on the PC** (`ArmKinematics` in `ui/robot_model.py`). Every waypoint, jog step, pose target and Self-motion step is solved to joint angles there; the app needs them for reach, limits, joint jumps, self-collision and the 3D view.
- **The app sends joint poses** (`J(...)`) for every move. The controller solves only between the points: for Move L and C it keeps the flange (tool 0) on the line or arc. How it interpolates a free curve is unknown (section 8.2).
- **Tool on the controller (not used):** would make Move L and C keep the pen tip on the line. Today the tip leaves the line only while the pen angle changes during a Move L. Test ready: 11.2 #4 (T16).

## 8. Curves

The plot legend shows two kinds of curve that look alike but are different:

- **Drawing: curve**: geometry from the SVG / DXF file, usually Bézier curves.
- **Free curve (Move S)**: a robot motion; the RC7 draws its own smooth curve through up to 200 pass points the app sends.

A drawing curve can only be approximated with Move S, not converted exactly.

### 8.1 Drawing curves (from the file)

- **SVG cubic Bézier** (`C` / `S`): B(t) = (1−t)³·P₀ + 3(1−t)²t·P₁ + 3(1−t)t²·P₂ + t³·P₃. Passes through P₀ and P₃; P₁ and P₂ only pull it into shape.
- **SVG quadratic Bézier** (`Q` / `T`) and **elliptical arc** (`A`; equal radii make it a circular arc).
- **DXF SPLINE**, **ELLIPSE** and polyline bulges become cubic Béziers in ezdxf; ARC / CIRCLE are read as arcs.
- After reading, every curve is sampled every 0.02 mm (`EXACT_STEP_MM`), so it counts as exact.

### 8.2 Free curve (Move S, on the robot)

- **Sent:** 2–200 pass points per curve as joint poses (point 201 raises error 26714). The curve passes through every point.
- **Unknown:** how the controller fills in between points (joint space or along the pen tip, end conditions).
- **The app's stand-in** (`smooth_points` in `plotter/track.py`), used for the preview, the simulation and choosing points: a cubic spline by chord length, "not-a-knot" ends (periodic when closed), C² continuous.

### 8.3 Why the conversion cannot be lossless

1. A Bézier chain (own control points per segment, corners allowed) has more freedom than a C² spline through a limited number of points.
2. A Bézier advances by its own t, the spline by chord length.
3. Circles and ellipses aren't polynomials; that's why circular arcs use Move C.
4. The controller's curve is a black box, and the kinematics bend any curve between joint space and the paper.

### 8.4 What the app does

- Only drawing curves become Move S; straight lines stay Move L and circular arcs Move C. A circle is drawn with arcs; an ellipse is a free curve.
- Points go on the drawing curve, at least every 40 mm and 45° of turn, plus more wherever the stand-in and the drawing differ by more than 0.05 mm (`SPLINE_TOLERANCE_MM`). Neighbouring gaps differ at most 3×. Curves over 200 points are split.
- The gap between the stand-in and the real controller curve can't be computed; T2 measures it (11.3 #1).

## 9. UI terms

Terms follow industrial-robot (DENSO) and CNC / plotter usage. **Rule:** use these terms in every UI text. When a requested text uses a term that is not the usual one in robotics, CNC or plotting, propose the usual term and say why before using it; add agreed terms here.

### 9.1 Glossary

| Term | Meaning |
|---|---|
| Joint (J1–J6) | One robot axis; its position is an angle in degrees. |
| Flange | The J6 mounting face where the tool is attached. |
| TCP (tool center point) | The working point of the tool: here the pen tip. |
| Tool | What is mounted on the flange: a folder under `tools/` (Tool tab: **Load…**), or **No tool** (TCP at the flange). Checked by the self-collision guard and drawn in the 3D view. |
| Mounting | Position and rotation of the whole tool on the flange (rotations X, then Y, then Z). |
| Part | One 3D file of a tool, with its own position, rotation, scale and *Collision*. |
| Tool parameter | A tool's measurement (for example `pen_length`) used by name in formulas. |
| Formula | Computes one part value from the tool parameters (ƒ after the value). |
| Moved by Calibrate | The tool part that Calibrate moves with the TCP; how far is the *Calibration shift*. |
| TCP on a part | The TCP defined as a point on one of the tool's 3D parts, instead of typed. |
| Tool box | A tool without 3D parts, as a box on the flange. |
| Settings (tab) | Connection (IP, port, feedback rate, Connect, Motors, RobSlave), motion (Interpolation, Speed, Acceleration, High path accuracy), Self-collision guard, 3D view and Poses. |
| Motors ON / OFF, RobSlave running / stopped | Settings buttons that show the state (red / green when on) and switch it on click. |
| Target | The pose the robot is asked to move to. |
| Actual | The pose the controller reports (feedback). |
| Pose | A set of joint angles (Settings tab, Poses box: preset positions). |
| Jog | Moving the robot step by step; jog step buttons +10 / +1 / −1 / −10 (mm or °). |
| PTP (joint move) | Every joint moves at once; the tool path is not a straight line. DENSO: Move P. |
| Linear move | The TCP moves in a straight line. DENSO: Move L. |
| Arc move | The TCP moves on a circle through a via point. DENSO: Move C. |
| Free curve | A smooth curve through points. DENSO: Move S. |
| Blending | A move flows into the next without stopping. DENSO: pass motion (@P). |
| Blend point | 3D view legend: where one move flows into the next without stopping. |
| Interpolation | How the path between points is made: PTP (joint) or Linear. |
| Speed (%) | DENSO external speed: a share of the robot's maximum. |
| Speed (mm/s) | Pen (TCP) speed along the path. |
| Units | mm/s (CNC feed) or % (DENSO external speed). |
| High path accuracy | DENSO's mode (SetHighPathAccuracy) that reduces path error. |
| Toolpath | The planned path of the pen: drawing moves plus pen-up travel. |
| Travel move | A pen-up move between lines. |
| Safe height | The pen height above the paper at the start and end. |
| Pen-up height | Height of travel moves above the paper. |
| Paper height | The Z of the paper surface (pen tip touching); default 0 mm. |
| Pen Z | The pen tip's Z target on the Plotter tab, with jog steps. |
| Calibrate (Plotter) | With the pen touching the paper: sets the tool offset along the pen axis so the pen tip is at the paper height. |
| Drawing (Plotter) | The file path row with Browse; the drawing's size below it. |
| Layout (Plotter box) | The drawing, its placement, tolerance, pen axis, paper height, Pen Z and Calibrate. |
| Tolerance | How far a simplified toolpath may deviate from the drawing. |
| Sharp corner | The turn angle where moves split; *Stop at sharp corners* decides whether the arm stops there. |
| Corner rounding | DENSO numeric pass `@n`: the arm blends near the corner without stopping. *Corner distance* sets it in mm (0.354 mm per n). |
| Pen angle | The pen's turn about its own axis. *Let the pen angle change*: the pen may turn where it must. |
| Skip unreachable lines | Plot only the reachable lines; the rest are *Skipped lines* (red in the 3D view). |
| Command list | Every request a plot sends to the controller, in order, with its values. |
| Self-motion | Joint motion that keeps the tool point in place (null-space motion). |
| Orientation | Free / Tool Z down / Tool X down / Tool Y down: locks the tool orientation. |
| Tilt limit | The largest angle the tool axis may lean from straight down. |
| Time remaining | Plot / simulation progress from the plot time estimate. |
| Simulate / Execute | The mode: only the target moves, or the robot moves. |
| Move button | The Simulate / Execute / Stop button under the tabs. |

### 9.2 Spelling

"center" (US, as in the code). "Arcs", not "arches".

### 9.3 Translations

UI texts are English in the code, marked with `self.tr("…")` (or `QT_TRANSLATE_NOOP` outside a class).

1. `pyside6-lupdate denso_robot_ui/ui/*.py -ts denso_robot_ui/translations/ultra_control_fi.ts`
2. Translate the `.ts` file in Qt Linguist (`pyside6-linguist`) or a text editor.
3. `pyside6-lrelease denso_robot_ui/translations/ultra_control_fi.ts` makes `ultra_control_fi.qm`.
4. The app loads the `.qm` for the system language at start-up (`main.py`).

Marked so far: Motion, Connection and status, Angles & target, View settings and the Plotter tab (not yet translated). The other tabs and tooltips still need marking.

## 10. Code review

### 10.1 Open

| # | Item | Status |
|---|---|---|
| 1 | **MotionComp race (unverified):** MotionComp might briefly report complete between a move that ended and a queued one that hasn't started. Comment in `motion_status`. | ⏳ Robot (11.2 #5) |
| 2 | **`plot_report` maximum speed:** absurd values when two samples have almost the same time stamp. Skip pairs closer than a few ms. | ⏳ Offline fix |
| 3 | **Wrist flip on the way to the start:** a joint move to the start pose can flip the wrist and swing the tool low. The way to the start now checks the tool model's lowest point and raises the crossing (up to 250 mm). Still open: prefer a start pose with the current wrist configuration, and confirm the tool model against the real holder (11.2 #6). | ⏳ Robot check |
| 4 | **Timing model fit (2026-12-14 runs), applied:** `ACCEL_MM_S2_PER_PERCENT` 55, `STOP_PAUSE_S` 0.0, `BLEND_SPEED_FACTOR` 0.7, `SPEED_MM_S_PER_PERCENT` 8.0 (estimate error on the fit runs: mean +1%, RMS 5.3%; worst T23 at 30%/50%, −14%). Simulate joint speeds `PREVIEW_JOINT_SPEED_DEG_S` J1–J5 180, J6 300 °/s at 100% (per joint in `motion_preview.plan`). Still open: one blend factor for every join kind (L → S may need less, 11.2 #3); check on drawings outside the fit (11.2 #1). | ⏳ Robot check |
| 5 | `test_points` `connect_with_motors` timed out twice in full runs (two different tests; both passed on rerun). Its wait is now 30 s. | Watch |
| 6 | App exit: a rare freeze on close was fixed (2026-12-10); not proven with a native stack. | Watch |
| 7 | **Safety: Execute can send a running plot simulation's pose** (review 2026-12-14, reproduced with the mock). Simulate / Execute stay enabled during a plot simulation or a Simulate preview, and the simulation keeps writing its pose into the targets. Simulate on the Plotter, switch to Execute, press the move button: the arm goes (PTP) to the simulation's pose, possibly pen-on-paper. Same cause in Simulate: a pose button pressed during a plot simulation loses its target when it ends. Fix: stop `plotter.sim` and `_preview_move` on a mode change, and lock the mode buttons and `_robot_can_take` while either runs (`ultra_window.py` ~621, 1016, 1148). | ⏳ Fix first |
| 8 | **Stop leaves `_stop_requested` set, so the next plot's curves aren't predefined** (review, reproduced on the RobSlave fake). Only a move, `test_prepare` or a disconnect clears it, but a plot defines its first 20 curves before its first move: all are refused, and each Move S then defines its curve when sent (arm still up to seconds: ink dots). The mock ignores the flag, so tests miss it. Fix: a queued worker slot `begin_run` that clears the flag and `_move_cancelled` before `_prepare_splines`; drop the reset in `move_joints` (it can also overwrite a Stop pressed during a send, `denso_client.py:865`). | ⏳ Fix |
| 9 | **Safety: identical free curves share a curve number** (review, mechanism shown on the fake). A curve already defined returns its old number without advancing the rotation; with more than 20 curves, curve k + 20 can then rewrite a number whose Move S is still queued or running, so the arm follows the wrong points. Needs a duplicate path within 20 curves (no de-duplication in the plotter). Fix: the client refuses to clear a number that belongs to a sent, unfinished Move S (or no cache hits within a run). | ⏳ Fix |
| 10 | **`curves_handled` changed from two threads** (`robot_worker.py:370` GUI, `:413` worker): a lost update keeps `_definitions_pending()` true, so every later run waits forever at "defining free curves". Fix: only the worker changes it. | ⏳ Fix |
| 11 | **X / Y / Z jog in Execute sends an IK solution that didn't converge** (traced, not run): near the edge of reach the arm moves at once to the closest pose found, possibly mm off or tilted. Fix: `jog_step` refuses in Execute when the IK didn't converge (`ultra_window.py` ~886, 960). | ⏳ Fix |
| 12 | **Feedback polls inside `_send_arc` can clear `_motion_active`** while a command is still in T0: after Stop, a queued move is then not skipped again (adds to #1). Fix: don't clear it in `motion_status` during a send. | ⏳ Fix |
| 13 | **Estimate and Simulate include the first 20 curve definitions** (about 5 s on the logo), which the robot does before the way to the start; Simulate shows a pause above line 1 that doesn't happen. Fix: leave it out of `total_s` and the simulation; show it apart ("+5 s defining curves"). | ⏳ Fix |
| 14 | **Simulate plays the joint legs of the way to the start at Travel speed**; the robot runs them at max(Draw, Travel). Differs when Draw > Travel. Fix: max(draw, travel) for joint legs in the preview (`plotter_tab.py` ~1489). | ⏳ Fix |
| 15 | **Last robot pose lost after Disconnect:** `clear_state` drops the snapshot, so the next start shows the pose from the shutdown before. Fix: keep the last joints. | ⏳ Fix |
| 16 | **Performance:** Generate builds the track on the UI thread; most of it is `directed_hausdorff` in `_gap_errors` (frog 3.8 s freeze, logo 0.7 s): vectorise or `cKDTree`, and move `tracks()` into `TrackWorker`. Startup: about 1 s parsing the full robot meshes; cache them in the `.npz` like the simplified ones. One read less per curve point in `prepare_spline` (about 15%). | ⏳ |
| 17 | **Dead code:** `PlotterTab._lowest_speed`, `SelfCollisionChecker.pairs`, `denso_client._rbs_variable`, `timing.run_acceleration_mm_s2`, `ViewPanel.panel_changed` and `RobotView.view_mode_changed` (never connected), `setDepthValue` stubs, the `ultra_window.py` alias attributes (`points_view_timer`, `add_point`, …, `poses_page`); wrappers used only by tests (`robot_view.py` "Older calls", `ultra_window.py` Points wrappers, `tool_box_mm`, `drawing.load_drawing`). One-off scripts `robot_feedback_check.py`, `robot_curve_check.py`: keep or delete (user). | ⏳ Cleanup |
| 18 | **Refactor:** split `track.py` (solver into `plotter/solve.py`: then an edit to `robot_moves` no longer re-solves every saved toolpath, `SOLVER_SOURCES` hashes the whole file); split `plotter_tab.py` (toolpath persistence; run and recording); `ultra_window.py` Poses box into its own widget; `robot_view.py` layer classes into a module; one helper for the four "wait while busy" loops in `denso_client.py`. | Later |

**Fit data (motion time in s, measured; plan start to plan end, pen lifted, travel at draw speed; recordings `logs/plots/plot_check_20261214-1130*`–`1132*`, `-1157*`).** Scratch script: `fit_timing.py` rebuilds each run offscreen (mock client) and re-times it.

| Drawing | Settings | 10%/10% | 30%/20% | 30%/50% |
|---|---|---|---|---|
| Suunto-Logo 220% | defaults | 25.83 | – | 10.02 |
| T20 100% | Corner rounding `@6`, sharp | 5.62 | – | – |
| T22 100% | `--lines-only` | 7.17 | 4.37 | 3.00 |
| T23 100% | defaults | 15.02 | 10.74 | 7.51 |
| T15 line 100% | defaults | 3.13 | 1.41 | 1.19 |

Way to the start (joint move, J6 about 360°): 12.9 s measured at 10%, Simulate 20.4 s. Cruise on the 200 mm line: 80.4 mm/s at 10%, 237 mm/s at 30%.

### 10.2 Fixed, not yet committed

- Code review 2026-12-14, trivial fixes: Command list and docstrings say curve numbers 1–20 (were 1–3); `SPLINE_SLOTS` defined once (`plotter/timing.py`); `timing.py` docstring updated to the 2026-12-14 fit.

## 11. Robot tests

Prepared in advance so a session with the controller can start straight away. Drawings are in [testdata/robot_tests/](testdata/robot_tests/), in mm, to be run at scale 100%.

### 11.1 Before any robot test

- Someone at the pendant, ready to stop.
- Claude runs anything on the robot only after the user's explicit yes to the exact action shown. The app must be closed while Claude's scripts run (one b-CAP client).
- Start at 10% speed with the pen lifted (5 mm unless the test says otherwise).
- **Default test settings:** Move types S, C and L on; Blend moves on; Sharp corner 40°; Stop at sharp corners off; Return to start on.
- End of session: motors off, RobSlave stopped, disconnect.

| File | Shape | Moves |
|---|---|---|
| `T1_joins.svg` | Line → S-bend → line; line → two arcs → line, all tangent | L, S, L and L, C, C, L |
| `T2_free_curves.svg` | Bézier S-curve 40 × 20 mm, ellipse 30 × 20 mm | Move S |
| `T5_T6_lines.svg` | Three 40 mm lines, 15 mm apart | Move L, pen down / up and travel |
| `T7_long_curve_and_chain.svg` | 240 mm wave; 36-sided polygon r 30 mm | Two Move S; 36 blended Move L |
| `T8_circle_30mm.svg` | Circle, 30 mm diameter | Four Move C; one Move S with Arcs off |
| `T9_circle_r10/_r30/_r100.svg` | Circles r 10, 30, 100 mm | Four Move C each |
| `T12_tight_bends.svg` | Half turns of r 20, 5 and 2 mm | One Move S |
| `T14_corners.svg` | Four 30 mm lines, turns of 90°, 135°, 170° | Four Move L |
| `T15_line_200mm.svg`, `T15_wave_200mm.svg` | 200 mm line; gentle 200 mm wave | One Move L; one Move S |
| `T17_line_arc_radii.svg` | Line → tangent arc → line, r 1000 … 1 mm | L, C, L each |
| `T18_line_curve_radii.svg` | The same shapes as Bézier curves | L, S, L each |
| `T20_corner_rounding.svg` | Sharp corners: L→L 90° and 135°; arc → line; curve → line | L, L, L; C, L; S, L |
| `T22_join_angles.svg` | Line → line joins turning 5–40° | L, L each (`--lines-only`) |
| `T23_dashes.svg` | 20 dashes of 5 mm | 20 short Move L with lifts |
| `T24_many_curves.svg` | 24 short S-curves, then a 100 mm wave | 25 Move S (more than the 20 the RC7 keeps) |

### 11.2 Open, on the robot, no photo

Each runs from Claude's scripts with the user's yes. Plotting speeds of 2–10% are what matters (section 2), so tests stay at 10%, with 30% only where a speed effect needs a second point.

1. ⏳ **Timing model check on drawings outside the fit (10.1 #4):** after the new constants, `robot_plot_check --drawing <gear or TestVectorImage> --runs 10/10` (dry run, then `--go`): estimate and Simulate's way to the start against measured. Expect within about 5%.
2. ⏳ **More than 20 free curves (T24):** `robot_plot_check --drawing testdata/robot_tests/T24_many_curves.svg --scale 100 --runs 10/10` (dry run, then `--go`). 25 free curves; the long wave (curve 25) follows many short ones. Expect no pause over 0.15 s before it; otherwise define curves earlier.
3. ⏳ **L → S joins nearly stop** (logo, 15–19° turns, seen in feedback 2026-12-14; T22 showed none for L → L): `robot_plot_check --drawing testdata/robot_tests/T1_joins.svg --scale 100 --runs 10/10,30/20` and the logo; per join the lowest speed against cruise. Decides whether the timing model needs a blend factor per join kind. Feedback only, so also by eye.
4. ⏳ **T16 the pen as the controller's tool (7.7):** `robot_tool_check` (dry run), `--static` (define tool 9, compare poses, no motion), `--go` (Move L 30 mm with a 30° tilt, tool 0 then 9). Check on the pendant that tool 9 is free first.
5. ⏳ **T6 queued `@0` Move L stops exactly**, and MotionComp around the stop (10.1 #1, probe `record`).
6. ⏳ **Tool model against the real holder:** `robot_plot_check --lift 100` (dry run) reports the lowest tool point; measure the holder's lowest point at the start pose with a ruler. Decides whether the safety rule in section 13 can go.

### 11.3 Open, on the robot, with a photo of the drawing

Pen on paper, 10%; photo from straight above with a ruler.

1. ⏳ **T2 free curve against the drawing:** does the stand-in spline (section 8) match the controller's curve?
2. ⏳ **T8 circle, Move C vs one Move S (Arcs off):** decides the Arcs (C) default.
3. ⏳ **Corner rounding on a real drawing:** the logo with Corner rounding `@1`–`@3` at every join against plain blending. Decides the Corner rounding default.

### 11.4 Open, no controller

- ⏳ Fix the `plot_report` maximum speed (10.1 #2).
- ⏳ Re-check the test drawings generate after any placement change.

Dropped on 2026-12-14 as no longer useful: tests at 50–100% speed (T9 arc accuracy per speed, T14 at 50%, T15 at 100%, T7 at 100% acceleration; plotting runs at 2–10%), T3 Command list vs `app.log` (the Command list is the code's own record), T5 speed share per move (travel speed equals draw speed in plots), T7 L → L dips (T22: none), T13 High path accuracy on curves (small effect, 5.79 → 5.31 mm on a corner).

## 12. Agents

Working rules for Claude (and other coding agents). AGENTS.md points here.

- **At the start of a session** read this file. **While working** keep sections 5–11 and 13–16 current: add findings as facts (with the source where it matters), mark ✅ / ❌ / ⏳, and remove what is fixed and committed or out of date. **Never edit sections 1–4:** they are the user's; read them only.
- **Robot tests:**
  - When adding a test that needs the controller or robot (section 11), also write its script or test case right away, with a dry run, so a session with the controller is spent on testing only.
  - Run controller and robot tests directly from scripts, so the user doesn't need to press buttons or use the UI. The user helps only where a photo or a human action is needed. Before anything that connects or moves the arm (dry runs included: they connect and start RobSlave), show the exact action and get the user's yes (Suunto AI policy).
  - Record every robot finding here.
- **Robot feedback can't be trusted** for path accuracy (coarse, jittery samples with gaps). Use it for timing, stops and rough speed only; judge accuracy from ink on paper or the probe's fast `record`, and say so when a conclusion rests on feedback.
- **Code review** (when asked), check at least: dead code and files; possible bugs; refactoring needs; where startup or execution can be made faster. Fix trivial bugs straight away; write the other findings to section 10.
- **Fixing a bug listed here:** after it is fixed and verified, move it to 10.2, then out when committed. Ask the user to verify non-trivial fixes.
- **Commit** this file with the normal commits, and update 10.2 when committing. When asked to commit and push, commit on `main` and push to `origin/main`; no feature branch unless asked.
- **Settings:** every persistent setting goes in the repository-root `settings.json`, loaded at startup and saved on exit through `denso_robot_ui/config.py`. Wire new UI settings into both loading and saving; no other preferences file or registry. Keep transient robot state out of it. Preserve unrelated settings and replace the file atomically. Scripts that drive the app exit with `os._exit` so they don't save settings. **Exception:** a tool's own settings are tool data and go in its folder's `tool.json` (`robot/tool.py`, atomic replace); `settings.json` keeps only which tool was loaded (`TOOL_PATH`). Tests turn the Tool tab's autosave off (`tests/__init__.py`).
- **UI text:** use the terms in section 9; propose the usual robotics / CNC / plotter term before using a non-standard one, and add agreed terms to section 9.
- **Simulation:** mirror every change to real plotting in the simulation and the 3D view.
- **Tests:** `py -3 -X utf8 -m unittest discover -s denso_robot_ui/tests -t .` (plain unittest; about 15 minutes). Test settings are patched in `setUp` with `patch.multiple(config, ...)`, so tests don't read the user's `settings.json`.

## 13. Safety and operating rules

- Someone at the pendant whenever the arm can move. The pendant's emergency stop and the controller's safety inputs are the real stop; the app's Stop (MotionSkip) is a software request.
- Start new things at 10% speed with the pen lifted.
- Every path is checked (reach, joint limits, self-collision) before it is sent; don't turn the guard off for plots on paper.
- Keep J5 away from 0° (wrist singularity) for linear moves and Self-motion.
- Don't try b-CAP slave mode again before DENSO says how to enable it (it stops RobSlave and the motors).
- Never send more than 200 free-curve points per curve (error 26714 stops RobSlave and the motors).
- Don't open a second b-CAP connection (refused; pendant error 601F).
- Avoid heavy jobs on the PC while plotting.
- End of session: motors off, RobSlave stopped, disconnect.
- The PenPlotter tool model's placement isn't yet confirmed against the real holder (11.2 #6). Until it is, the collision check is only as good as the model; read the dry run's lowest pen tip, flange and tool heights before `--go`.

## 14. Controller errors seen

| Code | Text | Cause | Cleared by |
|---|---|---|---|
| 30718 | System extension is invalid | b-CAP slave mode not enabled | Pendant; then Start RobSlave and Motors ON |
| 26714 (0x685A) | Free curve pass point overflow | More than 200 points per curve | Pendant; restart RobSlave and motors |
| 0x685B | Not recorded | Unknown; a curve defined while the previous curve's pass move ran (2026-12-10) | Pendant |
| 607D | Level 4 | Unknown; twice during free curves (2026-12-10, 2026-12-11), once while curve numbers were reused | Pendant reset |
| 600C | Level 0 | Unknown; after T15 (2026-12-11), probably at motors off / RobSlave stop / disconnect (guess) | Not recorded |
| 601F | Level 1 | Most likely the refused second b-CAP connection (2026-12-14) | Pendant |
| (none) | b-CAP stops answering: Service_Start never replies | Controller reset the socket during a plain read, then hung (2026-12-14); not caused by the app as far as known | Controller restart |

The app shows a status read refused with an error code as "controller error (HRESULT …); check the pendant", and a stopped RobSlave as such.

## 15. Open questions

| Question | How to settle it |
|---|---|
| What do 600C, 601F, 607D and 0x685B mean? | RC7M error list in the controller manual |
| Does MotionComp briefly report complete between a move and a queued one? | 11.2 #5 |
| How does the controller's free curve bend between points? | 11.3 #1 |
| What does enabling b-CAP slave mode take (option, licence, cost)? | Ask DENSO |
| Change J5 of the saved Logo pose (J5 = 0°, so Self-motion refuses from it)? | User's choice |

## 16. Decisions

| Date | Decision |
|---|---|
| 2026-12-02 | Always send acceleration explicitly (`ExtSpeed [speed, accel, accel]`). |
| 2026-12-03 | Arcs and free curves through RobSlave's own variables; no own PAC program for now. |
| 2026-12-03 | Free-curve tracks from the drawing's own segments, points within 0.05 mm. |
| 2026-12-08 | Keep the split into Move L, C and S. |
| 2026-12-08 | *Stop at sharp corners* off by default. |
| 2026-12-10 | Reachability overlay removed. Feedback rate up to 50 Hz. |
| 2026-12-10 | No cheaper screening in `solve_track_best` (it would change which toolpath is chosen); keep `trimesh` and `pyqtgraph` at startup (3D view). |
| 2026-12-11 | Pose buttons always PTP; Self-motion needs \|J5\| ≥ 10°. |
| 2026-12-11 | 8 mm/s per % speed conversion (confirmed again 2026-12-14). |
| 2026-12-11 | One project document (this file); AGENTS.md points here. |
| 2026-12-14 | Corner rounding set in mm; `@1` (0.35 mm) is the smallest (fractions refused). |
| 2026-12-14 | Live feedback stays on the single b-CAP connection (a second one is refused). |
