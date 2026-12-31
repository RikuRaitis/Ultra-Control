# Ultra Control: project status


## 1. Questions & ToDo (user only, Claude does not edit)

## 2. Issues (user only, Claude does not edit)

## 3. Notes (user only, Claude does not edit)

## 4. Bigger Tasks (user only, Claude does not edit)

# Plotter


# Plasma cutter


## 5. About this file

- The one living document of the project: how things work, what we know, what is open. Not a diary: git history and the recordings (`logs/plots/`, `logs/probes/`) have the details.
- [README.md](README.md) is the user guide for the app.
- Sections 1–4 are the user's own. Claude reads them but never edits them; Claude keeps the rest current and removes what is done or out of date.
- ✅ done or confirmed, ❌ failed or refused, ⏳ open or not yet on the robot. Exact figures only where Claude uses them (model constants, test reference values).

## 6. Project target

Study what a second-hand industrial robot arm can do when driven from our own PC app, and build useful demos on it:

- ✅ **Control and simulation:** connect, jog, move, simulate in 3D and check every path before it is sent.
- ⏳ **Pen plotter:** draw SVG/DXF drawings accurately, at an even pen speed and without pauses, with Stop working during a plot. In use; accuracy still being tuned.
  - **End goal: b-CAP slave mode** (a pose every controller cycle). It needs a controller option we don't have. Until then the plotter uses RobSlave's Move L, C and S.
- ✅ **Self-motion:** joints move while the pen tip stays in place (good enough, 16).
- **Later ideas:** CNC-style work (milling or engraving light materials), sensors on the arm, other demos.

Safety stays as it is today: every path is checked before it is sent, Stop works, and the controller keeps the final say on limits and safety inputs.

## 7. Project info

### 7.1 Hardware

| Item | Value |
|---|---|
| Robot | DENSO VP-6242 (SETPRM: VP-6242G; WINCAPS III: `VP-6242 A`, ID 262208) |
| Controller | RC7M-VPG5/6CA-BP, part no. 410200-0590, serial 06N094, built 2011; software 3.300M |
| Mini pendant | MP7/8E3P4, part no. 410100-1633 rev. 10; shows only an error code and level |
| Network | Controller at 192.168.1.101, b-CAP port 5007, WINCAPS port 4112 |
| Pen | HorizontalHolder (default, stiffer and more accurate; pen 70 mm off J6) or VerticalHolder (pen along J6) on the flange; TCP and parts in the tool's `tool.json` |

### 7.2 Controller and RobSlave

- **How b-CAP moves reach the arm:** the b-CAP server writes the target into `P2` and a command into `T0`. The PAC task **RobSlave** (`ROBSLAVE 1.300`) polls `T0`, runs the motion, clears `T0` and sets its state in `I0` (1 doing, 2 done, 3 value in `T1`, −1 error).
- **The app writes RobSlave's variables directly** for what the b-CAP server doesn't translate: Move C (1002, via `J2`, end `J3`), Move S (1003, with `ClrSplinePoint` 10007 and `SetSplinePoint` 10008, points through `J4`), Move L (1001) with a speed share per move, High path accuracy 10086 / 10087.
- **`T0` layout:** X command, Y pose type (0 P, 2 J), Z path (0 `@0`, −1 `@P`, −2 `@E`, n `@n`), Ox via index, Oz end path, Ax end index, Ay completion (0 wait, else NEXT), Az speed (0 keep).
- **Queue:** RobSlave holds one move waiting behind the running one and replies busy (`0x80010004`) to more, MotionSkip included, until the waiting move starts. So the app queues the next move only shortly before the running one ends (`run_engine`: 0.5 s, 0.15 s while a free curve is defined), and a move behind one already waiting only shortly before that one ends. Every free-curve point also needs `T0`, so definitions are slow (about 46 ms per point) while a queued move holds it.
- **MotionComp** reports complete only after the last queued move, about 70 ms before the final pose arrives.
- **Free curves:** the RC7 keeps curves 1–20, at most 200 points each. A plot defines its first 20 curves before the first move (arm still; about 5 s on the robot for T7, 2026-12-18), later ones in the background when a number is free again.
- **Free variables:** RobSlave's own `P2`–`P5` / `J2`–`J5`. `P100` and up don't exist. The site's own programs also use `I0`–`I4`, `S0`, `F1`.
- **Controller facts:** `@CURRENT_TOOL` and `@CURRENT_WORK` 0 (poses are flange poses in the base frame). Name lists and help aren't available over b-CAP (`0x80004001`). `@SPEED` reads RobSlave's internal speed (100% on 2026-12-18); the app warns under 100%.
- **One b-CAP client at a time:** a second connection, even read-only, times out at Service_Start, and the pendant shows 601F. Feedback stays on the moving connection; the app must be closed while Claude's scripts run.
- **Not available:** b-CAP slave mode (error 30718, option not enabled; ask DENSO before trying again); Move C / S through `Robot_Move` (`0x80070057`); a speed option inside a move (`0x80070057`); fractional numeric pass such as `@0.5` (`0x80070057`).
- **Speed and acceleration:** the app always sends `ExtSpeed [speed, accel, accel]` (one value alone gives speed² / 100 acceleration). Speed: 8 mm/s per %. Acceleration about 55 mm/s² per %.
- **Speed shares** (`T0` Az) set RobSlave's internal SPEED for one move and restore it after. A controller stop in between (60D0 in Self-motion, 2026-12-17) most likely left it at 24.6% until a power cycle. Plots send shares only with Travel ≠ Draw speed: no error, but slower (#28). No shares in continuous motion.
- **Turning the tool:** a Move L that changes the flange's orientation runs no faster than the controller's rotation speed: move time = the longer of the line and the turn. Fitted as about 3 °/s per % of speed and 18 °/s² per % of acceleration (`plotter/timing.py`). VerticalHolder turning the pen about J6: about 30 °/s at 10%.
- **Feedback:** reads take about 1.4 ms; at the 50 Hz setting the app gets about 32 Hz, gaps up to about 0.16 s.
- **Connecting starts RobSlave;** motors are unchanged. Execute connects, starts RobSlave and turns the motors on; Simulate turns the motors off and stops RobSlave.

### 7.3 Pen plotter

**How it works**

- `svgelements` (SVG) and `ezdxf` (DXF) read the drawing. Each line keeps its own segments (lines, circular arcs, other curves sampled every 0.02 mm). Lines whose ends meet within 0.01 mm are joined.
- Each smooth stretch becomes moves by type: straight line → Move L; circular arc → Move C; other curves → Move S (free curve) through points placed so the app's stand-in spline stays within 0.05 mm of the drawing (section 8). *Split free curves at* (default 30°) ends a free curve where the drawing's curve segments meet at a sharper turn.
- Moves split at sharp corners (default 40°). With Blend moves on, joins are passed with `@P`.
- Every waypoint is solved with the app's arm model and checked for reach, joint limits and joint jumps. Generate picks the pen angle (about the pen's axis) with the least wrist travel. It tries every other angle (30° apart) and the neighbours of those that work, and all 24 before it gives up on one angle. Where no single angle reaches everything (both off by default; one angle is always tried first):
  - *Turn pen while up* (`PLOTTER_TURN_PEN_UP`): the pen turns between lines. Lines drawn at different angles meet exactly only if the tool offset is exact.
  - *Turn pen while drawing* (`PLOTTER_TURN_PEN_DRAWING`): the pen turns during a line instead of lifting; that line becomes Move L only, 5° per mm at most.
  - ✅ On the robot pen lifted (H1–H3) and on paper at the inner edge of reach (S10 / S11, 2026-12-18: no error, but the pen drew poorly there). Whether pieces drawn at two angles meet on paper: not yet judged (#25).
- *Rotate pen along line* (`PLOTTER_ROTATE_ALONG_LINE`, off): for a pen tip that is not round; the pen keeps one angle to the line (`solve.along_line_track`). Lines only (Move L); stops and turns on the spot at sharp corners (steps of at most 10°, blended); 180° period; Generate picks the pen's angle to the line.
  - The pen turns at about 29 °/s at 10% (slow). With HorizontalHolder a pen turn needs J1–J5 too, so drawings that turn 180° or more along a curve are out of reach. VerticalHolder draws them with J6 alone (✅ the gear, 6507° of turning, 2026-12-17).
  - Generate refuses waypoints within 5° of J5 = 0° and lines where J5 changes sign (`J5_MIN_DEG`; 607F otherwise). *Lift pen to change arm configuration* can change it in the air.
  - ⏳ J6 range ±360°: a long spiral can run out of J6 (no unwinding in the air yet).
- *Skip unreachable lines* (`plotter/reach.py`, off): every line is drawn as far as the robot reaches, also mid line; the parts left out show red. Lines sampled every 1 mm, 72 pen angles each (closed form); the plan that draws the most wins; then the whole toolpath is solved and collision-checked, refusals blocked and planned again (up to 12 times). The pen stops 1–2 mm before the limit; no piece under 1 mm. Pen-up moves go straight, or round the base where straight is out of reach.
- The whole toolpath is checked for self-collision at Generate.
- **Pen changes:** lift and travel in the air (`@P`); the pen stops 1 mm above the paper and goes straight down, and the arm stops when the pen touches and before it lifts (no ink dots). *Blend pen down and up* (`PLOTTER_BLEND_PEN_CHANGES`, off) uses `@1` instead: no visible difference. The way to the start rises straight up, crosses at a safe height and comes straight down (`plotter/start_path.py`).
- **Wrist at the start:** a plot's joints are turned to the configuration nearest the arm (J6 by whole turns, or the wrist flipped), with every pose within the limits (`nearest_wrist` / `shift_wrist`).
- **Short lines:** three or more lines in a row under 2 mm each are refitted with arcs and lines within 0.05 mm (`SHORT_LINE_FIT_MM`): each queued move costs about 64 ms.
- **Short blended moves** (the gear as 170 arcs and lines of 0.2–3 mm) draw smoothest and fastest with blended corners and no Corner rounding; stopping at every sharp corner costs +60% time.
- **More than 20 free curves:** at most 20 are left when the curves are short; definitions during a plot wait behind queued moves.
- **Corners** (photos of T14, 30 mm lines; accepted as it is, 16): plain blending (`@P`) cuts a 90° corner by about 1 mm at 10%, 3–5 mm at 20% and 4–6.5 mm from 30% on, where the blend takes the whole half move; 135° and hairpin turns more (5.5 and 7–9 mm from 20%). Lower acceleration cuts more; 10% speed with 30% acceleration is nearly sharp. On 30 mm lines the blends of neighbouring corners overlap, so the pen stays 1–3 mm inside the middle lines. Options:
  - *Stop corners sharper [angle]*: turns above it stop exactly (no visible ink dot).
  - *Round corners with [distance] @n* (needs Blend moves, off): DENSO numeric pass, 0.354 mm per n from a 90° corner (`@3` ≈ 1.0 mm, `@10` ≈ 3.5 mm); `@1` is the smallest. On the logo at 10% no visible or time difference from plain blending. Settings `PLOTTER_CORNER_ROUNDING`, `PLOTTER_CORNER_PASS_N`, `PLOTTER_CORNER_PASS_ALL`.
- **Circles** r10 mm were drawn about 0.9 mm inside at 10% and 20% (photos 2026-12-18, rough).
- **Plot time estimate** (`plotter/timing.py`): trapezoidal speed per move, reduced speed through blended joins, waits for free curves not yet defined, at least 64 ms per move, tool turns (7.2). Pass mark ±50% (16); on 2026-12-18 every plot was within −11% to +16%. Simulate plays the same timeline.
- **Estimated pen track** (`plotter/pen_estimate.py`, v2 2026-12-18): corners cut by a quadratic curve that starts s mm before the corner, s from (v² / a) ** 2.1 fitted to the T14 photos, at most half the move; arcs and free curves drawn inside by 2.8e-4 × v² / r (a smoothing along the stroke). Not modelled: overlapping blends on short lines (hairpins come out about 1.5× the model) and the circles' 0.9 mm at 10%.

**Speed at move joins (what the controller does)**

| Join | What happens |
|---|---|
| Inside one Move S | No slowdown, also in tight bends (r 2–5 mm) |
| L → L (`@P`), turns 5–40° | No slowdown |
| L → C / C → L, L → S / S → L, tangent | No stop; slows briefly only at radii around 10 mm or less |
| S → S (queued) | About half speed |
| L ↔ S at 15–22° turns | Slows to 0.3–0.5 of cruise, sometimes nearly to a stop; under 12° no slowdown |
| Full stop (sharp corner, pen down / up) | Stop, then the next move |

**Text plotting** (Text plotting tab, 2026-12-18): text with font, size (capital height in mm), bold, italic, alignment and line spacing per paragraph; the preview shows the pen's exact strokes. Single-line fonts are the Hershey fonts (`denso_robot_ui/fonts/hershey`, notice in `hershey.txt`; ASCII plus ä ö ü å é built from marks); *Outline font* traces one of the computer's fonts (both edges of each stroke, about twice the plot time). *Fill* (outline fonts, per letter, 2026-12-29, `plotter/text_fill.py`): Hatch, Cross-hatch, Wave, Circles or Solid (hatch 0.3 mm apart) with Spacing and Angle; the pattern is cut to the letter by the nonzero rule (holes stay empty), every fill line ends *Inset* inside the outline (per letter, 0 to 2 mm, default 0: up to the outline; user 2026-12-30, a fixed 0.15 mm inset left visible gaps at shallow angles) and is drawn on its own, all parallel lines the same way (joins between them made a zigzag inside some letters, user 2026-12-29; so every fill line is a pen lift), and each letter's fill is drawn before its outline. Waves and circles are polylines of segments under 1.5 mm, which the Plotter refits with arcs and lines. Fill makes a plot several times longer (*SUUNTO* at 25 mm, five letters filled: 3.9 m of line, measured with the earlier 0.15 mm inset, against 0.75 m outlines only); ⏳ not yet plotted on the robot. *Add to workspace* adds the text to the Plotter's workspace; *Edit text* (Plotter) opens it again, *Update in workspace* changes it in place.

**Surface** (Surface tab, user 2026-12-30, `plotter/surface.py`, `ui/surface_tab.py`): flat surfaces taught with the pen tip; 3 or more points per surface (Execute: the robot's pen tip, Simulate: the target's; each point keeps its joints for *Recompute from joints*), typed, deleted, reordered or added later. The plane is a least-squares fit; *flatness* is the largest point distance from it (warning over 0.5 mm, a value chosen, not measured); points closer than about 5 mm across or in a line are refused. The normal points up for a surface facing up, towards the robot's axis for a steep one; *Flip normal* turns it. **Ground** (Z 0) is a built-in surface that is always there; plotting is always on a surface (*Plot to*; Paper height and Tilt removed 2026-12-31, old settings become a surface "Paper"): `frame()` is the plane under the paper sheet's centre, its X / Y the robot's X / Y tilted onto it, so the toolpath, Simulate, the 3D view, Calibrate and plotting are unchanged and the pen stays perpendicular (up to 80° from level). *Generate reach line* works out the loaded tool's reach on a surface in the background and is kept with it. *Orientation: Perpendicular* (Angles & target) holds the tool perpendicular to the *Surface* chosen there; X / Y / Z stay robot coordinates. The 3D view draws a disc of 50 cm radius round each surface (`DISC_RADIUS_MM`); the guard takes the plane without an edge. *Jog along the normal* (Surface tab) moves the pen tip straight towards or away from it with the Interpolation setting. Workspace files keep the surface (name and points). Curved surfaces: a later step (per-waypoint normals through solve, track, timing, collision and the pen-track estimate). ⏳ Not yet tried on the robot.

**Workspace** (Plotter tab, 2026-12-29, `plotter/workspace.py`, `ui/workspace_box.py`): several objects (SVG / DXF drawings and texts), each with its own X, Y, Rotation and Scale, plotted together with the same settings. Before Generate they are merged into one drawing (moving, turning and scaling the same in X and Y keeps lines and arcs exact), so the toolpath, Simulate, the 3D view and plotting are unchanged; objects are drawn one after another in list order (*Skip unreachable lines* plans its own order). In the 3D / 2D view (`ui/selection.py`): click selects an object, point, the paper or a surface (one at a time, shown in its tab too, highlighted yellow; a workspace object gets a yellow frame and faint fill that show whatever the View panel hides), Shift + drag / right-drag / wheel move, rotate and scale the object under the cursor, Del deletes, Ctrl+Z brings back the last deleted, Esc clears the selection. Saved in `settings.json` as `PLOTTER_WORKSPACE` (older `PLOTTER_DRAWING` settings restore as one object) and in `*.workspace.json` files (objects and placements and the surface; no plot settings). Moving any object makes the whole toolpath stale: Generate solves every object again. ⏳ Not yet plotted on the robot.

**Start from move** (user 2026-12-31, *Start from* box, `start_at` in `plotter/resume.py`): the plot starts at a chosen robot move, 0 (the default, the whole plot) to the last move that draws. The arm goes there at Safe height; a move on the paper starts with the pen coming down where it begins, also mid-line; a pen-up right after a line is left out. Simulate, Go to start, the command list and the time left follow it; Return to start still goes to the drawing's own start. The place is a yellow dot in the 3D view. Not saved; a new toolpath sets it to 0. The numbers are the toolpath's moves, not those in a run's status text, which counts the way to the start too. Tested on the mock only. ⏳ Robot.
**Pause** (user 2026-12-31, `ui/pause.py`): the arrow beside the move button while a plot, Go to start, point run, cycle, single move, Self-motion or simulation runs. The arm stops as with Stop (a MotionSkip, so up to about 0.5 s later when a move waits); the motors stay on and the pen stays where it stopped, on the paper too. The button then says Continue (the arrow offers Stop). A plot goes on as after an error (below), from where the pen came to rest, also when the arm was jogged away meanwhile; a point run goes on to its next point, a single move is sent again, Self-motion starts again from the pose it is in, a simulation runs on. **Settings during a paused plot** (user 2026-12-31): speeds, acceleration, Blend moves, corner stops and rounding, Blend pen down and up and Return to start can be changed and hold for the rest of the plot (`_with_new_settings` in `plot_run.py`; also after an error, and in a paused simulation); the moves go to the same places. What needs a new toolpath is locked until Stop. Dropped when another move starts, the mode changes or the connection ends (a plot: also when the toolpath or tool changes). Not for the Test tab. Tested on the mock only. ⏳ Robot.
**Continue after an error** (user 2026-12-31, `plotter/resume.py`, `ui/plot_run.py`): a plot that stopped on an error (not on the user's Stop) keeps its run; the arrow beside the move button offers Stop (default) or Continue. Continue connects, starts RobSlave, turns the motors on and sends what is left, **moving as soon as the robot is ready** (it waits 0.5 s first, so it never acts on feedback from before the error): lift, cross at Safe height, down on the line at the pen's place by the feedback. A line or arc is cut at its last waypoint before that point (about 2 mm drawn twice), a free curve at the point itself with extra pass points (the app's stand-in curve stays within 0.15 mm). In the air: from the start of the move it was in. The way back is checked for self-collision move by move. Lost when the app closes or the toolpath or tool changes. Tested on the mock only. ⏳ Robot: the feedback lags about 70 ms, so where the pen comes down has to be seen on paper.

**Practical:** avoid CPU-heavy jobs on the PC while plotting. The pen draws poorly near the inner edge of reach (about 120–150 mm from the robot's axis, HorizontalHolder); 30 mm further out it draws well (S10 / S11, 2026-12-18).

### 7.4 Self-motion

- The Self-motion tab moves the joints at random while the pen tip (TCP) stays in place, until Stop. Each step turns the tool inside a cone around "down" (Tilt limit), or freely with Orientation Free. Start refuses when |J5| < 10°.
- Each step turns through up to 4 orientations, solved with the pen tip fixed every 2.5° and sent as one free curve through those joint poses; steps join without a corner (`hermite_turn`).
- Steps are planned in a separate process, two ahead, and run as one open-ended run (`start_moves(open_end=True)`, `extend_moves`), each queued blended behind the one before, at one external speed per run (`run_speed`), no speed shares. The run engine holds each step until shortly before the one ahead ends, from the plan or the feedback.
- ✅ On the robot (2026-12-18, HorizontalHolder, 10%): Stop 0.39–0.56 s, never refused; one 0.22 s standstill at one join in one run, not seen by eye. The pen tip is 1.7–3.2 mm off its point by the feedback (not trusted).

### 7.5 Jogging, poses and moves

- In Execute, only the jog step buttons (+10 / +1 / −1 / −10) move the robot straight away. Target edits wait for the move button (Simulate / Execute / Stop) under the tabs.
- Pose buttons (Settings tab, Poses box) always use a PTP (joint) move.
- Settings tab: Interpolation (PTP / Linear), Speed and Acceleration in % (for targets, Points, poses and Self-motion; the Plotter has its own), High path accuracy (sent once per connection when it changes).
- The self-collision guard checks every path before it is sent: the arm, the tool, and the ground (Z 0 mm). The tool and links 2–6 may be at most 1 mm below it (the pen on the paper); an arm already lower may only move up. The Settings tab has a checkbox per surface: Ground on by default, taught surfaces off until ticked (then the arm and tool stay on the normal's side of the plane). The Pen Z jog steps on the Plotter tab never check the ground or the surfaces, so the pen can always be lowered for Calibrate. Arc and free-curve moves run only as part of a toolpath checked at Generate.

### 7.6 Simulation, recordings and tools

- Simulate plays moves on the target robot in the 3D view with the plot timing model. Every change to real plotting is mirrored in the simulation and the 3D view.
- **Every robot plot is recorded** to `logs/plots/<time>_<drawing>/` (`feedback.csv`, `plan.csv`, `run.json`, `analysis.csv`); `python -m denso_robot_ui.tools.plot_report [folder]` summarises one. `app.log` has every move sent, with times.
- **The app's feedback is not the real pen track.** Use it for timing, stops and rough speed only. Judge accuracy from ink on paper or the probe's `record` (a read every ~2 ms).
- **Scripts** (app closed; dry run unless `--go`; each needs the user's yes):
  - `robot_plot_check [--drawing FILE] [--scale %] [--runs 10/10,30/50] [--lift MM] [--lines-only] [--no-arcs] [--no-lines] [--no-free-curves] [--tolerance MM] [--rotate-along] [--corner-rounding N] [--blend-pen-changes] [--split-curve DEG] [--at X,Y[,RZ]] [--shift DX,DY] [--stop-after S] [--skip-unreachable] [--turn-up] [--turn-drawing] [--tool NAME] [--high-path-accuracy on|off] [--mock] [--go]`: plots through the app's window code; reports estimate vs measured, pauses, joins, the way to the start and return vs Simulate (`logs/plots/plot_check_*.json`). `--stop-after` counts from the first move sent.
  - `robot_self_motion_check [--steps N] [--speed %] [--at X,Y,Z] [--stop-after S] [--tool NAME] [--mock] [--go]`: Self-motion as one run; pass: pen tip within 4 mm by the feedback, no standstill over 0.3 s, still within 1 s of Stop.
  - `robot_close_check [--times N] [--mock | --go]`: opens, connects and closes the app; no motion.
  - `robot_probe` `info`, `chain`, `rbs`, `record`: speed limited to 25%, moves to 60 mm; Ctrl+C sends MotionSkip.
  - `robot_tool_check`, `robot_pen_turn_check`: the pen as the controller's tool (dropped test) and the pen's turn rate.
  - All are `py -3 -X utf8 -m denso_robot_ui.tools.<name>`.
- **Tools:** a folder under `Plotter tools/` with `tool.json` (TCP, mounting, orientation, parts, tool box, parameters, formulas; format in `robot/tool.py`) and optional 3D files in mm (STL, OBJ, PLY). The Tool tab saves every edit to its `tool.json`. Parts with *Collision* on are convex envelopes for the guard; a tool without parts is its tool box. Formulas are plain arithmetic, never run as Python.
  - `HorizontalHolder` (default), `VerticalHolder`, `TestTool` (a 40 × 40 × 100 mm box). By formulas the pen rests in the 90° V-slot with its tip fixed; Ø6–19.5 mm (Ø7 vertical). Calibrate moves the pen part along the pen; calibrate after every remount (HorizontalHolder TCP X 79.7 mm, 2026-12-17).
  - `reach.svg` in a tool's folder: its Reach limit, made by `plotter/reach_map.py` (Update reach limit on the Tool tab, about 3 minutes). HorizontalHolder 119–470 mm from the axis, VerticalHolder 139–429 mm, TestTool 131–418 mm.

- **Flow line generator** (user, 2026-12-31): standalone tool in [tools/flow_line_generator/](tools/flow_line_generator/README.md) that makes line artwork as SVG files (its README is the guide). It imports nothing from the app and never connects to the robot. The same seed, settings and modifiers must always give the same file: raise `GENERATOR_VERSION` when a change alters old drawings. New settings whose defaults change nothing need no new version. It has eight presets (fire and smoke too), layers that go over and under each other, settings per layer, scale and move of the artwork, and the artwork's name and artist. Checked: the app's SVG import reads the first four presets with nothing skipped (Folded ribbons, 118 m, in about 8 s). ⏳ Not checked: import of the newer presets, a plot on the robot.

### 7.7 Kinematics

- **The app does inverse kinematics on the PC** (`ArmKinematics` in `ui/robot_model.py`) for every waypoint, jog step, pose target and Self-motion step, and sends joint poses (`J(...)`). The controller solves only between the points: Move L and C keep the flange on the line or arc; how it interpolates a free curve is unknown.
- The pen as the controller's tool is not used (dropped 2026-12-15); the tip leaves the line only while the pen angle changes during a Move L.

## 8. Curves

- **Drawing curve:** geometry from the SVG / DXF file (cubic and quadratic Béziers, elliptical arcs; DXF SPLINE, ELLIPSE and bulges become cubic Béziers; ARC / CIRCLE are arcs), sampled every 0.02 mm (`EXACT_STEP_MM`).
- **Free curve (Move S):** a robot motion; the RC7 draws its own smooth curve through 2–200 pass points sent as joint poses (point 201 raises error 26714). How it fills in between the points is unknown.
- **The app's stand-in** (`smooth_points` in `plotter/track.py`): a cubic spline by chord length, not-a-knot ends (periodic when closed). Points go on the drawing curve at least every 40 mm and 45° of turn, plus more wherever the stand-in and the drawing differ by more than 0.05 mm (`SPLINE_TOLERANCE_MM`); neighbouring gaps differ at most 3×; curves over 200 points are split.
- The conversion can't be lossless (a Bézier chain has more freedom than a C² spline; the controller's curve is a black box), but on paper the controller's curves match the drawing (T2). Only drawing curves become Move S; circles are drawn with arcs (Move C).

## 9. UI terms

Terms follow industrial-robot (DENSO) and CNC / plotter usage. **Rule:** use these terms in every UI text. When a requested text uses a term that is not the usual one in robotics, CNC or plotting, propose the usual term and say why before using it; add agreed terms here.

### 9.1 Glossary

| Term | Meaning |
|---|---|
| Joint (J1–J6) | One robot axis; its position is an angle in degrees. |
| Flange | The J6 mounting face where the tool is attached. With No tool the Cartesian X / Y / Z on Angles & target are the flange's; with a tool, its TCP's. |
| Plotter page | One page: Workspace, Plot to, Toolpath (Speed and smoothness, Accuracy, Reach, Other), Limits; Command list, Generate toolpath and Go to start at the bottom. Number fields have sliders; special values (Draw, Auto, N/A) sit at the slider's left end. |
| Help card (Plotter settings) | Hovering over a setting's label or field shows its card: what it does, its effect (Speed ↑, Accuracy ↓, Reach ↑), the normal value, what it needs and the robot test results. A setting that does nothing now is greyed out and its card says why first. |
| Draw (Travel speed, Acceleration) | Travel speed turned below its lowest speed: travel moves at the draw speed (the default). Plot acceleration turned below Auto: the acceleration % is the draw speed's %. |
| TCP (tool center point) | The working point of the tool: here the pen tip. |
| Tool | What is mounted on the flange: a folder under `Plotter tools/`, or **No tool** (TCP at the flange). |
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
| Mouse and keys | The pop-up of the "?" button in the 3D view: every mouse and key control there. |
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
| Plot to | Plotter tab: the surface plotted on, the paper sheet on it and Pen Z with Calibrate. |
| Paper sheet | A paper size (A5–A1, Letter, Legal) shown in the 3D view where the real sheet lies (Paper, Paper X / Y, Paper rotation; Shift + drag moves it, Shift + right-drag rotates it). A visual aid only; not the Paper outline (the selected object's bounding rectangle). |
| X-ray (3D view) | On, the drawing, toolpath, pen tracks, paper sheet, reach lines, surfaces, points, names and markers show through the robot; off, the robot hides them (its own axes and joint centres always show). Saved as `VIEW_XRAY`. |
| Reach limit | The line in the 3D view around where the selected tool's pen tip can touch the paper (Tool tab, Update reach limit; `reach.svg`). A guide only: Generate checks every drawing. |
| Pen Z | The pen tip's height above the surface plotted on (*Plot to*). Its jog steps move along the normal, the pen perpendicular, not checked against the ground or the surfaces. Execute refuses them when the pen is more than 1° off. |
| Calibrate (Plotter) | With the pen touching the paper: sets the tool offset along the pen axis so the pen tip is on the surface. Execute: from the robot's pen tip; Simulate: from the target's. |
| Estimated pen track | A line in the 2D / 3D view: where the pen is likely to draw with the current settings, corners cut and curves drawn inside at speed. An estimate (v2), not measured mm. |
| Workspace (Plotter) | The objects plotted together, in list order, with the same settings; saved as a workspace file (`*.workspace.json`). Was the Drawing box (one drawing) until 2026-12-29. |
| Surface | A flat surface the pen draws on, taught with 3 or more pen-tip points (Surface tab). Robotics: a user frame or work object; DENSO: work coordinates. |
| Normal (surface) | The direction straight out of a surface, to the side the pen comes from. |
| Flatness | The largest distance of a surface's points from its fitted plane. |
| Perpendicular (Orientation) | Angles & target: the tool's axis is held perpendicular to the chosen surface; Free: any orientation. |
| Reach line | A surface's own reach limit: where the loaded tool's pen tip reaches it (*Generate reach line*, Surface tab). |
| Jog along the normal | Surface tab: jog steps that move the pen tip straight towards or away from the surface. |
| Object (workspace) | One drawing (SVG / DXF) or text in the workspace, with its own placement (X, Y, Rotation, Scale). The *selected* object is the one the placement fields edit. |
| Tolerance | How far the toolpath may deviate from the drawing where curves are fitted with lines and arcs. N/A when nothing uses it. |
| Sharp corner | A join that turns more than the angle in *Stop corners sharper [angle]*: ticked, the arm stops there; Round corners at sharp corners and Rotate pen along line use the angle too. Turns inside one smooth curve or arc never count. |
| Split free curves at | Where the drawing's curve segments meet at a sharper turn, the free curve ends and a new one starts. Joins between a curve and a line or arc always end it. Needs Free curves. |
| Corner rounding | DENSO numeric pass `@n`: the arm blends near the corner without stopping. Plotter row *Round corners with [distance] @n at [Sharp corners / Every join]*: the distance in mm, 0.354 mm per n. |
| Blend pen down and up | The pen lands and lifts while the arm moves (numeric pass `@1`), instead of stopping on the paper. |
| Pen angle | The pen's turn about its own axis. *Turn pen while up* / *Turn pen while drawing*: the pen may turn where one angle does not reach everything. |
| Rotate pen along line | The pen turns with the line's direction, keeping one angle to the line (CNC: tangential tool control). For a flat or square pen tip. |
| Skip unreachable lines | Draw every line as far as the robot reaches and leave out the rest, also mid line; the parts left out are *Skipped lines* (red). |
| Command list | Every request a plot sends to the controller, in order, with its values. |
| Self-motion | Joint motion that keeps the tool point in place (null-space motion). |
| Orientation | Tool tab: the tool axis along the pen (`tool.json`). Angles & target: Free or Perpendicular to the chosen surface. |
| Ground | The built-in surface at Z 0 mm of the robot coordinates; can't be moved or deleted. |
| Start from move | The robot move the plot starts from; 0: the whole plot. |
| Pause | Arrow beside the move button while something runs: the arm stops where it is, at once, and what is left is kept. The pen stays down. |
| Continue | After Pause, or after a plot stopped on an error: go on from where it stopped (move button). |
| Tilt limit | The largest angle the tool axis may lean from straight down. |
| Time remaining | Plot / simulation progress from the plot time estimate. |
| Sent to the robot | Under the plot progress in the 3D view: moves sent to the controller so far, of the moves in the run; ahead of the progress by the moves queued. Not shown in a simulation. |
| Simulate / Execute | The mode: only the target moves, or the robot moves. |
| Move button | The Simulate / Execute / Stop / Continue button under the tabs; its arrow offers Pause, or Stop / Continue. |
| Single-line font | A font drawn as single strokes (CNC engraving: stroke font, Hershey font); the pen draws each stroke once. |
| Outline font | A normal computer font; the pen traces the outline of each letter. |
| Text size | The height of a capital letter (cap height), mm. |
| Fill | A pattern drawn inside the letters of an outline font (plotter usage: fill, hatching): Hatch, Cross-hatch, Wave, Circles, Solid; *Spacing* between its lines, *Angle* of its lines, *Inset*: how far inside the outline its lines end. The user's first name for it was "colored". |
| Limit speed and acceleration to 20% | *Limits* (Plotter tab): the speed fields and their sliders end at 20% of the robot's maximum. On by default. |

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
| 25 | **Turn pen while up as the default?** Turning works on the robot (H1–H3 lifted; S10 / S11 on paper, no error), but at the inner edge of reach the pen drew poorly, and 30 mm further out the drawing needs no turning. Whether pieces drawn at two angles meet on paper is not judged yet. | ⏳ Robot (11.4 N4) |
| 26 | **Generate is slow for a large drawing partly out of reach** with *Skip unreachable lines* and both turn settings on (frog, profiled 2026-12-18: 845 s; planner 709 s, of it collision tests 266 s; final collision check 198 s). Done 2026-12-18, same results: the final check tests poses in batches with the guard's own quick tests first (`clear_many`; 4× faster on a 3000-waypoint path), the planner's collision test runs in float32 in chunks (116 s → 48 s on the frog's 178 957 recorded poses). Frog on the mock, same script: 914 s before, 489 s after. 2026-12-29, same toolpath (pen angle 345°, joints within 3e-12°): the frog placed within reach (whole drawing solved) took 122 s on the mock, now 35.5 s; of it 82% was the waypoint IK one pose at a time. Generate now screens every pen angle and wrist in one batched IK per waypoint (`solve._solve_many`, `VP6242Model.solve_flange_poses`), and once the best candidate fails the collision check, solves the next `FULL_BATCH` (4) together; with Show search on, one at a time as before. Left: the planner's search (`_draw`, `_poses`, `_landing`, `_fly`) for a drawing partly out of reach; not re-measured (the 2026-12-18 placement is no longer in settings.json). Wall times on this PC vary a lot between runs; compare old and new code in one run. | ⏳ Open |
| 28 | **Moves with a speed share send slower** (B12: +48%, a move every 0.20 s). Cause not looked at; Travel = Draw kept (16). | ⏳ Open, low |
| 32 | **Corners in free curves:** split at each corner (P9) or one free curve through them (P10): by eye on the photos the same (not measured). Later maybe a radius rule: a bend tighter than some radius inside one curve counts as a corner. | ⏳ Low |
| 33 | **Estimated pen track v2** (7.3): overlapping blends on short lines (hairpins about 1.5× the model) and the circles' 0.9 mm at 10% (lag or a calibration offset?) are not modelled; the (v² / a) ** 2.1 law is fitted on 30 mm lines only and predicts cuts of 10 mm at 30% on 60 mm lines (untested). | ⏳ Robot (11.4 N1–N3) |

### 10.2 Fixed, to be verified

Committed; ⏳ waits for the user or the robot.

- **Generate never finished on a drawing that fits at few pen angles** (user 2026-12-31, *Still Breathing 2026*, 3410 lines, 29 m: over 32 min, then cancelled). Only 195° and 345° work, and the search tried every other angle and gave up, so the slow line-by-line planner took over. Now all angles are tried first: 42 s on the mock with the user's settings (self-collision check 26 s, building the toolpath 10 s). The planner's quick step also asks the collision guard itself where the quick test sees a collision. ⏳ User to verify in the app.
- **Adding a large drawing froze the app** (`folded_lines_a4.svg`: 17 325 curves, 131 m; over 105 s in the profiler, now 6.7 s on the mock). The drawing's centre was worked out from all its points again for every piece placed (`Drawing.bounds` is now cached). The SVG is also read once instead of twice, curves are sampled in one call each, and the preview is thinned before it is placed and not redrawn when only the selection changes. Same points as before in 27 test drawings (one curve of the frog has one 0.02 mm sample more or less). Moving this drawing by a field still takes about 2 s a step. ⏳ User to verify in the app.
- **Generate is faster** (#26): closed-form arm solutions in a batch (`plotter/arm_ik.py`), a quick plane test before the guard's exact test, and with *Turn pen while up* the pen angle planned line by line. On the mock: `flow_lines_a4.svg` about 7 min → 20.6 s; `folded_lines_a4.svg` 55.5 s as 697 kB, 44 s as the simplified 239 kB file it is now.
- **Plotter tab, Ground, surfaces, selection in the 3D view, Continue after an error** (user's list of 2026-12-31; 7.3, 7.5, 9.1). Checked with the tests on the mock and rendered pictures. ⏳ User to verify in the app; nothing of it tried on the robot.
- **The ways to and from the start are checked for self-collision** (user 2026-12-31): Generate's check covers the toolpath only, but every move after the first counted as checked, so of the crossing to the start and the return only the pen's and tool's height was checked. Now the worker checks each of these moves as it sends it, for a plot, *Go to start* and Continue. One that would collide is not sent and the run stops there. ⏳ Robot: not run yet.
- **3D view: X-ray and the View list** (user 2026-12-31): X-ray off, the robot hides everything behind it (points, names, markers, surfaces and reach lines too), and a hidden point cannot be clicked. The View list has one checkbox per surface, nothing nested; the surfaces' shared style opens by right-clicking a surface row. ⏳ User to verify in the app.
- **Plot stopped by 0x685B** (robot, 2026-12-31; section 14): a curve number is now defined again only when all curves joined to it have ended too (at most 10; `curve_released_after` in `plotter/timing.py`, used by the run and the estimate). ✅ Robot 2026-12-31: `folded_lines_a4.svg` from move 1074 ran past the joined curves of lines 227, 228 and 238 without an error.
- **"Robot moved during self-collision check"** (robot, 2026-12-31, four times: the way to the start, Continue): a side effect of checking these ways. MotionComp comes while the arm still settles (up to 0.04° in 0.1 s; the check allows 0.01°). The worker now waits until the arm stands still (normally 0.05–0.15 s, at most 1 s) before it checks such a move. ⏳ Robot: *Go to start* from away, in one go.
- **Start from move** slider on the Plotter tab (user 2026-12-31; 7.3). ✅ Robot 2026-12-31: went on from move 1074 (line 227) after a restart. ⏳ User: does the line meet on paper?
- **Pause** beside the move button (user 2026-12-31; 7.3, `ui/pause.py`). Continue now also waits for feedback newer than the press. ⏳ User to verify; robot not run yet.
- **Settings changed during a pause** (user 2026-12-31; 7.3). ⏳ User to verify; robot not run yet.
- **Qt warning at start** (`QWidget::mapTo(): parent must be in parent hierarchy`, user's log 2026-12-31): the tab titles were aligned once while the window was still being built. That call is now skipped; the first resize aligns them. The warning was harmless.

## 11. Robot tests

Prepared in advance so a session with the controller can start straight away. Drawings are in [testdata/robot_tests/](testdata/robot_tests/), in mm, to be run at scale 100%.

### 11.1 Before any robot test

- Someone at the pendant, ready to stop.
- Claude runs anything on the robot only after the user's explicit yes to the exact action shown. The app must be closed while Claude's scripts run (one b-CAP client).
- Start at 10% speed with the pen lifted (5 mm unless the test says otherwise).
- **Default test settings:** Move types S, C and L on; Blend moves on; Stop corners off; Round corners off; Return to start on.
- End of session: motors off, RobSlave stopped, disconnect.

| File | Shape | Moves |
|---|---|---|
| `T1_joins.svg` | Line → S-bend → line; line → two arcs → line, all tangent | L, S, L and L, C, C, L |
| `T2_free_curves.svg` | Bézier S-curve 40 × 20 mm, ellipse 30 × 20 mm | Move S |
| `T5_T6_lines.svg` | Three 40 mm lines, 15 mm apart | Move L, pen down / up and travel |
| `T7_long_curve_and_chain.svg` | 240 mm wave; 36-sided polygon r 30 mm | Two Move S; 36 blended Move L |
| `T8_circle_30mm.svg` | Circle, 30 mm diameter | Four Move C |
| `T9_circle_r10/_r30/_r100.svg` | Circles r 10, 30, 100 mm | Four Move C each |
| `T12_tight_bends.svg` | Half turns of r 20, 5 and 2 mm | One Move S |
| `T14_corners.svg` | Four 30 mm lines, turns of 90°, 135°, 170° | Four Move L |
| `T15_line_200mm.svg`, `T15_wave_200mm.svg` | 200 mm line; gentle 200 mm wave | One Move L; one Move S |
| `T17_line_arc_radii.svg` | Line → tangent arc → line, r 1000 … 1 mm | L, C, L each |
| `T18_line_curve_radii.svg` | The same shapes as Bézier curves | L, S, L each |
| `T20_corner_rounding.svg` | Sharp corners: L→L 90° and 135°; arc → line; curve → line | L, L, L; C, L; S, L |
| `T22_join_angles.svg` | Line → line joins turning 5–40° | L, L each (`--lines-only`) |
| `T23_dashes.svg` | 20 dashes of 5 mm | 20 short Move L with lifts |
| `T24_many_curves.svg` | 24 short S-curves, then a 100 mm wave | 25 Move S |
| `T26_reach.svg` | 100 mm line, 80 mm circle, 100 mm wave across the edge of reach | L, C, S, each cut where the reach ends |
| `T28_curve_corners.svg` | Curve → curve corners of 0, 45, 90, 135° | Free curves, split or not (`--split-curve`) |
| `T29_surface.svg` | 40 mm square, 30 mm circle, S-curve, on a taught surface | L, C, S, the pen perpendicular to the surface |

### 11.2 What the robot sessions established (2026-12-11 to 2026-12-18)

Findings are in sections 7, 10, 13, 14 and 16; details in git history and `logs/`.

- **Plots:** no MotionComp race; `@0` stops exact; Stop halts a plot within 0.5 s and sends nothing after it (B2, S6); free curves and circles match the drawing on paper (T2); more than 20 free curves run without pauses, the first 20 defined before the first move (B9, S7); lines partly out of reach are drawn as far as the arm reaches (B10, H1–H3, S9–S11); VerticalHolder draws the gear with the pen turning 6507° (V4); no ink dots at pen down and up (C1, C2); the app closes in under 1.3 s (D1); the new one-page Plotter tab works (S8).
- **Send rate:** a move every 0.16 s (median).
- **Path from the feedback:** p95 0.5–0.9 mm, highest where the arm slows at blended corners and pen stops.
- **Corners and circles from photos** (T14, T9, T28, 2026-12-18): 7.3 and 10.1 #33. Photos were read by fitting the drawing to the picture on its straight end lines, scale from the grid × 1.04 (script kept only in the session scratchpad; rewrite if needed).
- **Self-motion:** 7.4. **Internal speed** `@SPEED` 100% at connect (S1).
- **Holders:** HorizontalHolder's TCP X moved 71.0 → 79.7 mm over one day (pen remounted); VerticalHolder Z 159.0 mm (model 160.4). Calibrate after every remount.

Dropped: T16 the pen as the controller's tool; tests at 50–100% speed; T3, T5, T7 L → L dips, T13; Self-motion at 20% (S5).

### 11.3 Before the next session, no controller

1. Close the app. `git pull`; if refused because of local changes, stop and let Claude look.
2. Claude runs every step of 11.4 with `--mock`: all plan; times into the table.
3. Claude finds N4's placement with `--mock` (below).

### 11.4 Next session, step by step

**Target:** check the pen estimate v2 where it extrapolates (60 mm lines, 10.1 #33), find whether the circles' 0.9 mm at 10% is lag or an offset, and judge turning on paper where the pen draws well (#25). HorizontalHolder throughout, no holder change. About 25 minutes after setup, plus photos. You are needed at the pendant, for two sheets of mm paper and their photos.

- `PC` = `py -3 -X utf8 -m denso_robot_ui.tools.robot_plot_check --tool HorizontalHolder`. Guard and ground check on; test defaults (11.1).
- **How a step goes:** Claude shows the exact command, you say yes, Claude runs it. If a step fails the script stops the arm, turns the motors off and disconnects; note a pendant code before clearing it (14).
- **Paper:** A4 mm paper on the saved outline (x 101–311, y −70 to 227), drawings inside the 20% margin (x 143–269, y −10.8 to 167.4): sheet 1 N1 (x 175, y 35), N2 (238, 35), N3 (175, 125), each about 60 × 67 mm; sheet 2 N4. Pass mark: time within ±50% of the estimate (16); the N steps measure.
- **Photos:** from straight above, one drawing per photo, the camera parallel to the sheet (the grid's lines straight in the picture), and the whole drawing with at least 10 mm of grid round it.

**A. Setup (You, about 10 minutes):** controller on, no error, pendant in hand; HorizontalHolder with a round pen; the sheet on the outline. Open the app, Connect, Execute, 10%; Plotter tab, Calibration box: jog the pen to about x 230, y 80, lower it with the Pen Z jog steps until it just touches, Calibrate. Tell Claude tool X before → after (79.7 mm; over 5 mm change: stop and measure). Raise the pen 50 mm, close the app.

| Step | Command | Closes | Measures | v2 predicts | Time (about) | Run by | Photo needed |
|---|---|---|---|---|---|---|---|
| N1 Corners on 60 mm lines, 20/20 | `PC --at 175,35,90 --drawing testdata/robot_tests/T14_corners.svg --scale 200 --runs 20/20 --lift 0 --go` | #33 | Corner cuts 90° / 135° / 170°, and whether the pen reaches the middle lines | 4.4 / 5.7 / 6.1 mm | 1 min | Claude | Yes |
| N2 Corners on 60 mm lines, 30/30 | the same with `--at 238,35,90 --runs 30/30` | #33 | As N1: does the cut keep growing when the move is longer? | 10.3 / 10.5 / 14.3 mm (extrapolated) | 1 min | Claude | Yes |
| N3 Circle r30 at 10% | `PC --at 175,125,90 --drawing testdata/robot_tests/T9_circle_r30.svg --scale 100 --runs 10/10 --lift 0 --go` | #33 | How far inside: about 0.9 mm as r10 means an offset (calibration, holder), about 0.06 mm means lag | 0.06 mm | 1 min | Claude | Yes |
| N4 Turning on paper | Claude picks the placement before the session with `--mock`: TestVectorImage (or `T26_reach.svg`) where *Turn pen while up* needs at least two pen angles, at least 160 mm from the robot's axis, on a second sheet. Then `PC --at X,Y,RZ --drawing … --skip-unreachable --turn-up --lift 0 --go` | #25 | Where pieces drawn at two angles meet: gap or step in mm | 0 mm | 2 min + 2 min new sheet | Claude | Yes, close-ups of the joins |

**D. End:** raise the pen, motors off, controller off. Claude records the results here and refits `plotter/pen_estimate.py`.

### 11.5 Later tests (not in a session yet)

- #32: P9 / P10 again with two pen colours, if one is found.
- **T29 Surface** (Surface tab, 2026-12-30). Script: `py -3 -X utf8 -m denso_robot_ui.tools.robot_surface_check --tool HorizontalHolder --surface "Surface A"` (dry run; `--go` moves). Dry run checked with `--mock` and a typed 5° surface (`--points`): all checks pass.
  - **Setup (You, about 10 minutes):** mm paper taped on a flat board, the board raised about 15 mm at one end (5–10° tilt) within reach near x 260, y 0. In the app: Surface tab, Add surface; jog the pen tip onto 4 corners of the paper (Pen Z steps until it just touches) and *Add from pen tip* at each; the fit should say flatness under 0.5 mm. Raise the pen 50 mm, close the app.
  - **Step 1 (Claude, dry run, 1 min):** plane, point visits and plot planned and checked; nothing moves.
  - **Step 2 (Claude, `--go`, about 3 min):** the pen hovers 5 mm over each point, 3 s each (you: measure the gap, should be 5 mm at every point), then plots T29 5 mm above the surface. Then `--go --lift 0 --no-points` draws it.
  - **Measures:** gap at each point (taught points and plane right); drawing on paper: square 40 mm a side, circle 30 mm, line weight even everywhere (pen perpendicular, same pressure on the slope). **Photo:** yes, from straight above the board.

## 12. Agents

Working rules for Claude (and other coding agents). AGENTS.md points here.

- **At the start of a session** read this file. **While working** keep sections 5–11 and 13–16 current: add findings as facts (with the source where it matters), mark ✅ / ❌ / ⏳, and remove what is fixed and committed or out of date. **Never edit sections 1–4:** they are the user's; read them only.
- **Robot tests:**
  - When adding a test that needs the controller or robot (section 11), also write its script or test case right away, with a dry run, so a session with the controller is spent on testing only.
  - Run controller and robot tests directly from scripts, so the user doesn't need to press buttons or use the UI. The user helps only where a photo or a human action is needed. Before anything that connects or moves the arm (dry runs included: they connect and start RobSlave), show the exact action and get the user's yes.
  - Record every robot finding here.
  - Give every robot test in the session plan (11.4) an estimated execution time (*Time (about)*: dry run, run, photos), and update it from the real runs (user, 2026-12-18).
  - **Plot time: estimate / Simulate against the robot.** After every robot plot (script or the app's own, from `run.json` / `app.log`), compare the measured total plot time with the estimate. One line in the results is enough. **Warn the user when the difference is more than 50% and more than 10 s** (both), and add it to 10.1 as a new item.
- **Robot know-how (keep in mind when planning or reading a run):**
  - One b-CAP client: check `logs/app.log` (Startup / Shutdown) that the app is closed before a script connects.
  - Scripts don't save settings (`os._exit`). "Saved plotter toolpath not rebuilt: IndexError" in a script's log is harmless.
  - `--tool` must match the holder on the flange; `--at` is the centre of the drawing's ink; at rz 90° the drawing's width runs along robot Y. Moving a drawing outwards can bring it all within reach at one pen angle, so a reach test no longer turns the pen: check the dry run's "pieces drawn" line.
  - RobSlave keeps one move waiting behind the running one and refuses MotionSkip (Stop) while a move waits (`0x80010004`, busy): never queue a move behind a waiting one before the waiting one starts.
  - No speed shares during continuous motion; check the "Internal speed (@SPEED)" line in `app.log`.
  - A Move L or Move C across J5 = 0° stops the RC7 with 607F: use Joint interpolation for positioning.
  - The mock moves joints straight (it doesn't follow a Move S, so the pen-tip check fails on it), stops instantly and never refuses Stop: it can't test the queue or Stop timing. Don't time mock runs while the full test suite runs.
  - Scripts started through `runpy` wrappers must end with `os._exit(0)` in a `finally`, or they hang at exit. Don't grep recursively from the project root (OneDrive: very slow); search `denso_robot_ui/`.
  - Several robot steps can run back to back when the user says so ("run P3 and on until I'm needed"); stop at the first step that needs the user or fails.
- **Photos of plots** (from the user) are on mm paper: thin lines 1 mm apart, thick lines 5 mm. The print is scaled: 10 cm on the grid is 10.4 cm by ruler, so multiply a distance read off the grid by 1.04 to get real mm. Read cuts by fitting the known drawing to the photo on its straight parts; check each fit with an overlay image before trusting it.
- **Robot feedback can't be trusted** for path accuracy (coarse, jittery samples with gaps). Use it for timing, stops and rough speed only; judge accuracy from ink on paper or the probe's fast `record`, and say so when a conclusion rests on feedback.
- **Code review** (when asked), check at least: dead code and files; possible bugs; refactoring needs; where startup or execution can be made faster. Fix trivial bugs straight away; write the other findings to section 10.
- **Fixing a bug listed here:** after it is fixed and verified, move it to 10.2, then out when committed. Ask the user to verify non-trivial fixes.
- **Commit** this file with the normal commits, and update 10.2 when committing.
- **Always commit `settings.json` and changed `tool.json` files** with the other changes (user, 2026-12-18). First check that they hold only relative paths (the absolute-path check under *Before every push*); convert or remove any absolute path before staging them.
- **Branches and pull requests** (the repository is public, 2026-12-18): never push to `main` unless the user asks for it that time. Commit on a branch (`git switch -c short-name`), push it (`git push -u origin short-name`) and open a pull request on GitHub (`gh pr create`). Tell people who ask how to contribute to do the same (README, "Contributing").
- **Before every push** (public repository):
  - **No absolute paths** in tracked files, `settings.json` and `tool.json` included: `git grep -n -I -E "[A-Za-z]:[\\/][A-Za-z]|/Users/|/home/"` (fake paths in tests are fine). Convert a path inside the repository to a relative one (`robot/tool.py` `path_setting` / `folder_from_setting`), or remove it.
  - **No personal or private data:** commits use this repository's own Git email (`git config user.email`, set 2026-12-18; never pass another with `-c`); no email addresses other than in authorship, no passwords, tokens or keys, no names of people other than in authorship, no files from work or from others without the right to share them (third-party files keep their licence and source, as `testdata/ezdxf/LICENSE`).
  - **Nothing generated:** `logs/`, plot recordings, `__pycache__`, profiling output (`prof*`) and scratch files stay out.
  - Show the user the list of files and the branch before pushing.
- **Settings:** every persistent setting goes in the repository-root `settings.json`, loaded at startup and saved on exit through `denso_robot_ui/config.py`. Wire new UI settings into both loading and saving; no other preferences file or registry. Keep transient robot state out of it. Preserve unrelated settings and replace the file atomically. Scripts that drive the app exit with `os._exit` so they don't save settings. **Exception:** a tool's own settings are tool data and go in its folder's `tool.json` (`robot/tool.py`, atomic replace); `settings.json` keeps only which tool was loaded (`TOOL_PATH`). Tests turn the Tool tab's autosave off (`tests/__init__.py`).
- **UI text:** use the terms in section 9; propose the usual robotics / CNC / plotter term before using a non-standard one, and add agreed terms to section 9.
- **Simulation:** mirror every change to real plotting in the simulation and the 3D view.
- **3D view help:** when a mouse or keyboard action in the 3D or 2D view is added, changed or removed, update the help behind the view's ? button (`ui/view_help.py`) in the same change.
- **Tests:** `py -3 -X utf8 -m unittest discover -s denso_robot_ui/tests -t .` (plain unittest; 15–30 minutes; run it in the background). Test settings are patched in `setUp` with `patch.multiple(config, ...)`, so tests don't read the user's `settings.json`.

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
- The holders' models are not checked with a ruler on the robot (the old holder reached about 5 mm further down than its model). Read the dry run's lowest heights before `--go` when the tool or the pose changes a lot.

## 14. Controller errors seen

| Code | Text | Cause | Cleared by |
|---|---|---|---|
| 30718 | System extension is invalid | b-CAP slave mode not enabled | Pendant; then Start RobSlave and Motors ON |
| 26714 (0x685A) | Free curve pass point overflow | More than 200 points per curve | Pendant; restart RobSlave and motors |
| 0x685B | Not recorded (the official text is still to be looked up) | A free curve's number defined again while the arm is still drawing that curve. Where a curve runs straight into the next one (@P), the app counts the first as ended a little early (line 227: about 11 mm before its end). 2026-12-31, `folded_lines_a4.svg` at 10%, every stop was at joined curves: line 1 (twice), 58, 105, 167, 168, 169, 227 (43 in the drawing); each 0.3–1.2 s after the second curve started. Numbers freed after a curve that ended in a stop or a line gave no error, nor did line 117 (joined), where a slow PC defined it later. Probably also 2026-12-10. The definition is refused with 0x80070005, the plot stops | Pendant; restart RobSlave and motors |
| 607F | Level 3: Robot figure mismatch | A Move L or Move C may not end in a different arm figure (DENSO VS/VP programmer's manual); J5 changing sign flips the wrist figure | Pendant |
| 60D0 | Level 4 | Unverified: motion optimization fault, the controller couldn't change the command speed; emergency stop, motors off. Seen with per-step speed shares on Move S in Self-motion | Pendant |
| 607D | Level 4 | Unknown; twice during free curves, once while curve numbers were reused | Pendant reset |
| 600C | Level 0 | Unknown; probably at motors off / RobSlave stop / disconnect (guess) | Not recorded |
| 6673 | Level 3. Unconfirmed (a Google AI summary, not a DENSO document): *Dest. pos. out of J3 soft motion limit*; a Move L / Move C path, the tool, work or figure may take J3 past its limit | Unknown: every target sent had J3 56.5–152.8°, within the app's 19–160°; at the stop J3 was 73.7°. The controller's own J3 limit was not read. 2026-12-29, plotting text (outline font) at 7%: line 15/65, move 204/945, short arcs (Move C, 4–7 mm, radius 5–12 mm, J5 ≈ +100°, J6 188–191°). The status read between moves (MotionComp) was refused with 0x80004005; the app showed "controller feedback lost". Feedback: logs/plots/20261229-102634_plot | Pendant |
| 601F | Level 1 | Most likely the refused second b-CAP connection | Pendant |
| (none) | b-CAP stops answering: Service_Start never replies | Controller reset the socket during a plain read, then hung (2026-12-14) | Controller restart |

The app shows a status read refused with an error code as "controller error (HRESULT …); check the pendant", and a stopped RobSlave as such. Since 2026-12-29 also when the refusal comes while a move is being queued (it was "controller feedback lost", and the log blamed Continuous motion).

## 15. Open questions

| Question | How to settle it |
|---|---|
| What do 600C, 601F and 607D mean, and what is 0x685B's official text? | RC7M error list in the controller manual |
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
| 2026-12-11 | 8 mm/s per % speed conversion. |
| 2026-12-11 | One project document (this file); AGENTS.md points here. |
| 2026-12-14 | Corner rounding set in mm; `@1` (0.35 mm) is the smallest. |
| 2026-12-14 | Live feedback stays on the single b-CAP connection. |
| 2026-12-15 | Arcs (C) stay on by default. |
| 2026-12-15 | Corner rounding stays off by default. |
| 2026-12-15 | The pen as the controller's tool (T16) dropped. |
| 2026-12-15 | A plot starts in the wrist configuration nearest the arm. |
| 2026-12-17 | Plot time estimate and Simulate: within ±50% of the robot is good enough; warn the user over ±50% and 10 s (12). |
| 2026-12-17 | Travel speed = Draw speed in plots (speed shares send slower, #28). |
| 2026-12-17 | No photos of VerticalHolder plots (holder not stiff enough): judged from the feedback. |
| 2026-12-17 | Robot tests fit an A4 sheet at x 206, y 78.3 with a 20% margin. |
| 2026-12-18 | Plotter tab on one page with sliders (replaces the three sub-tabs of 2026-12-17). |
| 2026-12-18 | Self-motion is good enough (not a key feature): its check's limits loosened to pen tip 4 mm by the feedback and standstill 0.3 s. |
| 2026-12-18 | Plot time estimate and Simulate are close enough (#4 closed): every plot on 2026-12-18 within −11% to +16%; no more timing tests. Simulate's ways to the start stay up to 0.6 s short at low acceleration. |
| 2026-12-18 | Corner cutting at speed stays as it is (#29 closed): the user chooses with the settings (speed, acceleration, Stop corners sharper, Round corners). |
| 2026-12-18 | Pushes go to a branch with a pull request; to `main` only when the user asks that time (as on 2026-12-18, three times). |
| 2026-12-18 | Speed and acceleration limited to 20% by default (*Limits*, Plotter tab; named *UI Settings* until 2026-12-29); off allows 100%. `robot_plot_check` turns it off for a run that asks for more. |
| 2026-12-18 | View: a robot's axes, TCP marker, tool and joint centres keep their own opacity; hiding the robot body (0%) no longer hides them. The target's overlays default to 45% (what they showed before at the body's 55%). |
| 2026-12-18 | Text plotting with the Hershey single-line fonts (free with their acknowledgement, kept in `fonts/hershey/hershey.txt`) and outline fonts from the computer. |
| 2026-12-29 | Fill patterns per letter for outline fonts (Text plotting tab). No dots (stipple): every dot is a pen down and up. Fill lines are never joined (user: the joins made a zigzag). |
| 2026-12-29 | Workspace: several drawings and texts plotted together with the same settings; Del deletes from the 3D view without asking, Ctrl+Z brings it back (user). Plot settings are not part of a workspace file. |
| 2026-12-30 | Fill inset is the user's setting (*Inset*, per letter), default 0: fill lines run up to the letter's outline (user): a 0.15 mm inset, measured straight out from the outline, left visible gaps where lines meet the outline at a shallow angle. The outline is drawn after the fill and covers the ends. |
| 2026-12-30 | Tab titles wrap onto more rows when the panel is narrow, instead of scroll buttons (user). Qt's tab bar has one row only: it stays hidden and keeps the tabs and the current tab; `ui/scroll_tabs.py` TabTitles shows them as buttons. |
| 2026-12-30 | Surfaces, flat first (user): best-fit plane through 3 or more taught points; the Plotter plots on one through its frame (unchanged pipeline, pen perpendicular). Curved surfaces later. Generate sends an arc whose via is within 0.01° of its start or end as a line (a plot stopped on one). The worker's move_result is a slot of the window (it ran on the worker thread). |
