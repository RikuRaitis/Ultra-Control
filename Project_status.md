# Ultra Control: project status


## 1. Questions & ToDo (user only, Claude does not edit)

Test: Run the robot session in project_status.md 11.4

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
| Pen | HorizontalHolder or VerticalHolder on the J6 flange; TCP and parts in the tool's `tool.json` |

### 7.2 Controller and RobSlave

- **How b-CAP moves reach the arm:** the b-CAP server writes the target into `P2` and a command into `T0`. The PAC task **RobSlave** (`ROBSLAVE 1.300`) polls `T0`, runs the motion, clears `T0` and sets its state in `I0` (1 doing, 2 done, 3 value in `T1`, −1 error).
- **The app writes RobSlave's variables directly** for what the b-CAP server doesn't translate: Move C (1002, via `J2`, end `J3`), Move S (1003, with `ClrSplinePoint` 10007 and `SetSplinePoint` 10008, points through `J4`), Move L (1001) with a speed share per move, High path accuracy 10086 / 10087.
- **`T0` layout:** X command, Y pose type (0 P, 2 J), Z path (0 `@0`, −1 `@P`, −2 `@E`, n `@n`), Ox via index, Oz end path, Ax end index, Ay completion (0 wait, else NEXT), Az speed (0 keep).
- **Queue:** RobSlave holds one move waiting behind the running one and replies busy (`0x80010004`) to more, MotionSkip included, until the waiting move starts. So the app queues the next move only shortly before the running one ends (`run_engine`: 0.5 s, 0.15 s while a free curve is defined). Every free-curve point also needs `T0`, so definitions are slow (about 46 ms per point) while a queued move holds it.
- **MotionComp:** reports complete only after the last queued move (probe, 2026-12-15: no race between queued moves).
- **Free curves:** the RC7 keeps curves 1–20, at most 200 points each. A plot defines its first 20 curves before the first move (arm still), later ones in the background when a number is free again.
- **Free variables:** RobSlave's own `P2`–`P5` / `J2`–`J5`. `P100` and up don't exist. The site's own programs also use `I0`–`I4`, `S0`, `F1`.
- **Controller facts:** `@CURRENT_TOOL` and `@CURRENT_WORK` 0 (poses are flange poses in the base frame); about 40 PAC tasks. Name lists and help aren't available over b-CAP (`0x80004001`).
- **One b-CAP client at a time:** a second connection, even read-only, times out at Service_Start, and the pendant then shows 601F (level 1). So feedback must stay on the moving connection, and the app must be closed while Claude's scripts run.
- **Not available:** b-CAP slave mode (error 30718, option not enabled; ask DENSO before trying again); Move C / S through `Robot_Move` (`0x80070057`); a speed option inside a move (`0x80070057`); fractional numeric pass such as `@0.5` (`0x80070057`).
- **Speed and acceleration:** the app always sends `ExtSpeed [speed, accel, accel]` (one value alone gives speed² / 100 acceleration). Speed: 8 mm/s per % (confirmed). Acceleration about 55 mm/s² per % (fitted, 10.1 #4).
- **Turning the tool:** a Move L that changes the flange's orientation runs no faster than the controller's rotation speed, and the line waits for it: move time = the longer of the line and the turn. Measured (T25, 2026-12-15, two poses): a 45° turn takes 1.57 s at 10% and 0.91 s at 20% (acceleration 20%), with or without a 30 mm line; fitted as about 3 °/s per % of speed and 18 °/s² per % of acceleration (`plotter/timing.py`).
- **Feedback:** reads take about 1.4 ms; at the 50 Hz setting the app gets about 32 Hz. Feedback is also read while RobSlave waits, so gaps are now short (longest about 0.16 s). `MotionComp` reports complete about 70 ms before the final pose arrives.
- **Connecting starts RobSlave;** motors are unchanged. Execute connects, starts RobSlave and turns the motors on; Simulate turns the motors off and stops RobSlave.

### 7.3 Pen plotter

**How it works**

- `svgelements` (SVG) and `ezdxf` (DXF) read the drawing. Each line keeps its own segments (lines, circular arcs, other curves sampled every 0.02 mm). Lines whose ends meet within 0.01 mm are joined.
- Each smooth stretch becomes moves by type: straight line → Move L; circular arc → Move C; other curves → Move S (free curve) through points placed so the app's stand-in spline stays within 0.05 mm of the drawing (section 8).
- Moves split at sharp corners (default 40°). With Blend moves on, joins are passed with `@P`.
- Every waypoint is solved with the app's arm model and checked for reach, joint limits and joint jumps. Generate picks the pen angle (about the pen's axis) with the least wrist travel. Two settings (Advanced, both off by default, ⏳ not yet on the robot) let it turn where no single angle reaches everything; one angle is always tried first:
  - *Turn pen while up* (`PLOTTER_TURN_PEN_UP`): the pen turns between lines. Arcs and free curves stay. It costs time, and lines drawn at different angles meet exactly only if the tool offset is exact.
  - *Turn pen while drawing* (`PLOTTER_TURN_PEN_DRAWING`): the pen turns during a line instead of lifting. That line becomes lines (Move L) only, 5° per mm at most.
  - Split 2026-12-16 from *Let the pen angle change* (`PLOTTER_TURN_PEN`), whose value both take over. Neither is used with *Rotate pen along line*. HorizontalHolder gains most: its pen is 70 mm off J6.
- *Rotate pen along line* (Advanced, off by default, `PLOTTER_ROTATE_ALONG_LINE`): for a pen tip that is not round. The pen turns about its own axis so it keeps one angle to the line (`solve.along_line_track`, `solve_track(pen_angles=…)`). Lines only (Move L). Each straight piece keeps one angle; where pieces meet at less than Sharp corner (curves drawn as short lines) the pen turns while it moves on; at sharper corners the arm stops, turns the pen on the spot in steps of at most 10° that flow into each other (`@P`, with Blend moves), and stops again. A line drawn either way gives the same angle (180° period, as for a flat nib), and round a closed outline the pen turns either way at 90° corners, whichever stays nearer its first angle (`_balanced_unwrap`). Pen up, the angle changes evenly to the next line's. Generate picks the pen's angle to the line (least wrist travel).
  - **On the robot (2026-12-15, pen lifted):** T14 corners and the T15 wave ran without error, but slowly: the pen turns at about 29 °/s at 10% (see 7.2), so T14 took 10.6 s and T15 16.4 s (lines alone about 3 s). The estimate and Simulate now include the turn time.
  - **The holder limits it:** the pen is 70 mm off J6 (Tool X), so a pen turn needs J1–J5 too. Drawings whose lines turn 180° or more along a curve (circles, the logo, TestVectorImage's arcs) are out of reach at any placement; only straight lines and gentle curves work. That was the first holder and is still so for HorizontalHolder.
  - **VerticalHolder (pen along J6) draws them:** the pen turns with J6 alone. The gear DXF (150%, 494° of pen angle range, 6758° of turning in all) solves and passes the collision check at x 193 (saved), 230, 260 (y 35.7) and x 300, y −42 (offline, 2026-12-15; ⏳ robot). Estimate at x 260: 252 s at 10%, nearly all of it the pen's turning at the teeth. Needed for it: the pen turns at most 10° per waypoint while moving too (added waypoints; a tooth root turns 30° in 1.4 mm), J6 takes the pen's turn before each solve (`solve._turn_flange`; near J5 = 0° J4 drifted otherwise) and the quick screening solves every waypoint in this mode. Below about x 250 (y 35.7) J5 passes 0°: not known how the controller's Move L takes that (13), so test at x 260 or more first.
  - ⏳ J6 range (±360° in settings): a long spiral or repeated circles can run out of J6; Generate then reports the waypoints as not reachable. No unwinding in the air yet.
  - ⏳ The pen's angle to the line is chosen by Generate; a setting for it (for example "nib across the line") if needed.
- *Skip unreachable lines* (Advanced, off by default; `plotter/reach.py`): every line is drawn as far as the robot reaches, also when that is in the middle of it, and goes on where it comes back within reach. The drawn parts keep the drawing's exact shape (a cut arc is the same arc, shorter); only the parts left out show red in the 3D view. "Can't reach" is every reason a point is refused: distance, joint limits, joint jumps, self-collision. The pen stops 1–2 mm before the limit; no piece is shorter than 1 mm.
  - How: lines are sampled every 1 mm, the arm's pose is computed for 72 pen angles at each sample (closed form), and the plan that draws the most is chosen. The finished toolpath is then solved and collision-checked as a whole as always; what that refuses is blocked and planned again (up to 12 times).
  - The one pen angle that draws the most; with *Turn pen while up* or *Turn pen while drawing* the pen turns where that draws more. Pieces drawn at one angle stay arcs and free curves.
  - With *Rotate pen along line*: cut the same way, at the pen's angle to the line that draws the most.
  - Pen-up moves go straight, or round the robot's base where straight is out of reach.
  - ⏳ Not yet on the robot (11.4 B10, H1–H5).
- The whole toolpath is checked for self-collision at Generate.
- Pen changes: lift and travel in the air (`@P`); the pen stops 1 mm above the paper and goes straight down. The arm stops when the pen touches and before it lifts, which leaves a small ink dot (logo, 2026-12-15). *Blend pen down and up* (Advanced, off by default, `PLOTTER_BLEND_PEN_CHANGES`, ⏳ not yet on the robot) lands and lifts with numeric pass `@1` instead. The way to the start rises straight up, crosses at a safe height and comes straight down (`plotter/start_path.py`).
- **Wrist at the start:** a plot's joints are turned to the configuration nearest the arm: J6 by whole turns, or the wrist flipped (J4 ∓ 180°, J5 → −J5, J6 ∓ 180°, the same flange pose), whichever starts nearest with every pose within the limits (`nearest_wrist` / `shift_wrist`); a flipped plot is checked for self-collision when Plot is pressed, otherwise the planned wrist is kept.
- **Short lines:** three or more lines in a row under 2 mm each (a DXF curve as tiny lines) are refitted with arcs and lines within 0.05 mm (`SHORT_LINE_FIT_MM`): each queued move costs about 64 ms, so 0.46 mm lines held the pen to about 8 mm/s at any speed (gear, 2026-12-15; ⏳ not yet on the robot). Not free curves: a drawing with more than 20 free curves defines the rest during the plot, and the arm waits for them (below).
- **Gear as arcs and lines, in the app (2026-12-16, 150%, 10%/10%, 170 moves of 0.2–3 mm, pen on paper):** the same look on paper with every setting; drawing time 35.1 s with Stop at sharp corners at 40° (84 stops: tooth corners turn 47° and 54°), 21.9 and 25.7 s with blended corners (Sharp corner 80° or Stop off; same moves, so ±8% is run-to-run), 32.4 s with Corner rounding @1 at every join. The arm runs out of queued moves: sends 0.11 s apart (Move C 0.115, Move L 0.105; @1 0.15–0.16), 44–93 MotionComp (queue empty) per run. Smoothest and fastest for such drawings: blended corners, no Corner rounding. Recordings `logs/plots/20261216-0919*`–`0923*`.
- **More than 20 small free curves are slow:** the gear at 150% as 79 free curves of 2–9 points (Lines off, 2026-12-15 14:30): 95 definitions during the plot took 19.2 s (30–80 ms per point, behind queued moves), the arm stopped 53 times waiting (9.5 s), 30.7 s against an estimate of 8.7 s; path within 0.1 mm (p95). As 418 Move L (Lines on, before the short-line fix) it was send-limited and jerkier. Now at most 20 are left when the curves are short (10.1 #23, ⏳ robot).
- **Corners:** plain blending (`@P`) cuts a 90° corner by about 1.4 mm at 10%, more at higher speed. Options:
  - *Stop at sharp corners*: turns above Sharp corner stop exactly (sharp, no visible ink dot).
  - *Corner rounding* (Advanced, needs Blend moves, off by default): DENSO numeric pass `@n`; *Corner distance* in mm (0.354 mm per n, `@1`–`@100`, the `@n` shown beside it); *Apply at* Sharp corners or Every join. Confirmed on paper: `@3` ≈ 1.0 mm, `@10` ≈ 3.5 mm from a 90° corner. `@1` (0.35 mm) is the smallest. Works on Robot_Move J poses and RobSlave Move L/C/S. On the logo at 10% (2026-12-15, photo and close-up) `@1`–`@3` at every join looked the same as plain blending and took the same time.
  - Settings: `PLOTTER_CORNER_ROUNDING`, `PLOTTER_CORNER_PASS_N` (saved as n), `PLOTTER_CORNER_PASS_ALL`.
- **Plot time estimate** (`plotter/timing.py`): trapezoidal speed per move, reduced speed through blended joins, waits for free curves not yet defined, at least 64 ms per move, and moves that turn the tool last at least as long as the turn (7.2). Constants fitted to robot runs (10.1 #4); on 2026-12-15 every plot without pen turning was within 6% of it. Simulate plays the same timeline.
- **Pauses:** with up to 20 free curves a plot has no definition pauses. With more, a pause is possible where many short curves come in quick succession and a long one follows; not seen on the robot (T24, 2026-12-15: 25 curves, no pause).

**Speed at move joins (what the controller does)**

| Join | What happens |
|---|---|
| Inside one Move S | No slowdown, also in tight bends (r 2–5 mm) |
| L → L (`@P`), turns 5–40° | No slowdown |
| L → C / C → L, L → S / S → L, tangent | No stop; slows briefly only at radii around 10 mm or less |
| S → S (queued) | About half speed |
| L ↔ S at 15–22° turns (logo, TestVectorImage) | Slows to 0.3–0.5 of cruise, twice nearly to a stop (feedback, 2026-12-15); under 12° no slowdown |
| Full stop (sharp corner, pen down / up) | Stop, then the next move |

**Practical:** avoid CPU-heavy jobs on the PC while plotting.

### 7.4 Self-motion

- The Self-motion tab moves the joints at random while the pen tip (TCP) stays in place, until Stop. Each step turns the tool inside a cone around "down" (Tilt limit), or freely with Orientation Free.
- Each step turns smoothly through up to 4 random orientations, solved with the pen tip fixed every 2.5° of turn (3° until 2026-12-16: Simulate's tip then drifted just over 0.1 mm between points) and sent as one free curve (Move S) through those joint poses, so the arm moves at an even speed inside a step (2026-12-15; before: a chain of short Move L legs that slowed at every join). If no path through 4 orientations is found, 2, then 1 (the straight turn). Simulate plays the same points at the time the plot timing model gives (path, tool turn rate, joint speed).
- Steps run on without a stop (2026-12-16; ⏳ robot): each step is planned in a separate planning process (started when the tab is shown; it runs beside the window instead of sharing Python's lock with it: a planning thread took about 20 s a step in the tests, whose `QTest.qWait` holds the lock) from the planned end of the step before, two steps ahead, starting the way that step ended. In Execute the whole self-motion is one open-ended run (`start_moves(open_end=True)`, `extend_moves`): each step is added while the one before runs, its curve defined meanwhile, and queued blended (`@P`) behind it. Before: the arm stood still 1.3–2.2 s between steps of 0.5–1.1 s at 20% (log 2026-12-16 09:25: planning 0.6–1.5 s, curve definition 0.3–0.6 s, send). Simulate plays the next step as soon as the one before ends, at even speed: only the first step eases in (2026-12-16; each step used to start and stop gently).
- Smoother wander (2026-12-16; ⏳ robot): the orientations go on in one direction with a small drift (15–30° apart, `HEADING_DRIFT` 0.25), steered back gradually near the cone's edge, and the next step starts in the direction the last one ended (3 draws in 4). The turn through them is a local cubic (`hermite_turn`) that leaves exactly along the incoming direction, so steps join without a corner (the rotation spline before started each step with its own tangent). Offline, 12 steps at tilt 30°: joint-direction bends at the joins mean 13° (max 34–54°) against 25–31° (max 145–152°) before; bends over 20° inside steps 21–33 against 48–55. A cone under 15° or a start outside the cone keeps the independent draws.
- Start refuses when |J5| < 10° (wrist singularity).
- ✅ On the robot (Move L chains): pen tip within 0.1 mm of its point. ⏳ The free-curve steps on the robot (10.1 #24).

### 7.5 Jogging, poses and moves

- In Execute, only the jog step buttons (+10 / +1 / −1 / −10) move the robot straight away. Target edits wait for the move button (Simulate / Execute / Stop) under the tabs.
- Pose buttons (Settings tab, Poses box) always use a PTP (joint) move: a linear move can't change the arm configuration.
- Settings tab: Interpolation (PTP / Linear), Speed and Acceleration in % (always editable; for targets, Points, poses and Self-motion; the Plotter has its own), High path accuracy (sent once per connection when it changes).
- The self-collision guard checks every path before it is sent: the arm, the tool, and the ground (Z 0 mm in robot coordinates; since 2026-12-15, ⏳ not yet on the robot). The tool and links 2–6 may be at most 1 mm below it (the pen on the paper); an arm already lower may only move up. *Check the ground* (Plotter and Settings tabs, one setting), on by default; turn it off for paper below 0 mm. The Pen Z jog steps on the Plotter tab never check the ground, so the pen can always be lowered for Calibrate; everything else is still checked for them. Arc and free-curve moves run only as part of a toolpath checked at Generate.

### 7.6 Simulation, recordings and tools

- Simulate plays moves on the target robot in the 3D view with the plot timing model. Stop leaves the target where it stopped. A completed plot simulation stays at the plot's end and, with Return to start, travels back on the robot's moves at Travel speed. Every change to real plotting is mirrored in the simulation and the 3D view.
- **Every robot plot is recorded** to `logs/plots/<time>_<drawing>/`: `feedback.csv`, `plan.csv`, `run.json`, `analysis.csv`. `python -m denso_robot_ui.tools.plot_report [folder]` summarises one (measured time is plan start to plan end; `to_start_s` and `return_s` apart).
- **The app's feedback is not the real pen track.** Use it for timing, stops and rough speed only. Judge accuracy from ink on paper (photo from straight above with a ruler) or the probe's `record` (a read every ~2 ms).
- `app.log` has every move sent, with times.
- **Scripts** (app closed; dry run unless `--go`; each needs the user's yes):
  - `python -X utf8 -m denso_robot_ui.tools.robot_plot_check [--drawing FILE] [--scale %] [--runs 10/10,30/50] [--lift MM] [--lines-only] [--no-arcs] [--no-lines] [--no-free-curves] [--tolerance MM] [--rotate-along] [--corner-rounding N] [--blend-pen-changes] [--at X,Y[,RZ]] [--shift DX,DY] [--stop-after S] [--skip-unreachable] [--turn-up] [--turn-drawing] [--tool NAME] [--mock] [--go]`: plots through the app's window code with the pen lifted; reports estimate vs measured, pauses, joins, way to the start and return vs Simulate. Results in `logs/plots/plot_check_*.json`.
  - `python -X utf8 -m denso_robot_ui.tools.robot_self_motion_check [--steps N] [--speed %] [--at X,Y,Z] [--stop-after S] [--tool NAME] [--mock] [--go]`: Self-motion as one run (2026-12-16), judged from feedback: pen tip, no standstill from the first motion to Stop, the speed at each join (recorded), Stop.
  - `python -X utf8 -m denso_robot_ui.tools.robot_close_check [--times N] [--mock | --go]`: opens, connects and closes the app; no motion.
  - `python -m denso_robot_ui.tools.robot_probe` `info`, `chain`, `rbs`, `record`: speed limited to 25%, moves to 60 mm; Ctrl+C sends MotionSkip.
  - `python -X utf8 -m denso_robot_ui.tools.robot_tool_check [--tool N] [--static | --go] [--offline J1,…,J6]`: T16, the pen as the controller's tool.
  - `python -X utf8 -m denso_robot_ui.tools.robot_pen_turn_check [--speed 1–20] [--direction x,y,z] [--go] [--offline J1,…,J6]`: T25, the pen's turn rate (three Move L from the arm's pose; the pen at least 30 mm above the paper).
- **Tools:** a tool is a folder under `Plotter tools/` (renamed from `tools/` 2026-12-15; tools for other tabs, such as a plasma cutter, get their own folder later) with `tool.json` (TCP, mounting, orientation, parts, tool box, parameters, formulas; format in `robot/tool.py`) and optional 3D files in mm (STL, OBJ, PLY). The Tool tab lists them in a dropdown, with No tool, and saves every edit to its `tool.json`. Each part with *Collision* on is a convex envelope for the self-collision guard and the way to the start; a tool without parts is its tool box. Formulas are plain arithmetic, never run as Python (`robot/tool.py` `evaluate`).
  - `Plotter tools/HorizontalHolder`, `Plotter tools/VerticalHolder` (2026-12-15, ⏳ not checked on the robot): new versions of PenPlotter, the first pen holder (removed 2026-12-15; in git history, with its calibration shift of −28.5 mm along the pen). HorizontalHolder is the default tool. The vertical pen points along the flange Z (Plotter pen axis: tool Z). Mounting Z is 0, not −5 as in PenPlotter: the new exports have the flange face at file X 0. Parameters as in PenPlotter (pen 140 mm, Ø11.13 mm); the Fusion pen is 150 mm, Ø10 mm. By formulas the pen rests in the 90° V-slot with its tip fixed, and the screw (HandleWithScrew) touches the pen: it moves out 1.207 mm per mm of diameter, 0 at Ø10. Diameter limits from the models: Ø6–19.5 mm horizontal, Ø7–19.5 mm vertical (below that the handle meets the holder). The TCP is on the pen's tip and Calibrate moves the pen part along the pen. Calibrate before plotting. QuickToolAdapter.stl is PenPlotter's QuickAdapter exported in the new coordinates: position 0 puts it in the same place on the flange.
  - `Plotter tools/TestTool`: no 3D files; a 40 × 40 × 100 mm tool box, TCP (0, 0, 100) mm.
  - `reach.svg` in a tool's folder: its Reach limit (9.1), made by `plotter/reach_map.py` (rays from the robot's axis every 2° of J1, every pen angle and wrist tried, edges to 1 mm); Update reach limit on the Tool tab makes it again (HorizontalHolder about 3 minutes). Paper height 0 for all three tools (2026-12-16): HorizontalHolder 119–470 mm from the axis, VerticalHolder 139–429 mm, TestTool 131–418 mm.

### 7.7 Kinematics: where the arm's joint angles are computed

- **The app does inverse kinematics on the PC** (`ArmKinematics` in `ui/robot_model.py`). Every waypoint, jog step, pose target and Self-motion step is solved to joint angles there; the app needs them for reach, limits, joint jumps, self-collision and the 3D view.
- **The app sends joint poses** (`J(...)`) for every move. The controller solves only between the points: for Move L and C it keeps the flange (tool 0) on the line or arc. How it interpolates a free curve is unknown (section 8.2).
- **Tool on the controller (not used):** would make Move L and C keep the pen tip on the line. Today the tip leaves the line only while the pen angle changes during a Move L. Its robot test (T16, `robot_tool_check`) is left out of the test plan (user, 2026-12-15).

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
- The gap between the stand-in and the real controller curve can't be computed. On paper (T2, 2026-12-15, ruler) the controller's curves match the drawing: S-curve and ellipse as drawn, no kinks at the points.

## 9. UI terms

Terms follow industrial-robot (DENSO) and CNC / plotter usage. **Rule:** use these terms in every UI text. When a requested text uses a term that is not the usual one in robotics, CNC or plotting, propose the usual term and say why before using it; add agreed terms here.

### 9.1 Glossary

| Term | Meaning |
|---|---|
| Joint (J1–J6) | One robot axis; its position is an angle in degrees. |
| Flange | The J6 mounting face where the tool is attached. With No tool (Tool tab) the Cartesian X / Y / Z on Angles & target are the flange's; with a tool, its TCP's (2026-12-16; the Point selector TCP / Flange was removed). |
| Plotter sub-tabs | Layout, Paper, Toolpath and Settings under the Plotter tab (2026-12-16; were the Layout, Paper sheet, Toolpath and Advanced settings boxes). |
| TCP (tool center point) | The working point of the tool: here the pen tip. |
| Tool | What is mounted on the flange: a folder under `Plotter tools/`, or **No tool** (dropdown on the Tool tab) (TCP at the flange). Checked by the self-collision guard and drawn in the 3D view. |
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
| Paper height | The Z of the paper surface (pen tip touching); default 0 mm. |
| Paper sheet | A paper size (A5–A1, Letter, Legal) shown in the 3D view where the real sheet lies (Plotter tab, Paper sub-tab: Paper, Paper X / Y, Paper rotation; Paper under drawing centres it on the drawing; in the 3D view Shift + drag on the paper outside the drawing moves it, Shift + right-drag rotates it). A visual aid only. Not the same as Paper outline (the drawing's bounding rectangle). |
| X-ray (3D view) | The button next to 3D / 2D / ?: on, the drawing, toolpath, pen tracks, paper sheet, reach limit and Points path show through the robot (as before 2026-12-16); off, the robot hides them like real objects (also in 2D). Markers, axes and labels stay on top. Saved as `VIEW_XRAY`. |
| Reach limit | The line in the 3D view around where the selected tool's pen tip can touch the paper (Tool tab, Reach limit box, Update reach limit; saved as `reach.svg` in the tool's folder). Worked out for the paper flat at the Plotter's paper height, the pen turned freely about its axis at each line's start (Turn pen while up on; Turn pen while drawing and Rotate pen along line off), joint limits and the quick self-collision check. A guide only: Generate checks every drawing. |
| Pen Z | The pen tip's Z target on the Plotter tab, with jog steps. |
| Calibrate (Plotter) | With the pen touching the paper: sets the tool offset along the pen axis so the pen tip is at the paper height. |
| Drawing (Plotter) | The file path row with Browse; the drawing's size below it. |
| Layout (Plotter box) | The drawing, its placement, tolerance, pen axis, paper height, Pen Z and Calibrate. |
| Tolerance | How far a simplified toolpath may deviate from the drawing. |
| Sharp corner | The turn angle where moves split; *Stop at sharp corners* decides whether the arm stops there. |
| Corner rounding | DENSO numeric pass `@n`: the arm blends near the corner without stopping. *Corner distance* sets it in mm (0.354 mm per n). |
| Blend pen down and up | The pen lands and lifts while the arm moves (numeric pass `@1`), instead of stopping on the paper. |
| Pen angle | The pen's turn about its own axis. *Turn pen while up* / *Turn pen while drawing*: the pen may turn where one angle does not reach everything. |
| Rotate pen along line | The pen turns with the line's direction, keeping one angle to the line (CNC: tangential tool control, as a tangential knife). For a flat or square pen tip. |
| Skip unreachable lines | Draw every line as far as the robot reaches and leave out the rest, also mid line; the parts left out are *Skipped lines* (red in the 3D view). |
| Command list | Every request a plot sends to the controller, in order, with its values. |
| Self-motion | Joint motion that keeps the tool point in place (null-space motion). |
| Orientation | Free / Tool Z down / Tool X down / Tool Y down: locks the tool orientation. On the Tool tab it belongs to the tool (`tool.json`): the Plotter tab uses it as its pen axis, locked; Free leaves the pen axis to the Plotter tab. |
| Ground | The plane Z 0 mm of the robot coordinates, part of the self-collision guard (*Check the ground*, Settings tab). |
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
| 4 | **Timing model.** Fitted 2026-12-14: `ACCEL_MM_S2_PER_PERCENT` 55, `STOP_PAUSE_S` 0, `BLEND_SPEED_FACTOR` 0.7, `SPEED_MM_S_PER_PERCENT` 8; Simulate joint speeds `PREVIEW_JOINT_SPEED_DEG_S` J1–J5 180, J6 300 °/s at 100%. **Robot 2026-12-15:** plots within 6% of the estimate (TestVectorImage +3.9%, T24 −2.5%, logo ±1.5%, T1 −6% / +2.5%, T7 +3.3%, T2 −5%, T8 −8%). **Added 2026-12-15:** the tool's turn (7.2: `TURN_DEG_S_PER_PERCENT` 3.03, `TURN_DEG_S2_PER_PERCENT` 18, from T25), at least `MIN_MOVE_S` 0.064 s per move (gear), free-curve definition 15 ms per point (was 10.5; measured 17.6 and 13.1). Offline against the robot runs (mock, final code): T14 with stopping steps 10.2 s (measured 10.6, estimate was 2.7), T15 14.6 s (16.4, was 4.5), gear as 412 Move L 29.8 s (28.0, was 5.5); unchanged plots still match: logo 12.2 s (12.07), TestVectorImage 10.9 s (10.91), T24 22.7 s (22.11), T1 4.2 / 2.2 s (3.90 / 2.27). Predictions for the next session: T14 with blended steps 8.0 s, gear at 150% with short lines as arcs and lines 15.4 s, logo with Blend pen down and up 11.0 s. **Still open:** (a) blended joins slow with the turn (7.3 table), but the model has one factor 0.7; totals are unaffected, so left as is. (b) Simulate's joint moves: too slow where the wrist turns a lot (T14 / T15 way to the start and return 35–40% faster on the robot, TestVectorImage −16%), too fast on T24's lift and return (+24%); refit the joint speeds per joint from these runs. **Refit 2026-12-16** to the 2026-12-16 gear runs in the app (7.3): `MIN_MOVE_S` 0.064 → 0.14 s, new `MIN_ROUNDED_MOVE_S` 0.19 s (moves with Corner rounding @n), `STOP_PAUSE_S` 0 → 0.1 s (stops not sent ahead). Gear estimates 22.0 / 13.8 / 13.8 / 13.8 s → 34.5 / 24.6 / 24.6 / 32.6 s (measured 35.1 / 21.9 / 25.7 / 32.4). Rebuilt earlier runs: T1 4.05 s (3.90 measured), 2.48 s (2.27); **T24 25.8 s against 22.11 s** (+17%, was +3%): T24 ran from a plot_check script, which sent short moves every 64 ms; whether the app sends slower than the scripts (its 3D view and UI on the same thread) is unverified (⏳ T24 from the app). | ⏳ Robot (11.4 B1–B7), then refit (b) |
| 6 | App exit: a rare freeze on close was fixed (2026-12-10); not proven with a native stack. Not yet tested with the controller; on the mock four closes took 0.3 s each (`robot_close_check`). | ⏳ Robot (11.4 D1, scripted) |
| 16 | **Performance. Built 2026-12-15:** the full robot meshes are cached with the simplified ones (`.cache/robot_mesh`; the window opens in 0.73 s instead of 0.93 s on Claude's test PC, from the second start on), and a free-curve point takes one controller read less (`_rbs_run(free=True)`; was 13–17.6 ms per point). | ⏳ Robot (11.4 B1: ms per point) |
| 19 | **Short moves are send-limited** (gear DXF at 70%, 412 Move L of 0.46 mm: one move every 64 ms, so 28.0 s at 10% and 28.2 s at 5%). **Fixed 2026-12-15:** three or more lines in a row under 2 mm (inside one stretch) are refitted with arcs and lines within 0.05 mm (`track.runs` "short", `SHORT_LINE_MM`, `SHORT_LINE_RUN`, `SHORT_LINE_FIT_MM`; test_exact_paths), and the estimate has a least time per move. Gear at 150% offline: 190 blended Move C / L, no free curves, 15.4 s at 10%, 19.9 s at 5% (the user's runs as free curves or tiny lines: 29–37 s, with stops). A first version made them free curves: 41 curves, more than 20, so definitions during the plot (7.3). | ⏳ Robot (11.4 B3, C3) |
| 23 | **More than 20 small free curves stop the arm** (gear, Lines off, 2026-12-15 14:30; 7.3). **Built 2026-12-15:** in a drawing with more than 20 free curves, the shortest under 20 mm become arcs and lines within 0.05 mm until 20 are left (`track._refit_small_curves`): the gear needs 20 free curves instead of 81, all defined before the start, 13.2 s estimated. Longer curves stay free curves. **Also fixed:** a curve whose move went out before its queued definition was defined twice, the second time under the next number, which shifted the numbers of all later curves (`RobotWorker._curve_sent`; this explains the about 40 definitions after the last curve). | ⏳ Robot (11.4 B9) |
| 24 | **Self-motion as free curves** (2026-12-15, 7.4): each step is one Move S through joint poses 3° (2.5° since 2026-12-16) of turn apart; offline the pen tip stays within 0.01 mm at the points and Simulate within 0.1 mm (test_self_motion). On the robot not yet run: the pen tip between the points, the even speed, Stop during a step. Stop between steps removed 2026-12-16 (10.2). On the robot also check: no stop at the joins between steps, the pen tip at the blended joins, Stop during a step (the next step is held until 0.5 s before the running one's planned end). The smoother wander (2026-12-16, 7.4): check the motion looks continuous, without corners. | ⏳ Robot (11.4 B8, scripted) |
| 20 | **Stop latency.** The disconnect on Stop during a free curve is fixed (2026-12-15, robot re-run passed). But RobSlave refuses MotionSkip while a move waits behind the running one, so Stop took effect only when the running move ended (2.0 s into a free curve). **Fixed 2026-12-15:** the next move is queued only `STOP_QUEUE_AHEAD_S` 0.5 s before the running move's planned end (`run_engine._hold_queue`; test_run_engine); shorter moves still queue at once. Risk: a move that runs over 0.5 s longer than planned stops at its end before the next. `robot_plot_check --stop-after` now counts the arm still only over fresh feedback samples. | ⏳ Robot (11.4 B2) |
| 21 | **Ink dots at pen down and pen up** (logo close-up, 2026-12-15; the T8 circles showed a small tick there too): the pen rests on the paper while the arm stops. **Built:** *Blend pen down and up* (off by default; `PEN_CHANGE_PASS_N` 1): the pen-down move and the last move before the lift are sent with `@1`; `robot_plot_check --blend-pen-changes`. Test in test_plotter. | ⏳ Robot + photo (11.4 C1, C2) |
| 22 | **Rotate pen along line, corners** (T14, 2026-12-15): every 10° step of a turn on the spot stopped (19 standstills, the user saw the wrist stop). **Fixed:** the steps flow into each other (`_turns_on_the_spot` in `_mark_blends`, with Blend moves); the arm still stops before and after the turn. The T15 wave's speed swings with the turn rate (9–21 mm/s at 10%) stay: that is the holder (7.3). | ⏳ Robot (11.4 B5, B6) |
| 25 | **Partly reachable lines and turning the pen** (7.3). **Built 2026-12-16:** *Skip unreachable lines* leaves out only the parts out of reach; *Let the pen angle change* split into *Turn pen while up* and *Turn pen while drawing*. Offline, drawn with one pen angle / *Turn pen while up*: HorizontalHolder, TestVectorImage 150% at x 330, y 60: 89.5% / 99.2% (before: 0%; 84.3% / 96.5% with the 135 mm pen and TCP 71 mm since 35c70db); VerticalHolder, T26 at x 400: 74.4%. VerticalHolder gains almost nothing from turning (its pen is on J6). If H2 and H4 pass, *Turn pen while up* becomes the default. | ⏳ Robot (11.4 B10, H1–H5) |
| 26 | **Generate is slow for a large drawing partly out of reach** with *Skip unreachable lines* and both turn settings on: the frog (128.9%, x 193, y −4, HorizontalHolder, 4974 waypoints) took 9 min 46 s in the app (2026-12-16 00:34, other jobs running on the PC), about 2 minutes of it before planning starts. Not yet profiled. | ⏳ Open |

**Fit data (2026-12-14, motion time in s, measured; pen lifted, travel at draw speed; recordings `logs/plots/plot_check_20261214-1130*`–`1132*`, `-1157*`).**

| Drawing | Settings | 10%/10% | 30%/20% | 30%/50% |
|---|---|---|---|---|
| Suunto-Logo 220% | defaults | 25.83 | – | 10.02 |
| T20 100% | Corner rounding `@6`, sharp | 5.62 | – | – |
| T22 100% | `--lines-only` | 7.17 | 4.37 | 3.00 |
| T23 100% | defaults | 15.02 | 10.74 | 7.51 |
| T15 line 100% | defaults | 3.13 | 1.41 | 1.19 |

2026-12-15 runs: `logs/plots/plot_check_20261215-*.json`; pen-turn runs `logs/probes/20261215-1310*`, `-1412*`, `-1413*` (`_T25_summary.json`).

### 10.2 Fixed, not yet committed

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
| `T26_reach.svg` | 100 mm line, 80 mm circle, 100 mm wave; placed across the edge of reach | L, C, S, each cut where the reach ends |

### 11.2 Session 2026-12-15: results

All steps of the plan ran (B1–B9, C2–C4); C5 (flat nib) and D1 were not run. Findings are in sections 7, 10, 13, 14 and 16; in short:

- ✅ Tool model matches the real holder (13). ✅ No MotionComp race; `@0` stops exact (0.02 mm). ✅ More than 20 free curves: no pauses, a re-plot reuses the curves still defined. ✅ Free curves and circles match the drawing on paper; Arcs stay on; Corner rounding stays off (16).
- Fixed during the session and passed on the robot: Stop no longer disconnects; J6 and wrist configuration nearest the arm at the start (no more full pen turns or wrist flips on the way to the start).
- Fixed after the session, ⏳ on the robot: 10.1 #19–#22. Found after the session (user's own gear plots): #23.
- Timing within 6% except where the tool turns (now in the model) and short moves (now in the model).

### 11.3 Before the session, no controller

- ✅ Every command of 11.4 planned with `--mock` at x 300, y 0, rz 90° with VerticalHolder (2026-12-15): all reachable, guard and ground check on, J5 at least 9° from 0°, the tool's lowest point 0.9 mm below the pen tip (the ground check allows 1 mm). Stop, the pen-on-paper logo, Self-motion and the close check were also run to the end on the mock.
- ✅ Planned again with `--mock` after the reach changes (2026-12-16), each with its tool: the estimates of B1–B9 and C1–C4 are unchanged, Self-motion's steps and the close check pass, and the new steps B10 and H1–H5 plan with the guard and ground check on. The script's "lowest along every move" now follows straight moves as straight (it sampled them as joint moves and showed up to 15 mm too low on long moves near the edge of reach).
- ✅ Planned again with `--mock` after the timing refit (2026-12-16 afternoon): every step plans with the guard and ground check on; the estimates in 11.4 are the new ones (B3 gear 15.4 → 27.4 s and B9 13.2 → 22.2 s: the minimum move time 0.14 s; T24 25.7 s). HorizontalHolder now has a 135 mm, Ø10 mm pen and its TCP 71 mm out (was 140 mm, Ø11, 98.5 mm; commit 35c70db), so H1–H3 draw a little less (84% / 96.5% / 96.5%). `robot_self_motion_check` rewritten for the open-ended run and checked end to end on the mock.
- ✅ #16 and #23 are built (10.1) and tested offline; both have a robot step below.

Dropped: T16 the pen as the controller's tool (2026-12-15; the script `robot_tool_check` stays); tests at 50–100% speed, T3, T5, T7 L → L dips, T13 (2026-12-14).

### 11.4 Next session, step by step

**Target:** close 10.1 #4 (with T24 from the app, B11), #6, #16, #19–#25 (#24 with today's smooth Self-motion), the ground check (7.5) and both new holders' models (7.6). Claude runs every step from a script, reads the result and says pass or fail; feedback is the judge except where a photo is asked for. You are needed at the pendant the whole time, and by hand only in A, H0, D and where it says **You**. Order: 0, A, B, C, H, D. H can be left for another day.

- `PC` = `py -3 -X utf8 -m denso_robot_ui.tools.robot_plot_check --tool VerticalHolder --at 300,0,90` (always the same tool and place, whatever is saved in the app). **The script can't see which holder is on the flange:** `--tool` must match it. Guard and ground check are on in every run.
- **How a step goes:** Claude shows the exact command, you say yes, Claude runs it. First the same command without `--go` (it connects and starts RobSlave, nothing moves), then with `--go`.
- **If a step fails:** the script stops the arm, turns the motors off and disconnects. Note a pendant code before clearing it. Claude decides from the log whether the rest can go on; steps B2–B10 don't depend on each other.
- **On the paper:** the drawings lie within x 250–360, y ±125 mm of the robot base. Keep that area clear, and 30 mm round it. B10 reaches further: x 350–450, y ±65. H: x 240–420, y −132 to 252.

**0. The session's computer (before the controller is on)**

1. Close the app. In the project folder: `git pull`, then `git submodule update --init`. If the pull is refused because of local changes (usually `settings.json` or a `tool.json`), stop and let Claude look; don't discard them.
2. `py -3 -m pip install -r denso_robot_ui/requirements.txt`.
3. Open Claude Code in the project folder and say: "Run the robot session in Project_status.md 11.4".
4. Claude runs `PC --scale 70 --runs 10/10 --mock` and `py -3 -X utf8 -m denso_robot_ui.tools.robot_self_motion_check --tool VerticalHolder --mock` (no robot). Pass: the output names VerticalHolder, the estimate is about 13.6 s, the steps are planned. If `py` is not found, use `python` instead in every command.

**A. Setup (You, about 10 minutes)**

1. Controller on, no error on the pendant, pendant in hand, nothing within the arm's reach.
2. VerticalHolder on the flange, round pen in it (sharp, for the photos). Paper taped flat over the area above.
3. Open the app: Tool tab: select VerticalHolder (the saved tool may be HorizontalHolder). Connect, Execute, 10% speed. Jog the arm to about x 300, y 0 with the pen straight down, then lower it with Pen Z (+10 / +1 / −1 / −10) until it just touches the paper. Press **Calibrate**. Pass: tell Claude the two values in the message (tool Z before → after). A change over 5 mm means the holder's model or pen length is wrong: stop and check with the ruler.
4. Raise the pen at least 50 mm, then close the app (only one program may be connected).

**B. Pen lifted 5 mm: feedback only (Claude runs; you watch)**

| Step | Command | Closes | Pass |
|---|---|---|---|
| B1 Logo, the known plot first | `PC --scale 70 --runs 10/10 --go` | #4, #16, ground check | Within 5% of 13.6 s; no pause over 0.15 s; path within 0.3 mm (p95); ground check raises nothing; definition under 15 ms per point |
| B2 Stop | `PC --drawing testdata/robot_tests/T7_long_curve_and_chain.svg --scale 100 --runs 10/10,10/10 --stop-after 9 --go` | #20 | Run 1: arm still within 1 s of Stop, 0 moves sent after it. Run 2: within 5% of 14.7 s, no pause over 0.15 s |
| B3 Short lines | `PC --drawing testdata/involute-gear-20-teeth.dxf --scale 150 --runs 10/10,5/10 --go` | #19, #4 | Within 10% of 27.4 s and 30.3 s; no pause over 0.15 s; path within 0.3 mm (p95) |
| B4 Test image | `PC --drawing testdata/TestVectorImage_v1.dxf --scale 70 --runs 10/10 --go` | #4 | Within 5% of 12.5 s |
| B5 Pen turns at corners | `PC --drawing testdata/robot_tests/T14_corners.svg --scale 100 --runs 10/10 --rotate-along --go` | #22, #4 | Within 10% of 8.7 s. **You:** the pen turns in one motion at each corner, no ticking |
| B6 Pen turns along a curve | `PC --drawing testdata/robot_tests/T15_wave_200mm.svg --scale 100 --runs 10/10 --rotate-along --go` | #22, #4 | Within 10% of 20.4 s; path within 0.3 mm (p95) |
| B7 Pen turns round the gear | `PC --drawing testdata/involute-gear-20-teeth.dxf --scale 150 --runs 10/10 --rotate-along --go` | Rotate along with VerticalHolder (7.3) | Within 10% of 269 s (about 4.5 minutes); no error; path within 0.3 mm (p95). **You:** mainly the last joint turns, back and forth over about 500° |
| B8 Self-motion | `py -3 -X utf8 -m denso_robot_ui.tools.robot_self_motion_check --tool VerticalHolder --steps 5 --speed 10 --go` (pen tip held at 280, 0, 80 mm) | #24 | The script prints PASS: pen tip within 0.5 mm, no standstill over 0.1 s from the first motion to Stop (so no stop at the joins between steps), still within 1 s of Stop. It also prints the speed at each join as a share of the median (1.0: no dip; recorded, not judged). **You:** the motion looks continuous, without corners or slowing at the joins |
| B9 Many small free curves | `PC --drawing testdata/involute-gear-20-teeth.dxf --scale 150 --runs 10/10 --no-lines --go` | #23 | 20 free curves, all defined before the first move; within 10% of 22.2 s; no pause over 0.15 s; path within 0.3 mm (p95) |
| B10 Lines partly out of reach | `PC --at 400,0,0 --drawing testdata/robot_tests/T26_reach.svg --scale 100 --runs 10/10 --skip-unreachable --go` | #25 | Dry run: about 74% drawn in 3 pieces, pen up to 428 mm from the robot's axis. Then: within 10% of 7.4 s; no error near the edge of reach; path within 0.3 mm (p95). **You:** the arm is nearly stretched out; watch that nothing is in front of it |
| B11 T24 from the app (**You** plot, Claude reads) | Open the app (VerticalHolder, Execute, 10%). Plotter: load `testdata/robot_tests/T24_many_curves.svg`, scale 100%, X 300, Y 0, rotation 90°, Paper height as calibrated, Pen-up height 5 mm and the pen lifted: set Z (Layout) to 5 mm. Generate, then Execute. Close the app afterwards. Claude reads the recording in `logs/plots/` | #4 (T24 +17%) | Measured time against the estimate (25.7 s) and the script's 22.11 s (2026-12-15): if the app is as fast as the script, the model's minimum move time is too long for T24; if slower, the app sends slower than the scripts |

**C. Pen on the paper, 10% (needs A3)**

| Step | Command | Closes | You |
|---|---|---|---|
| C1 Ink dots, as today | `PC --scale 70 --runs 10/10 --lift 0 --go` | #21 | – |
| C2 Ink dots, blended pen changes | `PC --scale 70 --runs 10/10 --lift 0 --blend-pen-changes --shift 35,0 --go` | #21 | Photo of both logos from straight above with the ruler, and a close-up of the S tail, N tops and O top on each. Pass: no dots and no gaps on the second one; this decides the default |
| C3 Plain gear (fresh paper) | `PC --drawing testdata/involute-gear-20-teeth.dxf --scale 150 --runs 10/10 --lift 0 --go` | #19 | Fresh paper first. Don't move it before C4 |
| C4 The same gear, pen turning, on top | `PC --drawing testdata/involute-gear-20-teeth.dxf --scale 150 --runs 10/10 --rotate-along --lift 0 --go` | Pen tip centred on J6 | Photo from straight above with the ruler. Pass: the two outlines lie within 0.5 mm. A steady gap means the pen tip is off J6's axis; feedback can't show that |

Optional, only with a flat pen tip: `PC --drawing testdata/robot_tests/T14_corners.svg --scale 100 --runs 10/10 --rotate-along --lift 0 --shift 0,-80 --go`; photo: every line equally wide.

**H. HorizontalHolder: partial lines and turning the pen**

This holder gains most from turning. `PH` = `py -3 -X utf8 -m denso_robot_ui.tools.robot_plot_check --tool HorizontalHolder --at 330,60,90 --drawing testdata/TestVectorImage_v1.dxf --scale 150 --runs 10/10 --skip-unreachable`.

H0 (**You**): raise the pen at least 50 mm and turn the motors off. Change to HorizontalHolder with a round pen. Tape fresh paper (A3) over x 240–420, y −132 to 252. Motors on, then repeat A3 with HorizontalHolder selected in the Tool tab, and A4.

| Step | Command | Closes | Pass |
|---|---|---|---|
| H1 One pen angle | `PH --go` | #25, #4 | Dry run: about 84% drawn in 3 pieces, 3 parts left out. Then: within 10% of 20.2 s; no error; path within 0.3 mm (p95) |
| H2 Turn pen while up | `PH --turn-up --go` | #25 | Dry run: about 96.5% drawn in 3 pieces, pen angle changing 30°. Then as H1, within 10% of 24.2 s. **You:** the pen turns only in the air |
| H3 Turn pen while drawing | `PH --turn-drawing --go` | #25 | Dry run: about 96.5% drawn in 1 piece, pen angle changing 30°. Then as H1, within 10% of 32.1 s. **You:** the pen turns evenly, without stops |
| H4 H2 on the paper | `PH --turn-up --lift 0 --go` | #25 | Within 10% of 24.2 s. Don't move the paper before H5 |
| H5 H3 on the paper, on top | `PH --turn-drawing --lift 0 --go` | #25 | Within 10% of 32.1 s. **You:** photo from straight above with the ruler, and close-ups where the pen was lifted in H4. Pass: the pieces meet and the two outlines lie within 0.5 mm. A gap means the pen tip is not where the tool's TCP says |

H4 and H5 only if H1–H3 pass. H2 and H4 decide whether *Turn pen while up* becomes the default.

**D. End**

1. Claude: `py -3 -X utf8 -m denso_robot_ui.tools.robot_close_check --times 4 --go`: opens the app, connects and closes it four times, twice while still connected. The arm doesn't move. Pass: every close under 5 s. Closes #6.
2. You: motors off and no error on the pendant; controller off.
3. Claude, the same day: refits Simulate's joint speeds from the ways to the start and back in B1–B7 (#4 b), records every result here and removes the closed items.

#5 (`test_points` time-outs) was closed 2026-12-15: its wait is 30 s and the full runs since then passed.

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
- **3D view help:** when a mouse or keyboard action in the 3D or 2D view is added, changed or removed, update the help behind the view's ? button (`ui/view_help.py`) in the same change.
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
- The new holders' models are not yet checked with a ruler on the robot (the old PenPlotter holder reached about 5 mm further down than its model, 2026-12-15). Read the dry run's lowest heights before `--go` when the tool or the pose changes a lot (tilted pen).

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
| What does enabling b-CAP slave mode take (option, licence, cost)? | Ask DENSO |
| Change J5 of the saved Logo pose (J5 = 0°, so Self-motion refuses from it)? | User's choice |
| Move PenHolder.stl about 5 mm towards the pen in `tool.json` (the real holder reaches about 5 mm lower than its model, 13)? | User's choice |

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
| 2026-12-15 | Arcs (C) stay on by default (the circle as Move C is slightly rounder than as one free curve; same time). |
| 2026-12-15 | Corner rounding stays off by default (no visible or time difference on the logo at 10%). |
| 2026-12-15 | T16 (the pen as the controller's tool) dropped from the test plan. |
| 2026-12-15 | A plot starts in the wrist configuration nearest the arm (J6 by whole turns or the wrist flipped). |
