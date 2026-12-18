# Ultra Control: project status


## 1. Questions & ToDo (user only, Claude does not edit)

After current task is done. Update and prepare test plan in project_status.md 11.4. Minimize need for tool changes. Prefer Horizontal holder when possible (it is mechanically more robust and accurate). Prepare test to adjust "Estimated pen track". Do as many test as possible to one paper (with offset). A4 paper with 20% safety margin.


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
- **Queue:** RobSlave holds one move waiting behind the running one and replies busy (`0x80010004`) to more, MotionSkip included, until the waiting move starts. So the app queues the next move only shortly before the running one ends (`run_engine`: 0.5 s, 0.15 s while a free curve is defined), and a move behind one already waiting only shortly before that one ends (2026-12-17: Stop was refused for 2 s with two Self-motion steps queued). Every free-curve point also needs `T0`, so definitions are slow (about 46 ms per point) while a queued move holds it.
- **MotionComp:** reports complete only after the last queued move (probe, 2026-12-15: no race between queued moves).
- **Free curves:** the RC7 keeps curves 1–20, at most 200 points each. A plot defines its first 20 curves before the first move (arm still), later ones in the background when a number is free again.
- **Free variables:** RobSlave's own `P2`–`P5` / `J2`–`J5`. `P100` and up don't exist. The site's own programs also use `I0`–`I4`, `S0`, `F1`.
- **Controller facts:** `@CURRENT_TOOL` and `@CURRENT_WORK` 0 (poses are flange poses in the base frame); about 40 PAC tasks. Name lists and help aren't available over b-CAP (`0x80004001`).
- **One b-CAP client at a time:** a second connection, even read-only, times out at Service_Start, and the pendant then shows 601F (level 1). So feedback must stay on the moving connection, and the app must be closed while Claude's scripts run.
- **Not available:** b-CAP slave mode (error 30718, option not enabled; ask DENSO before trying again); Move C / S through `Robot_Move` (`0x80070057`); a speed option inside a move (`0x80070057`); fractional numeric pass such as `@0.5` (`0x80070057`).
- **Speed and acceleration:** the app always sends `ExtSpeed [speed, accel, accel]` (one value alone gives speed² / 100 acceleration). Speed: 8 mm/s per % (confirmed). Acceleration about 55 mm/s² per % (fitted, 10.1 #4).
- **Speed shares:** a Move L / C / S with a share (`T0` Az) makes RobSlave set its internal SPEED for that move and restore it after. A controller stop in between (60D0 in Self-motion, 2026-12-17 11:12) most likely left it at 24.6% until the controller was switched off: V0's jogs and V1 ran at a quarter of the set speed (unverified, from V1 against V4). The app reads `@SPEED` at connect and at each run start and warns under 100% (10.1 #30). Plots send shares only with Travel ≠ Draw speed: no error, but slower (#28).
- **Turning the tool:** a Move L that changes the flange's orientation runs no faster than the controller's rotation speed, and the line waits for it: move time = the longer of the line and the turn. Measured (T25, 2026-12-15, two poses): a 45° turn takes 1.57 s at 10% and 0.91 s at 20% (acceleration 20%), with or without a 30 mm line; fitted as about 3 °/s per % of speed and 18 °/s² per % of acceleration (`plotter/timing.py`). VerticalHolder turning the pen about J6: median 30 °/s at 10% (V4), up to 90 °/s on the spot (V5).
- **Feedback:** reads take about 1.4 ms; at the 50 Hz setting the app gets about 32 Hz. Feedback is also read while RobSlave waits, so gaps are now short (longest about 0.16 s). `MotionComp` reports complete about 70 ms before the final pose arrives.
- **Connecting starts RobSlave;** motors are unchanged. Execute connects, starts RobSlave and turns the motors on; Simulate turns the motors off and stops RobSlave.

### 7.3 Pen plotter

**How it works**

- `svgelements` (SVG) and `ezdxf` (DXF) read the drawing. Each line keeps its own segments (lines, circular arcs, other curves sampled every 0.02 mm). Lines whose ends meet within 0.01 mm are joined.
- Each smooth stretch becomes moves by type: straight line → Move L; circular arc → Move C; other curves → Move S (free curve) through points placed so the app's stand-in spline stays within 0.05 mm of the drawing (section 8).
- Moves split at sharp corners (default 40°). With Blend moves on, joins are passed with `@P`.
- Every waypoint is solved with the app's arm model and checked for reach, joint limits and joint jumps. Generate picks the pen angle (about the pen's axis) with the least wrist travel. Two settings (Toolpath, Reach; both off by default; ✅ on the robot 2026-12-17, H2 / H3, pen lifted) let it turn where no single angle reaches everything; one angle is always tried first:
  - *Turn pen while up* (`PLOTTER_TURN_PEN_UP`): the pen turns between lines. Arcs and free curves stay. It costs time, and lines drawn at different angles meet exactly only if the tool offset is exact.
  - *Turn pen while drawing* (`PLOTTER_TURN_PEN_DRAWING`): the pen turns during a line instead of lifting. That line becomes lines (Move L) only, 5° per mm at most.
  - Split 2026-12-16 from *Let the pen angle change* (`PLOTTER_TURN_PEN`), whose value both take over. Neither is used with *Rotate pen along line*. HorizontalHolder gains most: its pen is 70 mm off J6.
- *Rotate pen along line* (Toolpath, Special pens; off by default, `PLOTTER_ROTATE_ALONG_LINE`): for a pen tip that is not round. The pen turns about its own axis so it keeps one angle to the line (`solve.along_line_track`, `solve_track(pen_angles=…)`). Lines only (Move L). Each straight piece keeps one angle; where pieces meet at less than Sharp corner (curves drawn as short lines) the pen turns while it moves on; at sharper corners the arm stops, turns the pen on the spot in steps of at most 10° that flow into each other (`@P`, with Blend moves), and stops again. A line drawn either way gives the same angle (180° period, as for a flat nib), and round a closed outline the pen turns either way at 90° corners, whichever stays nearer its first angle (`_balanced_unwrap`). Pen up, the angle changes evenly to the next line's. Generate picks the pen's angle to the line (least wrist travel).
  - **On the robot (2026-12-15, pen lifted):** T14 corners and the T15 wave ran without error, but slowly: the pen turns at about 29 °/s at 10% (see 7.2), so T14 took 10.6 s and T15 16.4 s (lines alone about 3 s). The estimate and Simulate now include the turn time.
  - **The holder limits it:** the pen is 70 mm off J6 (Tool X), so a pen turn needs J1–J5 too. Drawings whose lines turn 180° or more along a curve (circles, the logo, TestVectorImage's arcs) are out of reach at any placement; only straight lines and gentle curves work. That was the first holder and is still so for HorizontalHolder.
  - **VerticalHolder (pen along J6) draws them:** the pen turns with J6 alone. Needed: the pen turns at most 10° per waypoint while moving too (a tooth root turns 30° in 1.4 mm), J6 takes the pen's turn before each solve (`solve._turn_flange`) and the quick screening solves every waypoint in this mode. ✅ On the robot (2026-12-17, V4): the gear at 100% at x 240, y 138, rz 90°, 876 moves, 6507° of pen turning, 256.6 s at 10%, no error. Placed nearer the robot (x 188) J5 passed 0° and the RC7 stopped with 607F; since 2026-12-17 Generate refuses waypoints within 5° of J5 = 0° and any line where J5 changes sign (`J5_MIN_DEG`), and *Lift pen to change arm configuration* can change it in the air.
  - ⏳ J6 range (±360° in settings): a long spiral or repeated circles can run out of J6; Generate then reports the waypoints as not reachable. No unwinding in the air yet.
  - ⏳ The pen's angle to the line is chosen by Generate; a setting for it (for example "nib across the line") if needed.
- *Skip unreachable lines* (Toolpath, Reach; off by default; `plotter/reach.py`): every line is drawn as far as the robot reaches, also when that is in the middle of it, and goes on where it comes back within reach. The drawn parts keep the drawing's exact shape (a cut arc is the same arc, shorter); only the parts left out show red in the 3D view. "Can't reach" is every reason a point is refused: distance, joint limits, joint jumps, self-collision. The pen stops 1–2 mm before the limit; no piece is shorter than 1 mm.
  - How: lines are sampled every 1 mm, the arm's pose is computed for 72 pen angles at each sample (closed form), and the plan that draws the most is chosen. The finished toolpath is then solved and collision-checked as a whole as always; what that refuses is blocked and planned again (up to 12 times).
  - The one pen angle that draws the most; with *Turn pen while up* or *Turn pen while drawing* the pen turns where that draws more. Pieces drawn at one angle stay arcs and free curves.
  - With *Rotate pen along line*: cut the same way, at the pen's angle to the line that draws the most.
  - Pen-up moves go straight, or round the robot's base where straight is out of reach.
  - ✅ On the robot (2026-12-17, pen lifted): B10, H1–H3 drew 80–97% with no error near the edge of reach.
- The whole toolpath is checked for self-collision at Generate.
- Pen changes: lift and travel in the air (`@P`); the pen stops 1 mm above the paper and goes straight down, and the arm stops when the pen touches and before it lifts (no ink dots on paper since #21, C1 2026-12-17). *Blend pen down and up* (`PLOTTER_BLEND_PEN_CHANGES`, off) lands and lifts with numeric pass `@1` instead: no visible difference on paper (C2). The way to the start rises straight up, crosses at a safe height and comes straight down (`plotter/start_path.py`).
- **Wrist at the start:** a plot's joints are turned to the configuration nearest the arm: J6 by whole turns, or the wrist flipped (J4 ∓ 180°, J5 → −J5, J6 ∓ 180°, the same flange pose), whichever starts nearest with every pose within the limits (`nearest_wrist` / `shift_wrist`); a flipped plot is checked for self-collision when Plot is pressed, otherwise the planned wrist is kept.
- **Short lines:** three or more lines in a row under 2 mm each (a DXF curve as tiny lines) are refitted with arcs and lines within 0.05 mm (`SHORT_LINE_FIT_MM`): each queued move costs about 64 ms, so 0.46 mm lines held the pen to about 8 mm/s at any speed (gear, 2026-12-15; ✅ 2026-12-17: the gear 28% faster). Not free curves: a drawing with more than 20 free curves defines the rest during the plot, and the arm waits for them (below).
- **Short blended moves:** the gear as 170 arcs and lines of 0.2–3 mm draws smoothest and fastest with blended corners and no Corner rounding (2026-12-16, `logs/plots/20261216-0919*`–`0923*`); Stop at sharp corners at 40° stops at every tooth corner (+60% time).
- **More than 20 small free curves are slow** (definitions wait behind queued moves; the gear as 79 curves took 3.5× its estimate, 2026-12-15): now at most 20 are left when the curves are short (✅ B9, 2026-12-17).
- **Corners:** plain blending (`@P`) cuts a 90° corner by about 1 mm at 10% and 3–5 mm at 20–30% (C3 photos, 2026-12-17; 10.1 #29). Options:
  - *Stop at sharp corners*: turns above Sharp corner stop exactly (sharp, no visible ink dot).
  - *Corner rounding* (Toolpath, Accuracy; needs Blend moves, off by default): DENSO numeric pass `@n`; *Corner distance* in mm (0.354 mm per n, `@1`–`@100`, the `@n` shown beside it); *Apply at* Sharp corners or Every join. Confirmed on paper: `@3` ≈ 1.0 mm, `@10` ≈ 3.5 mm from a 90° corner. `@1` (0.35 mm) is the smallest. Works on Robot_Move J poses and RobSlave Move L/C/S. On the logo at 10% (2026-12-15, photo and close-up) `@1`–`@3` at every join looked the same as plain blending and took the same time.
  - Settings: `PLOTTER_CORNER_ROUNDING`, `PLOTTER_CORNER_PASS_N` (saved as n), `PLOTTER_CORNER_PASS_ALL`.
- **Plot time estimate** (`plotter/timing.py`): trapezoidal speed per move, reduced speed through blended joins, waits for free curves not yet defined, at least 64 ms per move, and moves that turn the tool last at least as long as the turn (7.2). Constants fitted to robot runs (10.1 #4); pass mark ±50% (16). Simulate plays the same timeline.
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

- The Self-motion tab moves the joints at random while the pen tip (TCP) stays in place, until Stop. Each step turns the tool inside a cone around "down" (Tilt limit), or freely with Orientation Free. Start refuses when |J5| < 10°.
- Each step turns smoothly through up to 4 orientations (fewer if no path is found), solved with the pen tip fixed every 2.5° of turn and sent as one free curve (Move S) through those joint poses. The orientations wander on in one direction with a small drift, and each step leaves along the direction the last one ended (`hermite_turn`), so steps join without a corner.
- The steps are planned in a separate process, two ahead, and run as one open-ended run (`start_moves(open_end=True)`, `extend_moves`), each queued blended behind the one before. **One external speed per run** from the flange's path (`run_speed`: HorizontalHolder 5.1% at 10%, its pen 70 mm off J6; VerticalHolder 10%); no speed shares (they stopped the controller with 60D0, 7.2). The run engine holds each step until shortly before the one ahead of it ends, from the plan or, when the feedback shows it ahead or behind, from the feedback.
- Simulate plays the same points at the plot timing model's times; only the first step eases in.
- On the robot: ✅ Move L chains (pen tip within 0.1 mm, 2026-12-11). 2026-12-17 VerticalHolder, 10% (V2): no standstill at the joins, still 0.67 s after Stop; pen tip off by up to 3.2 mm by the feedback (10.1 #24). ❌ V2b, 5%: Stop refused with two steps queued: fixed, ⏳ robot.

### 7.5 Jogging, poses and moves

- In Execute, only the jog step buttons (+10 / +1 / −1 / −10) move the robot straight away. Target edits wait for the move button (Simulate / Execute / Stop) under the tabs.
- Pose buttons (Settings tab, Poses box) always use a PTP (joint) move: a linear move can't change the arm configuration.
- Settings tab: Interpolation (PTP / Linear), Speed and Acceleration in % (always editable; for targets, Points, poses and Self-motion; the Plotter has its own), High path accuracy (sent once per connection when it changes).
- The self-collision guard checks every path before it is sent: the arm, the tool, and the ground (Z 0 mm in robot coordinates). The tool and links 2–6 may be at most 1 mm below it (the pen on the paper); an arm already lower may only move up. *Check the ground* (Settings tab; on the Plotter tab too until 2026-12-17), on by default; turn it off for paper below 0 mm. The Pen Z jog steps on the Plotter tab never check the ground, so the pen can always be lowered for Calibrate; everything else is still checked for them. Arc and free-curve moves run only as part of a toolpath checked at Generate.

### 7.6 Simulation, recordings and tools

- Simulate plays moves on the target robot in the 3D view with the plot timing model. Stop leaves the target where it stopped. A completed plot simulation stays at the plot's end and, with Return to start, travels back on the robot's moves at Travel speed. Every change to real plotting is mirrored in the simulation and the 3D view.
- **Every robot plot is recorded** to `logs/plots/<time>_<drawing>/`: `feedback.csv`, `plan.csv`, `run.json`, `analysis.csv`. `python -m denso_robot_ui.tools.plot_report [folder]` summarises one (measured time is plan start to plan end; `to_start_s` and `return_s` apart).
- **The app's feedback is not the real pen track.** Use it for timing, stops and rough speed only. Judge accuracy from ink on paper (photo from straight above with a ruler) or the probe's `record` (a read every ~2 ms).
- `app.log` has every move sent, with times.
- **Scripts** (app closed; dry run unless `--go`; each needs the user's yes):
  - `python -X utf8 -m denso_robot_ui.tools.robot_plot_check [--drawing FILE] [--scale %] [--runs 10/10,30/50] [--lift MM] [--lines-only] [--no-arcs] [--no-lines] [--no-free-curves] [--tolerance MM] [--rotate-along] [--corner-rounding N] [--blend-pen-changes] [--at X,Y[,RZ]] [--shift DX,DY] [--stop-after S] [--skip-unreachable] [--turn-up] [--turn-drawing] [--tool NAME] [--high-path-accuracy on|off] [--mock] [--go]`: plots through the app's window code with the pen lifted; reports estimate vs measured, pauses, joins, way to the start and return vs Simulate. Results in `logs/plots/plot_check_*.json`.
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
| Plotter page | One page (2026-12-18; Layout, Paper and Toolpath sub-tabs before): Drawing, Calibration, Toolpath (Speed and smoothness, Accuracy, Reach, Other), Paper sheet, Paper height and pen; Command list, Generate toolpath and Go to start always in view at the bottom. |
| Help card (Plotter settings) | Hovering over a setting's label or field shows its card: what it does, its effect (Speed ↑, Accuracy ↓, Reach ↑: the effect of turning it on, or of a higher value), the normal value, what it needs and the robot test results. A setting that does nothing now is greyed out and its card says why first ("Not available: Needs Blend moves"). The Layout page still shows the effect as a short grey tag at the row's end; the Toolpath page has none, to be narrower (2026-12-17; ? buttons until 2026-12-18, tags on the Toolpath page until 2026-12-18). |
| Draw (Travel speed, Acceleration) | The Travel speed field turned below its lowest speed (the default): travel moves at the draw speed (2026-12-18; a checkbox of its own 2026-12-17). Plot acceleration turned below Auto: the acceleration % is the draw speed's % (draw 5%: acceleration 5%; 2026-12-18). Shown as *Draw* (was *Same as draw speed*, user 2026-12-18). |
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
| Paper sheet | A paper size (A5–A1, Letter, Legal) shown in the 3D view where the real sheet lies (Plotter tab, Paper sheet box: Paper, Paper X / Y, Paper rotation; in the 3D view Shift + drag on the paper outside the drawing moves it, Shift + right-drag rotates it). A visual aid only. Not the same as Paper outline (the drawing's bounding rectangle). |
| X-ray (3D view) | The button next to 3D / 2D / ?: on, the drawing, toolpath, pen tracks, paper sheet, reach limit and Points path show through the robot (as before 2026-12-16); off, the robot hides them like real objects (also in 2D). Markers, axes and labels stay on top. Saved as `VIEW_XRAY`. |
| Reach limit | The line in the 3D view around where the selected tool's pen tip can touch the paper (Tool tab, Reach limit box, Update reach limit; saved as `reach.svg` in the tool's folder). Worked out for the paper flat at the Plotter's paper height, the pen turned freely about its axis at each line's start (Turn pen while up on; Turn pen while drawing and Rotate pen along line off), joint limits and the quick self-collision check. A guide only: Generate checks every drawing. |
| Pen Z | The pen tip's Z target (Plotter tab, Calibration), with jog steps that move straight away, not checked against the paper. |
| Calibrate (Plotter) | With the pen touching the paper: sets the tool offset along the pen axis so the pen tip is at the paper height. Execute: from the robot's pen tip; Simulate: from the target's. |
| Turn tool to its axis | Plotter tab, Calibration: turns the tool so that its Orientation axis (Tool tab) points straight down, the pen tip staying. |
| Estimated pen track | A line in the 2D / 3D view (View panel): where the pen is likely to draw with the current settings, corners cut and curves drawn inside at speed. An estimate (v1), not measured mm. |
| Drawing box (Plotter) | The drawing file (whole file name, the folder's start shortened), its size, and its placement (X, Y, Rotation, Scale). |
| Tolerance | How far the toolpath may deviate from the drawing where curves are fitted with lines and arcs. Shows N/A when nothing uses it (Free curves on, unless Rotate pen along line or Turn pen while drawing with Skip unreachable lines). |
| Sharp corner | A join that turns more than the angle in *Stop corners sharper [angle]* (one row since 2026-12-18; *Sharp corner* and *Stop at sharp corners* before): ticked, the arm stops there; Round corners at sharp corners and Rotate pen along line use the angle too. Turns inside one smooth curve or arc never count. |
| Split free curves at | Plotter, Accuracy: where the drawing's curve segments meet at a sharper turn, the free curve ends and a new one starts (2026-12-18; the Sharp corner angle before). Joins between a curve and a line or arc always end it. Needs Free curves. |
| Corner rounding | DENSO numeric pass `@n`: the arm blends near the corner without stopping. Plotter row *Round corners with [distance] @n at [Sharp corners / Every join]* (one row since 2026-12-18; *Corner rounding*, *Corner distance* and *Apply at* before): the distance in mm, 0.354 mm per n. |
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
| 4 | **Timing model.** Pass mark ±50% of the robot (user, 2026-12-17; 16). Refit 2026-12-17 to the script runs (`logs/plots/plot_check_20261217-*.json`); the J6 turn rule fitted to V1 was taken out (V1 ran at a 24.6% internal speed, 7.2). The afternoon's runs, measured against today's estimate: V3 gear −10.5%, V4 gear with the pen turning +6%, V5 pen turns on the spot +5% / +7%, T1 −6.7% / −2.0%, T23 −4.8% / −15.9%, B11 from the app +3%: all well inside ±50%. Simulate's ways to the start ran up to 57% longer than on the robot (median +43%, 23 recordings of 2026-12-17): its joint moves took J4 and J5 at 180 °/s at 100%, the robot turned them about as fast as J6 (J4 203° in 7.1 s at 10%). **Fixed 2026-12-17, ⏳ to confirm on the next robot runs:** J4 and J5 300 °/s (`JOINT_SPEED_DEG_S`, also the plot's joint moves); by hand from the recordings the long ways come out about 8% short, short ones still up to 30% long (their pen lifts). | ⏳ Watch (12: warn over ±50% and 10 s) |
| 24 | **Self-motion: Stop** (7.4). V2 (VerticalHolder, 10%, one speed): no standstill at the joins, arm still 0.67 s after Stop. ❌ V2b (5%): RobSlave refused Stop for 2 s with two steps queued. **Fixed, ⏳ robot:** a move behind one already queued waits too, the feedback can lengthen a hold, a free curve counts as started only near the end of the one before (10.2). **Also:** the pen tip strays 2–3 mm from its point by the feedback, more at higher joint speed (V2, up to 3.2 mm): servo lag or samples not taken at one instant; feedback can't tell (unverified). | ⏳ Robot (11.4 S2–S6) |
| 25 | **Turn pen while up as the default?** H1–H3 passed (11.2). H4 / H5 (on paper where the pen must turn) moved onto A4 at the inner edge of reach (2026-12-18). | ⏳ Robot (11.4 S9–S11) |
| 26 | **Generate is slow for a large drawing partly out of reach** with *Skip unreachable lines* and both turn settings on: the frog (128.9%, 4974 waypoints) took 9 min 46 s (2026-12-16, other jobs running). Profiled 2026-12-17 (frog, x 193, y −4, HorizontalHolder; times under the profiler): 1359 s in all, 781 s of it in the pen-angle search checking each candidate's collisions in full. **Partly fixed 2026-12-17:** candidates are checked only to their first collision, now 664 s in all, the search 126 s. Then the reach planner's quick collision check tries a coarse 26-face shape around each arm part first (same results): its checks 199 s → 109 s, **566 s in all** (2.4× faster than at first). What is left: the reach planner 433 s (`_plan_for` 260 s, its pose and landing searches), the final full collision checks 177 s. | ⏳ Open, more than half done |
| 28 | **Moves with a speed share send slower:** B12 (Travel ≠ Draw speed) took 14.31 s against 9.65 s (+48%), a move every 0.20 s; no 60D0 or other error. Cause not looked at. Decision: keep Travel = Draw (16). | ⏳ Open, low |
| 29 | **Corner cutting against speed** (C3 photos): a 90° corner cut about 1 mm at 10%, 3–5 mm at 20–30%; 135° and 170° turns much more. High path accuracy shows no clear gain. | Decision (user): slow down or stop at sharp corners? |
| 30 | **Is `@SPEED` RobSlave's internal speed?** The app now reads it and warns under 100% (7.2); whether it is the value a share move changes is unverified. | ⏳ Robot (11.4 S1) |
| 32 | **Corners in free curves.** *Split free curves at* (2026-12-18) is apart from the stop angle: whether splitting a free curve at a corner draws it sharper than one free curve through it is not measured (11.5 T28). Later maybe a **radius rule**: a bend tighter than some radius inside one smooth curve counts as a corner too (today it never does; with #29). | ⏳ Robot (11.5 T28) |

### 10.2 Fixed, not yet committed

(None.)

## 11. Robot tests

Prepared in advance so a session with the controller can start straight away. Drawings are in [testdata/robot_tests/](testdata/robot_tests/), in mm, to be run at scale 100%.

### 11.1 Before any robot test

- Someone at the pendant, ready to stop.
- Claude runs anything on the robot only after the user's explicit yes to the exact action shown. The app must be closed while Claude's scripts run (one b-CAP client).
- Start at 10% speed with the pen lifted (5 mm unless the test says otherwise).
- **Default test settings:** Move types S, C and L on; Blend moves on; Stop corners sharper 40° off; Return to start on.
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

### 11.2 What the robot sessions established (2026-12-11 to 2026-12-17)

Details are in git history and the recordings (`logs/plots/`, `logs/probes/`); findings are in sections 7, 10, 13, 14 and 16.

- **Plots:** no MotionComp race; `@0` stops exact; Stop halts a plot within 0.2 s (B2); free curves and circles match the drawing on paper (T2); more than 20 free curves run without pauses, the first 20 defined before the first move (B9); lines partly out of reach are drawn as far as the arm reaches (B10, H1–H3: 80–97%); the pen turns at corners in one motion (B5); VerticalHolder draws the gear with the pen turning 6507° (V4); no ink dots at pen down and up (C1, C2); the app closes in under 1.3 s (D1).
- **The app's send rate:** after the display fix it sends a move every 0.16 s (median, B11; 0.27 s before), about as fast as the scripts.
- **Timing:** see 10.1 #4.
- **Path from the feedback:** p95 0.02–0.9 mm; the samples over 0.5 mm are where the arm slows at blended corners and pen stops (corner cutting, #29).
- **Speed shares:** in a plot no error (B12) but slow (#28); in Self-motion they stopped the controller with 60D0 (7.2).
- **Holders:** HorizontalHolder's TCP X moved 71.0 → 79.7 mm over the day (pen remounted); VerticalHolder Z 159.0 mm (model 160.4). Calibrate after every remount.
- **Not done:** H4 / H5 (now on A4, 11.4 S9–S11), the pen-tip-on-J6 check (needs a stiffer holder and a photo).

Dropped: T16 the pen as the controller's tool (`robot_tool_check` stays); tests at 50–100% speed, T3, T5, T7 L → L dips, T13.

### 11.3 Before the session, no controller

1. Close the app. `git pull`; if refused because of local changes, stop and let Claude look.
2. Claude runs the steps of 11.4 with `--mock` (planning only): all plan.
3. ✅ Run 2026-12-18 with `--mock`, HorizontalHolder: S1–S11 and P1–P10 plan and finish; times as in the table (S7 now 23.2 s). Self-motion shows CHECK on the mock, as always (it doesn't follow a Move S).

### 11.4 Next session, step by step

**Target:** close #24 (Self-motion's Stop, after the run-engine fix), #30 (`@SPEED`) and #25 (H4 / H5 on A4); check that the run-engine fix leaves plots as they were (Stop, free curves); measure what the **Estimated pen track** (v1) needs: corner cuts against speed and acceleration, how far inside a small circle the pen draws, and corners inside free curves (#32). **HorizontalHolder** the whole session (calibrated 79.7 mm, 2026-12-17; the stiffer and more accurate holder): no holder change. Claude runs every step from a script, reads the result and says pass or fail. You are needed at the pendant the whole time, and for two sheets of paper and their photos.

- `PC` = `py -3 -X utf8 -m denso_robot_ui.tools.robot_plot_check --tool HorizontalHolder`; `SM` = `py -3 -X utf8 -m denso_robot_ui.tools.robot_self_motion_check --tool HorizontalHolder`. Guard and ground check on; High path accuracy as saved; test defaults (11.1): Blend moves on, Stop corners and Round corners off.
- **How a step goes:** Claude shows the exact command, you say yes, Claude runs it: first without `--go` (connects, nothing moves), then with `--go`.
- **If a step fails:** the script stops the arm, turns the motors off and disconnects. Note a pendant code before clearing it (14). If Stop fails, use the pendant's stop.
- **Paper:** A4 on the saved outline (x 101–311, y −70 to 227); every drawing inside the 20% margin (x 143–269, y −10.8 to 167.4), except S10–S11 (below). Self-motion holds the pen tip 80 mm above the sheet.
- **Pass marks:** time within ±50% of the estimate (16); Stop: arm still within 1 s; no standstill over 0.1 s between Self-motion steps. The P steps have no pass mark: they measure.
- **Dry runs:** every P step planned with `--mock` on 2026-12-18: all reachable with HorizontalHolder, J5 at least 79° from 0°, only the pen tip at the paper.

**A. Setup (You, about 10 minutes)**

1. Controller on, no error on the pendant, pendant in hand, nothing within the arm's reach.
2. HorizontalHolder with a round pen; **sheet 1: A4 mm paper** on the outline.
3. Open the app. Settings: Interpolation Joint. Connect, Execute, 10%. Plotter tab, **Calibration** box: jog the pen to about x 155, y 150 (Angles & target), lower it with the Pen Z jog steps until it just touches, press **Calibrate**. Tell Claude tool X before → after (79.7 mm; over 5 mm change: stop and measure).
4. Raise the pen at least 50 mm, close the app.

**Sheet 1** (mm paper; robot X across the sheet, Y along it; centres of the drawings' ink, rotation 90°):

| Robot y \ x | 164 | 206 | 248 |
|---|---|---|---|
| 12 | P1 T14 20/20 | P2 T14 30/10 | P3 T14 10/30 |
| 56 | P4 T14 30/30 | P5 T14 40/40 | (free) |
| 108 | P9 + P10 T28 on top (x 147–265, y 81–135) | | |
| 152 | P6 circle r10, 10% | P7 r10, 20% | P8 r10, 30% |

**S. Steps**

| Step | Command | Closes | Pass | Run by | Photo needed |
|---|---|---|---|---|---|
| S1 Internal speed | `SM --steps 5 --speed 10 --at 240,100,80` (dry run: connects, nothing moves) | #30 | `app.log` shows "Internal speed (@SPEED) 100%". Under 100%: stop; controller off and on, then again. Not readable: note it, go on | Claude | No |
| S2 Self-motion, Stop at the usual moment | `SM --steps 5 --speed 10 --at 240,100,80 --go` | #24 | PASS printed; still within 1 s of Stop; no "Stop request failed"; no standstill over 0.1 s. **You:** continuous motion, the pen tip stays on its point by eye | Claude | No |
| S3 Stop early in a step | the same with `--stop-after 0.2` | #24 | As S2 | Claude | No |
| S4 Stop late in a step | the same with `--stop-after 3` | #24 | As S2 | Claude | No |
| S5 Faster steps | `SM --steps 5 --speed 20 --at 240,100,80 --go` | #24 | As S2 (more moves wait in the queue at 20%) | Claude | No |
| S6 Plot Stop | `PC --at 206,78,90 --drawing testdata/robot_tests/T7_long_curve_and_chain.svg --scale 65 --runs 10/10 --stop-after 5 --go` (pen lifted 5 mm) | run engine | Arm still within 1 s of Stop, no move sent after it, no error | Claude | No |
| S7 Many free curves | `PC --at 206,78,90 --drawing testdata/robot_tests/T24_many_curves.svg --scale 100 --runs 10/10 --go` (pen lifted) | run engine, #4 | Within ±50% of the estimate (2026-12-17: 22.34 s); "motion complete" under 15 times; no pause over 0.5 s | Claude | No |
| S8 The new Plotter tab (**You** plot, Claude reads) | Open the app: Plotter tab (one page, sliders): Drawing: File `T24_many_curves.svg`, Scale 100%, X 206, Y 78, Rotation 90°; Paper height and pen: Paper height 5 mm (pen lifted); Toolpath: test defaults (11.1); Generate toolpath, Execute. Set Paper height back to 0 mm, close the app | #4 | Within ±50% of the app's estimate; tell Claude anything in the new layout that is unclear | You | No |
| P1 Corners 20/20 | `PC --at 164,12,90 --drawing testdata/robot_tests/T14_corners.svg --scale 100 --runs 20/20 --lift 0 --go` | Pen estimate | Dry run: 1.40 s. Estimate cuts the 90° / 135° / 170° corners by 2.8 / 3.7 / 4.0 mm (C3 at 20%: about 3 mm at 90°) | Claude | No |
| P2 Corners, speed only | `PC --at 206,12,90 --drawing testdata/robot_tests/T14_corners.svg --scale 100 --runs 30/10 --lift 0 --go` | Pen estimate | Dry run: 1.60 s. Estimate 4.1 / 5.4 / 5.8 mm. Against P3: does acceleration alone change the cut? | Claude | No |
| P3 Corners, acceleration only | `PC --at 248,12,90 --drawing testdata/robot_tests/T14_corners.svg --scale 100 --runs 10/30 --lift 0 --go` | Pen estimate | Dry run: 1.99 s. Estimate 0.2 / 0.3 / 0.3 mm | Claude | No |
| P4 Corners 30/30 | `PC --at 164,56,90 --drawing testdata/robot_tests/T14_corners.svg --scale 100 --runs 30/30 --lift 0 --go` | Pen estimate | Dry run: 1.08 s. Estimate 4.1 / 5.4 / 5.8 mm (C3 at 30%: about 5 mm at 90°) | Claude | No |
| P5 Corners 40/40 | `PC --at 206,56,90 --drawing testdata/robot_tests/T14_corners.svg --scale 100 --runs 40/40 --lift 0 --go` | Pen estimate | Dry run: 0.92 s. Estimate the same as P4: the 30 mm lines keep the arm below its top speed. A bigger cut than P4 means the length cap is wrong | Claude | No |
| P6 Circle r10 at 10% | `PC --at 164,152,90 --drawing testdata/robot_tests/T9_circle_r10.svg --scale 100 --runs 10/10 --lift 0 --go` | Pen estimate | Dry run: 1.59 s. Estimate 0.2 mm inside the circle | Claude | No |
| P7 Circle r10 at 20% | `PC --at 206,152,90 --drawing testdata/robot_tests/T9_circle_r10.svg --scale 100 --runs 20/20 --lift 0 --go` | Pen estimate | Dry run: 1.04 s. Estimate 0.7 mm inside | Claude | No |
| P8 Circle r10 at 30% | `PC --at 248,152,90 --drawing testdata/robot_tests/T9_circle_r10.svg --scale 100 --runs 30/30 --lift 0 --go` | Pen estimate | Dry run: 0.87 s. Estimate 1.5 mm inside | Claude | No |
| P9 Free-curve corners, split | `PC --at 206,108,90 --drawing testdata/robot_tests/T28_curve_corners.svg --scale 100 --runs 10/10 --lift 0 --split-curve 30 --go` | #32 | Dry run: 6.96 s (+1.3 s defining curves). 7 free curves: each corner its own | Claude | No |
| P10 Free-curve corners, not split, on top | `PC --at 206,108,90 --drawing testdata/robot_tests/T28_curve_corners.svg --scale 100 --runs 10/10 --lift 0 --split-curve 170 --go` | #32 | Dry run: 6.92 s (+1.5 s). 4 free curves through the corners. **You:** a different colour pen if you have one. Then the sheet-1 photos (below) | Claude | Yes: sheet 1 |
| S9 H on A4, pen lifted | `PC --at 165,65,90 --drawing testdata/TestVectorImage_v1.dxf --scale 90 --runs 10/10 --skip-unreachable --turn-up --go` (pen lifted 5 mm) | #25 | Dry run: about 92% drawn in 2 pieces, pen angle changing about 25° (mock, 2026-12-18). Within ±50% of the estimate (mock: 14.3 s); no error. **You:** the pen turns only in the air | Claude | No |
| S10 H4 on A4, on the paper | the same with `--lift 0` | #25 | As S9. Don't move the paper before S11 | Claude | No (photo after S11) |
| S11 H5 on A4, on top | `PC --at 165,65,90 --drawing testdata/TestVectorImage_v1.dxf --scale 90 --runs 10/10 --skip-unreachable --turn-drawing --lift 0 --go` | #25 | Dry run: 1 piece, drawn while the pen turns. Within ±50% of the estimate (mock: 16.3 s). **You:** photo from straight above with the ruler, and close-ups where the pen was lifted in S10. Pass: the pieces meet and the two outlines lie within 0.5 mm; a gap means the pen tip is not where the tool's TCP says | Claude | Yes |

**Sheet-1 photos (after P10):** from straight above with the ruler on the sheet, the whole sheet; then close-ups of each T14 (every corner in view), each circle and the T28 corners (45°, 90°, 135°). Claude reads the cuts off the mm grid (× 1.04, 12) and refits `plotter/pen_estimate.py`.

**Sheet 2 for S9–S11:** a fresh plain A4 on the outline before S9. S9–S11 replace H4 / H5 on A3 (2026-12-18): the drawing (x 111–219, y −50 to 181) crosses the inner edge of reach (about 120 mm from the robot's axis), where one pen angle doesn't reach. **It goes outside the 20% margin on purpose** (the test is about that edge) but stays on the sheet.

**D. End**

1. You: raise the pen, motors off, no error on the pendant; controller off.
2. Claude: records the results in 10.1 / 11.2 and removes closed items.

### 11.5 Later tests (not in a session yet)

None: the pen-estimate and T28 tests moved into 11.4 (P1–P10, 2026-12-18).

## 12. Agents

Working rules for Claude (and other coding agents). AGENTS.md points here.

- **At the start of a session** read this file. **While working** keep sections 5–11 and 13–16 current: add findings as facts (with the source where it matters), mark ✅ / ❌ / ⏳, and remove what is fixed and committed or out of date. **Never edit sections 1–4:** they are the user's; read them only.
- **Robot tests:**
  - When adding a test that needs the controller or robot (section 11), also write its script or test case right away, with a dry run, so a session with the controller is spent on testing only.
  - Run controller and robot tests directly from scripts, so the user doesn't need to press buttons or use the UI. The user helps only where a photo or a human action is needed. Before anything that connects or moves the arm (dry runs included: they connect and start RobSlave), show the exact action and get the user's yes.
  - Record every robot finding here.
  - **Plot time: estimate / Simulate against the robot.** After every robot plot (script or the app's own, from `run.json` / `app.log`), compare the measured total plot time with the estimate. No detailed analysis each time: one line in the results is enough. **Warn the user when the difference is more than 50% and more than 10 s** (both), and add it to 10.1 #4. Within that, the model is good enough (user, 2026-12-17: it can't be made perfect).
- **Robot know-how (from the sessions; keep in mind when planning or reading a run):**
  - One b-CAP client: check `logs/app.log` (Startup / Shutdown) that the app is closed before a script connects.
  - Scripts don't save settings (`os._exit`). "Saved plotter toolpath not rebuilt: IndexError" in a script's log is harmless (the saved plan belongs to another drawing).
  - `--tool` must match the holder on the flange; `--at` is the centre of the drawing's ink; at rz 90° the drawing's width runs along robot Y.
  - RobSlave keeps one move waiting behind the running one and refuses MotionSkip (Stop) while a move waits (`0x80010004`, busy): never queue a move behind a waiting one before the waiting one starts.
  - Speed shares (T0 Az) set RobSlave's internal SPEED for one move and restore it after; a controller stop in between can leave it low until a power cycle (60D0, 2026-12-17). No shares during continuous motion; check the "Internal speed (@SPEED)" line in `app.log`.
  - A Move L or Move C across J5 = 0° stops the RC7 with 607F: use Joint interpolation for positioning.
  - The mock moves joints straight (it doesn't follow a Move S, so the pen-tip check fails on it), stops instantly and never refuses Stop: it can't test the queue or Stop timing. Don't time mock runs while the full test suite runs (a 6.27 s Stop on 2026-12-16 was that).
  - Scripts started through `runpy` wrappers must end with `os._exit(0)` in a `finally`, or they hang at exit. Don't grep recursively from the project root (OneDrive: very slow); search `denso_robot_ui/`.
- **Photos of plots** (from the user) are on mm paper: thin lines 1 mm apart, thick lines 5 mm. The print is scaled: 10 cm on the grid is 10.4 cm by ruler, so multiply a distance read off the grid by 1.04 to get real mm.
- **Robot feedback can't be trusted** for path accuracy (coarse, jittery samples with gaps). Use it for timing, stops and rough speed only; judge accuracy from ink on paper or the probe's fast `record`, and say so when a conclusion rests on feedback.
- **Code review** (when asked), check at least: dead code and files; possible bugs; refactoring needs; where startup or execution can be made faster. Fix trivial bugs straight away; write the other findings to section 10.
- **Fixing a bug listed here:** after it is fixed and verified, move it to 10.2, then out when committed. Ask the user to verify non-trivial fixes.
- **Commit** this file with the normal commits, and update 10.2 when committing.
- **Always commit `settings.json` and changed `tool.json` files** with the other changes (user, 2026-12-18). First check that they hold only relative paths (the absolute-path check under *Before every push*); convert or remove any absolute path before staging them.
- **Branches and pull requests** (the repository is public, 2026-12-18): never push to `main`. Commit on a branch (`git switch -c short-name`), push it (`git push -u origin short-name`) and open a pull request on GitHub (`gh pr create`, or the link git prints). Tell people who ask how to contribute to do the same (README, "Contributing").
- **Before every push** (public repository):
  - **No absolute paths** in tracked files, `settings.json` and `tool.json` included: `git grep -n -I -E "[A-Za-z]:[\\/][A-Za-z]|/Users/|/home/"` (fake paths in tests are fine). Convert a path inside the repository to a relative one (the app reads `PLOTTER_FILE` and `TOOL_PATH` relative to it: `robot/tool.py` `path_setting` / `folder_from_setting`), or remove it.
  - **No personal or private data:** no email addresses (commits use the GitHub noreply address: check `git log -1 --format=%ae`), no passwords, tokens or keys, no names of people other than in authorship, no files from work or from others without the right to share them (third-party files keep their licence and source, as `testdata/ezdxf/LICENSE`).
  - **Nothing generated:** `logs/`, plot recordings, `__pycache__`, profiling output (`prof*`) and scratch files stay out.
  - Show the user the list of files and the branch before pushing.
- **Settings:** every persistent setting goes in the repository-root `settings.json`, loaded at startup and saved on exit through `denso_robot_ui/config.py`. Wire new UI settings into both loading and saving; no other preferences file or registry. Keep transient robot state out of it. Preserve unrelated settings and replace the file atomically. Scripts that drive the app exit with `os._exit` so they don't save settings. **Exception:** a tool's own settings are tool data and go in its folder's `tool.json` (`robot/tool.py`, atomic replace); `settings.json` keeps only which tool was loaded (`TOOL_PATH`). Tests turn the Tool tab's autosave off (`tests/__init__.py`).
- **UI text:** use the terms in section 9; propose the usual robotics / CNC / plotter term before using a non-standard one, and add agreed terms to section 9.
- **Simulation:** mirror every change to real plotting in the simulation and the 3D view.
- **3D view help:** when a mouse or keyboard action in the 3D or 2D view is added, changed or removed, update the help behind the view's ? button (`ui/view_help.py`) in the same change.
- **Tests:** `py -3 -X utf8 -m unittest discover -s denso_robot_ui/tests -t .` (plain unittest; 10–15 minutes; run it in the background). Test settings are patched in `setUp` with `patch.multiple(config, ...)`, so tests don't read the user's `settings.json`.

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
| 607F | Level 3: Robot figure mismatch | DENSO (VS/VP programmer's manual, CP and arc interpolation): a Move L or Move C may not end in a different arm figure than the current one. J5 changing sign flips the wrist figure. Seen: a Move L from J5 0.3° to −0.3° with J4 ≈ 0° (VerticalHolder, gear at x 188, 2026-12-17); b-CAP closed | Pendant |
| 60D0 | Level 4 | Unverified (a web search summary the user found; not in DENSO's public pages): motion optimization fault, the controller couldn't change the command speed (motion optimization mode 2 or 3); emergency stop, motors off. Seen: Self-motion with per-step speed shares on Move S, at the third step (2026-12-17 11:12); it most likely left RobSlave's internal speed at 24.6% until the controller was switched off (7.2) | Pendant |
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
| 2026-12-17 | Plot time estimate and Simulate: within ±50% of the robot is good enough (it can't be made exact); warn the user over ±50% and 10 s (12). |
| 2026-12-17 | Travel speed = Draw speed in plots (speed shares send slower, 10.1 #28). |
| 2026-12-17 | No photos of VerticalHolder plots (holder not stiff enough, the pen draws poorly slowly): judged from the feedback. |
| 2026-12-17 | Robot tests fit an A4 sheet at x 206, y 78.3 with a 20% margin (bigger paper doesn't fit for now). |
| 2026-12-17 | Plotter tab: three sub-tabs (Layout, Paper, Toolpath), one setting per row with an effect tag and a ? card. |
