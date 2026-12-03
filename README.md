# Ultra Control — DENSO RC7M / VP-6242E

Desktop Python control interface for a DENSO VP-6242E connected through an
RC7M / NetwoRC b-CAP controller. The application combines live controller
feedback with an interactive 3D robot view: the solid model is the latest
polled robot pose and the translucent model is the unexecuted target pose.

## Clone

The DENSO b-CAP transport is included as a Git submodule, so clone recursively:

```powershell
git clone --recurse-submodules https://github.com/RikuRaitis/Ultra-Control.git
cd Ultra-Control
```

If you already cloned the repository without submodules:

```powershell
git submodule update --init --recursive
```

## Install and run

Use the existing Python installation on the control PC:

```powershell
& 'C:\Users\rikut\AppData\Local\Python\pythoncore-3.14-64\python.exe' -m pip install -r .\denso_robot_ui\requirements.txt
& 'C:\Users\rikut\AppData\Local\Python\pythoncore-3.14-64\python.exe' -X utf8 -m denso_robot_ui.main
```

Or double-click `Start GUI.bat`.

For an offline simulation with no controller connection:

```powershell
& 'C:\Users\rikut\AppData\Local\Python\pythoncore-3.14-64\python.exe' -X utf8 -m denso_robot_ui.main --mock
```

## Application

Connecting verifies controller feedback and then automatically starts RobSlave.
Execute target turns motors ON when needed, verifies feedback, then sends the move.
The motor toggle is also available for manual control. If the controller rejects RobSlave start,
the connection stays available and the status bar and log file report the reason.

All application settings are stored in the repository-root `settings.json`.
They load at startup, regardless of the working directory. On normal exit,
the app saves the IP address, port, polling rate, speed, joint-center and TCP-axis
visibility, live/target robot opacity, self-collision guard, tool down-axis
selection, tool offset, tool-axes visibility and the Cartesian reference point. Other configuration values in the file
are preserved. The `--mock` flag is a temporary override.

Edit `settings.json` while the app is closed to change controller timeouts,
robot configuration, or other defaults. Keep the file valid JSON.
Joint limits are the manufacturer's VP-6242 limits: narrow them if required by
the installation, never widen them beyond the manufacturer's envelope.
Motor state, connection state, and target poses are not
preferences and are not restored.

- 3D VP-6242 model with live (solid) and target (translucent) poses.
- A centimetre scale bar updates with zoom at the view centre; floor-grid squares
  measure 5 × 5 cm. Perspective changes the apparent size of nearer/farther objects.
- Independent live robot and target preview opacity sliders in the 3D view,
  from 0% (invisible) to 100% (opaque), restored on startup.
- Target joint sliders, target numeric values, and read-only live joint feedback.
- Cartesian target preview with inverse kinematics and a tool-axis-down choice.
- **Layout**: connection and controller state stay at the top. Below them are three
  tabs (Tool settings, Angles & target, Points) and a shared **Motion** area with
  path type, speed limit, Move to target / Stop and the self-collision guard.
- **Points** tab: named tool-head points (A, B, C, ...; names are editable) in robot
  coordinates (mm). Add a point from the current target (set by joint angles or
  Cartesian X/Y/Z), type values in the table, update, reorder or delete points, or
  show a point as the target without moving. *Go to selected*, *Run all once* and
  *Cycle all* (repeat until Stop) move through the points with the Motion path type
  and speed. Each point is solved with inverse kinematics before the run starts,
  using the Restrictions setting from the Angles & target tab; an unreachable point
  rejects the whole run. Each move waits until the controller reports completion and
  every joint is within 0.1° of the point; otherwise the run stops. Stop, a rejected
  move or lost feedback ends the run. Points are saved as `POINTS`. The 3D view
  shows the points (orange with name labels; red when unreachable) and the model's
  estimate of the tool-head path between consecutive points for the selected path type:
  a curve for Joint, and for Linear a straight flange line (the tool head follows it with
  the tool offset). *Show points and path* toggles them (saved as `SHOW_POINTS`).
- **Plotter** tab: load an SVG or DXF line drawing (read with the `svgelements` and `ezdxf`
  libraries; DXF may be ASCII or binary). Lines, curves, arcs and DXF blocks are read; text,
  fills, images, hatches, dimensions and hidden DXF layers are skipped and listed. The
  drawing itself is stored in `settings.json` (`PLOTTER_DRAWING`, up to 5 MB), so it comes
  back at startup even if the file is moved. The tab has these sections:
  - **Placement**: the drawing centre X/Y, its *Rotation* on the paper and *Scale*, or in
    the 3D view **Shift + drag** (move), **Shift + right-drag** (rotate) and **Shift +
    wheel** (scale). Lower the pen onto the paper and press *Set Z zero from pen tip*: it
    sets the paper height from the tool head (live robot when connected, otherwise the
    target) and the pen axis to the tool axis that points into the paper. The pen tip is
    the tool head from Tool settings.
  - **Pen**: *Lift between lines* and *Lift at start / end* set the pen-up heights.
  - **Plot**: *Drawing speed* is the top speed with the pen on the paper (lines, arcs and
    the pen-down move); curves and corners may be slower. *Travel speed* is for pen-up
    moves between lines and to the start and end. *Acceleration* (0 = Auto) applies only
    while plotting; the main window's Speed limit and Acceleration are not used for plots.
    *Accuracy* is how far the robot's lines and arcs may deviate from the drawing (0.2 mm
    by default). Arcs are accurate to under 0.5 mm at 10% drawing speed; faster, tight
    curves come out smaller (2.5–3.6 mm on 10–20 mm radii at 50%).
  - **Track and robot**: Generate, Simulate, Move to start position and Plot on robot. A
    finished plot shows how long it took. After Generate the 3D view shows every drawing
    move by command (lines yellow, arcs pink, free curves blue, each alternating between a
    bright and a light shade from move to move), pen-up travel in grey, pen down (green),
    pen up (orange), full stops with the pen on the paper (white) and places where one move
    flows into the next without stopping (small grey dots), with a legend under the status. The *estimated plot time* uses the same timing as Simulate.
  - *Simulate* plays the track in real time with the robot's own moves: each move speeds
    up and slows down at the plot Acceleration, cruises at the Drawing or Travel speed,
    stops at the end of an unblended move with the controller's pause, slows at blended
    joins, and waits for a free curve that is not yet defined. The model
    (`plotter/timing.py`) was calibrated on this robot with the logo: measured 40.0 s at
    10% and 22.0 s at 100% speed (50% acceleration), model 40.0 s and 22.3 s. Other
    drawings and settings are estimates; the move to the start position is not included.
  - The divider between the 3D view and the right-hand panel can be dragged; its position
    is saved as `MAIN_SPLITTER_SIZES`.
  - **Advanced settings** (folded away): paper Z, pen axis, tilt X/Y of the drawing plane,
    *Stop at corners sharper than* (default 40°), *Curves* and *Continuous motion* (on by
    default; off only for troubleshooting). *Curves*: **Free curves (Move S)** (default)
    follows the drawing's own segments exactly, without simplifying: the file's lines,
    circular arcs and curves (Béziers, ellipses, DXF splines) are kept as such when it is
    read. Sharp corners are where two segments meet at more than the corner angle; between
    them, a single straight line is drawn as a line (Move L), a single circular arc as
    arcs (Move C, at most 170° each), and anything else as one smooth free curve (Move S)
    through points taken on the curves themselves: at least every 2 mm and every 10° of
    turn, with neighbouring gaps differing at most 3 times so the curve does not overshoot
    at tight bends. On the Suunto logo the free curves stay within 0.004 mm of the SVG
    for 95% of the line and 0.03 mm at most (estimated with a smooth curve through the
    same points; DENSO does not document its free curve). *Accuracy* is greyed out in this
    mode; changing the corner angle regenerates the track. *Arcs (Move C)* fits
    circular arcs and lines instead; *Straight pieces* uses lines only.
  - *Generate track* simplifies each drawing line within the Accuracy (with lines and
    circular arcs when *Curves* is Arcs),
    orders the lines to shorten pen-up travel and adds the lifts. It then solves every
    waypoint (2 mm apart when drawing, 10 mm when the pen is up) in the background. The
    tool keeps one fixed orientation for the whole drawing, so the pen tip stays within
    0.02 mm of each waypoint and on the straight line during linear moves (checked; 0.3 mm
    limit). The arm's current pose plays no part: Generate compares pen angles about the
    pen's own axis (every 30° first, then the 15° neighbours of those that work, each from a
    fixed start posture with the wrist either way) on the move targets, and solves in full
    the one with the least wrist travel (J4 + J5 + J6). If that fails the full solve or the
    self-collision check, the next best is tried. The summary shows the chosen angle; 0°
    has the next tool axis along robot X. The move to the start position can turn the wrist
    a lot. Unreachable waypoints, joint limits, arm configuration jumps and pen drift are
    shown in red; if no angle works, the 0° angle's problems are shown (checking stops
    after 20).
  - *Plot on robot* (Stop plot while running) runs the track: a joint move to the start
    position, then linear moves for pen down, straight sides, pen up and travel, and free
    curves (Move S) or arcs (Move C) for the rest. Pen down, pen up, sharp corners and
    travel stop exactly; consecutive pieces of one smooth stretch flow into each other.
  - **Free curves on the controller:** the b-CAP server refuses `Move S`, so the app writes
    RobSlave's own commands: `ClrSplinePoint` (10007), one `SetSplinePoint` (10008) per
    joint point (copied from `J4`), then `Move S` (1003). A curve holds at most 200
    points (point 201 raises controller error 26714, "Free curve pass point overflow");
    longer stretches are split evenly into several curves that flow into each other.
    Defining takes about 10 ms per point, so the app defines the next curve while the arm
    runs the current move, rotating through curves 1–3 so a running curve is never
    redefined. With the self-collision guard
    on, the track is checked once at Generate. Stop, a rejected move or lost feedback ends
    the run; setup is locked while plotting. Test a new drawing at low speed with the pen
    lifted first (raise the paper Z).
  - **How the speeds reach the controller:** the external speed (`ExtSpeed`) is set once
    per run to the faster of the two speeds and cannot change during motion. When the
    drawing and travel speeds differ, every line and arc move is written into RobSlave's
    own command variables (`Move L` 1001 or `Move C` 1002, joint poses in `J2`/`J3`,
    command in `T0`) with its share of that speed in `T0`'s speed field; RobSlave sets the
    internal `SPEED` for that one move and restores it afterwards. When both speeds are
    equal, line moves use the ordinary b-CAP `Robot_Move` as before. Arcs always go through
    RobSlave, because the b-CAP server refuses `Robot_Move` comp 3. Per-move speed through
    RobSlave is offline-tested only (not yet run on the robot).
  - Saved as `PLOTTER_FILE`, `PLOTTER_DRAWING`, `PLOTTER_PLACEMENT`, `PLOTTER_PEN_AXIS`,
    `PLOTTER_START_LIFT_MM`, `PLOTTER_TRAVEL_LIFT_MM`, `PLOTTER_DRAW_SPEED_PERCENT`,
    `PLOTTER_TRAVEL_SPEED_PERCENT`, `PLOTTER_ACCELERATION_PERCENT`, `PLOTTER_SIMPLIFY_MM`,
    `PLOTTER_BLEND_CORNER_DEG`, `PLOTTER_CURVES` (`spline`, `arc` or `line`) and
    `PLOTTER_CONTINUOUS`. See
    [PenPlotterPlan.md](PenPlotterPlan.md).
  - After updating, install the new libraries on the control PC with the `pip install -r`
    command above.
- **Status bar and log file**: the latest message is shown in the status bar
  (warnings in red; hover for the last 10), with the controller state and an *Open
  log folder* button on the right. Everything is written to
  `denso_robot_ui/logs/app.log`, rotating at 5 MB with one backup (`app.log.1`), so
  logs never take more than 10 MB. Uncaught exceptions and Qt warnings are logged too.
- **Path type** (in the Motion area, saved as `PATH_TYPE`): *Joint (arc)* moves
  all joints together (b-CAP `comp=1`), so the tool follows a curve. *Linear (straight
  line)* sends `comp=2` with the same joint target, so the controller moves its active
  tool point in a straight line (the J6 flange with controller Tool0; this app's tool
  offset is not sent). `comp=2` on RC7 is not yet confirmed in the RC7 b-CAP guide;
  test linear moves at low speed first. With the self-collision guard on, a linear
  move is checked along a straight flange line sampled every 2 mm / 1°, and is
  blocked when the model can't follow the line (joint limits, near a singularity,
  or a different arm configuration at the end).
- **Tool on J6 flange**: set the tool head position (X/Y/Z in mm, in the J6 flange
  frame; default X 0, Y +100, Z +50) and choose whether the Cartesian target, IK and
  reachable area use the tool head or the end of J6. Changing these keeps the joint
  target and only moves the Cartesian reference point. Tool head axes (X red, Y green,
  Z blue) and a flange-to-tool line are drawn for the live and target poses. Moves are
  still sent as joint angles, so the controller's own tool setting is not used.
  Saved as `TOOL_OFFSET_MM`, `CARTESIAN_TARGET_AT_TOOL` and `SHOW_TOOL_AXES`.
  The self-collision guard does not include the tool yet.
- Editing a joint angle updates Cartesian X/Y/Z immediately and selects **None**
  under Restrictions. Cartesian edits continue to use the selected restriction.
- Optional **Self-collision guard (approximate)** below the motion controls. When
  enabled, suspected target collisions turn the affected preview links red and
  block Move. Before enabling motors, the worker checks a joint-interpolated path
  from fresh controller feedback, including intermediate poses at intervals of at
  most 1 degree. Stop cancels a pending check. Errors in the checker block motion.
  The checkbox is saved as `SELF_COLLISION_GUARD_ENABLED` and defaults to off.
- The guard uses convex envelopes of the full visual meshes with 2 mm padding;
  the URDF's referenced collision meshes are not included in this repository.
  It may reject clear poses around concave shapes. Adjacent links, attached tools,
  cables outside the model, and the environment are excluded. The sampled path is
  an estimate of motion, not a validated RC7 trajectory or a safety-rated function.
  It rejects suspect moves and does not plan a detour.
- **Draw reachable area** scans X/Y at the entered Cartesian Z and selected restriction,
  displaying a cyan surface in the left 3D view. The background calculation can be
  cancelled; **Clear area** removes the overlay. Changing Z or the restriction
  clears the old result. Toggling the self-collision guard also clears the result
  and cancels a running scan. X/Y edits leave it visible for comparison. When the
  guard is enabled, each retained point must have an IK pose that passes the same
  self-collision check used by the preview; colliding configurations are rejected
  and alternate IK seeds are tried. An unavailable or failing checker prevents
  drawing a result. With the guard off, only IK and joint limits are checked.
  The caption identifies the mode. This is a 10 mm sampled endpoint-pose estimate,
  not an exact boundary or a validated path from the current pose or between grid
  points. Move separately checks a sampled joint-interpolated path to the
  requested target. Drawing does not change targets or move the robot.
- **Acceleration** (Motion box, next to Speed limit): external acceleration and
  deceleration for every move, sent with the speed as `ExtSpeed [speed, accel, decel]`
  and verified before moving. Default 50%; **Auto** (0) sends the speed alone, and the
  RC7 then uses speed² / 100 (only 1% at 10% speed). Measured on a short plotter curve
  at 10% speed: 3.05 s on Auto, 0.78 s at 50%. Saved as `ACCELERATION_PERCENT`.
  See [PenPlotterPlan.md](PenPlotterPlan.md) for the measurements.
- **Test** tab (experimental): tries DENSO free-curve motion (`Move S`) on the RC7 and
  compares it with the Plotter's chain of linear moves (`@P` pass motion) on a small
  S-curve from the current position (orientation kept). Steps: **Use current position
  as start**, **1. Register points** (no motion), **2. Run Move S**, **Return to start**,
  **Run Move L chain**. Each run logs the controller's reply or HRESULT and the time
  until motion completes, with the average pen speed. The `Move S` syntax over b-CAP
  is not verified on the RC7, so the point and move commands are editable templates
  (defaults: `ClrSplinePoint` / `SetSplinePoint` / Robot_Move comp 4 with the path
  number). **Run Move C arcs** sends the same-length S as two arc moves (Robot_Move
  comp 3, pose template `["{via}", "{blend} {end}"]`, both unverified on the RC7).
  **Single Robot_Execute command** sends one command for probing.
  **Read controller info** (read-only, no motion) logs the controller, robot and
  RobSlave names, the variable, task, extension, command and file name lists the
  controller reports, and version, type, serial, speed, acceleration (including
  external acceleration and deceleration) and tool
  variables with their values; entries the RC7 does not support show as not
  available. Motion runs ask
  for confirmation, need motors ON, are capped at 25% speed, and must start within
  1 mm of the start. The self-collision guard does not check these moves: run with
  the pen lifted in free air. A controller refusal ends the run and keeps the
  connection; a missing reply disconnects. Settings are saved as `MOVE_S_TEST`.
- Background RC7M polling through b-CAP; controller communication does not run on the UI thread.
- RobSlave, motor, readiness, external-speed, Move, MotionComp, and MotionSkip handling.

The controller remains authoritative for configured limits, safety circuits,
operating mode, and speed limits. See [denso_robot_ui/README.md](denso_robot_ui/README.md)
for controller setup, operation details, and offline tests.

## Layout

- `denso_robot_ui/` — application, RC7M client, UI, model, and tests.
- `vendor/orin_bcap/` — DENSO b-CAP client submodule.
- `Ultra Control/` — preserved original standalone viewer source.
- `diagnostics/` — read-only controller probes and diagnostic scripts/results.
