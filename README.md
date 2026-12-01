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
