# Ultra Control — DENSO RC7M / VP-6242E

Desktop Python control interface for a DENSO VP-6242E connected through an
RC7M / NetwoRC b-CAP controller. The application combines live controller
feedback with an interactive 3D robot view: the solid model is the latest
polled robot pose and the translucent model is the unexecuted target pose.

![Ultra Control: the 3D view with a generated toolpath on the paper, and the Plotter tab](docs/screenshot.png)

Hardware: controller RC7M-VPG5/6CA-BP, serial no. 06N094 (2011), software 3.300M;
robot VP-6242G; mini pendant MP7/8E3P4 (part 410100-1633). Details in
[Project_status.md](Project_status.md), "Hardware".

> **Safety:** this app moves a real industrial robot. Someone must be at the pendant, ready to
> press the emergency stop, whenever the arm can move. Start new things at 10% speed with the pen
> lifted. The app's checks are not a safety function. See [Project_status.md](Project_status.md),
> "Safety and operating rules". The software comes without any warranty.

## Getting started (for beginners)

You need three things on a Windows PC: **Python 3**, **Git** and a free **GitHub** account.

1. **Python 3:** install it from [python.org](https://www.python.org/downloads/) (tick
   *Add python.exe to PATH* and keep the *py launcher*). Check it in PowerShell:
   `py -3 --version`.
2. **Git:** install it from [git-scm.com](https://git-scm.com/download/win) with the default
   options. Check: `git --version`.
3. **GitHub account:** sign up at [github.com](https://github.com/).
4. **Tell Git who you are** (once per PC). Use your GitHub *noreply* address so your own email
   doesn't become public: GitHub → *Settings* → *Emails* → tick *Keep my email addresses
   private* and copy the address shown (`12345678+yourname@users.noreply.github.com`).

   ```powershell
   git config --global user.name "Your Name"
   git config --global user.email "12345678+yourname@users.noreply.github.com"
   ```

### Get the code (clone)

The DENSO b-CAP transport is a Git submodule, so clone with `--recurse-submodules`:

```powershell
git clone --recurse-submodules https://github.com/RikuRaitis/Ultra-Control.git
cd Ultra-Control
```

If you already cloned without submodules: `git submodule update --init --recursive`.

### Install and run

```powershell
py -3 -m pip install -r .\denso_robot_ui\requirements.txt
py -3 -X utf8 -m denso_robot_ui.main
```

Or double-click `Start GUI.bat`. To try the app without a robot (simulation only):

```powershell
py -3 -X utf8 -m denso_robot_ui.main --mock
```

Run the tests (10–15 minutes): `py -3 -X utf8 -m unittest discover -s denso_robot_ui/tests -t .`

## Contributing: branches, commits, pushes and pull requests

Nobody pushes straight to `main`. Every change goes through a **branch** and a **pull request
(PR)**, so it can be looked at before it joins `main`.

1. **Start from the latest `main`:**

   ```powershell
   git switch main
   git pull
   ```

2. **Make a branch** for your change (a short name that says what it is):

   ```powershell
   git switch -c fix-travel-speed
   ```

3. **Change the files**, then look at what changed: `git status` (which files) and `git diff`
   (the lines).
4. **Commit:** choose the files and save them as one step with a message that says what and why.

   ```powershell
   git add denso_robot_ui/ui/plotter_tab.py
   git commit -m "Travel speed: keep Same as draw speed after a units change"
   ```

   Commit often; each commit should do one thing. Before committing, check that no file holds
   your own folder paths (such as `C:\Users\yourname\...`), passwords or personal data:
   `git diff --cached`.
5. **Push** the branch to GitHub (the first time with `-u`; after that `git push` is enough):

   ```powershell
   git push -u origin fix-travel-speed
   ```

   If you don't have write access to this repository, first press *Fork* on GitHub, clone your
   fork instead, and push there.
6. **Open a pull request:** on the repository's GitHub page press *Compare & pull request*
   (or *Pull requests* → *New pull request*), choose your branch, describe what you changed,
   why, and how you tested it (tests run, tried with `--mock`, tried on the robot), then
   *Create pull request*.
7. **Review:** answer the comments by committing and pushing to the same branch; the PR updates
   itself. When it is approved, it is merged into `main`, and you can delete the branch.

Never commit `logs/`, recordings of plots, or files you have no right to share. `settings.json`
is shared: keep paths in it relative to the repository (the app saves the drawing and the tool
that way when they are inside it).

## Application

Connecting verifies controller feedback and then automatically starts RobSlave.
Execute target turns motors ON when needed, verifies feedback, then sends the move.
The motor toggle is also available for manual control. If the controller rejects RobSlave start,
the connection stays available and the status bar and log file report the reason.

All application settings are stored in the repository-root `settings.json`.
They load at startup, regardless of the working directory. On normal exit,
the app saves the IP address, port, polling rate, speed, the View panel's styles,
self-collision guard, tool down-axis selection, tool offset and the Cartesian
reference point. Other configuration values in the file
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
- **View panel** (semi-transparent box over the 3D / 2D view; all of it is saved in
  `VIEW_ITEMS` and `VIEW_PANEL`). It lists every view item in collapsible groups:
  Actual robot, Target preview, Scene, Points, Surfaces (one row per surface),
  Drawing, Toolpath and Run. Each item shows
  its colour, marker or icon (bright and light boxes for types drawn in alternating
  shades); an X marks a hidden item.
  - Left click shows or hides an item. On a robot body it switches between 0% and the
    previous opacity, kept separately for 3D and 2D.
  - Right click opens the item's style: opacity, colour (base colour for two-shade
    types), line width, marker (dot, circle, square, diamond, triangle, cross, plus) and
    size, as far as they apply, and *Reset to default*. The TCP marker size is its
    radius in mm.
  - The eye after a group's title hides everything in it; the next click brings back the
    items that were shown.
  - Drag the header to move the panel: it snaps to the nearest corner. Its width stays
    the same whatever is folded.
  - The more opaque robot is drawn first, so a faint robot in the same pose does not
    hide the other one. The TCP marker is a ball at the Cartesian point (TCP or flange,
    as chosen on the Angles & target tab).
  - The drawing is coloured by segment type (line green, arc teal, other curve
    periwinkle) and the moves by command (Move L yellow, Move C pink, Move S blue). Red
    dots mark the waypoints sent to the robot with the drawing moves (every Move S pass
    point, Move C via and end, Move L end).
  - Older settings (`SHOW_*`, `LEGEND_HIDDEN`, `*_ROBOT_OPACITY*`) are read once when
    `VIEW_ITEMS` does not have the item yet.
- At shutdown the robot's last known joints are saved (`LAST_ROBOT_JOINTS`) and shown
  at the next start until the controller reports. They are a preview only: never
  sent to the robot, and the first feedback replaces them.
- **Angles & target** rows (J1–J6, then X / Y / Z of the Cartesian target): limits,
  a slider, the target and the actual (live) value, and a ↺ button that sets the
  target to the actual value (the ↺ on the *Joint* line copies all actual joints).
  The actual box shows one decimal; its tooltip has the full value. *Target* (tool
  head / J6 flange) and *Orientation* line up with the boxes. When the panel gets
  narrow the sliders shrink first, then the limit labels are hidden. The actual value is also an orange mark on the
  slider, taller than the handle so it shows when they overlap. The mouse wheel
  scrolls the panel; with Ctrl it changes the
  value in small steps (0.1° / 1 mm), with Shift in big steps (5° / 10 mm), on the
  slider and in the target box. Only the sliders stretch with the panel width.
  The rows are a reusable component (`ui/axis_row.py`).
- Cartesian target preview with inverse kinematics (Angles & target tab): *Surface*, then
  *Orientation*, then X/Y/Z, always in robot coordinates. *Orientation*: **Free**, or
  **Perpendicular**, which keeps the tool perpendicular to the chosen surface: X/Y/Z edits solve all joints, and J1–J3 edits turn the wrist (J4–J6)
  to keep it. Editing J4–J6 turns the restriction off, as does a J1–J3 edit the
  wrist cannot follow within its limits (shown in the status bar).
- **Jogging** (Execute): the +10 / +1 / −1 / −10 jog step buttons on the joint and X/Y/Z
  rows move the robot straight away, by the step from its actual pose. They are the only
  controls that move the robot immediately: edited targets (joints, X/Y/Z, Pen Z)
  are sent only with the Motion box's Execute button.
- **Simulate / Execute / Stop** button (Motion box, fixed width): in Simulate it plays
  the move to the target on the target preview, from the robot's pose, at the speed
  setting (an estimated 180°/s joint speed at 100%); in Execute it moves the robot;
  while anything moves it is Stop. Interpolation, speed and acceleration are greyed out
  except on Angles & target and Points, where they apply. The self-collision guard is
  in Connection and status, as it applies to every tab.
- **Simulate / Execute** (Connection and status, Simulate at every start): in
  Simulate nothing is sent to the robot. Targets, points and plotter tracks are
  previewed in the 3D view (the plotter's Simulate plays a track), while Move to
  target, Go / Run / Cycle points, Go to start, Plot, Motors,
  RobSlave and the Test tab are off. Connecting and reading the controller state
  work in both modes. Execute sends commands to the robot. The mode cannot change
  while anything moves or runs.
- **Layout**: **Connection and status** (IP / host, port, polling rate, Connect;
  Motors, RobSlave and Safety; Simulate / Execute) is always visible at the top of the panel and
  **Execute** (path type, Move to target / Stop, speed limit, acceleration and the
  self-collision guard) at the bottom. Between them are the tabs (Angles & target,
  which opens first, Plotter, Text plotting, Tool, Points, Self-motion, Settings, Test); each tab scrolls on its
  own and never sideways: the panel's minimum width follows the widest tab, and
  rows of buttons wrap when the panel is narrow. Why the
  controller is not ready, or that the guard blocks the target, shows in the status
  bar only while it blocks a move.
- **Points** tab: named tool-head points (A, B, C, ...; names are editable) in robot
  coordinates (mm). Add a point from the current target (set by joint angles or
  Cartesian X/Y/Z), type values in the table, update, reorder or delete points, or
  show a point as the target without moving. *Go to selected*, *Run once* and
  *Repeat* (repeat until Stop) move through the points with the Motion path type
  and speed. Each point is solved with inverse kinematics before the run starts,
  using the Orientation setting from the Angles & target tab; an unreachable point
  rejects the whole run. Each move waits until the controller reports completion and
  every joint is within 0.1° of the point; otherwise the run stops. Stop, a rejected
  move or lost feedback ends the run. Points are saved as `POINTS`. The 3D view
  shows the points (orange with name labels; red when unreachable) and the model's
  estimate of the tool-head path between consecutive points for the selected path type:
  a curve for Joint, and for Linear a straight flange line (the TCP follows it with
  the tool offset). *Show points and path* toggles them (saved as `SHOW_POINTS`).
- **Plotter** tab: plot SVG or DXF line drawings and texts (read with the `svgelements` and
  `ezdxf` libraries; DXF may be ASCII or binary). Lines, curves, arcs and DXF blocks are read;
  text, fills, images, hatches, dimensions and hidden DXF layers are skipped and listed. The
  tab has these sections:
  - **Workspace**: the objects to plot, in plot order, all with the same settings. **Add
    drawing…** adds an SVG or DXF file beside the selected object; texts come from the Text
    plotting tab. **Delete**, **Up** / **Down** (plot order) and **Edit text** act on the
    selected object; **Open workspace…** / **Save workspace…** read and write a
    `*.workspace.json` file (the objects with their files' contents, their placements, paper
    height and tilt; not the plot settings). The workspace is also kept in `settings.json`
    (`PLOTTER_WORKSPACE`; files over 5 MB by path only), so it comes back at startup.
  - **Placement**: the selected object's centre X/Y, its *Rotation* on the paper and *Scale*.
    In the 3D or 2D view: **click** selects an object, a point, the paper or a surface (empty
    space: none; its own tab shows it too), **Shift + drag** moves the object under the
    cursor, **Shift + right-drag** rotates it, **Shift + wheel** scales it, **Del** deletes
    what is selected, **Ctrl+Z** brings it back and **Esc** clears the selection.
  - **Plot to**: the *Surface* plotted on (Surface tab; **Ground**, Z 0, is always there), the
    paper sheet on it (size, X, Y, rotation; a visual aid) and **Pen Z**, the pen tip's height
    above the surface. The Pen Z steps move along the surface's normal with the pen
    perpendicular to it; in Execute they and *Calibrate* are refused while the pen is more than
    1° off (Angles & target: Orientation Perpendicular, then Execute). Lower the pen onto the
    paper and press *Calibrate*: it sets the pen length so the pen tip is on the surface.
  - **Limits** (at the bottom): *Pen-up height*, *Safe height* and *Limit speed and acceleration to 20%*, on by default:
    Draw speed, Travel speed and Acceleration and their sliders end at 20% of the robot's
    maximum. Off allows 100%.
  - **2D view:** the **3D / 2D** switch in the view's top-left corner sets the camera.
    *2D* looks straight down at the paper with a narrow lens and fits the drawing area,
    turned so the drawing reads as in the file (its X to the right, also when the paper
    is rotated on the table). Left or middle drag moves the view, right drag turns it
    around the pressed point (with Ctrl in 15° steps from the fitted angle), and the
    wheel zooms towards the cursor (down to a view about 1 cm wide). A compass under the
    switch shows which way robot X points; clicking it or *2D* again refits. *3D* orbits freely; clicking it
    resets the 3D camera. The robot stays visible in 2D; each mode keeps its own robot
    opacities (`LIVE_ROBOT_OPACITY` / `TARGET_ROBOT_OPACITY` for 3D, the same keys with
    `_2D` for 2D), so the sliders switch with the mode. The last mode is saved (`VIEW_MODE`). While plotting, the pen tip's actual
    track from the robot's feedback is shown in orange. Free curves and arcs are drawn
    as curves (a smooth curve through the free-curve points, the circle through an arc's
    points), in the view and in the simulation. The feedback comes
    from polling (about 20 per second), so at high speed the track shows how far the
    pen falls behind or cuts corners compared with the plan.
  - **Start from**: *Start from move* starts the plot at a later robot move (0, the default: the
    whole plot). The text under it names the line and the time left, and a yellow dot shows the
    place in the 3D view. Use it to go on with a plot after the app was closed. Generating a new
    toolpath sets it back to 0.
  - **Pause**: while something runs, the small arrow beside the button at the bottom offers
    *Pause*. The arm stops where it is and the button changes to *Continue*; its arrow offers
    *Stop*. The pen stays on the paper if it was drawing: jog Pen Z up if the ink bleeds, and
    Continue comes back to the same place. For plots, moves, point runs, Self-motion and
    simulations. While a plot is paused you can change the speeds, the acceleration, Blend moves,
    the corner settings and Return to start; Continue uses them for the rest of the plot. Settings
    that need a new toolpath are locked until you press Stop.
  - **After an error**: when a plot stops on an error, a small arrow appears beside the button
    at the bottom: *Stop* (the default) ends the plot; *Continue* goes on. Clear the error on
    the pendant first. Continue connects again if needed, starts RobSlave and turns the motors
    on, and **the robot moves as soon as it is ready**: the pen lifts, crosses at a safe height
    and comes down where it stopped. Up to about 2 mm of a line or arc are drawn twice. Not
    offered after your own Stop, or once the app, toolpath or tool has changed.
  - **Plot**: *Draw speed* is the top speed with the pen on the paper (lines, arcs and
    the pen-down move); curves and corners may be slower. *Travel speed* is for pen-up
    moves between lines and to the start and end; *Travel at draw speed* (on by default)
    keeps it equal to Draw speed. *Acceleration* (0 = Auto) applies only while plotting;
    the main window's Speed and Acceleration are not used for plots. *Units* shows the
    three in mm/s and mm/s² or as % of the robot's maximum (what the controller takes);
    the conversion, 8 mm/s and 50 mm/s² per %, comes from this robot's timing calibration
    and is an estimate away from 10% speed. Settings are saved in mm/s whichever units
    are shown.
    *Tolerance* is how far the robot's lines and arcs may deviate from the drawing when Free curves is off (0.2 mm
    by default). Arcs are accurate to under 0.5 mm at 10% drawing speed; faster, tight
    curves come out smaller (2.5–3.6 mm on 10–20 mm radii at 50%).
  - **Toolpath**: Generate, Command list, Simulate, Go to start and Plot. A
    finished plot shows how long it took. *Go to start* moves the robot to the start
    position in Execute mode; in Simulate mode it sets the target (the target preview) to
    the start and sends nothing. After Generate the 3D view shows every drawing
    move by command (lines yellow, arcs pink, free curves blue, each alternating between a
    bright and a light shade from move to move), pen-up travel in grey, pen down (green),
    pen up (orange), full stops with the pen on the paper (white) and places where one move
    flows into the next without stopping (small grey dots), with a legend under the status.
    The *Acceleration* layer (View panel, off by default) colours the toolpath by the
    model's acceleration, along the path and sideways in curves, from black (none) to red
    (the plot Acceleration); it is the timing model, not measured. The *estimated plot time* uses the same timing as Simulate.
  - *Simulate* plays the track in real time with the robot's own moves: each move speeds
    up and slows down at the plot Acceleration, cruises at the Drawing or Travel speed,
    stops at the end of an unblended move with the controller's pause, slows at blended
    joins, and waits for a free curve that is not yet defined. The model
    (`plotter/timing.py`) was calibrated on this robot with the logo: measured 40.0 s at
    10% and 22.0 s at 100% speed (50% acceleration), model 40.0 s and 22.3 s. Other
    drawings and settings are estimates; the move to the start position is not included.
  - The **?** button in the 3D view (beside 3D / 2D) lists its mouse and key controls.
  - The divider between the 3D view and the right-hand panel can be dragged; its position
    is saved as `MAIN_SPLITTER_SIZES`.
  - **Advanced settings** (folded away): pen axis,
    *Move types*, *Blend moves* (on by default; off only for troubleshooting), *Stop at
    sharp corners* (off by default, `PLOTTER_STOP_AT_CORNERS`) and *Return to start after
    plot* (on by default, `PLOTTER_RETURN_TO_START`): after the final lift the arm makes a
    joint move back to the start position. It is left out when the drawing already ends
    there, it is not in the estimated plot time or the simulation, and the self-collision
    guard (when on) checks it before it is sent.
  - *Move types* are three checkboxes: **Free curves (S)** and **Arcs (C)** (both on by
    default, `PLOTTER_FREE_CURVES`, `PLOTTER_ARC_MOVES`) and **Lines (L)** (on by default,
    `PLOTTER_LINE_MOVES`; with it off, drawn lines join the free curves too, for testing;
    pen down, pen up and travel stay Move L; it is forced on without Free curves). With Free curves the toolpath follows the drawing's
    own segments without simplifying: every straight line is a Move L, every circular arc
    Move C (at most 170° each), and consecutive other curves (Béziers, ellipses, DXF
    splines) one free curve (Move S) through points on the curves. Points are added until
    the app's stand-in for the controller's curve (a cubic spline, the same one the preview
    draws) and the drawing are within 0.05 mm of each other both ways, checked per Move S
    (curves over 200 points are split). With Arcs off, circular arcs join the free curve.
    Without Free curves, the drawing is simplified within the Tolerance into lines (and
    arcs when Arcs is on); Tolerance is greyed out with Free curves. See [Project_status.md](Project_status.md), "Curves".
  - Moves split where two drawing segments meet at more than the *Sharp corner* angle
    (40° by default, `PLOTTER_SHARP_CORNER_DEG`). *Stop at sharp corners* decides what the
    arm does there: off, it passes through (`@P`, the controller rounds the corner a little);
    on, it stops (`@0`). Pen down and pen up always stop.
  - *Command list* (next to Generate toolpath) shows every b-CAP request the plot will send,
    in order, with all values: the speed set-up, Robot_Move poses, and the RobSlave
    variables for Move L / C / S including every free-curve pass point. Nothing is sent.
  - *Generate toolpath* builds the moves (see *Move types*),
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
    after 20). *Show pen-angle search* (next to Generate toolpath, saved) plays the search in the 3D
    view: the target robot takes each angle's start pose and follows the solved waypoints
    (turquoise line), the first unreachable one is marked red, and a list under the status
    shows every quick check (✓ with its wrist travel, ✗ not reachable) and the full solves.
    It adds about a minute on the Suunto logo.
  - *Plot* (the Motion box's Execute on the Plotter tab) (Stop plot while running) runs the track: a joint move to the start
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
    lifted first (plot on a surface above the paper).
  - **How the speeds reach the controller:** the external speed (`ExtSpeed`) is set once
    per run to the faster of the two speeds and cannot change during motion. When the
    drawing and travel speeds differ, every line and arc move is written into RobSlave's
    own command variables (`Move L` 1001 or `Move C` 1002, joint poses in `J2`/`J3`,
    command in `T0`) with its share of that speed in `T0`'s speed field; RobSlave sets the
    internal `SPEED` for that one move and restores it afterwards. When both speeds are
    equal, line moves use the ordinary b-CAP `Robot_Move` as before. Arcs always go through
    RobSlave, because the b-CAP server refuses `Robot_Move` comp 3. Per-move speed through
    RobSlave is offline-tested only (not yet run on the robot).
  - **Plot recordings:** every plot on the real robot saves its feedback (time, joints,
    pose, pen tip) with the planned path and settings under
    `logs/plots/` (not in git). `py -3 -m denso_robot_ui.tools.plot_report`
    summarises the newest one: time against the estimate, deviation from the plan and pen
    speed. `py -3 -m denso_robot_ui.tools.robot_probe` sends test moves and RobSlave
    commands the tabs can't (app disconnected; dry run unless `--go`). See
    [Project_status.md](Project_status.md), "Robot tests".
  - Saved as `PLOTTER_FILE`, `PLOTTER_DRAWING`, `PLOTTER_PLACEMENT`, `PLOTTER_PEN_AXIS`,
    `PLOTTER_START_LIFT_MM`, `PLOTTER_TRAVEL_LIFT_MM`, `PLOTTER_DRAW_SPEED_MM_S`,
    `PLOTTER_TRAVEL_SPEED_MM_S`, `PLOTTER_ACCELERATION_MM_S2`, `PLOTTER_SPEED_UNITS`,
    `PLOTTER_SAME_SPEED`, `PLOTTER_SIMPLIFY_MM`, `PLOTTER_STOP_AT_CORNERS`,
    `PLOTTER_SHARP_CORNER_DEG`, `PLOTTER_FREE_CURVES`, `PLOTTER_ARC_MOVES`,
    `PLOTTER_LINE_MOVES` and
    `PLOTTER_CONTINUOUS`. See
    [Project_status.md](Project_status.md).
  - After updating, install the new libraries on the control PC with the `pip install -r`
    command above.
- **Status bar and log file**: the latest message is shown in the status bar
  (warnings in red; hover for the last 10), with the controller state and an *Open
  log folder* button on the right. Everything is written to
  `logs/app.log`, rotating at 5 MB with one backup (`app.log.1`), so
  logs never take more than 10 MB. Uncaught exceptions and Qt warnings are logged too.
- **Interpolation** (in the Motion area, saved as `PATH_TYPE`): *PTP (joint)* moves
  all joints together (b-CAP `comp=1`), so the tool follows a curve. *Linear (straight
  line)* sends `comp=2` with the same joint target, so the controller moves its active
  tool point in a straight line (the J6 flange with controller Tool0; this app's tool
  offset is not sent). `comp=2` on RC7 is not yet confirmed in the RC7 b-CAP guide;
  test linear moves at low speed first. With the self-collision guard on, a linear
  move is checked along a straight flange line sampled every 2 mm / 1°, and is
  blocked when the model can't follow the line (joint limits, near a singularity,
  or a different arm configuration at the end).
- **Tool on J6 flange**: set the TCP position (X/Y/Z in mm, in the J6 flange
  frame; default X 0, Y +100, Z +50). *Cartesian point* on the Angles & target
  tab chooses the TCP or the end of J6 for X/Y/Z and IK. Changing these keeps the joint
  target and only moves the Cartesian reference point. TCP axes (X red, Y green,
  Z blue) and a flange-to-tool line are drawn for the live and target poses. Moves are
  still sent as joint angles, so the controller's own tool setting is not used.
  Saved as `TOOL_OFFSET_MM`, `CARTESIAN_TARGET_AT_TOOL` and `SHOW_TOOL_AXES`.
  The self-collision guard does not include the tool yet.
- Editing a joint angle updates Cartesian X/Y/Z immediately (see Orientation above).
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
- **Acceleration** (Motion box, next to Speed): external acceleration and
  deceleration for every move, sent with the speed as `ExtSpeed [speed, accel, decel]`
  and verified before moving. Default 50%; **Auto** (0) sends the speed alone, and the
  RC7 then uses speed² / 100 (only 1% at 10% speed). Measured on a short plotter curve
  at 10% speed: 3.05 s on Auto, 0.78 s at 50%. Saved as `ACCELERATION_PERCENT`.
  See [Project_status.md](Project_status.md) for the measurements.
- **Text plotting** tab: write text and plot it. Font, *Size* (the height of a capital
  letter, mm), bold, italic, alignment and line spacing apply to the selected text; the
  preview under the editor shows the pen's exact strokes and the text's size. Single-line
  fonts (Sans, Serif, Script, Cursive, Gothic: the Hershey fonts, drawn stroke by stroke)
  suit most text; *Outline font* traces one of the computer's fonts, both edges of every
  stroke, for large headings. **Fill** (outline fonts) puts a pattern inside the selected
  letters: Hatch, Cross-hatch, Wave, Circles or Solid, with *Spacing*, *Angle* and *Inset* (how far inside the outline the fill's lines end; 0 by default, up to the outline); the pen
  draws each letter's fill first, then its outline. Fill makes the plot several times longer.
  **Add to workspace** adds the text to the Plotter's workspace as an object; place it,
  Generate and plot it there. **Edit text** (Plotter tab) opens a text object here again,
  and **Update in workspace** changes it in its place. **Save as SVG** saves the strokes.
  The text is saved in settings (`TEXT_PLOT`).
- **Surface** tab: flat surfaces to plot on, such as a tilted board. **Add surface**,
  then jog the calibrated pen tip onto the surface and press **Add from pen tip** at three
  or more points spread over it (Execute stores the robot's pen tip, Simulate the
  target's; each point keeps its joints too). Points can be typed, deleted, reordered and
  added later; **Recompute from joints** moves them after a new calibration. The tab
  shows the best-fit plane's tilt, normal and flatness (a warning when a point is more
  than 0.5 mm off the plane), **Flip normal** turns the side the pen comes from, and
  **Jog along the normal** moves the pen tip straight towards or away from the surface.
  The 3D view shows each surface with a disc of 50 cm radius round it; the plane itself has no
  edge. **Ground** (Z 0) is always there. **Generate reach line** works out where the loaded
  tool reaches the surface, in the background. The Plotter plots on the surface chosen in
  *Plot to*, the pen perpendicular to it (surfaces up to 80° from level). The Settings tab has
  a checkbox per surface: ticked, the self-collision guard keeps the arm and tool on its
  normal's side (Ground on by default, taught surfaces off). Saved in settings
  (`SURFACES`) and with a workspace file. Flat surfaces only; not yet plotted on the robot.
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
operating mode, and speed limits.

## Layout

- `denso_robot_ui/` — application, RC7M client, UI, model, and tests.
  The main window is `ui/ultra_window.py`. Its run engine (point runs, plotter runs, Simulate
  preview) is `ui/run_engine.py`, its Execute state machine is `ui/execute_state.py`, and the Points
  tab is `ui/points_tab.py`. The Text plotting tab is `ui/text_tab.py`, its layout
  `plotter/text.py`, and its single-line fonts `fonts/hershey/` (the Hershey fonts; their
  acknowledgement is in `fonts/hershey/hershey.txt`).
- `vendor/orin_bcap/` — DENSO b-CAP client submodule.
- `Ultra Control/` — preserved original standalone viewer source.
- `diagnostics/` — read-only controller probes and diagnostic scripts/results.
