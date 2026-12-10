# UI terms

The words the app uses on screen, and the renames applied on 2026-12-04. Terms follow
industrial-robot (DENSO) and CNC / plotter usage, so the UI matches what manuals and other
tools call the same thing.

## Rule for future changes

Use the terms in this file. When a new UI text is requested with a term that is not the
usual one in robotics, CNC or plotting, propose the usual term (and why) before using it.

## Glossary (the meaning each term should have)

| Term | Meaning |
|---|---|
| Joint (J1–J6) | One robot axis; its position is an angle in degrees. |
| Flange | The J6 mounting face where the tool is attached. |
| TCP (tool centre point) | The working point of the tool: here the pen tip. Set on the Tool tab as an offset from the flange. |
| Target | The pose the robot is asked to move to. |
| Actual | The pose the controller reports (feedback). |
| Jog | Moving the robot interactively, step by step, from the UI. |
| PTP (joint move) | Every joint moves at once; the tool path between start and end is not a straight line. DENSO: Move P. |
| Linear move | The TCP moves in a straight line. DENSO: Move L. |
| Arc move | The TCP moves on a circle through a via point. DENSO: Move C. |
| Free curve | A smooth curve through points. DENSO: Move S. |
| Blending | A move flows into the next without stopping. DENSO: pass motion (@P). |
| Speed (%) | DENSO external speed: a share of the robot's maximum. |
| Speed (mm/s) | Pen (TCP) speed along the path; plot speeds are shown in mm/s or %. |
| Toolpath | The planned path of the pen: drawing moves plus pen-up travel. |
| Travel move | A pen-up move between lines. |
| Safe height | The pen height above the paper at the start and end. |
| Paper height | The Z of the paper surface (pen tip touching). |
| Touch off | Setting the paper height from where the pen tip touches the paper. |
| Tolerance | How far a simplified toolpath may deviate from the drawing. |
| Command list | Every request a plot sends to the controller (b-CAP), in order, with its values. |

## Renames (applied 2026-12-04)

| Where | Now | Proposed | Why |
|---|---|---|---|
| 3D view settings | TCP axes | Flange axes | They show the J6 flange frame; TCP means the tool tip. |
| 3D view settings | Tool axes | TCP axes | The tool tip frame is the TCP. |
| 3D view settings | Tool tip | TCP marker | Same term as above. |
| 3D view settings | Grid arrows | World axes | Usual name for the base X / Y / Z arrows. |
| 3D view settings | Scale | Scale bar | Says what it is. |
| 3D view settings | Plot | Plotter layers | Says it is the Plotter's overlay, not a plot action. |
| Angles & target | Joint (header) | Joints | Header of six joints. |
| Angles & target | Cartesian → Target: Tool head / Robot flange (J6) | Cartesian → Point: TCP / Flange | Standard terms; "Target" is already the name of the target values. |
| 3D view settings | Live / Target (columns) | Actual / Target | "Actual" is the feedback pose, as in the rows. |
| Angles & target | Restrictions: None / Tool Z down / Tool X down / Tool Y down | Orientation: Free / Tool Z down / Tool X down / Tool Y down | It locks the tool orientation; "restriction" is vague. |
| Connection and status | Live | Jog | The usual term for moving the robot interactively. |
| Connection and status | Polling | Feedback rate (tooltip) | Says what is polled. |
| Execute box (title) | Execute | Motion | "Execute" is also a mode and a button text. |
| Motion box | Path type: Joint (arc) / Linear (straight line) | Interpolation: PTP (joint) / Linear | A joint move is not an arc; "interpolation" is the robot / CNC term for how the path between points is made. |
| Execute box | Speed limit | Speed | It is the speed setting (external speed %), not a separate limit. |
| Plotter | Track and robot (box), Generate track | Toolpath, Generate toolpath | CAM term for the planned pen path. |
| Plotter | Lift between lines | Pen-up height | Height of travel moves above the paper. |
| Plotter | Lift at start / end | Safe height | CNC term for the clearance height. |
| Plotter | Paper Z | Paper height | Plain word for the surface Z. |
| Plotter | Set Z zero from pen tip | Touch off | CNC term; tooltip explains it. |
| Plotter | Drawing speed / Travel speed | Draw speed / Travel speed | Shorter, parallel. |
| Plotter | Accuracy | Tolerance | It is a maximum deviation, not an accuracy. |
| Plotter | Stop at corners sharper than | Corner stop angle | Shorter. |
| Plotter | Continuous motion | Blend moves | Says what it does. |
| Plotter | Curves: Free curves (Move S) / Arcs (Move C) / Straight pieces | Curves: Free curves (S) / Arcs (C) / Lines only | Shorter; "pieces" is vague. |
| Plotter | Show search in 3D | Show pen-angle search | Says what is searched. |
| Plotter | Move to start position / Plot on robot / Simulate | Go to start; Plot and Simulate are the Motion box button | Shorter; the mode decides whether the robot moves. |
| Points | Go to selected / Run all once / Cycle all | Go to selected / Run once / Repeat | Shorter. |
| Tool settings (tab) | Tool settings | Tool | Tabs are short nouns (Plotter, Points, Test). |
| Everywhere | centre / center | center | One spelling (US, as in the code). |

## Renames (applied 2026-12-07)

| Where | Was | Now | Why |
|---|---|---|---|
| Plotter | Corner stop (angle, 0–90°) | Sharp corner (angle, 5–179°) + Stop at sharp corners (checkbox, off by default) | The goal is an even pen speed. The angle decides where moves split; the checkbox whether the arm stops there. (The angle was fixed at 40° for a day and came back on 2026-12-08.) |
| Plotter | Curves: Free curves (S) / Arcs (C) / Lines only (one choice) | Move types: ☑ Free curves (S) ☑ Arcs (C) ☑ Lines (L) (checkboxes) | Each mode used more than one move type; a checkbox per DENSO move says exactly which moves the robot gets. "Arcs", not "arches": arc is the robot, CNC and CAD term (Move C). Lines (L) can be turned off for testing (drawn lines become free curves; pen down, pen up and travel stay Move L). |

## Added (2026-12-08)

| Where | Text | Why |
|---|---|---|
| Plotter | Units: mm/s / % | mm/s is the CNC and plotter feed unit; % is DENSO's external speed. |
| Plotter | Travel at draw speed (checkbox) | Plain; plotter and CNC software use "travel" for pen-up (rapid) moves. |
| View panel | Acceleration (toolpath layer) | Plain; colours the planned toolpath by acceleration, black to red. |

## Added (2026-12-10)

| Where | Text | Why |
|---|---|---|
| 3D view | Plot / Simulation 42 % · 1:35 remaining (progress bar at the bottom) | "Time remaining" as in CNC controls and 3D-printer hosts; from the plot time estimate. |
| Plotter | Toolpath restored from settings | Says the saved toolpath was reused because nothing changed; nothing was solved. |
| Motion | High path accuracy (checkbox) | DENSO's own name for the mode (SetHighPathAccuracy, "high path accuracy control"). |
| Poses (tab), Pose 1–4 (blue buttons under Simulate / Jog / Execute), From target / From actual | Requested as "Quick pose". "Pose" is this app's term for a set of joint angles (glossary); robot pendants call these preset or home positions. Proposed: "Poses"; to confirm with the user. |
| Angles & target: +10 / +1 / −1 / −10 (jog step buttons) | Jog increments, as on a teach pendant; unit mm or ° from the row. |
| Plotter: Layout (box) | Requested; the drawing, its placement, tolerance and pen axis (CAM "layout"). |
| Plotter: Calibrate (box) | Requested; paper height and Touch off. |
| Plotter: Travel speed → Draw speed (below its lowest speed) | Replaces the "Travel at draw speed" checkbox; says which speed travel uses. |
| Connection and status: Simulate / Execute; Execute · Motors off, Execute · RobSlave stopped, Execute · Safety blocked, Execute · not connected (yellow) | Replaces the Motors, RobSlave and Safety controls: Execute connects, starts RobSlave and turns the motors on; the yellow text says what dropped. |
| Connection and status: Jog (checkbox, with Execute) | Was the third mode button; "jog" stays the robot term for sending target changes straight away. |
| Plotter: Calibrate box and Plot box removed (2026-12-10, later) | Paper height and Touch off are in Layout; plot speeds are in Toolpath, under its buttons. |
| Self-motion (tab) | Requested as "Dance". Robotics term for joint motion that keeps the tool point in place (the self-motion of a redundant arm; also called null-space motion). Proposed: "Self-motion"; agreed with the user. |
| Self-motion: Orientation (Free / Tool Z down / Tool X down / Tool Y down) | Requested as "pen restriction"; Free was requested as "No restriction". Same term and options as Orientation on Angles & target. Free: the tool may turn to any orientation (Tilt limit off). |
| Self-motion: Tilt limit (°) | Requested as "how many degrees the down rule can be broken". The largest angle the tool axis may lean from straight down: a cone around down (CNC and robot "tilt angle"). |
| Plotter: Let the pen angle change (Advanced settings) | Requested in these words. "Pen angle" is the app's term for the pen's turn about its own axis (Generate reports it). Off: one pen angle for the whole drawing. On: when no single angle reaches everything, the pen turns where it must and the toolpath uses lines (Move L) only. |
| View legend, Toolpath: Pen angle changes | Requested as "places where pen angle is changed". Diamond markers on the waypoints where the pen turns about its own axis; shown only for a toolpath generated with Let the pen angle change. |

## Translations

UI texts are English in the code, marked with `self.tr("…")` (or `QT_TRANSLATE_NOOP` for
lists defined outside a class). To translate:

1. `pyside6-lupdate denso_robot_ui/ui/*.py -ts denso_robot_ui/translations/ultra_control_fi.ts`
   collects the marked texts (new ones are added, translated ones kept).
2. Translate the `.ts` file in Qt Linguist (`pyside6-linguist`) or any text editor.
3. `pyside6-lrelease denso_robot_ui/translations/ultra_control_fi.ts` makes `ultra_control_fi.qm`.
4. The app loads the `.qm` for the system language at start-up (`main.py`).

`translations/ultra_control_fi.ts` is the reference file: the texts marked so far (Motion,
Connection and status, Angles & target, View settings and the Plotter tab), not yet
translated. The other tabs and tooltips still need marking.
