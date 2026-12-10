# Code review, 2026-12-10

This review covers the whole `denso_robot_ui` package: robot, plotter, UI, startup and tests.
Trivial bugs are already fixed in the working tree, which is not committed yet. Everything else below is
a finding for you to decide on. Findings marked *unverified* come from reading the code; no test shows them.

## 1. Fixed today (uncommitted)

| Area | File | Fix |
|---|---|---|
| Robot | `robot/denso_client.py` | `_withdraw_arc` now also withdraws the high-path-accuracy variables (`RBS_HIGH_PATH_ACCURACY`). |
| Robot | `robot/denso_client.py` | `move_joints` and `test_prepare` reset `_stop_requested`, `_continuous` and `_skips` *before* `_set_run_speed`. Before this, a Stop pressed during speed setup was lost. |
| Robot | `robot/denso_client.py` | `disconnect` resets `_stop_requested` and `_skips`. |
| Robot | `robot/denso_client.py` | Removed the dead `_motion_started` flag (and its line in `test_motion.py`). |
| Logging | `logging_setup.py` | Writes to the log file go through a lock, so lines from the worker and UI threads don't mix. |
| Plotter | `plotter/drawing.py` | DXF ARC and CIRCLE points use `entity.vertices()` (world coordinates). Arcs in mirrored or rotated blocks were drawn in the wrong place. New test `MirroredDxfArcTests`. |
| Plotter | `plotter/drawing.py`, `tools/robot_probe.py` | Removed unused imports (`ezdxf.recover`, `pathlib.Path`). |
| Plotter | `plotter/timing.py` | `next_spline` is precomputed in one backward pass (it was quadratic in the path length). |
| Plotter | `plotter/start_path.py` | The crossing-height search also works when the arm is already above `MAX_HEIGHT_MM`. |
| UI | `ui/ultra_window.py` `move_or_stop` | On the Plotter tab, the Motion button showed Stop during a point run, move or jog but started a plot. It now stops. |
| UI | `ui/plotter_tab.py` `run_on_robot` | A plot rejected by `start_moves` no longer starts the progress timer or the recording. |
| UI | `ui/ultra_window.py` `_advance_robot_step`, `_robot_problems` | An unknown RobSlave or motor state (`None`) is no longer treated as "off". Execute reports "state unknown" instead of retrying start commands. |
| Performance | `ui/axis_row.py` `set_actual` | Was two throw-away `QDoubleSpinBox` per call (about 1 ms × 12 rows per feedback). Now uses `QLocale` and skips unchanged values. |
| Startup | `ui/plotter_tab.py` `generate_track(saved_only=True)` | Returns before `build_track` when settings have no saved toolpath (about 0.85 s saved). |
| Text | `ui/ultra_window.py` | Stale Poses note ("blue buttons under Simulate / Jog / Execute") and stale comment above `JOG_HELP`. |
| Docs | `README.md` | Removed the link to the non-existent `denso_robot_ui/README.md`. |

## 2. Possible bugs

Items marked **✅ Fixed** were fixed on 2026-12-10 (uncommitted until you ask).

1. **✅ Fixed** – `prepare_spline` and the busy-retry loop check Stop and send feedback between points (`client.between_steps`); Stop sets the stop flag at once (`request_stop`). Not changed: the waits for RobSlave to take a `T0` command (polls there are not proven safe; test on the robot). ~~**High – the worker blocks during long robot calls.** `robot_worker` runs `queue`/`prepare_spline` loops on the worker thread. While they run there is no feedback poll, and Stop waits until the loop ends. This probably explains the ~70 ms gaps in the feedback log. Fix: split long loops into steps between polls, or send Stop on its own b-CAP connection.~~
2. **✅ Fixed** – after a time-out, disconnect closes the socket without per-handle releases and reports "Stop NOT confirmed" if a move was active. ~~**Medium-high – disconnect after a time-out can hang for minutes.** After a b-CAP time-out, `disconnect` releases every handle one by one, each with the full time-out. Fix: after a time-out, close the socket and skip the per-handle release.~~
3. **✅ Fixed** – a copy from the robot or a pose keeps the chosen Orientation when the pose holds it within 0.5°; otherwise it falls back to Free with a status message (test in `test_axis_rows`). ~~**Medium – Orientation resets to Free.** `_copy_joint_targets` calls `target_changed(None)`, which sets Orientation to Free. The saved `TOOL_DOWN_AXIS` is therefore never restored after a copy from actual. This needs a design decision: keep the orientation lock when the targets come from the robot?~~
4. **Open – needs the robot.** Not verifiable offline; how to probe it is in PenPlotterPlan.md finding 23 and a comment in `motion_status`. **Medium – MotionComp race (*unverified*).** A MotionComp value written while the previous move is still ending may apply to the wrong move. Check on the robot with the probe tool.
5. **✅ Fixed** – verified: a collinear arc piece in an exact path raised `TypeError`; it is now drawn as a line (test `CollinearArcTests`). ~~**Low – possible `None` unpack in `plotter/track.py` `arc()` (line ~590, *unverified*).** `_circle_through` can return `None` for collinear points; the caller unpacks it directly.~~
6. **✅ Fixed** – replaced by the existing `closed_curve` variable. ~~**Low – redundant condition in `plotter/track.py:1097`.** It is always true where it is evaluated. This is harmless but hides the intent.~~
7. **✅ Fixed (found during the fixes) – window could hang on close.** `_start_worker` connected the worker thread's `finished` to `worker.deleteLater`, so the robot worker was destroyed on its own thread. That can deadlock the Python GIL against Qt's signal lock: Qt tests hung now and then in `tearDown`, and the app window could stay open and frozen on exit (rare). The connection is removed; the worker is freed with the window on the GUI thread. After the fix, 30 repeated runs had no hang. Not proven with a native stack (`py-spy` was not allowed), so watch app exit.

## 3. Dead code and files

You asked on 2026-12-10 to remove these. Items marked ✅ are done.

| Item | Note |
|---|---|
| ✅ Deleted – `ui/main_window.py`, `ui/widgets.py` | The old main window. Nothing imports them except `tests/test_gui.py`. |
| ✅ Deleted – `tests/test_gui.py` | Tests the old window. It was already failing before today and rewrites `gui-mock.png` when it runs. |
| ✅ Deleted – `denso_robot_ui/gui-mock.png` | Output of `test_gui.py`. |
| ✅ Removed from settings.json – `POSE_LABELS`, `POSE_UNITS`, `JOINT_UNIT` | Used only by `main_window.py`. |
| ✅ Removed – `_solve_pose` wrapper (it was in `robot/collision.py`); a second `settimeout` call | Unused or redundant. |
| ✅ Merged – `_validate_collision_path`; `queue_move` uses it with `recheck_pose=False` | Duplicated logic. |
| ✅ Removed – `ui/robot_model.py` `transformed_points`, `rotation_to_rpy_deg`, `joint_frame_poses`, `keep_z_down` parameter | Not called. |
| ✅ Removed – `track.solve_track` orientation-`None` branch (orientation is now required), `_align_axis` | Not reachable from the UI. |
| ✅ Removed – `timing.plot_timeline` `start_index` parameter. Kept – `Timeline.stops`: the plotter tab reads it, so this finding was wrong. | |
| ✅ Removed – `plotter/drawing.py` `FORMATS` | Not used. |
| ✅ Removed – `ui/ultra_window.py` `_cartesian_reference`; `_fit_side_width` | Unused, or a no-op. |
| ✅ Removed (found during the fixes) – window `update_point_from_target`; `PlotterTab._pen_tip_mm`, `set_travel_at_draw_speed`; `robot_view` `DRAWING_COLOR(S)` | Unused. |
| ✅ Deleted – you decided on 2026-12-10 to remove the whole reachability feature: `ui/reachability.py` (`WorkspaceKinematics`, `calculate_surface`, `surface_from_mask`, `ReachSurface`, `ReachabilityWorker`), `tests/test_reachability.py`, and in `robot_view.py` `reach_surface_item`, `reach_points_item`, `clear_reach_surface`, `set_reach_surface` | Unused in the app. |
| ✅ Removed – unused imports in `plotter_tab.py`, `view_panel.py`, `test_recording.py`, `test_settings.py`; a redefined `check` and an unused `hint` | `pyflakes` is now clean over the whole package. |

## 4. Refactoring needs

1. **✅ Fixed** – `ultra_window.py` is 1,160 lines (was 1,764). New modules: `run_engine.py` and `execute_state.py` (mixins, so tests and tabs keep reading the window's attributes), `points_tab.py` (a real `PointsTab` widget), `button_styles.py`. Signal wiring is one statement per line; one `_request_move`; long lines split; `_pose_actual_buttons` is a plain list; the plotter's `refresh_buttons()` no longer calls back into the window. ~~**`ui/ultra_window.py` is too large** (over 3,000 lines). Suggested split:
   - the run engine (sequences, `start_moves`, preview);
   - the Points tab widget;
   - the Execute state machine (`enable_robot`, `_advance_robot_step`, `_request_step`).

   Also:
   - Signal wiring on one long line, and a duplicated move emit.
   - `_update_controls` and `_update_buttons` call each other.
   - Merged long lines around line 846, and in `wheel_guard.py:77`.
   - `_pose_actual_buttons` is built with `getattr`.~~
2. **✅ Fixed** – all IK uses one `ArmKinematics` class in `ui/robot_model.py`; the second copy left with `reachability.py`. `VP6242Model.forward_kinematics` stays because it returns every link pose for the 3D view and collision; a test checks both agree to 1e-9. ~~**Two forward-kinematics implementations**, in `robot_model` and in the IK code. Keep one.~~
3. **`plotter/track.py`**:
   - ✅ Fixed – `_circle_through` is gone; `smooth_points` uses `_circle`.
   - ✅ Fixed – one helper `_angle_deg` replaces the five `acos(clip(dot))` spots.
4. **`robot/denso_client.py`**:
   - ✅ Fixed – the wait-for-state loops are one helper (`_wait_for_task`, `_rbs_result`).
   - ✅ Fixed – handles were already cached per connection; the three caches are now one (`_cached_handle`), cleared on disconnect.

## 5. Performance

### Startup (about 15 s measured)

Measured after the UI fixes (offscreen mock window): window shown 5.8–6.0 s → 4.9–5.1 s; window construction 2.56 s → 1.72 s.

| Item | Cost | Proposal |
|---|---|---|
| ✅ Fixed – robot mesh simplification | ~3 s | int64 cell key in `_cluster_mesh_arrays`, plus a memory and `.npz` disk cache in the gitignored `.cache/robot_mesh/`, keyed on the URDF, mesh files and library versions. Model build about 4.7–6.6 s → 1.0–1.6 s with the cache; the cached mesh is identical (test). |
| ✅ Fixed – `ezdxf` import plus restoring the saved drawing | ~2.2 s | The drawing and saved toolpath restore after the window is shown (`_after_show` → `restore_saved`); `ezdxf` was already imported lazily. |
| Partly fixed – `trimesh`, `scipy`, `pyqtgraph` imports | ~1–2 s | ✅ `scipy` is imported where used. `trimesh` and `pyqtgraph` build the 3D view at startup, so they stay. |
| ✅ Fixed – `build_track` for the saved toolpath (GUI thread) | ~0.85 s | Already skipped when nothing is saved; run it after the window is shown when something is. |
| ✅ Fixed – `SelfCollisionChecker` setup | ~0.4 s | Built on first use (`window.collision_checker()`). |

### Execution

1. **✅ Fixed** – new `ArmKinematics` (forward kinematics from one precomputed table, batched in IK): one pose 5–7× faster, flange IK 11–12×. `solve_track_best` on four testdata drawings: 491 s → 62 s (7.9×), same toolpaths (joint values differ by at most 2.4e-11°). Same finite-difference algorithm; an analytic Jacobian was not used because it would change results. ~~**Inverse kinematics.** Each forward-kinematics call takes about 220 µs, and IK calls it many times per point. An analytic Jacobian or a dedicated forward-kinematics function would be about 10–20× faster, which also shortens toolpath generation.~~
2. **✅ Fixed** – see the startup table (a dict cache per digest rather than `lru_cache`, so the raw meshes aren't kept alive).
3. **Not done, on purpose** – cheaper screening in `solve_track_best`: almost all time is in screens that pass, and their wrist travel ranks the candidates, so a cheaper screen would change which toolpath is chosen. Failing screens already stop at the first bad point. ✅ Fixed – `curve_points` is vectorised; `build_track` on the Suunto logo went from about 2.4–3.0 s to about 1.0 s, with identical output.
4. **✅ Fixed** – `RobotView.link_poses` caches forward kinematics by joint values; `set_current`/`set_target` return early when nothing changed.
5. **✅ Fixed** – collision preview is coalesced by a 50 ms single-shot timer and flushed before any move is sent.
6. **✅ Fixed** – RobSlave status, mode, Auto Enable and protective stop are read at most every 0.25 s (`poll_motion_status`); servo, pose, joints and MotionComp still every poll. Commands still read everything fresh. The feedback poll reads 7 variables. The prerequisites (safety, mode) could be read at a lower rate, which matters now that the rate limit is 50 Hz (`MAX_POLL_HZ`, finding 22 in PenPlotterPlan.md).

## 6. Tests

**After all fixes (2026-12-10, evening): all 25 test modules pass, 276 tests, no hangs.** Each module ran in its own process; the whole suite took about 5.5 minutes (`test_plotter` alone went from about 4 minutes to 58 s). New test modules: `test_robot_model` (9), `test_worker_feedback` (4). `pyflakes` is clean.

Earlier runs, before the second round of fixes:

- Passed after the fixes:
  - `test_motion`, `test_splines`, `test_logging`, `test_client`, `test_test_tab` (62 tests).
  - `test_timing`, `test_plot_runtime`, `test_start_path`, `test_exact_paths` (35 tests, including the new mirrored-arc test).
- `test_axis_rows`, `test_quick_controls`, `test_controller_toggles`, `test_points` after the UI fixes (40 tests).
- `test_plotter` plus `test_settings`: 36 of 37 passed; the one failure is the known `test_settings` failure below.
- Known failures from before today:
  - ✅ `test_gui` deleted with the old main window.
  - ✅ `test_settings.test_exit_and_reload`: the test was wrong. It copied the real settings with `%` speed units, where 280 is clamped to 100 % (= 800 mm/s). It now forces mm/s.
