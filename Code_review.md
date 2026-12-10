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

## 2. Possible bugs (not fixed)

1. **High – the worker blocks during long robot calls.** `robot_worker` runs `queue`/`prepare_spline` loops on the worker thread. While they run there is no feedback poll, and Stop waits until the loop ends. This probably explains the ~70 ms gaps in the feedback log. Fix: split long loops into steps between polls, or send Stop on its own b-CAP connection.
2. **Medium-high – disconnect after a time-out can hang for minutes.** After a b-CAP time-out, `disconnect` releases every handle one by one, each with the full time-out. Fix: after a time-out, close the socket and skip the per-handle release.
3. **Medium – Orientation resets to Free.** `_copy_joint_targets` calls `target_changed(None)`, which sets Orientation to Free. The saved `TOOL_DOWN_AXIS` is therefore never restored after a copy from actual. This needs a design decision: keep the orientation lock when the targets come from the robot?
4. **Medium – MotionComp race (*unverified*).** A MotionComp value written while the previous move is still ending may apply to the wrong move. Check on the robot with the probe tool.
5. **Low – possible `None` unpack in `plotter/track.py` `arc()` (line ~590, *unverified*).** `_circle_through` can return `None` for collinear points; the caller unpacks it directly.
6. **Low – redundant condition in `plotter/track.py:1097`.** It is always true where it is evaluated. This is harmless but hides the intent.

## 3. Dead code and files

Nothing has been deleted: these need your yes first.

| Item | Note |
|---|---|
| `ui/main_window.py`, `ui/widgets.py` | The old main window. Nothing imports them except `tests/test_gui.py`. |
| `tests/test_gui.py` | Tests the old window. It was already failing before today and rewrites `gui-mock.png` when it runs. |
| `gui-mock.png` | Output of `test_gui.py`. |
| `config` settings `POSE_LABELS`, `POSE_UNITS`, `JOINT_UNIT` | Used only by `main_window.py`. |
| `robot/denso_client.py` `_solve_pose` wrapper; a second `settimeout` call | Unused or redundant. |
| `robot/denso_client.py` `_validate_collision_path` | Duplicated logic; merge it. |
| `plotter/robot_model.py` `transformed_points`, `rotation_to_rpy_deg`, `joint_frame_poses`, `keep_z_down` parameter | Not called. |
| `plotter/track.py` `solve_track` orientation-`None` branch, `_align_axis` | Not reachable from the UI. |
| `plotter/timing.py` `start_index` parameter; `Timeline.stops` | Never passed or never read. |
| `plotter/drawing.py` `FORMATS` | Not used. |
| `ui/ultra_window.py` `_cartesian_reference`; `_fit_side_width` | Unused, or a no-op. |

## 4. Refactoring needs

1. **`ui/ultra_window.py` is too large** (over 3,000 lines). Suggested split:
   - the run engine (sequences, `start_moves`, preview);
   - the Points tab widget;
   - the Execute state machine (`enable_robot`, `_advance_robot_step`, `_request_step`).

   Also:
   - Signal wiring on one long line, and a duplicated move emit.
   - `_update_controls` and `_update_buttons` call each other.
   - Merged long lines around line 846, and in `wheel_guard.py:77`.
   - `_pose_actual_buttons` is built with `getattr`.
2. **Two forward-kinematics implementations**, in `robot_model` and in the IK code. Keep one.
3. **`plotter/track.py`**:
   - `_circle` and `_circle_through` duplicate each other.
   - The `acos(clip(dot))` angle formula is repeated in several places; make it one helper.
4. **`robot/denso_client.py`**:
   - The wait-for-state loops are duplicated; make them one helper.
   - Variable handles are fetched again on each call; cache them per connection.

## 5. Performance

### Startup (about 15 s measured)

| Item | Cost | Proposal |
|---|---|---|
| Robot mesh simplification | ~3 s | Cache the simplified mesh to `.npz` per URDF file hash; or use an int64 key in `_cluster_mesh_arrays` (measured 2.82 → 1.25 s). |
| `ezdxf` import plus restoring the saved drawing | ~2.2 s | Import `ezdxf` lazily; restore the drawing after the window is shown (`QTimer.singleShot(0, …)`). |
| `trimesh`, `scipy`, `pyqtgraph` imports | ~1–2 s | Import where used. |
| `build_track` for the saved toolpath (GUI thread) | ~0.85 s | Already skipped when nothing is saved; run it after the window is shown when something is. |
| `SelfCollisionChecker` setup | ~0.4 s | Build it on first use. |

### Execution

1. **Inverse kinematics.** Each forward-kinematics call takes about 220 µs, and IK calls it many times per point. An analytic Jacobian or a dedicated forward-kinematics function would be about 10–20× faster, which also shortens toolpath generation.
2. Cache the mesh simplification per URDF (`functools.lru_cache`).
3. Screen candidates more cheaply in `solve_track_best` before the full solve. Vectorise `curve_points`.
4. Forward kinematics runs again for every feedback in the UI; cache it by the last joint values.
5. Collision preview runs on every slider tick; coalesce it with a 50 ms single-shot timer.
6. The feedback poll reads 7 variables. The prerequisites (safety, mode) could be read at a lower rate, which matters now that the rate limit is 50 Hz (`MAX_POLL_HZ`, finding 22 in PenPlotterPlan.md).

## 6. Tests

- Passed after the fixes:
  - `test_motion`, `test_splines`, `test_logging`, `test_client`, `test_test_tab` (62 tests).
  - `test_timing`, `test_plot_runtime`, `test_start_path`, `test_exact_paths` (35 tests, including the new mirrored-arc test).
- `test_axis_rows`, `test_quick_controls`, `test_controller_toggles`, `test_points` after the UI fixes (40 tests).
- `test_plotter` plus `test_settings`: 36 of 37 passed; the one failure is the known `test_settings` failure below.
- Known failures from before today:
  - `test_gui` tests the old main window (see section 3).
  - `test_settings.test_exit_and_reload` saves `PLOTTER_DRAW_SPEED_MM_S` as 800 where the test expects 280. The draw-speed limit in mm/s probably clamps or rescales the value; check whether the test or the code is wrong.
