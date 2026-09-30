# DENSO RC7M joint-control GUI

Windows 10 / global Python 3 / PySide6. The robot is a VP-6242E (confirmed by
the user). Direct TCP b-CAP uses DENSO's local open-source client, not COM or
the licensed ORiN2 Windows runtime. No virtual environment is used.

## Run

Double-click **Start GUI.bat** in `C:\Users\rikut\Desktop\Robotti`.
Alternatively, in PowerShell:

```powershell
cd C:\Users\rikut\Desktop\Robotti
& 'C:\Users\rikut\AppData\Local\Python\pythoncore-3.14-64\python.exe' -X utf8 .\denso_robot_ui\main.py
```

Add `--mock` to run offline. Mock mode opens no robot socket and now simulates
movement toward requested joint targets and software stopping.

Dependencies are installed globally on this PC (Python 3.14.7, PySide6 6.11.2).
To reinstall the GUI dependency:

```powershell
& 'C:\Users\rikut\AppData\Local\Python\pythoncore-3.14-64\python.exe' -m pip install -r .\denso_robot_ui\requirements.txt
```

## Moving from the UI

**Move Targets is now a real motion command, not a stub.**

1. Open the app and connect to `192.168.1.101:5007`.
2. If the status says RobSlave is dormant or ready, press **Start RobSlave**.
   This starts only the already-installed DENSO command task in cyclic mode and
   verifies RUN/WAIT status. It does not upload code, enable motors, change
   controller mode, move the robot, or resume other tasks.
   RC7 pendant error **2287** means *Ethernet has no privilege of running*:
   select **Ethernet** under **Ext.Run**. Error **2288** means the source IP
   is not permitted: set **Client IP** to this PC's active Ethernet address.
   Then select **External Auto mode**, check E-stop and controller errors, and
   retry. The app keeps the connection open for this recoverable rejection.
3. Read the readiness message beneath Motion Control. Motors can be enabled
   using the controller's normal operating procedure or the explicit
   **Motor ON** button. The button sends the documented RC7 command and
   verifies `@SERVO_ON`. It cannot bypass controller mode, E-stop, safety
   circuits, or other controller interlocks. **Motor OFF** requests motors off
   and also verifies the feedback.
4. With the work area clear and controller safeguards operational, click
   **Copy actual → targets**. This only sets target values in the GUI.
5. Select the desired joint targets within the configured joint limits.
   Sliders and spinboxes never stream movement.
6. Check **Motion Enabled — physical movement**, then click **Move Targets**.
   Moves can exceed 1° per joint. The speed limit is
   **0.1–100% external speed**, initially set to **1%**.
   The controller's configured limits still apply. Motor commands clear the
   checkbox, so check it after Motor ON completes. The readiness message shows
   why Move Targets is disabled, including this checkbox requirement.
7. **Stop (MotionSkip)** requests a software stop. It works with Motion Enabled
   off. Unchecking Motion Enabled also requests Stop for a pending/active move.

Each Move checks fresh feedback and prerequisites again in the communication
worker. The app rejects nonfinite data, targets outside the robot profile,
nonzero/unknown additional axes, invalid speed, motors OFF,
a dormant RobSlave task, a controller already moving, and revoked permission.
Queued requests carry permission tokens so unchecking/rechecking the box does
not revive an old request. Only one move can be in flight. A failed or timed-out
Move is never automatically retried.

For this installed RC7, the user verified the Protective Stop input polarity
on the pendant: `@PROTECTIVE_STOP=1` means ON/closed (permission present),
and `0` means OFF/open (stop requested). Readiness and Move preflight require
`1`; unexpected values also block motion. This is a polarity correction,
not an override of the input check.

The speed setting explicitly sets the controller-wide external speed to the
selected value and verifies its readback before movement. It stays in effect
after a move or disconnect. Acceleration and deceleration are not changed.

Stop is **not an E-stop**: it depends on TCP communication and a working
RobSlave task. It shares the worker/session with reads and Move acknowledgement,
so an outstanding request can delay it by the configured 3-second timeout.
The app polls MotionComp after an accepted asynchronous Move; an acknowledgement
alone is not reported as completed motion. Closing/disconnecting during an
app-owned move attempts MotionSkip before releasing the connection. Loss of
communication does not guarantee the robot stopped; use physical stop controls.

## Current controller readiness and validation

Read-only check on **2026-09-25** returned:

```text
@SERVO_ON = 0
RobSlave @STATUS = 1 (DORMANT)
```

Therefore the controller was **not ready for motion**. RobSlave was accessible
but not running, and the motors were OFF. Prepare these using DENSO/controller
tools before trying physical movement. The installed tool is:

```text
C:\ORiN2\CAO\ProviderLib\DENSO\NetwoRC\Bin\RobMaster.exe
```

The installed RC7 b-CAP Guide describes RobMaster as the official setup tool
for External Auto mode, starting/stopping RobSlave, motor control, and viewing
E-stop/controller-error state (pp.18–19).

Follow the installed RC7 b-CAP Guide section 2.5 and your cell operating
procedure. The GUI can now start the already-installed RobSlave task after an
explicit click. Motor controls are implemented but were not exercised on this
controller. No program was uploaded, motor enabled, speed changed, or
physical Move/Stop sent during development. Motion commands have been tested
only with a fake transport and mock robot; on-controller commissioning remains
outstanding. Read-only pose, joints and readiness were tested on the real RC7M.

Run the offline suite (no physical robot commands):

```powershell
& 'C:\Users\rikut\AppData\Local\Python\pythoncore-3.14-64\python.exe' -X utf8 -m unittest discover -s denso_robot_ui/tests -v
```

All **20 offline tests passed**. The tests cover connection/thread lifecycle, target synchronization/preservation,
extra returned values, transport fragmentation/EOF/timeouts, cleanup failures,
wire argument types, permission revocation, motion prerequisites, position/speed
limits, ambiguous command results, mock motion and Stop. Injected-error
tracebacks in the test output are intentional.

## Protocol and limits

Installed authoritative references:

- `C:\ORiN2\CAP\b-CAP\CapLib\DENSO\RC7\Doc\b-CAP_Guide_en.pdf`:
  pp.18–20 RobSlave prerequisite; pp.31–34 session setup; pp.45–46 robot
  variables; pp.48–49 joint Move syntax, PTP interpolation and NEXT;
  pp.53–55 ExtSpeed, MotionComp and MotionSkip; pp.71–75 task handles/status;
  p.82 explains the RobSlave command interpreter.
- `C:\ORiN2\CAO\ProviderLib\DENSO\NetwoRC\Doc\NetwoRC_ProvGuide_en.pdf`,
  pp.54–55: external speed, MotionSkip abort, MotionComp running/done.
- Installed `NetwoRC\Bin\RobSlave.pac` and `RobSlave.h`: inspected, unchanged.
  They implement the motion interpreter. The app does not edit reserved I/T/J
  variables or call their internal instructions directly.

The implemented commands are:

```python
client.robot_execute(robot, 'ExtSpeed', [ctypes.c_float(speed)])
client.robot_move(robot, 1, '@0 J(j1,j2,j3,j4,j5,j6)', 'NEXT')
client.robot_execute(robot, 'MotionComp')   # 0 running, 1 done
client.robot_execute(robot, 'MotionSkip')   # software abort request
client.task_start(robs_slave_task, 2, '')   # start installed RobSlave cyclically
client.robot_execute(robot, 'Motor', ctypes.c_short(1))  # Motor ON
```

The six numeric values are formatted from validated targets; no arbitrary
command text is accepted. ExtSpeed is sent only if a reduction is needed and
uses the documented VT_ARRAY | VT_R4 type. The generic Python robot_halt()
method is deliberately not used: its function ID is absent from the RC7
supported-function list. Motor uses the RC7-documented `VT_I2` argument,
not an RC8-specific example.

The manufacturer's VP-6242 joint ranges are configured in `config.py`:

| Joint | Minimum (°) | Maximum (°) |
| --- | ---: | ---: |
| J1 | -160 | 160 |
| J2 | -120 | 120 |
| J3 | 19 | 160 |
| J4 | -160 | 160 |
| J5 | -120 | 120 |
| J6 | -360 | 360 |

Source: [DENSO VP-5243/6242 specifications](https://www.denso-wave.com/en/robot/product/five-six/vp.html).
Use the six-axis VP-6242 column, particularly its positive J3 minimum. If the
controller has narrower configured limits, narrow `JOINT_LIMITS` accordingly.
These bounds do not check tools, obstacles, joint coupling or swept paths.

Cartesian labels/units and figure interpretation remain provisional; Cartesian
motion is not implemented. The RC7 English table duplicates Ry. Complete raw
pose and joint arrays remain visible, including elements beyond J6. The real
robot returned eight joint elements; extra values are preserved for display,
and motion is rejected if extra axes have nonzero values.

## Architecture and maintenance

- `main.py`: GUI entry and rotating file/console logging.
- `config.py`: connection defaults, polling, robot profile, commissioning limits.
- `robot/denso_client.py`: real RC7 reads, prerequisites, Move and Stop.
- `robot/motion.py`: validation, readiness model and revocable permission tokens.
- `robot/rc7_transport.py`: pinned upstream framing/timeout/close adaptations.
- `robot/mock_client.py`: independent offline motion simulation.
- `robot/models.py`: immutable state snapshots and numeric validation.
- `robot/robot_worker.py`: QThread worker with QTimer polling (default 5 Hz).
- `ui/main_window.py`, `ui/widgets.py`: UI and synchronized target rows.
- `tests/test_client.py`, `tests/test_gui.py`, `tests/test_motion.py`: offline tests.
- `console_test.py`, `PHASE1.md`, `phase1-output.txt`: preserved Phase 1 test/history.
- `gui-mock.png`: test screenshot containing simulated data.

GUI communication uses queued signals; socket operations never run on the GUI
thread. On failure, feedback is cleared, motion permission revoked, polling
stopped and the session closed. Reconnect is explicit. Closing waits
asynchronously for the worker's bounded requests/cleanup; several failing
release calls can take longer than one timeout. INFO logs record operations
and errors; frequent feedback is DEBUG. The GUI retains 200 message lines;
`logs/app.log` rotates at 1 MB with three backups.

Source: https://github.com/DENSORobot/orin_bcap, local
`../vendor/orin_bcap/Python/bCAPClient`, revision
`18c503c37d41ed0dc2a9d1f9ea97d30186042ae0`. The source uses sibling imports and
is loaded by adding that directory to sys.path; no pip packaging is needed.
Vendor code/MIT notices remain unchanged. The adapter uses zero-argument RC7
Service_Start, exact-length TCP reads, whole-request deadlines and explicit
socket cleanup. It advances request serials after a timeout so a late Move
reply cannot be mistaken for a Stop acknowledgement. Review these private
hooks before updating the vendor source.
