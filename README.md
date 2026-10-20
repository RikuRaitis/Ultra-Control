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
the connection stays available and the application log reports the reason.

All application settings are stored in the repository-root `settings.json`.
They load at startup, regardless of the working directory. On normal exit,
the app saves the IP address, port, polling rate, speed, joint-center and TCP-axis
visibility, and tool down-axis selection. Other configuration values in the file
are preserved. The `--mock` flag is a temporary override.

Edit `settings.json` while the app is closed to change controller timeouts,
robot configuration, or other defaults. Keep the file valid JSON.
Joint limits are the manufacturer's VP-6242 limits: narrow them if required by
the installation, never widen them beyond the manufacturer's envelope.
Motor state, connection state, and target poses are not
preferences and are not restored.

- 3D VP-6242 model with live (solid) and target (translucent) poses.
- Target joint sliders, target numeric values, and read-only live joint feedback.
- Cartesian target preview with inverse kinematics and a tool-axis-down choice.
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
