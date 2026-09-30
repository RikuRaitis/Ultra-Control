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
