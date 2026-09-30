# Ultra Control

A small standalone Windows/Python control viewer for the DENSO VP-6242 robot arm.

It does **not** require ROS. The first launch downloads the public VP-6242 URDF and visual DAE meshes from:

https://github.com/bglima/VP6242_ROS

The model files are cached locally in `model/` after the first download.

## What it does

- Displays the VP-6242 as an articulated 3D model.
- J1-J6 target sliders and precise numeric angle boxes.
- Solid current robot plus semi-transparent target robot; Move animates current toward target.
- X/Y/Z TCP target sliders with optional blue-axis-down inverse kinematics.
- Joint limits come directly from the source URDF.
- Mouse orbit / pan / zoom.
- Original/simplified mesh selector for slower graphics drivers or remote desktops.
- Tool menu with selectable TCP attachments, including procedural and OBJ bottle openers.
- Shows J1-J6 joint centers.
- Shows the `tool0` / TCP coordinate axes.
- Displays TCP X/Y/Z in millimetres and R/P/Y in degrees.
- Exposes `viewer.set_joint_angles_deg(...)` as a clean hook for later b-CAP integration.

## Windows 10 quick start

1. Install 64-bit Python 3.10 or newer from python.org. During installation, enable **Add Python to PATH** if offered.
2. Extract this folder somewhere writable.
3. Double-click `run.bat`.
4. On the first run, the script uses your installed Python, installs any missing Python packages into that Python user environment, and the app downloads the VP-6242 model files.

Later starts use the installed packages and cached model files.

## Manual start

```bat
py -3 -m pip install --user -r requirements.txt
py -3 viewer.py
```

For automatic test motion:

```bat
python viewer.py --demo-motion
```

## Later b-CAP integration

The 3D viewer is deliberately separated from the robot communication layer. When we add b-CAP, controller joint values can be fed into the viewer like this:

```python
# Degrees from the real robot/controller:
real_joints = [j1, j2, j3, j4, j5, j6]
viewer.set_joint_angles_deg(real_joints)
```

That means the same UI can later support:

- actual joint position from the controller,
- requested/target position,
- optionally a second transparent robot showing the target pose,
- TCP path/trail,
- world-coordinate jogging.

## Notes

The upstream URDF defines these approximate joint ranges:

- J1: -160 ... +160 deg
- J2: -120 ... +120 deg
- J3: +19 ... +160 deg
- J4: -160 ... +160 deg
- J5: -120 ... +120 deg
- J6: -360 ... +360 deg

The app reads the exact limits from the downloaded URDF rather than hard-coding them.

## Troubleshooting

### Model download fails

Run `download_model.bat` once while internet access is available. Corporate proxies/firewalls can block `raw.githubusercontent.com`.

### OpenGL error / black window

Update the laptop graphics driver. PyQtGraph uses OpenGL for the 3D viewport.

### DAE loading error

Make sure the packages from `requirements.txt` were installed for the Python used by `run.bat`; `trimesh` and `pycollada` are both required for the COLLADA model files.
