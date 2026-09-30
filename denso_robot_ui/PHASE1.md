# DENSO RC7M: Phase 1 read-only console test

Historical Phase 1 notes. The original `main.py` console script is now
preserved as `console_test.py`; current `main.py` launches the GUI. Use
`console_test.py` in the command below to repeat the original console test.

Successfully tested against `192.168.1.101:5007` on 2026-09-24.
Reads `Robot0/@CURRENT_POSITION` once, prints the complete Python result and
every array element, then releases all acquired resources. No GUI, polling,
joint reads, motor commands, motion, controller configuration, or task starts.

## Run

From `C:\Users\rikut\Desktop\Robotti` in PowerShell, the exact tested command is:

```powershell
& 'C:\Users\rikut\AppData\Local\Python\pythoncore-3.14-64\python.exe' -X utf8 .\denso_robot_ui\main.py
```

The global interpreter is Python 3.14.7, 64-bit. No virtual environment was
created. No VS Code Python interpreter selection was found in user/workspace
settings or the Python extension logs; the explicit path avoids relying on
an unverified editor selection. The WindowsApps `python` alias failed inside
the sandbox, while the actual executable works.

The script has no pip dependencies and does not use COM or the licensed ORiN2
runtime. Keep `../vendor/orin_bcap/Python/bCAPClient` beside this project.
`pypdf` 6.19.0 was installed into the existing Python environment solely to
inspect the installed documentation; it is not an application dependency.

## Verified calls and source evidence

Official source: https://github.com/DENSORobot/orin_bcap

Local checkout: `../vendor/orin_bcap`, revision
`18c503c37d41ed0dc2a9d1f9ea97d30186042ae0`. Upstream files are unchanged and
retain DENSO's MIT license headers. There are no Python examples or packaging
metadata in this checkout; the installed RC7 C example provides the RC7 flow.

Inspected `Python/bCAPClient/bcapclient.py`:

| Step | Actual Python API |
| --- | --- |
| Import | `from bcapclient import BCAPClient` with its directory on `sys.path` (upstream uses sibling imports) |
| TCP connection | `BCAPClient(host, port, timeout)`; constructor opens `AF_INET/SOCK_STREAM`, timeout in seconds |
| Start session | Upstream `service_start(option="")`; see RC7 adaptation below |
| Controller | `controller_connect("", "", "", "")` |
| Robot | `controller_getrobot(controller, "Robot0", "")` |
| Variable | `robot_getvariable(robot, "@CURRENT_POSITION", "")` |
| Read | `variable_getvalue(variable)` |
| Cleanup | `variable_release(variable)`, `robot_release(robot)`, `controller_disconnect(controller)`, `service_stop()` |

Local DENSO references inspected:

- `C:\ORiN2\CAP\b-CAP\CapLib\DENSO\RC7\Samples\old\C\sample.c`:
  RC7 branch explicitly uses four empty ControllerConnect strings because
  RC7 ignores these parameters. Also demonstrates the robot variable read
  and reverse-order cleanup. The sample contains motion code and was **not run**.
- `C:\ORiN2\CAP\b-CAP\CapLib\DENSO\RC7\Doc\b-CAP_Guide_en.pdf`:
  pp.31-34 describe session sequence, Service_Start with zero arguments,
  and unused ControllerConnect fields. pp.44-47 document GetRobot and
  @CURRENT_POSITION; p.76 documents Variable_Release and Variable_GetValue.
- `C:\ORiN2\CAO\ProviderLib\DENSO\NetwoRC\Doc\NetwoRC_ProvGuide_en.pdf`,
  p.78: @CURRENT_POSITION is a read-only P-type array.
- Installed RC7 tester INI confirms the saved TCP endpoint and `UDP=0`.

This is direct b-CAP to the RC7 server. A NetwoRC COM provider connection
string is not required. The RC7 manual also says the GetRobot name is unused;
the script passes the requested `Robot0`, which succeeded on this controller.

### Small transport adaptations

`RC7Client` subclasses the actual upstream client:

1. `service_start()` uses upstream `_send_and_recv(1, [])` because RC7 p.32
   specifies **zero wire arguments**. Upstream's default sends one empty
   option string. The zero-argument form was verified on the real RC7M.
2. `_recv_with_select()` reads exactly the remaining byte count, detects EOF,
   and applies a deadline per exact read. Upstream's implementation can loop
   forever on EOF and over-read after a fragmented receive. Socket writes
   also have a timeout. This is not a whole-session deadline.
3. `close()` explicitly shuts down/closes the socket and clears `_sock`.
   Upstream exposes only `__del__`, not a public transport close method.

These adaptations intentionally use private internals from the pinned
revision; review them before updating the vendor checkout. Cleanup is attempted
for each successfully acquired resource even if another release fails.
Errors include the failed stage, traceback, and HRESULT when available; any
operation or release failure gives exit status 1. There is no reconnect loop.

## Live result

Exit status: **0**. Complete captured console output is in `phase1-output.txt`.

```text
@CURRENT_POSITION (list) = [27.343441009521484, -67.14080047607422, 615.0694580078125, 138.71304321289062, -52.3477897644043, -17.7138671875, 5.0]
```

All four b-CAP cleanup calls succeeded and the TCP socket closed.
The initial sandboxed attempt failed at TCP connect with WinError 10013;
the approved run outside the sandbox succeeded.

Values remain indexed rather than labelled: the RC7 guide's table on p.46
prints `(X, Y, Z, Ry, Ry, Rz, Fig)` (duplicated `Ry`). The NetwoRC table
identifies P type but does not resolve that typo or specify fixed units.
Phase 1 therefore preserves every value without guessing orientation labels.

## Next phase (not implemented)

Phase 1 communication is proven. The next task is Phase 2: verify the joint
array layout and units in controller documentation, then read
`@CURRENT_ANGLE` (listed in both installed manuals) and print J1-J6. Resolve
the Cartesian orientation labels before a later GUI. Do not add motion yet.
