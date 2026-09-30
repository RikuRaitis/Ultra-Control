"""Read-only RC7 Slave Mode capability probe; no mode or motor changes."""
import json
import sys
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from denso_robot_ui import config
from denso_robot_ui.robot.denso_client import DensoRobotClient

report = {"time": datetime.now().astimezone().isoformat(),
          "host": config.CONTROLLER_IP, "port": config.CONTROLLER_PORT,
          "read_only": True, "reads": {}}
client = DensoRobotClient()
try:
    client.connect(config.CONTROLLER_IP, config.CONTROLLER_PORT)
    reads = [
        ("@VERSION", lambda: client._controller_value("@VERSION")),
        ("@MODE", lambda: client._controller_value("@MODE")),
        ("@SERVO_ON", lambda: client._robot_value("@SERVO_ON")),
        ("RobSlave @STATUS", client._task_state),
        ("slvGetMode", lambda: client._client.robot_execute(client._robot, "slvGetMode", "")),
    ]
    for name, read in reads:
        try:
            value = read()
            report["reads"][name] = value
            print(name, repr(value), flush=True)
        except Exception as exc:
            hr = getattr(exc, "hresult", None)
            detail = {"error": str(exc), "hresult": None if hr is None else f"0x{hr & 0xffffffff:08X}"}
            report["reads"][name] = detail
            print(name, detail, flush=True)
            if hr is None:
                break
except Exception as exc:
    report["connection_error"] = str(exc)
    print(type(exc).__name__, str(exc), flush=True)
finally:
    try:
        client.disconnect()
    except Exception as exc:
        report["cleanup_error"] = str(exc)
    output = Path(__file__).with_name("slave_mode_probe.json")
    output.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"Saved {output}", flush=True)
