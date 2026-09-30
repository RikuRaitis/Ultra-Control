"""Activate/read/exit Slave Mode without sending any movement targets.

Requires operator confirmation of Machine Lock on the pendant. Motors must
be OFF. RobSlave may be started and is left running after this test.
"""
import argparse
import json
import sys
from ctypes import c_short
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from denso_robot_ui import config
from denso_robot_ui.robot.denso_client import DensoRobotClient


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--machine-lock-confirmed", action="store_true")
    args = parser.parse_args()
    if not args.machine_lock_confirmed:
        parser.error("Confirm Machine Lock ON on the pendant before running")
    client = DensoRobotClient()
    report = {"time": datetime.now().astimezone().isoformat(), "events": []}
    attempted = False
    success = False

    def record(name, value):
        report["events"].append({"name": name, "value": value})
        print(name, repr(value), flush=True)

    try:
        client.connect(config.CONTROLLER_IP, config.CONTROLLER_PORT)
        mode = client._controller_value("@MODE")
        servo = client._robot_value("@SERVO_ON")
        current = client._client.robot_execute(client._robot, "slvGetMode", "")
        record("preflight", {"mode": mode, "servo": servo, "slave_mode": current})
        if mode != 4 or servo != 0 or current != 0:
            raise RuntimeError("Require External Auto, motors OFF, and normal mode before testing")
        record("RobSlave", client.start_robs_slave())
        attempted = True
        client._client.robot_execute(client._robot, "slvChangeMode", c_short(0x102))
        active = client._client.robot_execute(client._robot, "slvGetMode", "")
        record("activated_mode", active)
        success = active == 0x102
    except Exception as exc:
        hr = getattr(exc, "hresult", None)
        record("error", {"message": str(exc), "hresult": None if hr is None else f"0x{hr & 0xffffffff:08X}"})
    finally:
        if attempted:
            try:
                client._client.robot_execute(client._robot, "slvChangeMode", c_short(0))
                restored = client._client.robot_execute(client._robot, "slvGetMode", "")
                record("restored_mode", restored)
                success = success and restored == 0
            except Exception as exc:
                success = False
                record("RESTORE NOT CONFIRMED - CHECK PENDANT", str(exc))
        try:
            client.disconnect()
        except Exception as exc:
            record("cleanup_error", str(exc))
        report["success"] = success
        Path(__file__).with_name("slave_activation_result.json").write_text(
            json.dumps(report, indent=2), encoding="utf-8")
    return 0 if success else 1


if __name__ == "__main__":
    raise SystemExit(main())
