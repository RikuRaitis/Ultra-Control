"""Phase 1 only: read Robot0/@CURRENT_POSITION once, then disconnect."""

import logging
from pathlib import Path
import socket
import sys
import time

# Upstream uses sibling imports and has no pip packaging in this checkout.
CLIENT_DIR = Path(__file__).resolve().parents[1] / "vendor/orin_bcap/Python/bCAPClient"
sys.path.insert(0, str(CLIENT_DIR))
from bcapclient import BCAPClient

LOG = logging.getLogger(__name__)
HOST, PORT, TIMEOUT = "192.168.1.101", 5007, 3.0


class RC7Client(BCAPClient):
    """Small, documented adaptations to the pinned DENSO transport."""

    def service_start(self):
        # RC7 b-CAP Guide p.32: function 1 has NO arguments. Upstream sends
        # one option string, even when its public method is called with none.
        self._send_and_recv(1, [])

    def _recv_with_select(self, len_recv):
        # Upstream loops forever on EOF and requests the original length on
        # every partial receive. Preserve framing and bound each exact read.
        deadline = time.monotonic() + self._timeout
        data = bytearray()
        while len(data) < len_recv:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("b-CAP receive timed out")
            self._sock.settimeout(remaining)
            chunk = self._sock.recv(len_recv - len(data))
            if not chunk:
                raise ConnectionError("Controller closed the b-CAP socket")
            data.extend(chunk)
        self._sock.settimeout(self._timeout)
        return bytes(data)

    def close(self):
        # Upstream has only __del__, no public close/disconnect transport API.
        sock, self._sock = self._sock, None
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            finally:
                sock.close()


def main():
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s", stream=sys.stdout)
    client = None
    cleanup = []
    failed = False
    stage = "TCP connect"
    try:
        LOG.info("Python: %s", sys.executable)
        LOG.info("Connecting to %s:%s via TCP (timeout %.1f seconds)", HOST, PORT, TIMEOUT)
        client = RC7Client(HOST, PORT, TIMEOUT)
        client._sock.settimeout(TIMEOUT)
        stage = "Service_Start"
        client.service_start()
        cleanup.append(("Service_Stop", client.service_stop, ()))
        stage = "Controller_Connect"
        # RC7 b-CAP Guide pp.33-34 and installed RC7 C sample: all unused.
        controller = client.controller_connect("", "", "", "")
        cleanup.append(("Controller_Disconnect", client.controller_disconnect, (controller,)))
        LOG.info("Controller connected; handle=%r", controller)
        stage = "Controller_GetRobot"
        robot = client.controller_getrobot(controller, "Robot0", "")
        cleanup.append(("Robot_Release", client.robot_release, (robot,)))
        LOG.info("Robot0 acquired; handle=%r", robot)
        stage = "Robot_GetVariable(@CURRENT_POSITION)"
        variable = client.robot_getvariable(robot, "@CURRENT_POSITION", "")
        cleanup.append(("Variable_Release", client.variable_release, (variable,)))
        stage = "Variable_GetValue"
        value = client.variable_getvalue(variable)
        print(f"@CURRENT_POSITION ({type(value).__name__}) = {value!r}", flush=True)
        if isinstance(value, (list, tuple)):
            print(f"Returned values: {len(value)}", flush=True)
            for index, item in enumerate(value):
                print(f"  [{index}] = {item!r}", flush=True)
    except Exception as exc:
        failed = True
        hr = getattr(exc, "hresult", None)
        detail = f" HRESULT=0x{hr & 0xFFFFFFFF:08X}" if hr is not None else ""
        LOG.exception("Failed at %s%s", stage, detail)
    finally:
        # A release failure must not prevent the remaining cleanup attempts.
        for name, operation, args in reversed(cleanup):
            try:
                operation(*args)
                LOG.info("%s succeeded", name)
            except Exception:
                failed = True
                LOG.exception("%s failed", name)
        if client is not None:
            client.close()
            LOG.info("TCP socket closed")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
