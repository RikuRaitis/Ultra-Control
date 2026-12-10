"""RC7 framing adaptations for the pinned DENSO source (see PHASE1.md)."""

from pathlib import Path
import socket
import sys
import time

# Upstream uses sibling imports and has no pip packaging in this checkout.
CLIENT_DIR = Path(__file__).resolve().parents[2] / "vendor/orin_bcap/Python/bCAPClient"
sys.path.insert(0, str(CLIENT_DIR))
from bcapclient import BCAPClient

class RC7Client(BCAPClient):
    """Small, documented adaptations to the pinned DENSO transport."""

    timed_out = False  # Set by a request that timed out: the stream may be out of step.

    def service_start(self):
        # RC7 b-CAP Guide p.32: function 1 has NO arguments. Upstream sends
        # one option string, even when its public method is called with none.
        self._send_and_recv(1, [])

    def _send_and_recv(self, funcid, args):
        # Bound a whole request, including mismatched/S_EXECUTING responses.
        # This object is used exclusively by the one communication worker.
        self._deadline = time.monotonic() + self._timeout
        self._sock.settimeout(self._timeout)
        serial = self._serial
        try:
            return super()._send_and_recv(funcid, args)
        except Exception as exc:
            if isinstance(exc, (TimeoutError, socket.timeout)):
                self.timed_out = True
            # Upstream advances the serial only after receiving a reply. A
            # timed-out Move may still reply later: never let that old reply
            # be mistaken for acknowledgement of a subsequent Stop/cleanup.
            if self._serial == serial:
                self._serial = 1 if serial >= 0xffff else serial + 1
            raise
        finally:
            self._deadline = None

    def _recv_with_select(self, len_recv):
        # Upstream loops forever on EOF and requests the original length on
        # every partial receive. Preserve framing and bound each exact read.
        deadline = getattr(self, "_deadline", None) or time.monotonic() + self._timeout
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

