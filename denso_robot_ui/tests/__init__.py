"""Offline tests only. No test sends a command to a physical robot."""
import os
import tempfile
from pathlib import Path

# Keep test output out of the application's log (denso_robot_ui/logs/app.log): tests
# that start the app's main() or subprocesses log to a file in the temp folder instead.
os.environ.setdefault("ULTRA_CONTROL_LOG_FILE", str(Path(tempfile.gettempdir()) / "ultra_control_tests.log"))

# Tests start from the default pose, not the robot pose saved at the user's last shutdown.
from denso_robot_ui import config as _config  # noqa: E402
_config.LAST_ROBOT_JOINTS = None
_config.TOOL_DOWN_AXIS = 0  # No restriction, whatever the user last chose.
