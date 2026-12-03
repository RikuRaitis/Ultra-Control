"""Offline tests only. No test sends a command to a physical robot."""
import os
import tempfile
from pathlib import Path

# Keep test output out of the application's log (denso_robot_ui/logs/app.log): tests
# that start the app's main() or subprocesses log to a file in the temp folder instead.
os.environ.setdefault("ULTRA_CONTROL_LOG_FILE", str(Path(tempfile.gettempdir()) / "ultra_control_tests.log"))
