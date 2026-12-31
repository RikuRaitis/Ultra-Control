"""Offline tests only. No test sends a command to a physical robot."""
import os
import tempfile
from pathlib import Path

# Keep test output out of the application's log (logs/app.log): tests
# that start the app's main() or subprocesses log to a file in the temp folder instead.
os.environ.setdefault("ULTRA_CONTROL_LOG_FILE", str(Path(tempfile.gettempdir()) / "ultra_control_tests.log"))

# Tests start from the default pose, not the robot pose saved at the user's last shutdown.
from denso_robot_ui import config as _config  # noqa: E402
_config.LAST_ROBOT_JOINTS = None
_config.TOOL_DOWN_AXIS = 0  # No restriction, whatever the user last chose.
_config.PLOTTER_PEN_AXIS = 0  # The test tool's pen points along Tool X; the user's last tool may differ.
_config.SURFACES = []  # Surface tab: none of the user's surfaces.
_config.SURFACE_SELECTED = None
_config.PLOTTER_SURFACE = None  # Plot on the Ground.
_config.ORIENTATION_REFERENCE = "down"
_config.CARTESIAN_SURFACE = None
_config.CARTESIAN_PERPENDICULAR = False
_config.COLLISION_GROUND_CHECK = True
_config.PLOTTER_PLACEMENT = {"x": 300.0, "y": 0.0}

# Tests use their own tool (a box, no 3D parts) in a temporary folder: the Tool tab saves every
# edit to the loaded tool's tool.json, and tests must not change the user's tools.
TEST_TOOL_TCP_MM = [76.9, 0.0, 23.0]


def make_test_tool(name="Test tool", tcp_mm=None, parts=(), folder=None):
    """A tool folder in the temp directory (TOOL_BOX_MM box); its path."""
    from denso_robot_ui.robot.tool import Tool, save_tool
    folder = Path(folder or tempfile.mkdtemp(prefix="ultra_control_tool_"))
    folder.mkdir(parents=True, exist_ok=True)
    save_tool(Tool(folder, name, list(tcp_mm or TEST_TOOL_TCP_MM), parts=list(parts)))
    return folder


_config.TOOL_PATH = str(make_test_tool())
# Tool tab edits stay in the window; tests that check saving turn it on with their own tool.
from denso_robot_ui.ui.tool_tab import ToolTab as _ToolTab  # noqa: E402
_ToolTab.AUTOSAVE = False
