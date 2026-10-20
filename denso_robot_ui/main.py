"""Run with python -m denso_robot_ui.main, or python denso_robot_ui/main.py."""
import argparse
import logging
from logging.handlers import RotatingFileHandler
from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from PySide6.QtWidgets import QApplication
from denso_robot_ui import config
from denso_robot_ui.ui.ultra_window import UltraWindow


def main():
    parser = argparse.ArgumentParser(description="DENSO RC7M joint-control engineering GUI")
    parser.add_argument("--mock", action="store_true", help="Simulated feedback; no network")
    args = parser.parse_args()
    log_path = Path(__file__).resolve().parent / "logs"
    log_path.mkdir(exist_ok=True)
    logging.basicConfig(
        level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s",
        handlers=[logging.StreamHandler(), RotatingFileHandler(log_path / "app.log", maxBytes=1_000_000, backupCount=3, encoding="utf-8")],
    )
    mock = args.mock or config.USE_MOCK_ROBOT
    if mock:
        from denso_robot_ui.robot.mock_client import MockRobotClient
        client = MockRobotClient()
    else:
        from denso_robot_ui.robot.denso_client import DensoRobotClient
        client = DensoRobotClient()
    logging.info("Startup: %s; Python %s", "MOCK" if mock else "LIVE", sys.executable)
    app = QApplication(sys.argv[:1])
    app.setStyle("Fusion")
    window = UltraWindow(client, mock=mock)
    window.show()
    try:
        return app.exec()
    finally:
        window.save_settings()


if __name__ == "__main__":
    raise SystemExit(main())
