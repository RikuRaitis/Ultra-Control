"""Run with python -m denso_robot_ui.main, or python denso_robot_ui/main.py."""
import argparse
import logging
from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from PySide6.QtCore import QCoreApplication, QLocale, Qt, QTranslator
from PySide6.QtWidgets import QApplication
from denso_robot_ui import config
from denso_robot_ui.logging_setup import setup_logging
from denso_robot_ui.ui.ultra_window import UltraWindow


def main():
    parser = argparse.ArgumentParser(description="DENSO RC7M joint-control engineering GUI")
    parser.add_argument("--mock", action="store_true", help="Simulated feedback; no network")
    args = parser.parse_args()
    log_file = setup_logging()
    mock = args.mock or config.USE_MOCK_ROBOT
    if mock:
        from denso_robot_ui.robot.mock_client import MockRobotClient
        client = MockRobotClient()
    else:
        from denso_robot_ui.robot.denso_client import DensoRobotClient
        client = DensoRobotClient()
    logging.info("Startup: %s; Python %s; settings %s; log %s",
                 "MOCK" if mock else "LIVE", sys.executable, config.SETTINGS_PATH, log_file)
    # The 3D views share OpenGL resources: pyqtgraph compiles its shaders once, and a second
    # view (the plot top view) cannot use them unless the contexts are shared.
    QCoreApplication.setAttribute(Qt.AA_ShareOpenGLContexts)
    app = QApplication(sys.argv[:1])
    app.setStyle("Fusion")
    # UI translation, if one is compiled for the system language (translations/ultra_control_<lang>.qm,
    # made from the .ts file with pyside6-lrelease). English is the source text.
    translator = QTranslator(app)
    if translator.load(QLocale.system(), "ultra_control", "_", str(Path(__file__).resolve().parent / "translations")):
        app.installTranslator(translator)
        logging.info("UI translation loaded: %s", translator.filePath())
    window = UltraWindow(client, mock=mock)
    window.show()
    code = None
    try:
        code = app.exec()
        return code
    finally:
        try:
            window.save_settings()
            logging.info("Settings saved to %s", config.SETTINGS_PATH)
        except Exception:
            logging.exception("Saving settings failed")
            raise
        logging.info("Shutdown (exit code %s)", code)


if __name__ == "__main__":
    raise SystemExit(main())
