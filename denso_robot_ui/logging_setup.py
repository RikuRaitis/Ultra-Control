"""Application logging: a size-limited rotating file plus the console."""
import logging
from logging.handlers import RotatingFileHandler
import os
from pathlib import Path
import sys
import threading

LOG_DIR = Path(__file__).resolve().parent / "logs"
# Tests set ULTRA_CONTROL_LOG_FILE (denso_robot_ui/tests/__init__.py) so that their
# windows, mock robots and subprocesses never write into the application's log.
LOG_FILE = Path(os.environ.get("ULTRA_CONTROL_LOG_FILE") or LOG_DIR / "app.log")
# Total disk use stays at or below 10 MB: app.log (5 MB) + one backup app.log.1 (5 MB).
MAX_TOTAL_BYTES = 10 * 1024 * 1024
BACKUP_COUNT = 1
MAX_FILE_BYTES = MAX_TOTAL_BYTES // (BACKUP_COUNT + 1)
FORMAT = "%(asctime)s %(levelname)-7s %(threadName)s %(name)s: %(message)s"

_installed_handler = None


def setup_logging(log_file=LOG_FILE, level=logging.INFO):
    """Configure the root logger once; safe to call again (replaces the file handler)."""
    global _installed_handler
    log_file = Path(log_file)
    log_file.parent.mkdir(parents=True, exist_ok=True)
    _remove_extra_backups(log_file)
    root = logging.getLogger()
    root.setLevel(level)
    if _installed_handler is not None:
        root.removeHandler(_installed_handler)
        _installed_handler.close()
    file_handler = RotatingFileHandler(
        log_file, maxBytes=MAX_FILE_BYTES, backupCount=BACKUP_COUNT, encoding="utf-8")
    file_handler.setFormatter(logging.Formatter(FORMAT))
    root.addHandler(file_handler)
    _installed_handler = file_handler
    if not any(isinstance(h, logging.StreamHandler) and not isinstance(h, logging.FileHandler)
               for h in root.handlers):
        console = logging.StreamHandler()
        console.setFormatter(logging.Formatter(FORMAT))
        root.addHandler(console)
    _install_exception_hooks()
    _install_qt_message_handler()
    return log_file


def _remove_extra_backups(log_file):
    """Delete backups beyond BACKUP_COUNT (e.g. app.log.2-3 from older settings)."""
    for path in log_file.parent.glob(log_file.name + ".*"):
        suffix = path.name[len(log_file.name) + 1:]
        if suffix.isdigit() and int(suffix) > BACKUP_COUNT:
            try:
                path.unlink()
            except OSError:
                pass


def _install_exception_hooks():
    """Write uncaught exceptions (main and worker threads) to the log file."""
    def log_exception(exc_type, exc, traceback):
        if issubclass(exc_type, KeyboardInterrupt):
            sys.__excepthook__(exc_type, exc, traceback)
            return
        logging.getLogger("uncaught").critical("Uncaught exception", exc_info=(exc_type, exc, traceback))

    sys.excepthook = log_exception
    threading.excepthook = lambda args: log_exception(args.exc_type, args.exc_value, args.exc_traceback)


def _install_qt_message_handler():
    """Route Qt warnings (OpenGL, threads, layouts) into the same log."""
    try:
        from PySide6.QtCore import QtMsgType, qInstallMessageHandler
    except ImportError:
        return
    levels = {QtMsgType.QtDebugMsg: logging.DEBUG, QtMsgType.QtInfoMsg: logging.INFO,
              QtMsgType.QtWarningMsg: logging.WARNING, QtMsgType.QtCriticalMsg: logging.ERROR,
              QtMsgType.QtFatalMsg: logging.CRITICAL}
    qt_log = logging.getLogger("qt")
    qInstallMessageHandler(lambda kind, context, text: qt_log.log(levels.get(kind, logging.INFO), text))
