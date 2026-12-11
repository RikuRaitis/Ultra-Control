"""Application settings loaded from the repository-root settings.json."""
import json
import os
from pathlib import Path
import tempfile

SETTINGS_PATH = Path(__file__).resolve().parents[1] / "settings.json"


def load_settings():
    """Load settings independently of the launcher's working directory."""
    with SETTINGS_PATH.open(encoding="utf-8") as source:
        values = json.load(source)
    if not isinstance(values, dict):
        raise ValueError(f"{SETTINGS_PATH} must contain a JSON object")
    for key, value in values.items():
        if key.isupper() and key != "SETTINGS_PATH":
            globals()[key] = value


def save_settings(remove=(), **changes):
    """Preserve other settings and replace the file atomically; `remove`: keys no longer used."""
    with SETTINGS_PATH.open(encoding="utf-8") as source:
        values = json.load(source)
    if not isinstance(values, dict):
        raise ValueError(f"{SETTINGS_PATH} must contain a JSON object")
    for key in remove:
        values.pop(key, None)
    values.update(changes)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(
                mode="w", encoding="utf-8", dir=SETTINGS_PATH.parent,
                prefix=".settings-", suffix=".tmp", delete=False) as target:
            temporary = Path(target.name)
            json.dump(values, target, indent=2, ensure_ascii=False, allow_nan=False)
            target.write("\n")
            target.flush()
            os.fsync(target.fileno())
        os.replace(temporary, SETTINGS_PATH)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


load_settings()
