from __future__ import annotations

import os
from pathlib import Path
import shutil
import tempfile
import urllib.request

SOURCE_PAGE = "https://github.com/bglima/VP6242_ROS"
RAW_BASE = "https://raw.githubusercontent.com/bglima/VP6242_ROS/master/vp6242_description"

FILES = {
    "vp6242.urdf": f"{RAW_BASE}/urdf/vp6242.urdf",
    "meshes/visual/base.dae": f"{RAW_BASE}/meshes/visual/base.dae",
    "meshes/visual/link1.dae": f"{RAW_BASE}/meshes/visual/link1.dae",
    "meshes/visual/link2.dae": f"{RAW_BASE}/meshes/visual/link2.dae",
    "meshes/visual/link3.dae": f"{RAW_BASE}/meshes/visual/link3.dae",
    "meshes/visual/link4.dae": f"{RAW_BASE}/meshes/visual/link4.dae",
    "meshes/visual/link5.dae": f"{RAW_BASE}/meshes/visual/link5.dae",
}


def model_dir() -> Path:
    return Path(__file__).resolve().parent / "model"


def model_complete(root: Path | None = None) -> bool:
    root = root or model_dir()
    return all((root / rel).is_file() and (root / rel).stat().st_size > 0 for rel in FILES)


def _download(url: str, dst: Path) -> None:
    dst.parent.mkdir(parents=True, exist_ok=True)
    request = urllib.request.Request(
        url,
        headers={"User-Agent": "VP6242-PC-Viewer/1.0 (+personal robotics visualization)"},
    )
    with urllib.request.urlopen(request, timeout=45) as response:
        with tempfile.NamedTemporaryFile(delete=False, dir=str(dst.parent), suffix=".part") as tmp:
            shutil.copyfileobj(response, tmp)
            temp_name = tmp.name
    os.replace(temp_name, dst)


def ensure_model(root: Path | None = None, progress=print) -> Path:
    root = root or model_dir()
    root.mkdir(parents=True, exist_ok=True)

    missing = [(rel, url) for rel, url in FILES.items() if not (root / rel).is_file()]
    if not missing:
        return root

    progress("VP-6242 model files are missing. Downloading them from the public GitHub repository...")
    for index, (rel, url) in enumerate(missing, start=1):
        progress(f"[{index}/{len(missing)}] {rel}")
        _download(url, root / rel)

    if not model_complete(root):
        raise RuntimeError("Model download finished, but one or more required files are still missing.")

    progress("VP-6242 model ready.")
    return root


if __name__ == "__main__":
    try:
        path = ensure_model()
        print(f"Model stored in: {path}")
        print(f"Source: {SOURCE_PAGE}")
    except Exception as exc:
        print(f"ERROR: {exc}")
        raise SystemExit(1)
