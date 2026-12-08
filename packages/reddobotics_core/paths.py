"""Resolución de rutas en desarrollo y en ejecutable portátil congelado (PyInstaller)."""

from __future__ import annotations

import os
import sys
from pathlib import Path

__all__ = ["bundle_root", "is_frozen", "runtime_root"]


def is_frozen() -> bool:
    """True cuando la aplicación corre empaquetada (PyInstaller)."""
    return bool(getattr(sys, "frozen", False))


def _macos_app_bundle_parent(exe_dir: Path) -> Path | None:
    """Si `exe_dir` está dentro de `*.app/Contents/MacOS`, devuelve la carpeta padre del `.app`."""
    if (
        exe_dir.name == "MacOS"
        and exe_dir.parent.name == "Contents"
        and len(exe_dir.parents) >= 3
        and exe_dir.parents[1].name.endswith(".app")
    ):
        return exe_dir.parents[2]
    return None


def runtime_root() -> Path:
    """Raíz de datos portables (junto al ejecutable o `.app` cuando está congelado, o raíz del repo)."""
    if is_frozen():
        exe_dir = Path(sys.executable).resolve().parent
        if sys.platform == "darwin":
            app_parent = _macos_app_bundle_parent(exe_dir)
            if app_parent is not None:
                # Si se ejecuta desde AppTranslocation o una carpeta sin permisos (ej. /Applications),
                # guardar los datos portables en ~/Documents/ReddoBOTICS Studio.
                if "/AppTranslocation/" not in str(app_parent) and os.access(app_parent, os.W_OK):
                    return app_parent
                fallback = Path.home() / "Documents" / "ReddoBOTICS Studio"
                fallback.mkdir(parents=True, exist_ok=True)
                return fallback
        return exe_dir
    return Path(__file__).resolve().parents[2]


def bundle_root() -> Path:
    """Raíz de recursos empaquetados (`_MEIPASS` cuando está congelado, o raíz del repo)."""
    if is_frozen():
        meipass = getattr(sys, "_MEIPASS", None)
        if meipass:
            return Path(meipass).resolve()
        return Path(sys.executable).resolve().parent
    return Path(__file__).resolve().parents[2]
