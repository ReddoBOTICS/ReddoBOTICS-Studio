"""Resolución de rutas en desarrollo y en ejecutable portátil congelado (PyInstaller)."""

from __future__ import annotations

import sys
from pathlib import Path

__all__ = ["bundle_root", "is_frozen", "runtime_root"]


def is_frozen() -> bool:
    """True cuando la aplicación corre empaquetada (PyInstaller)."""
    return bool(getattr(sys, "frozen", False))


def runtime_root() -> Path:
    """Raíz de datos portables (junto al `.exe` cuando está congelado, o raíz del repo)."""
    if is_frozen():
        return Path(sys.executable).resolve().parent
    return Path(__file__).resolve().parents[2]


def bundle_root() -> Path:
    """Raíz de recursos empaquetados (`_MEIPASS` cuando está congelado, o raíz del repo)."""
    if is_frozen():
        meipass = getattr(sys, "_MEIPASS", None)
        if meipass:
            return Path(meipass).resolve()
        return Path(sys.executable).resolve().parent
    return Path(__file__).resolve().parents[2]
