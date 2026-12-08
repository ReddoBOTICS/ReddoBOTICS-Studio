"""Conversiones de unidades entre el SI interno y lo que lee una persona.

Unidades internas: **metros, radianes, segundos**. La GUI muestra **milímetros y grados**
(`SAFE-08`, `.clinerules/01-project-principles.md` §6). El redondeo ocurre **solo** en la
presentación: convertir nunca redondea, así un valor puede atravesar toda la pila sin
acumular error.

Requisitos: `SAFE-05` (validar en unidades internas con tolerancias explícitas) y `SAFE-08`.
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np

__all__ = [
    "DEG_PER_RAD",
    "MM_PER_M",
    "RAD_PER_DEG",
    "deg",
    "format_deg",
    "format_mm",
    "m",
    "mm",
    "rad",
    "require_finite",
]

RAD_PER_DEG = math.pi / 180.0
DEG_PER_RAD = 180.0 / math.pi
MM_PER_M = 1000.0


def _convert(value: Any, factor: float) -> Any:
    """Escalar → ``float``; secuencia → ``ndarray``. Nunca redondea."""
    if isinstance(value, (int, float)):
        return float(value) * factor
    return np.asarray(value, dtype=float) * factor


def deg(value: Any) -> Any:
    """Grados → radianes."""
    return _convert(value, RAD_PER_DEG)


def rad(value: Any) -> Any:
    """Radianes → grados."""
    return _convert(value, DEG_PER_RAD)


def mm(value: Any) -> Any:
    """Milímetros → metros."""
    return _convert(value, 1.0 / MM_PER_M)


def m(value: Any) -> Any:
    """Metros → milímetros."""
    return _convert(value, MM_PER_M)


def require_finite(value: Any, name: str) -> None:
    """Rechaza ``NaN`` e infinitos donde el contrato exige un número real.

    Un ``NaN`` que se cuela en un objetivo de movimiento no es un valor "raro": es un
    comando inválido que hay que rechazar antes de convertirlo en counts (`SAFE-05`).
    """
    array = np.asarray(value, dtype=float)
    if not np.all(np.isfinite(array)):
        raise ValueError(f"{name} must be finite, got {value!r}")


def format_deg(value_rad: float, places: int = 2) -> str:
    """Texto de presentación en grados (aquí sí se redondea)."""
    return f"{rad(value_rad):.{places}f}°"


def format_mm(value_m: float, places: int = 2) -> str:
    """Texto de presentación en milímetros (aquí sí se redondea)."""
    return f"{m(value_m):.{places}f} mm"
