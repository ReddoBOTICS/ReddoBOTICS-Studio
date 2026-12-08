"""Origen del dato que muestra el gemelo (`GUI-11`).

Vive en su propio módulo, sin Qt, para que la política de la interfaz y las pruebas puedan hablar de
"dato real / simulado / anticuado / no disponible" sin abrir una ventana. El gemelo (`twin.py`) lo
re-exporta para no romper a quien ya lo importaba desde ahí.
"""

from __future__ import annotations

from enum import Enum

__all__ = ["DataState", "STATE_TEXT", "STATE_TOKEN"]


class DataState(Enum):
    """De dónde sale la pose que se está dibujando. La etiqueta lo dice **con palabras**."""

    REAL = "real"
    SIMULATED = "simulated"
    STALE = "stale"
    UNAVAILABLE = "unavailable"


# Texto obligatorio: el color nunca es el único indicador.
STATE_TEXT: dict[DataState, str] = {
    DataState.REAL: "POSICIÓN REAL · telemetría del robot",
    DataState.SIMULATED: "SIMULACIÓN (calculada en PC · no es el robot)",
    DataState.STALE: "DATOS DESACTUALIZADOS",
    DataState.UNAVAILABLE: "POSICIÓN NO DISPONIBLE",
}

# Rol de color (token), siempre como pista secundaria.
STATE_TOKEN: dict[DataState, str] = {
    DataState.REAL: "color-state-ok",
    DataState.SIMULATED: "color-brand-secondary",
    DataState.STALE: "color-state-attention",
    DataState.UNAVAILABLE: "color-text-muted",
}
