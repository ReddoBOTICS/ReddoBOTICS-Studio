"""Lado **padre** del protocolo del sandbox: construir la petición y leer el resultado.

Módulo puro (sin Qt y sin robot): la aplicación lo usa para hablar con el proceso del sandbox, y las
pruebas pueden comprobar el protocolo sin arrancar una interfaz. El otro lado —el que ejecuta el
script— es `reddobotics_sandbox.runner`.

El contrato es una **línea JSON** en cada dirección: la petición por *stdin* y el resultado por
*stdout*. Nada del script se mezcla con el protocolo, porque lo que el script imprime viaja dentro del
resultado (``printed``).
"""

from __future__ import annotations

import json
import os
import sys
from dataclasses import dataclass, field
from pathlib import Path

from reddobotics_transport import SANDBOX_ENV

__all__ = [
    "PACKAGES_DIR",
    "SandboxProtocolError",
    "SandboxResult",
    "build_request",
    "command",
    "environment",
    "result_from_json",
]

#: Directorio `packages/`: lo que el proceso hijo necesita en el PYTHONPATH para importar el proyecto.
PACKAGES_DIR = Path(__file__).resolve().parents[1]


class SandboxProtocolError(ValueError):
    """La salida del proceso del sandbox no es el JSON que dice el contrato."""


@dataclass(frozen=True)
class SandboxResult:
    """Lo que el sandbox devolvió: las llamadas grabadas, lo que se imprimió y si hubo error."""

    ok: bool
    calls: tuple[dict, ...] = ()
    printed: tuple[str, ...] = ()
    execution_requested: bool = False
    error: str | None = None
    line: int | None = None
    traceback: str = ""
    duration_s: float = 0.0
    serial_locked: bool = False
    raw: dict = field(default_factory=dict)

    @property
    def reason(self) -> str:
        """Motivo de una línea para el registro: con la línea del script si se sabe."""
        if not self.error:
            return ""
        if self.line:
            return f"línea {self.line}: {self.error}"
        return self.error


def build_request(
    script: str,
    waypoints=None,
    name: str = "",
    *,
    mode: str = "check",
    sim_inputs: dict[int, bool] | None = None,
    start_deg: tuple[float, ...] | list[float] | None = None,
) -> dict:
    """La petición del sandbox: el script, modo (``check``/``live``) y puntos guardados."""
    points = {}
    for point_name, degrees in dict(waypoints or {}).items():
        values = [float(value) for value in degrees]
        if len(values) == 6:
            points[str(point_name)] = values
    request: dict = {"script": str(script), "waypoints": points, "mode": str(mode or "check")}
    if name:
        request["name"] = str(name)
    if sim_inputs is not None:
        request["sim_inputs"] = {str(int(k)): bool(v) for k, v in sim_inputs.items()}
    if start_deg is not None:
        vals = [float(v) for v in start_deg]
        if len(vals) == 6:
            request["start_deg"] = vals
    return request


def command() -> list[str]:
    """Cómo se arranca el sandbox: en subproceso propio (también si corre congelado)."""
    if getattr(sys, "frozen", False):
        return [sys.executable, "--sandbox-worker"]
    return [sys.executable, "-m", "reddobotics_sandbox"]


def environment() -> dict:
    """Entorno del proceso hijo: el proyecto en el PYTHONPATH y el puerto serie **bloqueado**.

    El propio sandbox bloquea el puerto al arrancar; ponerlo también aquí es defensa en profundidad:
    si alguien ejecutara el runner de otra forma, el proceso seguiría sin poder hablar con el robot
    (`EDU-03`).
    """
    env = dict(os.environ)
    if not getattr(sys, "frozen", False):
        existing = env.get("PYTHONPATH", "")
        parts = [part for part in existing.split(os.pathsep) if part]
        if str(PACKAGES_DIR) not in parts:
            parts.insert(0, str(PACKAGES_DIR))
        env["PYTHONPATH"] = os.pathsep.join(parts)
    env[SANDBOX_ENV] = "1"
    return env


def result_from_json(text: str) -> SandboxResult:
    """Lee el resultado del sandbox. Un texto que no cumpla el contrato es un error explícito."""
    try:
        payload = json.loads(text)
    except (json.JSONDecodeError, TypeError) as exc:
        raise SandboxProtocolError(f"el sandbox no devolvió JSON: {exc}") from exc
    if not isinstance(payload, dict) or "ok" not in payload:
        raise SandboxProtocolError("el sandbox devolvió un JSON sin el campo «ok»")
    calls = payload.get("calls") or []
    if not isinstance(calls, list):
        raise SandboxProtocolError("«calls» no es una lista")
    return SandboxResult(
        ok=bool(payload.get("ok")),
        calls=tuple(dict(call) for call in calls if isinstance(call, dict)),
        printed=tuple(str(line) for line in (payload.get("printed") or [])),
        execution_requested=bool(payload.get("execution_requested")),
        error=None if payload.get("error") is None else str(payload["error"]),
        line=None if payload.get("line") is None else int(payload["line"]),
        traceback=str(payload.get("traceback") or ""),
        duration_s=float(payload.get("duration_s") or 0.0),
        serial_locked=bool(payload.get("serial_locked")),
        raw=payload,
    )
