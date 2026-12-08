"""Puntos guardados (posiciones con nombre) — módulo puro, sin Qt.

Un **punto** es una posición de las seis articulaciones con un nombre que pone el usuario
(«Punto1»). Se guarda en **grados**, que es la unidad de la interfaz
(`.clinerules/01-project-principles.md` §6), y se persiste en JSON dentro del proyecto
(`assets/waypoints.json`).

Por qué existe: el jogging sirve para colocar el brazo, pero sin poder guardar la posición no se
puede construir una secuencia. Los puntos son el puente entre «mover a mano» y «programar».

Vive en `reddobotics_core` —y no en la GUI— porque lo usan **los tres** caminos que programan el
robot: la interfaz, el editor por bloques y la biblioteca de Python (`reddobotics`). Es un módulo de
datos puro: no importa Qt, no abre el puerto serie y **no toca el robot**.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path

from .paths import runtime_root

__all__ = ["Waypoint", "WaypointError", "WaypointStore", "default_waypoints_path"]

DOF = 6
SCHEMA = "reddobotics.waypoints/1"


class WaypointError(ValueError):
    """Nombre inválido o punto mal formado."""


@dataclass(frozen=True)
class Waypoint:
    """Posición con nombre, en **grados** y en la convención del usuario (la que ve la GUI)."""

    name: str
    joint_deg: tuple[float, ...]
    created: str = ""

    def __post_init__(self) -> None:
        if not self.name.strip():
            raise WaypointError("el punto necesita un nombre")
        if len(self.joint_deg) != DOF:
            raise WaypointError(
                f"el punto necesita {DOF} valores de articulación, recibidos {len(self.joint_deg)}"
            )
        for value in self.joint_deg:
            if value != value or value in (float("inf"), float("-inf")):  # NaN o infinito
                raise WaypointError(f"valor de articulación no válido en {self.name!r}: {value}")

    def to_dict(self) -> dict:
        return {
            "name": self.name,
            "joint_deg": [round(float(value), 4) for value in self.joint_deg],
            "created": self.created,
        }

    @classmethod
    def from_dict(cls, payload: dict) -> "Waypoint":
        try:
            name = str(payload["name"])
            values = tuple(float(value) for value in payload["joint_deg"])
        except (KeyError, TypeError, ValueError) as exc:
            raise WaypointError(f"punto mal formado en el archivo: {payload!r}") from exc
        return cls(name=name, joint_deg=values, created=str(payload.get("created", "")))

    def summary(self) -> str:
        """Texto de una línea para la lista: nombre y ángulos redondeados."""
        angles = ", ".join(f"{value:+.1f}°" for value in self.joint_deg)
        return f"{self.name}: {angles}"


def default_waypoints_path() -> Path:
    """`assets/waypoints.json` (dentro del proyecto o junto al ejecutable portátil)."""
    return runtime_root() / "assets" / "waypoints.json"


class WaypointStore:
    """Colección de puntos con guardado en JSON.

    Reglas:

    * guardar con un nombre ya existente **actualiza** el punto (y lo dice en el mensaje de estado);
    * un archivo ilegible o corrupto **no** rompe la aplicación: se avisa y se empieza vacío, sin
      sobrescribir el archivo hasta que el usuario guarde algo.
    """

    def __init__(self, path: str | Path | None = None) -> None:
        self.path = Path(path) if path is not None else default_waypoints_path()
        self._items: dict[str, Waypoint] = {}
        self.last_error: str = ""

    # ------------------------------------------------------------------ lectura
    def __len__(self) -> int:
        return len(self._items)

    def names(self) -> tuple[str, ...]:
        return tuple(self._items)

    def waypoints(self) -> tuple[Waypoint, ...]:
        return tuple(self._items.values())

    def get(self, name: str) -> Waypoint | None:
        return self._items.get(name)

    # ------------------------------------------------------------------ escritura
    def add(self, name: str, joint_deg) -> Waypoint:
        """Añade o actualiza un punto y lo persiste. Devuelve el punto guardado."""
        waypoint = Waypoint(
            name=name.strip(),
            joint_deg=tuple(float(value) for value in joint_deg),
            created=datetime.now(timezone.utc).replace(microsecond=0).isoformat(),
        )
        self._items[waypoint.name] = waypoint
        self.save()
        return waypoint

    def remove(self, name: str) -> bool:
        if name not in self._items:
            return False
        del self._items[name]
        self.save()
        return True

    def clear(self) -> None:
        self._items.clear()
        self.save()

    # ------------------------------------------------------------------ archivo
    def save(self) -> Path:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "schema": SCHEMA,
            "waypoints": [waypoint.to_dict() for waypoint in self._items.values()],
        }
        self.path.write_text(
            json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8", newline=""
        )
        return self.path

    def load(self) -> None:
        """Lee el archivo si existe. Deja el motivo en ``last_error`` si no se puede leer."""
        self.last_error = ""
        if not self.path.is_file():
            return
        try:
            payload = json.loads(self.path.read_text(encoding="utf-8"))
            entries = payload.get("waypoints", [])
            self._items = {}
            for entry in entries:
                waypoint = Waypoint.from_dict(entry)
                self._items[waypoint.name] = waypoint
        except (json.JSONDecodeError, WaypointError, OSError, AttributeError) as exc:
            self._items = {}
            self.last_error = f"no se pudo leer {self.path.name}: {exc}"
