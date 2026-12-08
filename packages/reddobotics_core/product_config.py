"""Configuración de producto del robot: límites, velocidades, convención de signos y masas.

**Por qué existe.** `D-04` decidió que los límites de velocidad/par y los topes de software viven
en **configuración**, no en el URDF (que solo aporta geometría). `D-03`/`D-47` decidieron que la
convención de signos es una **tabla única** aplicada en un solo punto del motor de movimiento. Este
módulo es esa configuración y ese punto: nada de signos "a mano" repartidos por el código.

**Dos convenciones, dos conversiones, cada una en un solo sitio:**

* **modelo/CAD** (la que usan el URDF, la FK y la IK),
* **usuario/producto** (la que muestra la GUI y donde están los límites de `SAFE-01`),

unidas por `joint_sign` y `zero_offset_rad` (`D-03`). La tercera conversión —usuario ↔ counts de
servo— vive en `calibration.py`, porque depende de la calibración de cada robot (`CAL-03`).

**Lo que este módulo NO inventa:** los signos y ceros de los ejes que la calibración real aún no ha
ratificado se declaran como **identidad con el CAD** y se marcan `convention_ratified = False`
(`unratified_joints()` los lista). El único ratificado por medición es J3 (`D-47`).

Requisitos: `SAFE-01`, `SAFE-03`, `SAFE-04`, `SAFE-05`, `SAFE-08`, `D-03`, `D-04`, `D-11`, `D-47`.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Sequence

import numpy as np

from .units import deg

__all__ = [
    "HRV2_CONFIG",
    "JointSpec",
    "LinkMass",
    "MassProfile",
    "RobotConfig",
    "UnmeasuredDataError",
]


class UnmeasuredDataError(Exception):
    """Se pidió un dato dinámico (masa/inercia) que **no** se ha medido (`D-11`)."""


@dataclass(frozen=True)
class JointSpec:
    """Un eje: topes de producto, tope de velocidad y convención respecto al modelo.

    ``lower_rad``/``upper_rad`` están en la **convención de usuario** (la de `SAFE-01`).
    ``sign`` y ``zero_offset_rad`` convierten modelo → usuario:
    ``q_usuario = sign * q_modelo + zero_offset_rad``.

    ``direction`` es el **sentido de giro físico** declarado por el producto: ``-1`` invierte el
    sentido de giro de ese eje **sin tocar sus topes** y es la forma de corregir un eje que se ha
    vuelto a montar al revés (`D-92`). El motor de movimiento lo compone con el signo de la
    calibración del robot en un solo punto (`CalibrationSet.with_direction`), así que el signo
    efectivo es el **producto** de los dos.

    Aviso al recalibrar un eje declarado aquí: el signo declarado en el asistente se refiere al
    **montaje de referencia** (el que había antes del re-montaje). Si se vuelve a calibrar el eje
    declarando el signo ya invertido, hay que devolver `direction` a ``+1`` para no invertirlo dos
    veces. Queda registrado como `R-23`.
    """

    name: str
    index: int
    lower_rad: float
    upper_rad: float
    speed_cap_rad_s: float
    sign: int = 1
    zero_offset_rad: float = 0.0
    convention_ratified: bool = False
    direction: int = 1

    def __post_init__(self) -> None:
        if self.direction not in (1, -1):
            raise ValueError(f"{self.name}: direction must be +1 or -1, got {self.direction}")

    @property
    def range_deg(self) -> tuple[float, float]:
        return (float(np.degrees(self.lower_rad)), float(np.degrees(self.upper_rad)))

    @property
    def speed_cap_deg_s(self) -> float:
        return float(np.degrees(self.speed_cap_rad_s))

    def to_user(self, q_model: float) -> float:
        return self.sign * float(q_model) + self.zero_offset_rad

    def to_model(self, q_user: float) -> float:
        return (float(q_user) - self.zero_offset_rad) / self.sign

    def limits_model_rad(self) -> tuple[float, float]:
        """Topes de usuario traducidos a la convención del modelo (pueden quedar invertidos)."""
        first = self.to_model(self.lower_rad)
        second = self.to_model(self.upper_rad)
        return (min(first, second), max(first, second))


@dataclass(frozen=True)
class LinkMass:
    """Masa de un eslabón con su procedencia declarada (nunca un número "de relleno")."""

    link: str
    mass_kg: float | None
    source: str


@dataclass(frozen=True)
class MassProfile:
    """Masas e inercias del modelo. Sin medir ⇒ ``is_measured`` es ``False`` (`D-11`)."""

    links: tuple[LinkMass, ...]
    status: str  # "medida" | "aproximada" | "pendiente"

    @property
    def is_measured(self) -> bool:
        return self.status == "medida" and all(item.mass_kg is not None for item in self.links)

    def require_measured(self) -> None:
        """Se llama antes de cualquier cálculo dinámico (pares, gravedad, carga útil)."""
        if not self.is_measured:
            raise UnmeasuredDataError(
                "masses/inertias are not measured (D-11): dynamic calculations are refused "
                "instead of being computed from invented values"
            )


@dataclass(frozen=True)
class RobotConfig:
    """Configuración de producto: seis ejes, multiplicador global y masas."""

    name: str
    joints: tuple[JointSpec, ...]
    global_speed_pct: int = 100
    mass_profile: MassProfile | None = None
    tool_frame: str | None = None  # None ⇒ no hay TCP: `move_l` debe negarse (`D-42`)

    def __post_init__(self) -> None:
        if not 1 <= int(self.global_speed_pct) <= 100:
            raise ValueError(
                f"global_speed_pct must be 1..100 (a multiplier never removes a limit), "
                f"got {self.global_speed_pct}"
            )
        indexes = sorted(joint.index for joint in self.joints)
        if indexes != list(range(len(self.joints))):
            raise ValueError(f"joint indexes must be 0..{len(self.joints) - 1}, got {indexes}")

    # ------------------------------------------------------------------ consultas
    @property
    def dof(self) -> int:
        return len(self.joints)

    def joint(self, name_or_index: str | int) -> JointSpec:
        for spec in self.joints:
            if spec.name == name_or_index or spec.index == name_or_index:
                return spec
        raise KeyError(f"joint {name_or_index!r} is not part of {self.name}")

    def limits_user_rad(self) -> np.ndarray:
        """``(dof, 2)`` con los topes de `SAFE-01` en convención de usuario."""
        return np.array([[joint.lower_rad, joint.upper_rad] for joint in self.joints], dtype=float)

    def limits_model_rad(self) -> np.ndarray:
        """``(dof, 2)`` en convención del modelo (la que esperan la FK y la IK)."""
        return np.array([joint.limits_model_rad() for joint in self.joints], dtype=float)

    def speed_caps_rad_s(self) -> np.ndarray:
        return np.array([joint.speed_cap_rad_s for joint in self.joints], dtype=float)

    def effective_speed_caps_rad_s(self) -> np.ndarray:
        """Topes individuales escalados por el multiplicador global (`SAFE-04`).

        El multiplicador **solo reduce**: nunca eleva ni elimina el tope individual, así que el
        resultado siempre queda por debajo del tope de `SAFE-03`.
        """
        factor = self.global_speed_pct / 100.0
        return self.speed_caps_rad_s() * factor

    def unratified_joints(self) -> tuple[str, ...]:
        """Ejes cuya convención sigue siendo "identidad con el CAD" sin ratificar (`CAL-01`)."""
        return tuple(joint.name for joint in self.joints if not joint.convention_ratified)

    # ------------------------------------------------------------- conversiones
    def to_user(self, q_model: Sequence[float]) -> np.ndarray:
        """Convierte una configuración ``(dof,)`` o una ruta ``(n, dof)`` a convención de usuario.

        Aceptar la matriz completa evita el error clásico de aplanar una ruta y perder su forma,
        que es justo lo que ocurre al convertir muestras de MoveL.
        """
        return self._convert(q_model, to_user=True)

    def to_model(self, q_user: Sequence[float]) -> np.ndarray:
        """Convierte una configuración ``(dof,)`` o una ruta ``(n, dof)`` a convención del modelo."""
        return self._convert(q_user, to_user=False)

    def _convert(self, values_in: Sequence[float], *, to_user: bool) -> np.ndarray:
        values = np.asarray(values_in, dtype=float)
        single = values.ndim == 1
        matrix = np.atleast_2d(values)
        if matrix.shape[1] != self.dof:
            raise ValueError(
                f"expected {self.dof} joint values per row, got shape {values.shape}"
            )
        rows = []
        for row in matrix:
            if to_user:
                rows.append([joint.to_user(value) for joint, value in zip(self.joints, row)])
            else:
                rows.append([joint.to_model(value) for joint, value in zip(self.joints, row)])
        converted = np.array(rows, dtype=float)
        return converted[0] if single else converted

    # ---------------------------------------------------------------- variantes
    def with_speed(self, percent: int) -> "RobotConfig":
        """Copia con otro multiplicador global (la configuración es inmutable)."""
        return replace(self, global_speed_pct=int(percent))

    def with_tool(self, frame: str | None) -> "RobotConfig":
        """Copia con perfil de herramienta activo (necesario para `move_l`, `D-42`)."""
        return replace(self, tool_frame=frame)

    # -------------------------------------------------------------- validación
    def violations_user(self, q_user: Sequence[float], tolerance_rad: float = 1e-9) -> list[str]:
        """Topes excedidos, con el margen real. Lista vacía ⇒ la configuración es válida.

        La tolerancia es explícita (`SAFE-05`): "justo en el límite" es válido y "un poco fuera"
        no lo es; quien llama decide cuánto es "un poco" en lugar de comparar valores redondeados.
        """
        values = np.asarray(q_user, dtype=float).reshape(-1)
        if values.size != self.dof:
            raise ValueError(f"expected {self.dof} joint values, got {values.size}")
        problems: list[str] = []
        for joint, value in zip(self.joints, values):
            problems.extend(_joint_problems(joint, value, tolerance_rad))
        return problems

    def violations_joint(self, joint, value_rad: float, tolerance_rad: float = 1e-9) -> list[str]:
        """Topes de **un** eje, con el mismo criterio que `violations_user` (una sola comparación).

        Existe porque un movimiento parcial (`move_joint`) solo puede validar el eje que mueve: de los
        otros cinco no se sabe el valor, así que no se puede (ni se debe) inventarlo.
        """
        index = joint.index if isinstance(joint, JointSpec) else int(joint)
        if not 0 <= index < self.dof:
            raise ValueError(f"joint index out of range: {index}")
        return _joint_problems(self.joints[index], float(value_rad), tolerance_rad)


def _joint_problems(joint: JointSpec, value: float, tolerance_rad: float) -> list[str]:
    """Un eje frente a sus topes. Fuente única de la comparación de `SAFE-01`/`SAFE-05`.

    La tolerancia es explícita: «justo en el límite» es válido y «un poco fuera» no lo es, y quien
    llama decide cuánto es «un poco» en lugar de comparar valores ya redondeados.
    """
    if not np.isfinite(value):
        return [f"{joint.name}: value is not finite ({value!r})"]
    if value < joint.lower_rad - tolerance_rad:
        return [
            f"{joint.name}: {np.degrees(value):.3f} deg < lower limit "
            f"{np.degrees(joint.lower_rad):.3f} deg"
        ]
    if value > joint.upper_rad + tolerance_rad:
        return [
            f"{joint.name}: {np.degrees(value):.3f} deg > upper limit "
            f"{np.degrees(joint.upper_rad):.3f} deg"
        ]
    return []


def _hrv2() -> RobotConfig:
    """HRV2 tal y como lo fija el contexto maestro. Cada número cita su requisito."""
    # Topes físicos sin colisiones y topes software de velocidad: SAFE-01 y SAFE-03.
    # J3 se ratificó por medición el 2026-10-23 (D-47) y su signo respecto al CAD es -1,
    # porque el URDF preliminar declara el rango invertido (-120..+180).
    #
    # `direction` (D-92, 2026-10-31): J1 y J4 se volvieron a montar físicamente y ahora giran al
    # revés que antes, así que se declara `direction = -1` **solo para esos dos ejes**: los topes de
    # SAFE-01 no cambian y lo único que se invierte es el sentido de giro (`JointSpec.direction`).
    table = [
        # name,      lower deg, upper deg, cap deg/s, sign, direction, ratified
        ("joint_1", -150.0, 150.0, 120.0, 1, -1, False),
        ("joint_2", -65.0, 65.0, 120.0, 1, 1, False),
        ("joint_3", -180.0, 120.0, 120.0, -1, 1, True),
        ("joint_4", -160.0, 160.0, 120.0, 1, -1, False),
        ("joint_5", -90.0, 90.0, 240.0, 1, 1, False),
        ("joint_6", -180.0, 180.0, 240.0, 1, 1, False),  # rango finito de 360°, no continuo
    ]
    joints = tuple(
        JointSpec(
            name=name,
            index=index,
            lower_rad=float(deg(lower)),
            upper_rad=float(deg(upper)),
            speed_cap_rad_s=float(deg(cap)),
            sign=sign,
            zero_offset_rad=0.0,
            convention_ratified=ratified,
            direction=direction,
        )
        for index, (name, lower, upper, cap, sign, direction, ratified) in enumerate(table)
    )
    masses = MassProfile(
        links=tuple(
            LinkMass(link=link, mass_kg=None, source="sin medir (D-11, pendiente de banco)")
            for link in ("base_link", "link_1", "link_2", "link_3", "link_4", "link_5", "link_6")
        ),
        status="pendiente",
    )
    # Velocidad de operación **por defecto**: 30 % (≈36 °/s en J1–J4 y ≈72 °/s en J5–J6) en vez del
    # 100 %. Es el valor seguro de banco (`D-92`): con el movimiento ya continuo (`D-89`) los topes
    # absolutos de `SAFE-03` resultaban bruscos en los puntos alejados. El multiplicador solo reduce
    # (`SAFE-04`): el usuario puede subirlo hasta el 100 % desde la interfaz.
    return RobotConfig(name="HRV2", joints=joints, global_speed_pct=30, mass_profile=masses)


HRV2_CONFIG = _hrv2()
