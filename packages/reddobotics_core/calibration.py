"""Calibración por eje: counts de servo ↔ convención de usuario, con validación y persistencia.

**Qué resuelve.** `D-10` decidió que el mapeo bruto↔articular es lineal por eje y se calibra con
`zero_offset` y `sign`. `CAL-02` exige validar, guardar y **verificar la lectura posterior**;
`CAL-03` exige que la calibración sea de cada robot y que una GUI nueva la lea sin repetirla.

**Modelo (una sola fórmula, en un solo sitio):**

    q_usuario = sign * (raw - zero_offset) / counts_per_rad
    raw       = zero_offset + sign * q_usuario * counts_per_rad

`counts_per_rad` es explícito y **por eje** porque la reducción servo↔eje no está medida: se
declara con `scale_ratified = False` hasta que el banco la ratifique. El formato de EEPROM
(`CALIBRATION_DATA`) **no** tiene campo de escala, así que la diferencia está registrada como punto
abierto (`D-53`) y no se disimula.

La validación de counts replica la del firmware (`jointIsValid`): `0 ≤ min < zero < max ≤ 4095` y
`sign ∈ {+1, -1}`. La PC no relaja lo que el firmware va a rechazar.

Requisitos: `CAL-02`, `CAL-03`, `D-10`, `SAFE-05`, `SAFE-14`.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, replace
from datetime import datetime, timezone
from pathlib import Path
from typing import Sequence

import numpy as np

from .product_config import RobotConfig

__all__ = [
    "CALIBRATION_SCHEMA",
    "COUNTS_PER_REV",
    "CalibrationError",
    "CalibrationSet",
    "JointCalibration",
    "counts_per_rad_from_rev",
]

CALIBRATION_SCHEMA = "reddobotics.calibration/1"
COUNTS_PER_REV = 4096  # rango bruto 0..4095, como valida el firmware
_MIN_COUNTS = 0
_MAX_COUNTS = 4095

# Un count vale 2π/4096 rad ≈ 0,088°. La comprobación cruzada contra los topes de producto tolera
# **medio** count, que es el error máximo de redondear un límite continuo a counts enteros; no
# tolera más, porque un rango calibrado realmente más ancho sí es un problema que hay que ver.
COUNT_RESOLUTION_RAD = 2.0 * np.pi / COUNTS_PER_REV
_LIMIT_TOLERANCE_RAD = 0.5 * COUNT_RESOLUTION_RAD


class CalibrationError(Exception):
    """La calibración es inválida, ilegible o no coincide con lo que se guardó."""


def counts_per_rad_from_rev(counts_per_rev: float = COUNTS_PER_REV) -> float:
    """Escala por defecto: ``counts_per_rev`` counts por vuelta completa del eje."""
    return float(counts_per_rev) / (2.0 * np.pi)


@dataclass(frozen=True)
class JointCalibration:
    """Calibración de un eje. ``counts_per_rad`` es explícito y puede estar sin ratificar.

    ``servo_id`` es el identificador del servo de ese eje en el bus FE-URT-1. ``0`` significa
    **sin provisionar**: el firmware no puede leer la posición de ese eje (`R-17`). Sin ID no hay
    lectura en vivo, y por tanto tampoco calibración posible.
    """

    name: str
    min_counts: int
    max_counts: int
    zero_offset: int
    sign: int
    counts_per_rad: float = counts_per_rad_from_rev()
    scale_ratified: bool = False
    servo_id: int = 0

    def __post_init__(self) -> None:
        if self.sign not in (1, -1):
            raise CalibrationError(f"{self.name}: sign must be +1 or -1, got {self.sign}")
        if not np.isfinite(self.counts_per_rad) or self.counts_per_rad <= 0.0:
            raise CalibrationError(
                f"{self.name}: counts_per_rad must be a positive finite number, "
                f"got {self.counts_per_rad}"
            )
        if not 0 <= int(self.servo_id) <= 253:
            raise CalibrationError(
                f"{self.name}: servo_id debe estar en 0..253 (0 = sin provisionar), "
                f"llegó {self.servo_id}"
            )

    @property
    def counts_per_rev(self) -> int:
        """Counts por vuelta del eje, redondeados al entero que viaja en el protocolo.

        ``0`` cuando la escala **no** está ratificada: es el valor que el robot guarda para decir
        «nadie ha medido esto» (`CAL-04`).
        """
        if not self.scale_ratified:
            return 0
        return int(round(self.counts_per_rad * 2.0 * np.pi))

    @classmethod
    def from_counts_per_rev(cls, counts_per_rev: int, **kwargs) -> "JointCalibration":
        """Construye el eje desde lo que dice el robot: ``0`` ⇒ escala sin ratificar."""
        value = int(counts_per_rev)
        if value <= 0:
            return cls(counts_per_rad=counts_per_rad_from_rev(), scale_ratified=False, **kwargs)
        return cls(
            counts_per_rad=float(value) / (2.0 * np.pi), scale_ratified=True, **kwargs
        )

    @property
    def valid_counts(self) -> bool:
        """Misma regla que el firmware: no se acepta en PC lo que el robot rechazaría."""
        return (
            _MIN_COUNTS <= self.min_counts < self.zero_offset < self.max_counts <= _MAX_COUNTS
        )

    @property
    def violations(self) -> list[str]:
        problems: list[str] = []
        if self.min_counts < _MIN_COUNTS or self.max_counts > _MAX_COUNTS:
            problems.append(
                f"{self.name}: counts out of 0..{_MAX_COUNTS} "
                f"({self.min_counts}..{self.max_counts})"
            )
        if not self.min_counts < self.zero_offset:
            problems.append(f"{self.name}: zero_offset {self.zero_offset} is not above min")
        if not self.zero_offset < self.max_counts:
            problems.append(f"{self.name}: zero_offset {self.zero_offset} is not below max")
        return problems

    # ------------------------------------------------------------- conversiones
    def raw_to_user(self, raw_counts: float) -> float:
        """Counts brutos → ángulo de usuario (rad). No redondea."""
        return self.sign * (float(raw_counts) - self.zero_offset) / self.counts_per_rad

    def user_to_raw(self, q_user: float) -> float:
        """Ángulo de usuario (rad) → counts brutos (float; redondear es decisión de quien envía)."""
        return self.zero_offset + self.sign * float(q_user) * self.counts_per_rad

    def user_limits_rad(self) -> tuple[float, float]:
        """Rango de usuario que implican los counts calibrados."""
        first = self.raw_to_user(self.min_counts)
        second = self.raw_to_user(self.max_counts)
        return (min(first, second), max(first, second))


@dataclass(frozen=True)
class CalibrationSet:
    """Calibración de los seis ejes de **un** robot (`CAL-03`: no es portable entre robots).

    El núcleo no habla protocolo a propósito: la conversión a/desde `CALIBRATION_DATA` vive en la
    capa de transporte (`reddobotics_transport.executor`), que ya depende del protocolo.
    """

    joints: tuple[JointCalibration, ...]
    calibrated: bool = False
    robot: str = "HRV2"
    serial: str | None = None
    saved_at: str | None = None

    @property
    def dof(self) -> int:
        return len(self.joints)

    def joint(self, name_or_index: str | int) -> JointCalibration:
        for item in self.joints:
            if item.name == name_or_index or item.name == f"joint_{name_or_index}":
                return item
        if isinstance(name_or_index, int) and 0 <= name_or_index < len(self.joints):
            return self.joints[name_or_index]
        raise KeyError(f"joint {name_or_index!r} is not calibrated")

    def violations(self, config: RobotConfig | None = None) -> list[str]:
        """Problemas que impiden considerar la calibración **válida**.

        Con ``config`` se añade la comprobación cruzada importante: el rango útil que implican
        los counts **no puede exceder** los topes de `SAFE-01`. Si la calibración los excede, se
        informa; nunca se recorta en silencio (`CAL-02`, `SAFE-05`).
        """
        problems: list[str] = []
        if not self.calibrated:
            problems.append("calibration flag is not set: the robot has not been calibrated")
        for item in self.joints:
            problems.extend(item.violations)
        if config is not None:
            if self.dof != config.dof:
                problems.append(
                    f"calibration has {self.dof} joints but the configuration has {config.dof}"
                )
            else:
                for spec, item in zip(config.joints, self.joints):
                    if spec.name != item.name:
                        problems.append(
                            f"joint order mismatch: configuration {spec.name} vs calibration "
                            f"{item.name}"
                        )
                        continue
                    low, high = item.user_limits_rad()
                    if (
                        low < spec.lower_rad - _LIMIT_TOLERANCE_RAD
                        or high > spec.upper_rad + _LIMIT_TOLERANCE_RAD
                    ):
                        problems.append(
                            f"{item.name}: calibrated useful range "
                            f"{np.degrees(low):.2f}..{np.degrees(high):.2f} deg exceeds the "
                            f"product limits {np.degrees(spec.lower_rad):.2f}.."
                            f"{np.degrees(spec.upper_rad):.2f} deg"
                        )
        return problems

    def is_valid(self, config: RobotConfig | None = None) -> bool:
        return not self.violations(config)

    # ------------------------------------------------------------- conversiones
    def raw_to_user(self, raw_counts: Sequence[float]) -> np.ndarray:
        values = np.asarray(raw_counts, dtype=float).reshape(-1)
        if values.size != self.dof:
            raise CalibrationError(f"expected {self.dof} raw values, got {values.size}")
        return np.array([item.raw_to_user(value) for item, value in zip(self.joints, values)])

    def user_to_raw(self, q_user: Sequence[float]) -> np.ndarray:
        values = np.asarray(q_user, dtype=float).reshape(-1)
        if values.size != self.dof:
            raise CalibrationError(f"expected {self.dof} joint values, got {values.size}")
        return np.array([item.user_to_raw(value) for item, value in zip(self.joints, values)])

    def user_to_counts(self, q_user: Sequence[float]) -> np.ndarray:
        """Counts **enteros** listos para el protocolo, con rechazo si caen fuera del rango útil.

        Se redondea al count más cercano (la resolución real del servo) y se comprueba contra
        `min_counts`/`max_counts`: enviar un objetivo fuera del rango calibrado es un comando
        inválido, no un detalle de redondeo.
        """
        raw = self.user_to_raw(q_user)
        counts = np.rint(raw).astype(int)
        for item, value, count in zip(self.joints, raw, counts):
            if not (item.min_counts <= count <= item.max_counts):
                raise CalibrationError(
                    f"{item.name}: target {count} counts is outside the calibrated range "
                    f"{item.min_counts}..{item.max_counts}"
                )
        return counts

    def counts_to_user(self, counts: Sequence[int]) -> np.ndarray:
        return self.raw_to_user(np.asarray(counts, dtype=float))

    # ------------------------------------------------------------ persistencia
    def to_dict(self) -> dict:
        """Representación estable en JSON (mismos campos y orden siempre)."""
        return {
            "schema": CALIBRATION_SCHEMA,
            "robot": self.robot,
            "serial": self.serial,
            "calibrated": bool(self.calibrated),
            "saved_at": self.saved_at,
            "counts_per_rev": COUNTS_PER_REV,
            "joints": [
                {
                    "name": item.name,
                    "min_counts": int(item.min_counts),
                    "max_counts": int(item.max_counts),
                    "zero_offset": int(item.zero_offset),
                    "sign": int(item.sign),
                    "counts_per_rad": float(item.counts_per_rad),
                    "scale_ratified": bool(item.scale_ratified),
                    # Identificador del servo en el bus: sin él el robot no puede leer la posición
                    # de ese eje (`R-17`). Va también en la copia local, para poder reconstruirla.
                    "servo_id": int(item.servo_id),
                }
                for item in self.joints
            ],
        }

    @staticmethod
    def _digest(payload: dict) -> str:
        canonical = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode("utf-8")
        return hashlib.sha256(canonical).hexdigest()

    def save_json(self, path: str | Path) -> Path:
        """Escribe la calibración con su huella SHA-256. Devuelve la ruta escrita.

        ``saved_at`` se rellena al guardar (UTC) si no venía puesto: la calibración es un dato de
        cada robot y saber cuándo se tomó forma parte del registro (`CAL-02`).
        """
        target = Path(path)
        payload = self.to_dict()
        payload["saved_at"] = payload["saved_at"] or datetime.now(timezone.utc).isoformat()
        payload["sha256"] = self._digest({key: value for key, value in payload.items()})
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")
        return target

    @classmethod
    def from_dict(cls, payload: dict) -> "CalibrationSet":
        if payload.get("schema") != CALIBRATION_SCHEMA:
            raise CalibrationError(
                f"unsupported calibration schema {payload.get('schema')!r}; "
                f"expected {CALIBRATION_SCHEMA!r}"
            )
        try:
            joints = tuple(
                JointCalibration(
                    name=str(item["name"]),
                    min_counts=int(item["min_counts"]),
                    max_counts=int(item["max_counts"]),
                    zero_offset=int(item["zero_offset"]),
                    sign=int(item["sign"]),
                    counts_per_rad=float(item.get("counts_per_rad", counts_per_rad_from_rev())),
                    scale_ratified=bool(item.get("scale_ratified", False)),
                    servo_id=int(item.get("servo_id", 0)),
                )
                for item in payload["joints"]
            )
        except (KeyError, TypeError, ValueError) as exc:
            raise CalibrationError(f"malformed calibration payload: {exc}") from exc
        return cls(
            joints=joints,
            calibrated=bool(payload.get("calibrated", False)),
            robot=str(payload.get("robot", "HRV2")),
            serial=payload.get("serial"),
            saved_at=payload.get("saved_at"),
        )

    @classmethod
    def load_json(cls, path: str | Path) -> "CalibrationSet":
        """Lee y **verifica** la huella antes de devolver nada (`CAL-02`).

        Una calibración manipulada o truncada se rechaza con error explícito en vez de usarse:
        mover el robot con counts mal calibrados es un riesgo de seguridad, no una molestia.
        """
        source = Path(path)
        if not source.exists():
            raise CalibrationError(f"calibration file not found: {source}")
        try:
            payload = json.loads(source.read_text(encoding="utf-8"))
        except json.JSONDecodeError as exc:
            raise CalibrationError(f"{source} is not valid JSON: {exc}") from exc
        stored = payload.pop("sha256", None)
        if stored is None:
            raise CalibrationError(f"{source} has no integrity hash; refusing to use it")
        if cls._digest(payload) != stored:
            raise CalibrationError(
                f"{source} failed its integrity check: the file changed after it was saved"
            )
        return cls.from_dict(payload)

    @staticmethod
    def verify_json(path: str | Path) -> bool:
        """``True`` solo si el archivo se lee y su huella cuadra. No lanza: informa."""
        try:
            CalibrationSet.load_json(path)
        except CalibrationError:
            return False
        return True

    def with_scale_ratified(self, ratified: bool) -> "CalibrationSet":
        """Copia marcando si la reducción servo↔eje está ratificada por medición (`D-53`)."""
        return replace(
            self, joints=tuple(replace(item, scale_ratified=ratified) for item in self.joints)
        )

    def with_direction(self, config: RobotConfig) -> "CalibrationSet":
        """Copia con el **sentido de giro de producto** aplicado (`D-92`).

        La calibración dice cómo está montado cada eje en el robot (signo declarado, y por eso vive en
        la EEPROM); el producto declara si ese montaje hay que invertirlo —un eje que se ha vuelto a
        montar al revés—. La relación que el movimiento necesita es el **producto de las dos**, y se
        compone aquí, en un solo punto, en lugar de repartir signos por el código (`D-03`).

        Los topes no cambian: `min_counts`/`max_counts`/`zero_offset`/`counts_per_rad` se copian tal
        cual, así que el rango útil en la convención de usuario sigue siendo el mismo y lo único que se
        invierte es el sentido. La calibración del robot **no se toca**: lo que se escribe en la
        EEPROM o en la copia local sigue siendo el montaje declarado, sin componer.
        """
        if len(self.joints) != config.dof:
            raise CalibrationError(
                f"calibration has {len(self.joints)} joints but the configuration has {config.dof}"
            )
        joints = []
        for spec, item in zip(config.joints, self.joints):
            if spec.name != item.name:
                raise CalibrationError(
                    f"joint order mismatch: configuration {spec.name} vs calibration {item.name}"
                )
            joints.append(replace(item, sign=int(item.sign) * int(spec.direction)))
        return replace(self, joints=tuple(joints))
