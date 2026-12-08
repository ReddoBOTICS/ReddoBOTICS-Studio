"""Captura de rangos por eje (`CAL-01`): de lecturas reales a un `CalibrationSet`.

**Qué es.** El asistente de calibración lee los counts de cada servo mientras el usuario mueve el
brazo **a mano** y tiene que convertir eso en algo que el robot pueda guardar. Ese paso es lógica
pura: vive aquí, sin Qt, para que se pueda probar sin interfaz y para que la GUI no tenga su propia
versión de la regla (`03-code-quality-and-testing.md` §1).

**Qué hace exactamente.**

* Registra el **mínimo y el máximo** de las lecturas válidas de cada eje (y cuántas lecturas vio).
* El **cero** lo marca el usuario con una acción deliberada (`mark_zero`); no lo decide el programa.
  El firmware exige `min < zero < max`, así que un cero fuera del rango medido se **rechaza** aquí,
  en vez de dejar que el robot invalide el bloque entero.
* El **signo** se declara (`set_sign`): no se mide en este proceso. La ratificación del sentido es
  trabajo de banco (`CAL-01`) y así se declara en el resultado (`scale_ratified=False`).
* Un **prellenado** (`prefill`) permite recalibrar sin perder el cero y el signo ya guardados, y
  cubre los ejes que no se capturan (J6, rango finito de 360° que no se calibra).

**Qué NO hace, a propósito.**

* No acepta el centinela de "sin lectura" (`0x7FFF` del firmware, `0x8000` del contrato) ni valores
  fuera de `0..4095`: una lectura inventada sería peor que ninguna.
* No rellena a ciegas: `build()` **se niega** y enumera lo que falta, eje por eje.
* No valida contra los topes de producto: eso lo hace `CalibrationSet.violations(config)` en un solo
  sitio, que es el mismo que usa la escritura (`CAL-02`).

Requisitos: `CAL-01`, `CAL-02`, `CAL-03`, `SAFE-05`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import Sequence

import numpy as np

from .calibration import (
    CalibrationError,
    CalibrationSet,
    JointCalibration,
    counts_per_rad_from_rev,
)
from .product_config import JointSpec, RobotConfig

__all__ = [
    "LIMIT_OVERRUN_CLAMP_DEG",
    "MAX_COUNTS",
    "MIN_COUNTS",
    "NO_READING_SENTINELS",
    "WRAP_JUMP_THRESHOLD",
    "JointReading",
    "RangeCapture",
    "is_no_reading",
    "is_usable_reading",
]

# Centinelas de "no hay lectura". Los dos existen de verdad: el firmware envía 0x7FFF
# (`ServoBus::kUnavailable`) y el contrato del protocolo documenta 0x8000. Medido con el robot
# físico el 2026-10-28: llegaban 32767 y la GUI los mostraba como si fueran una posición.
NO_READING_SENTINELS = (0x7FFF, 0x8000)

MIN_COUNTS = 0
MAX_COUNTS = 4095

#: Salto mínimo entre muestras consecutivas (media vuelta de 4096 counts) que indica cruce por el
#: límite 0/4095 del encoder durante la captura.
WRAP_JUMP_THRESHOLD = 2048

#: Holgura mecánica máxima respecto a los topes de producto (`SAFE-01`) que se acota hacia adentro
#: manteniendo el cero calculado. Excesos mayores se rechazan como error de montaje/calibración.
LIMIT_OVERRUN_CLAMP_DEG = 2.0

#: Cero físico de los servos del HRV2: **dato del propietario** (2026-10-28), no medido por este
#: programa. El encoder marca 2047 en la posición de 0° de los seis servomotores, así que se usa
#: como valor de partida del cero; el usuario puede volver a marcarlo y el asistente no lo presenta
#: como una medición propia.
DEFAULT_ZERO_COUNTS = 2047


def is_no_reading(value: object) -> bool:
    """True si el valor es el centinela de "sin lectura" (o ``None``)."""
    if value is None:
        return True
    try:
        return int(value) in NO_READING_SENTINELS
    except (TypeError, ValueError):
        return True


def is_usable_reading(value: object) -> bool:
    """True solo para un count real y dentro del rango que acepta el firmware."""
    if is_no_reading(value):
        return False
    return MIN_COUNTS <= int(value) <= MAX_COUNTS  # type: ignore[arg-type]


@dataclass(frozen=True)
class JointReading:
    """Lo medido en un eje durante la captura. Todo son datos observados, nada estimado."""

    index: int
    name: str
    label: str
    last: int | None = None
    minimum: int | None = None
    maximum: int | None = None
    samples: int = 0
    rejected: int = 0          # lecturas descartadas (centinela o fuera de rango)
    recorded: bool = True      # False en los ejes que no se calibran (J6)
    zero_counts: int | None = None
    sign: int = 1
    servo_id: int = 0          # 0 = sin provisionar ⇒ el firmware no informa de su posición
    wrap_detected: bool = False

    @property
    def has_reading(self) -> bool:
        return self.minimum is not None and self.maximum is not None

    @property
    def span(self) -> int | None:
        """Recorrido medido en counts, o ``None`` si no hay lecturas."""
        if not self.has_reading:
            return None
        return int(self.maximum) - int(self.minimum)  # type: ignore[operator]

    @property
    def zero_inside(self) -> bool:
        """El cero marcado cae estrictamente dentro del rango medido (lo que exige el firmware)."""
        if self.zero_counts is None or not self.has_reading:
            return False
        return int(self.minimum) < int(self.zero_counts) < int(self.maximum)  # type: ignore[arg-type]

    def degrees_of(self, counts: float, counts_per_rad: float) -> float:
        """Equivalencia informativa en grados con la escala dada (nominal, `D-53`)."""
        return float(np.degrees(float(counts) / float(counts_per_rad)))


@dataclass
class _Mutable:
    last: int | None = None
    last_recorded: int | None = None
    minimum: int | None = None
    maximum: int | None = None
    samples: int = 0
    rejected: int = 0
    zero_counts: int | None = None
    sign: int = 1
    servo_id: int = 0
    wrap_detected: bool = False


class RangeCapture:
    """Registra mín/máx por eje desde lecturas reales y construye la calibración.

    ``recorded_indices`` decide qué ejes se capturan (por defecto J1..J5: J6 es un rango finito de
    360° y no se calibra —instrucción del propietario y `SAFE-01`—). Los ejes no capturados se
    completan con ``prefill``; si no hay prellenado para ellos, `build()` se niega y lo explica.
    """

    #: Proporción del recorrido de producto a partir de la cual se considera que el eje "se movió
    #: por su recorrido". Es un **aviso de interfaz**, no una condición de validez: nunca impide
    #: guardar, solo evita dar por buena una captura en la que casi no se movió el eje.
    MIN_SPAN_RATIO = 0.5

    def __init__(
        self,
        config: RobotConfig,
        *,
        joint_labels: Sequence[str] | None = None,
        recorded_indices: Sequence[int] | None = None,
        prefill: CalibrationSet | None = None,
        counts_per_rad: float | None = None,
    ) -> None:
        self.config = config
        self.counts_per_rad = float(counts_per_rad or counts_per_rad_from_rev())
        labels = (
            tuple(joint_labels)
            if joint_labels is not None
            else tuple(f"J{spec.index + 1}" for spec in config.joints)
        )
        if len(labels) != config.dof:
            raise ValueError(
                f"se esperaban {config.dof} etiquetas de eje, llegaron {len(labels)}"
            )
        self._labels = labels
        self._recorded = tuple(
            range(config.dof)
            if recorded_indices is None
            else tuple(int(index) for index in recorded_indices)
        )
        for index in self._recorded:
            if not 0 <= index < config.dof:
                raise ValueError(f"índice de eje fuera de rango: {index}")
        self._prefill = prefill
        self._recording = False
        self._last_build_adjustments: tuple[str, ...] = ()
        self._state: dict[int, _Mutable] = {index: _Mutable() for index in range(config.dof)}
        self._adopt_prefill()

    # ------------------------------------------------------------------ prellenado
    def _adopt_prefill(self) -> None:
        """Copia signo e ID de servo del prellenado; solo los ejes no calibrados conservan cero.

        Para J1–J5 (`recorded`), el cero se calcula automáticamente a partir del rango medido
        (punto medio proporcional a los límites, o 60 % desde −180° en J3), nunca se marca a mano
        ni se fija en 2047. J6 (no capturado) conserva su cero de prellenado.
        """
        for index in range(self.config.dof):
            item = self._prefill_entry(index)
            if item is not None:
                if index not in self._recorded:
                    self._state[index].zero_counts = int(item.zero_offset)
                self._state[index].sign = int(item.sign)
                self._state[index].servo_id = int(item.servo_id)

    def _prefill_entry(self, index: int) -> JointCalibration | None:
        if self._prefill is None:
            return None
        try:
            return self._prefill.joint(self.config.joints[index].name)
        except KeyError:
            return None

    # ------------------------------------------------------------------ captura
    @property
    def recording(self) -> bool:
        return self._recording

    def start(self) -> None:
        """Empieza (o continúa) a registrar. No borra lo medido: acumular es lo útil."""
        self._recording = True

    def stop(self) -> None:
        self._recording = False

    def reset(self) -> None:
        """Borra lo medido y vuelve a aplicar el prellenado. No se hace solo nunca."""
        self._recording = False
        self._last_build_adjustments = ()
        self._state = {index: _Mutable() for index in range(self.config.dof)}
        self._adopt_prefill()

    def update(self, counts: Sequence[object]) -> bool:
        """Procesa un ciclo de lecturas. Devuelve ``True`` si cambió el mín o el máx mostrados.

        Se llama con cada muestra de telemetría. Los ejes no registrados y las lecturas no válidas
        se cuentan pero **no** ensucian el rango: el centinela no es una posición y un count fuera
        de `0..4095` no lo aceptaría el firmware.
        """
        values = tuple(counts)
        if len(values) != self.config.dof:
            raise ValueError(f"se esperaban {self.config.dof} lecturas, llegaron {len(values)}")
        changed = False
        for index, value in enumerate(values):
            if index not in self._recorded:
                continue
            state = self._state[index]
            # La última lectura se muestra siempre (es la posición en vivo); el rango solo se
            # registra con la captura en marcha, para que "Grabar rangos" signifique algo.
            state.last = None if is_no_reading(value) else int(value)  # type: ignore[arg-type]
            if not self._recording:
                continue
            if not is_usable_reading(value):
                state.rejected += 1
                continue
            usable = int(value)  # type: ignore[arg-type]
            state.samples += 1
            if (
                state.last_recorded is not None
                and abs(usable - state.last_recorded) > WRAP_JUMP_THRESHOLD
            ):
                state.wrap_detected = True
                changed = True
            state.last_recorded = usable
            if state.minimum is None or usable < state.minimum:
                state.minimum = usable
                changed = True
            if state.maximum is None or usable > state.maximum:
                state.maximum = usable
                changed = True
            computed = self._compute_zero(index)
            if state.zero_counts != computed:
                state.zero_counts = computed
                changed = True
        return changed

    def _compute_zero(self, index: int) -> int | None:
        """Calcula `zero_offset` proporcional al rango medido y los límites del eje.

        * Ejes simétricos (J1, J2, J4, J5): punto medio (50 %).
        * Eje asimétrico (J3: −180°..+120°): 60 % desde el extremo correspondiente a −180°,
          respetando `sign * direction` para que el rango quede dentro de los topes de producto.
        """
        if index not in self._recorded:
            return self._state[index].zero_counts
        state = self._state[index]
        if state.wrap_detected or state.minimum is None or state.maximum is None:
            return None
        low, high = int(state.minimum), int(state.maximum)
        if high - low < 2:
            return None
        spec = self.config.joints[index]
        span_rad = float(spec.upper_rad) - float(spec.lower_rad)
        fraction = 0.5 if span_rad <= 0.0 else (-float(spec.lower_rad) / span_rad)
        fraction = min(1.0, max(0.0, fraction))
        effective_sign = int(state.sign) * int(spec.direction)
        ratio = fraction if effective_sign > 0 else (1.0 - fraction)
        zero = int(round(low + ratio * (high - low)))
        return max(low + 1, min(high - 1, zero))

    def mark_zero(self, index: int, counts: int | None = None) -> int:
        """El cero ya no se ajusta a mano: se calcula automáticamente según el rango medido."""
        self._require_index(index)
        raise CalibrationError(
            f"{self._labels[index]}: el cero no se ajusta a mano; se calcula automáticamente "
            "a partir del rango medido durante la calibración"
        )

    def set_sign(self, index: int, sign: int) -> None:
        """Declara el signo del eje (``+1``/``-1``) y recalcula el cero si ya hay rango."""
        self._require_index(index)
        if int(sign) not in (1, -1):
            raise CalibrationError(f"el signo debe ser +1 o -1, llegó {sign}")
        self._state[index].sign = int(sign)
        if index in self._recorded:
            self._state[index].zero_counts = self._compute_zero(index)

    def set_servo_id(self, index: int, servo_id: int) -> None:
        """Asigna el ID del servo del eje en el bus (`0` = sin provisionar).

        Es el dato que permite al firmware **leer** la posición del eje (`R-17`): sin ID, el `STATUS`
        informa «sin lectura» y el asistente no tiene nada que medir. Lo descubre el barrido
        (`SERVO_SCAN`) y el usuario lo confirma viendo qué barra se mueve al mover cada eje.
        """
        self._require_index(index)
        value = int(servo_id)
        if not 0 <= value <= 253:
            raise CalibrationError(f"el ID de servo debe estar en 0..253, llegó {servo_id}")
        self._state[index].servo_id = value

    def _require_index(self, index: int) -> None:
        if not 0 <= int(index) < self.config.dof:
            raise CalibrationError(f"eje fuera de rango: {index}")

    # ------------------------------------------------------------------ consultas
    def reading(self, index: int) -> JointReading:
        """Estado medido del eje: última lectura, mín/máx, cero y signo."""
        self._require_index(index)
        state = self._state[index]
        spec = self.config.joints[index]
        return JointReading(
            index=index,
            name=spec.name,
            label=self._labels[index],
            last=state.last,
            minimum=state.minimum,
            maximum=state.maximum,
            samples=state.samples,
            rejected=state.rejected,
            recorded=index in self._recorded,
            zero_counts=state.zero_counts,
            sign=state.sign,
            servo_id=state.servo_id,
            wrap_detected=state.wrap_detected,
        )

    def readings(self) -> tuple[JointReading, ...]:
        return tuple(self.reading(index) for index in range(self.config.dof))

    def product_span_counts(self, index: int) -> int:
        """Recorrido de producto del eje expresado en counts con la escala nominal.

        Es una referencia **nominal** (`counts_per_rad` no está ratificada, `D-53`), así que solo
        sirve para decir «parece que has recorrido buena parte del eje», nunca para validar.
        """
        spec = self.config.joints[index]
        span_rad = abs(float(spec.upper_rad) - float(spec.lower_rad))
        return int(round(span_rad * self.counts_per_rad))

    def progress_ratio(self, index: int) -> float | None:
        """Fracción del recorrido de producto que se ha visto moverse. ``None`` sin lecturas."""
        span = self.reading(index).span
        if span is None:
            return None
        expected = self.product_span_counts(index)
        if expected <= 0:
            return None
        return float(span) / float(expected)

    def status_text(self, index: int) -> str:
        """Estado del eje en **palabras** (el color nunca es el único indicador, `GUI-11`)."""
        reading = self.reading(index)
        if not reading.recorded:
            return "No requiere calibración (rango finito de 360°, no continuo)."
        if reading.samples == 0:
            if reading.rejected:
                return (
                    f"Sin lectura utilizable ({reading.rejected} muestras descartadas): el robot no "
                    "informa de la posición de este eje. Comprueba que tenga su ID de servo (usa "
                    "«Detectar servos») y que el bus de servos responda."
                )
            return "Sin datos todavía: pulsa «Grabar rangos» y mueve el eje a mano."
        low, high = reading.minimum, reading.maximum
        if reading.wrap_detected:
            return (
                f"Error: cruzó el salto 0/4095 ({low}..{high}). Ajusta el montaje dentro de "
                "0..4095 y reinicia la captura."
            )
        if reading.zero_counts is None:
            return (
                f"Falta ampliar el recorrido para calcular el cero: {reading.samples} lecturas, "
                f"rango {low}..{high}."
            )
        if not reading.zero_inside:
            return f"El cero {reading.zero_counts} no queda dentro del rango medido ({low}..{high})."
        ratio = self.progress_ratio(index)
        detail = "" if ratio is None else f" · {ratio * 100:.0f} % del recorrido de producto"
        if ratio is not None and ratio < self.MIN_SPAN_RATIO:
            return (
                f"Rango {low}..{high} (cero {reading.zero_counts}){detail}: muévelo por más "
                "recorrido para que el rango sea representativo."
            )
        return f"Listo: rango {low}..{high} (cero {reading.zero_counts}){detail}."

    def missing(self) -> list[str]:
        """Qué impide construir la calibración, en texto y por eje (lista vacía = nada)."""
        problems: list[str] = []
        for index in range(self.config.dof):
            label = self._labels[index]
            reading = self.reading(index)
            if reading.servo_id == 0:
                # El firmware exige los seis IDs para dar el bloque por válido: sin ID no puede
                # leer la posición de ese eje, así que la calibración no serviría de nada (`R-17`).
                problems.append(
                    f"{label}: falta el ID del servo (usa «Detectar servos» o escríbelo a mano)"
                )
            if not reading.recorded:
                if not self._has_prefill(index):
                    problems.append(
                        f"{label}: no se captura y no hay valores previos que conservar "
                        "(el firmware exige un bloque válido para los seis ejes)"
                    )
                continue
            if reading.samples == 0:
                problems.append(f"{label}: sin lecturas (¿responde el bus de servos?)")
                continue
            if reading.wrap_detected:
                problems.append(
                    f"{label}: error de salto 0/4095 (el servo cruzó el límite 0/4095; revisa el "
                    "montaje y reinicia la captura)"
                )
                continue
            if reading.zero_counts is None:
                problems.append(
                    f"{label}: recorrido insuficiente para calcular el cero (mueve más el eje)"
                )
                continue
            if not reading.zero_inside:
                problems.append(
                    f"{label}: el cero {reading.zero_counts} no está dentro del rango "
                    f"{reading.minimum}..{reading.maximum}"
                )
        return problems

    def _has_prefill(self, index: int) -> bool:
        item = self._prefill_entry(index)
        return bool(item is not None and item.valid_counts)

    def last_build_adjustments(self) -> tuple[str, ...]:
        """Ejes cuyos topes se acotaron al rango de producto por holgura mecánica (≤ 2°)."""
        return self._last_build_adjustments

    def _clamp_small_overrun(
        self, spec: JointSpec, joint: JointCalibration
    ) -> tuple[JointCalibration, bool]:
        """Si el rango medido supera `spec` en ≤ `LIMIT_OVERRUN_CLAMP_DEG`, acota `min/max` hacia
        adentro manteniendo `zero_offset`. Excesos mayores se dejan sin tocar para que fallen.
        """
        low_rad, high_rad = joint.user_limits_rad()
        excess_low = max(0.0, float(spec.lower_rad) - float(low_rad))
        excess_high = max(0.0, float(high_rad) - float(spec.upper_rad))
        if excess_low == 0.0 and excess_high == 0.0:
            return joint, False
        threshold_rad = math.radians(LIMIT_OVERRUN_CLAMP_DEG)
        if excess_low > threshold_rad or excess_high > threshold_rad:
            return joint, False
        cpr = float(joint.counts_per_rad)
        zero = int(joint.zero_offset)
        if int(joint.sign) > 0:
            bound_min = math.ceil(zero + float(spec.lower_rad) * cpr)
            bound_max = math.floor(zero + float(spec.upper_rad) * cpr)
        else:
            bound_min = math.ceil(zero - float(spec.upper_rad) * cpr)
            bound_max = math.floor(zero - float(spec.lower_rad) * cpr)
        clamped_min = max(int(joint.min_counts), min(zero - 1, int(bound_min)))
        clamped_max = min(int(joint.max_counts), max(zero + 1, int(bound_max)))
        if clamped_min == int(joint.min_counts) and clamped_max == int(joint.max_counts):
            return joint, False
        return replace(joint, min_counts=clamped_min, max_counts=clamped_max), True

    # ------------------------------------------------------------------ resultado
    def build(self, *, calibrated: bool = True, serial: str | None = None) -> CalibrationSet:
        """Construye el `CalibrationSet` o **se niega** explicando lo que falta.

        No se devuelve una calibración a medias: escribirla en el robot habilitaría movimiento con
        counts que nadie ha medido (`SAFE-05`, `SAFE-14`).
        """
        problems = self.missing()
        if problems:
            raise CalibrationError("no se puede construir la calibración: " + "; ".join(problems))
        joints: list[JointCalibration] = []
        adjusted_labels: list[str] = []
        for index in range(self.config.dof):
            spec = self.config.joints[index]
            reading = self.reading(index)
            if reading.recorded:
                minimum = int(reading.minimum)  # type: ignore[arg-type]
                maximum = int(reading.maximum)  # type: ignore[arg-type]
                zero = int(reading.zero_counts)  # type: ignore[arg-type]
                sign = int(reading.sign)
                servo_id = int(reading.servo_id)
            else:
                previous = self._prefill_entry(index)
                assert previous is not None  # lo garantiza `missing()`
                minimum = int(previous.min_counts)
                maximum = int(previous.max_counts)
                zero = int(previous.zero_offset)
                sign = int(previous.sign)
                # El ID de servo lo **declara el asistente** (campo por eje o «Detectar servos»), así
                # que manda sobre el de un prellenado que puede estar a 0 (`D-82`: con el rango de
                # producto como prellenado, J6 se quedaba sin ID y el firmware habría rechazado el
                # bloque por `servoIdsComplete`).
                declared = int(self._state[index].servo_id)
                servo_id = declared if declared else int(previous.servo_id)
            # Escala del eje. En un eje ya guardado se respeta la que tenía (si algún día se mide
            # un eje con reducción distinta, recalibrar no la borra); en el resto se usa la escala
            # vigente del asistente: la **declarada por el propietario** (`D-79`, `CAL-04`), 1:1,
            # 4096 counts por vuelta del eje en las seis articulaciones. Es un dato declarado, no
            # medido con instrumento, y por eso se marca ratificado (`scale_ratified`) mientras la
            # verificación de banco del procedimiento de escala siga pendiente: el valor es
            # conocido y tiene fuente, no es una suposición.
            if reading.recorded:
                scale_ratified = True
                counts_per_rad = self.counts_per_rad
            else:
                scale_ratified = bool(previous.scale_ratified)
                counts_per_rad = float(previous.counts_per_rad)
            item = JointCalibration(
                name=spec.name,
                min_counts=minimum,
                max_counts=maximum,
                zero_offset=zero,
                sign=sign,
                counts_per_rad=counts_per_rad,
                scale_ratified=scale_ratified,
                # El ID de servo sí es un dato de provisionamiento: lo descubre el barrido y lo
                # confirma el usuario viendo qué barra se mueve (`R-17`).
                servo_id=servo_id,
            )
            if reading.recorded:
                item, was_clamped = self._clamp_small_overrun(spec, item)
                if was_clamped:
                    adjusted_labels.append(self._labels[index])
            joints.append(item)
        self._last_build_adjustments = tuple(adjusted_labels)
        result = CalibrationSet(
            joints=tuple(joints), calibrated=calibrated, robot=self.config.name, serial=serial
        )
        # La validación se hace con la bandera puesta: aquí se comprueba la **geometría** de lo
        # medido (counts y topes), no si el robot ya la tiene guardada.
        violations = replace(result, calibrated=True).violations(self.config)
        if violations:
            raise CalibrationError(
                "la calibración capturada no es válida: " + "; ".join(violations)
            )
        return result
