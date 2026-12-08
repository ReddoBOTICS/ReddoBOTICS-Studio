"""Telemetría de solo lectura derivada de `STATUS`/`INFO` (panel de telemetría, `GUI-10`).

Este módulo es Python puro: convierte el mensaje del protocolo en algo que la interfaz puede
mostrar sin inventar nada.

Reglas:

* Si un servo no responde, su posición llega como ``0x8000`` (`NO_DISPONIBLE`) y **así se muestra**;
  no se dibuja un cero que parecería una posición real.
* Los ángulos en grados solo se calculan cuando hay calibración válida **y** escala ratificada
  (`A-08`/`D-53`); si la escala no está ratificada se muestran los counts crudos y se dice por qué.
* Las edades y latencias son medidas, no estimaciones: se calculan con el reloj que se inyecta.
"""

from __future__ import annotations

from dataclasses import dataclass

from reddobotics_core import NO_READING_SENTINELS, is_no_reading
from reddobotics_protocol.messages import Info, Status

__all__ = [
    "FAULT_LABELS",
    "FIRMWARE_STATES",
    "NO_DISPONIBLE",
    "NO_READING_SENTINELS",
    "SIN_NUMERO_DE_SERIE",
    "TelemetrySnapshot",
    "fault_labels",
    "is_no_reading",
    "serial_label",
    "state_name",
]

# Mirror of firmware/ReddoBOTICS_HRV2/protocol.h (fault_flags u16) and state_machine.h.
FAULT_LABELS: dict[int, str] = {
    1 << 0: "BUS DE SERVOS",
    1 << 1: "SERVO SIN RESPONDER",
    1 << 2: "EEPROM",
    1 << 3: "POLARIDAD DEL STEPPER SIN MEDIR",
    1 << 4: "CALIBRACIÓN INVÁLIDA",
    1 << 5: "AUTOTEST DE PROTOCOLO FALLIDO",
}

FIRMWARE_STATES: tuple[str, ...] = (
    "BOOT",
    "INIT",
    "EMERGENCY_LATCHED",
    "NO_SESSION",
    "SESSION_IDLE",
    "RUNNING",
    "PAUSED",
    "ABORTED",
    "FAULT",
)

# Centinelas de "posición no disponible". Hay **dos** de verdad y hay que aceptar los dos:
# el contrato del protocolo documenta `0x8000`, pero el firmware envía `0x7FFF`
# (`ServoBus::kUnavailable`). Medido con el robot físico el 2026-10-28: llegaban 32767 y el panel
# los mostraba como si fueran una posición real. La comprobación vive en un solo sitio
# (`reddobotics_core.is_no_reading`) y aquí solo se conserva el nombre histórico.
NO_DISPONIBLE = 0x8000


# Medido con el robot físico el 2026-10-28: un AT24C256 sin provisionar responde `INFO` con el
# campo de serie **vacío**. Mostrar «serie ,» parecía un fallo del software cuando en realidad es
# el estado del chip, así que se dice con palabras. No se inventa ningún número de serie.
SIN_NUMERO_DE_SERIE = "SIN N.º DE SERIE"


def serial_label(serial: str) -> str:
    """Número de serie que llegó del robot, o el texto explícito si vino vacío."""
    return serial.strip() or SIN_NUMERO_DE_SERIE


def state_name(code: int) -> str:
    """Nombre del estado del firmware a partir del byte de `STATUS`."""
    if 0 <= code < len(FIRMWARE_STATES):
        return FIRMWARE_STATES[code]
    return f"DESCONOCIDO({code})"


def fault_labels(fault_flags: int) -> tuple[str, ...]:
    """Etiquetas de texto de los fallos activos (el color nunca es el único indicador)."""
    return tuple(
        label for bit, label in sorted(FAULT_LABELS.items()) if fault_flags & bit
    )


@dataclass(frozen=True)
class TelemetrySnapshot:
    """Última telemetría conocida, con la edad y la latencia **medidas**."""

    status: Status
    info: Info | None
    received_at: float          # segundos del reloj monotónico de la aplicación
    latency_ms: float | None    # ida y vuelta del último STATUS medido
    port: str | None = None
    servo_ids: tuple[int, ...] = ()

    # ---------------------------------------------------------------- derivados
    @property
    def firmware_state(self) -> str:
        return state_name(self.status.state)

    @property
    def faults(self) -> tuple[str, ...]:
        return fault_labels(self.status.fault_flags)

    @property
    def uptime_s(self) -> float:
        return self.status.uptime_ms / 1000.0

    def age_s(self, now: float) -> float:
        """Antigüedad del dato en segundos (nunca negativa)."""
        return max(0.0, now - self.received_at)

    def is_stale(self, now: float, limit_s: float = 1.0) -> bool:
        """True cuando el dato ya no se puede presentar como "real"."""
        return self.age_s(now) > limit_s

    def joint_counts(self) -> tuple[int | None, ...]:
        """Counts por eje; ``None`` donde el firmware dijo "no disponible"."""
        return tuple(
            None if is_no_reading(value) else int(value) for value in self.status.joint_counts
        )

    def io_lines(self) -> tuple[tuple[str, bool], ...]:
        """Entradas y salidas con nombre, para el panel de E/S."""
        return (
            ("IN1", bool(self.status.io_inputs & 0b001)),
            ("IN2", bool(self.status.io_inputs & 0b010)),
            ("GRIPPER_IN", bool(self.status.io_inputs & 0b100)),
            ("OUT1", bool(self.status.io_outputs & 0b001)),
            ("OUT2", bool(self.status.io_outputs & 0b010)),
            ("GRIPPER_OUT", bool(self.status.io_outputs & 0b100)),
        )

    def source_label(self) -> str:
        """Texto que acompaña al dato: puerto y versión, o "sin sesión"."""
        if self.info is None:
            return f"PUERTO {self.port}" if self.port else "SIN SESIÓN"
        return (
            f"{self.info.model} · serie {serial_label(self.info.serial)} · fw "
            f"{self.info.fw_major}.{self.info.fw_minor}.{self.info.fw_patch}"
        )
