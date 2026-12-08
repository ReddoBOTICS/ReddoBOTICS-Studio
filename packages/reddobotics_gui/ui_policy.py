"""Política de la interfaz: la GUI como **segunda barrera visual** (`02-robot-safety.md` §1 y §3).

La GUI no es la primera barrera: el firmware manda. Pero sí decide qué se puede **solicitar**, y
debe explicarlo. Este módulo concentra esa decisión en un único sitio, en Python puro, para que se
pueda probar sin interfaz y para que no haya dos versiones de la regla (una en el botón y otra en
el menú).

Reglas implementadas (espejo de las del firmware, no una interpretación nueva):

* Sin calibración válida: **no** hay jogging, ni ejecución, ni subida de programas al hardware.
* Con la emergencia enclavada: no hay ningún comando físico; el rearme exige pulsación mantenida y
  el Wemos informando `LOW`.
* `RUN` exige programa válido **y** calibración.
* En modo simulación offline **no se envía nada al robot**, pero el gemelo sí se puede mover: el
  jogging y las secuencias se **simulan** en pantalla (sin calibración, porque no hay servo que
  mover). Subir un programa a la EEPROM sigue siendo una acción de hardware y está bloqueada.
* El gemelo distingue dato real, simulado, anticuado y no disponible (`GUI-11`).
"""

from __future__ import annotations

from dataclasses import dataclass, field

from .data_state import DataState

__all__ = [
    "CONNECTED",
    "DISCONNECTED",
    "OFFLINE",
    "RobotUiState",
    "UiMode",
    "UiPolicy",
    "blocked_reason",
]


class UiMode:
    """Modos de trabajo de la aplicación (espejo de `state_machines.md` §2)."""

    CONNECTED = "CONNECTED"
    OFFLINE = "OFFLINE_SIMULATION"
    # `DISCONNECTED` existe por un caso real de uso, no por simetría: al conectar con el robot
    # físico el enlace se cayó y la interfaz seguía diciendo «CONECTADO AL ROBOT» mientras
    # ningún comando funcionaba. Un enlace perdido **no** es simulación offline (el robot está
    # ahí, solo no se puede hablar con él) ni sesión viva: es su propio estado, y se dice.
    DISCONNECTED = "DISCONNECTED"


CONNECTED = UiMode.CONNECTED
OFFLINE = UiMode.OFFLINE
DISCONNECTED = UiMode.DISCONNECTED


@dataclass(frozen=True)
class RobotUiState:
    """Todo lo que la interfaz necesita saber para habilitar o bloquear acciones."""

    mode: str = OFFLINE
    session_state: str = "DISCONNECTED"   # SessionState del transporte, como texto
    calibrated: bool = False
    emergency_latched: bool = False
    emergency_level: bool = False
    program_valid: bool = False
    #: La aplicación tiene una **secuencia compilada** (`D-88`): es lo que permite simularla en el
    #: gemelo, probarla en el robot sin guardarla o subirla. `program_valid` es distinto: significa
    #: que el **robot** tiene un programa guardado y ejecutable.
    sequence_compiled: bool = False
    program_running: bool = False
    program_paused: bool = False
    model_loaded: bool = False
    telemetry_age_s: float | None = None  # None = nunca se recibió telemetría
    stepper_polarity_known: bool = True

    @property
    def has_session(self) -> bool:
        return self.mode == CONNECTED and self.session_state not in {"DISCONNECTED", "LOST"}

    @property
    def hardware_blocked(self) -> bool:
        """True cuando ningún comando físico debe enviarse (simulación o emergencia)."""
        return self.mode != CONNECTED or self.emergency_latched


@dataclass
class UiPolicy:
    """Decisiones de habilitación derivadas de :class:`RobotUiState`, con su motivo en texto."""

    state: RobotUiState = field(default_factory=RobotUiState)
    stale_after_s: float = 1.0

    # ------------------------------------------------------------------ modo
    @property
    def simulation(self) -> bool:
        """True **solo** en `OFFLINE_SIMULATION`: nada sale hacia el robot.

        Antes era ``mode != CONNECTED``, que con un enlace perdido habría convertido el modo
        «sin conexión» en una simulación: el gemelo se movería como si fuera un simulador y el
        usuario creería que está operando algo. Un enlace perdido no simula nada.
        """
        return self.state.mode == OFFLINE

    # ------------------------------------------------------------------ motivos
    def blocked_reason(self) -> str:
        """Motivo por el que no se puede mover **el robot** (vacío si sí se puede).

        En simulación devuelve el motivo igualmente (es información útil: el hardware está
        bloqueado), pero eso **no** impide mover el gemelo; para eso está :meth:`jog_reason`.
        """
        if self.state.mode == DISCONNECTED:
            return (
                "SIN CONEXIÓN AL ROBOT: el enlace no está vivo. Pulsa «Reconectar» en el panel "
                "de Telemetría antes de enviar comandos."
            )
        if self.state.mode != CONNECTED:
            return "Modo SIMULACIÓN OFFLINE: ningún comando llega al robot."
        if self.state.emergency_latched:
            return "EMERGENCIA ACTIVA: todo el movimiento está bloqueado."
        if not self.state.calibrated:
            return "SIN CALIBRACIÓN VÁLIDA: no se permite jogging ni ejecución."
        if not self.state.has_session:
            return "SIN SESIÓN: reconectar antes de enviar comandos."
        return ""

    def jog_reason(self) -> str:
        """Texto que explica qué va a pasar al mover: simulación o motivo del bloqueo."""
        if self.state.emergency_latched:
            return "EMERGENCIA ACTIVA: el movimiento está bloqueado, también en simulación."
        if self.simulation:
            return (
                "Movimiento SIMULADO en el gemelo: no se envía ningún comando y no hace falta "
                "calibración (no hay servo que mover)."
            )
        return self.blocked_reason()

    # ------------------------------------------------------------------ permisos
    def can_jog(self) -> bool:
        """Jogging efectivo: en hardware exige todos los interlocks; en simulación solo el gemelo."""
        if self.state.emergency_latched:
            return False
        if self.simulation:
            return True
        return not self.blocked_reason()

    def can_run(self) -> bool:
        if self.state.emergency_latched:
            return False
        if self.state.program_running:
            return False
        if not self.state.program_valid:
            return False
        if self.simulation:
            return True
        return not self.blocked_reason()

    def can_upload(self) -> bool:
        """Subir a la EEPROM es **hardware**: en simulación no hay nada que escribir."""
        if self.simulation:
            return False
        return not self.blocked_reason()

    def can_simulate(self) -> bool:
        """Reproducir la secuencia en el gemelo: con modelo cargado, también **con el robot conectado**.

        Petición del propietario (`D-88`): quiere ver la secuencia en el gemelo antes de mover el
        robot o de guardarla. Simular no envía nada y **no** usa el programa compilado (reproduce los
        pasos en grados de usuario), así que no exige calibración ni secuencia compilada: lo único que
        no se puede es simular con la emergencia activa. Que la secuencia no esté vacía lo comprueba
        quien la reproduce, con su motivo en el registro.
        """
        if self.state.emergency_latched:
            return False
        if self.state.mode not in (OFFLINE, CONNECTED):
            return False
        return self.state.model_loaded

    def can_probe(self) -> bool:
        """«Probar en el robot» (`D-88`): ejecuta la secuencia compilada **sin** escribir la EEPROM.

        Es hardware (mueve los servos), así que exige los mismos interlocks que `RUN`, y además que
        haya una secuencia compilada en la aplicación.
        """
        if self.simulation or self.state.program_running:
            return False
        if not self.state.sequence_compiled:
            return False
        return not self.blocked_reason()

    def can_pause(self) -> bool:
        return not self.simulation and self.can_jog() and self.state.program_running

    def can_resume(self) -> bool:
        return not self.simulation and self.can_jog() and self.state.program_paused

    def can_stop(self) -> bool:
        if self.simulation:
            return False  # en simulación se detiene la reproducción, no el robot
        return self.state.has_session and (self.state.program_running or self.state.program_paused)

    def can_set_output(self) -> bool:
        return not self.simulation and self.can_jog()

    def can_servo_enable(self) -> bool:
        """«Habilitar robot» (`D-86`): par de los servos, con robot calibrado y sesión viva.

        Es hardware: en simulación no hay servos. Exige los mismos interlocks que el movimiento porque
        deja los ejes rígidos (a partir de ahí el brazo no se mueve a mano).
        """
        if self.simulation:
            return False
        return not self.blocked_reason()

    def can_move_stepper(self) -> bool:
        return not self.simulation and self.can_jog() and self.state.stepper_polarity_known

    def can_clear_emergency(self) -> bool:
        """El rearme solo se habilita con el pulsador liberado **y** sesión viva."""
        return (
            self.state.mode == CONNECTED
            and self.state.emergency_latched
            and not self.state.emergency_level
            and self.state.has_session
        )

    def requires_emergency_modal(self) -> bool:
        """Modal bloqueante de emergencia (`GUI-12`)."""
        return self.state.emergency_latched

    def requires_calibration_warning(self) -> bool:
        return self.state.mode == CONNECTED and self.state.has_session and not self.state.calibrated

    # ------------------------------------------------------------------ gemelo
    def data_state(self) -> DataState:
        """Qué está mostrando el gemelo: real, simulado, anticuado o no disponible."""
        if not self.state.model_loaded:
            return DataState.UNAVAILABLE
        if self.state.mode == OFFLINE:
            return DataState.SIMULATED
        if self.state.mode != CONNECTED:
            # Sin sesión (enlace perdido o desconexión): lo que se ve es la última posición
            # conocida. Solo se puede afirmar como «anticuada» si se sabe cuándo llegó.
            return DataState.STALE if self.state.telemetry_age_s is not None else DataState.UNAVAILABLE
        if self.state.telemetry_age_s is None:
            return DataState.UNAVAILABLE
        if self.state.telemetry_age_s > self.stale_after_s:
            return DataState.STALE
        return DataState.REAL

    def twin_age_s(self) -> float | None:
        """Edad que se muestra junto al gemelo cuando el dato está anticuado."""
        if self.data_state() is DataState.STALE:
            return self.state.telemetry_age_s
        return None

    def mode_text(self) -> str:
        """Modo en texto, sin depender del color."""
        return {
            CONNECTED: "CONECTADO AL ROBOT",
            OFFLINE: "SIMULACIÓN OFFLINE",
            DISCONNECTED: "SIN CONEXIÓN AL ROBOT",
        }[self.state.mode]


def blocked_reason(state: RobotUiState) -> str:
    """Atajo sin construir la política completa (útil en pruebas y mensajes)."""
    return UiPolicy(state=state).blocked_reason()
