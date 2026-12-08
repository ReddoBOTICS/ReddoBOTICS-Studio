"""Trabajador de sesión: el único sitio que habla con el robot.

**Cómo se usa hoy (dicho con precisión, porque la versión anterior de esta docstring no era
cierta).** El objeto vive en un ``QThread`` y los resultados vuelven por señales, pero sus métodos se
invocan **directamente desde el hilo de la interfaz** (`RobotApp.connect_to_port()` llama a
``open()`` y su ``QTimer`` llama a ``poll()``). El efecto práctico es que **un solo hilo** toca la
sesión a la vez: no hay comandos concurrentes que puedan entrelazar tramas en el puerto.

El precio está medido y documentado (`R-16`): si el hilo de la interfaz se bloquea con una sesión
abierta, el robot se queda sin latidos y el firmware cierra la sesión a los 1750 ms. Por eso
`SAFE-25`/`D-73` obligan a preparar la vista **antes** de abrir el puerto. Mover el sondeo a un
temporizador del propio hilo del trabajador exige antes serializar **todas** las operaciones de la
sesión en una cola de ese hilo; hoy no está hecho y el motivo está registrado en `R-16`.

El trabajador es también el único sitio que conoce `MotionExecutor`: la planificación (jogging) y la
compilación de programas se ejecutan aquí, con la barrera de seguridad del PC como segunda capa.
"""

from __future__ import annotations

from PySide6.QtCore import QObject, Signal, Slot

from reddobotics_core import (
    HRV2_CONFIG,
    CalibrationError,
    CalibrationSet,
    is_no_reading,
)
from reddobotics_transport import (
    BusyError,
    MotionExecutor,
    NoSessionError,
    RobotError,
    RobotSession,
    SerialTransport,
    TimeoutError_,
    TransportError,
    calibration_from_protocol,
)

from .telemetry import serial_label

__all__ = ["SessionWorker"]

DEFAULT_BAUD = 115200


class SessionWorker(QObject):
    """Sesión + ejecutor en un hilo aparte, con slots invocables desde la interfaz."""

    connected = Signal(object)             # HelloResp
    info_ready = Signal(object)            # Info
    status_ready = Signal(object, float)   # Status, latencia medida en ms
    program_info = Signal(object)          # ProgramInfo
    servo_scan_ready = Signal(object)      # ServoScanResp (qué servos transmiten y dónde están)
    bus_positions_ready = Signal(object)   # {servo_id: position} leído del bus (asistente, `D-82`)
    servo_enable_changed = Signal(bool)    # estado confirmado del par de los servos (`D-86`)
    program_compiled = Signal(object)      # resumen del programa compilado (`D-88`)
    staged_move_planned = Signal(float, object)  # duración planificada (s) y destino articular (°)
    staged_move_started = Signal()         # movimiento temporal lanzado sin EEPROM (Bloques en vivo)
    staged_move_failed = Signal(str)       # fallo al lanzar movimiento temporal en Bloques en vivo
    calibration_ready = Signal(object)     # CalibrationData (lo que dice el robot)
    calibration_written = Signal(object)   # CalibrationData tras una escritura verificada
    event = Signal(object)                 # SessionEvent (emergencia, EXECUTE…)
    failed = Signal(str, str)              # (código de evento, detalle)
    log = Signal(str, dict)                # (código de evento, campos)
    closed = Signal()

    def __init__(self, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self._session: RobotSession | None = None
        self._executor: MotionExecutor | None = None
        self._port = ""
        # Lecturas del asistente de calibración cuando el robot **todavía no tiene IDs guardados**:
        # `STATUS` informa «sin lectura» en los seis ejes, así que las posiciones se piden al bus
        # (`SERVO_SCAN`, solo lectura) usando los IDs declarados por eje (`D-82`).
        self._bus_ids: tuple[int, ...] = ()
        self._bus_positions: dict[int, int] | None = None
        #: Programa compilado de la secuencia de la interfaz (`D-88`): se usa para simular, probar en
        #: el robot sin guardar y subir a la EEPROM.
        self._compiled_program = None
        #: Modelo del robot para la cinemática del jogging cartesiano (`D-95`): la ruta llega de la
        #: aplicación y el *backend* se construye aquí, en el hilo del trabajador, la primera vez.
        self._model_path = ""
        self._model_backend = None

    # ------------------------------------------------------------------ estado
    def is_connected(self) -> bool:
        return self._session is not None and self._session.connected

    def port(self) -> str:
        return self._port

    def session(self) -> RobotSession | None:
        return self._session

    def executor(self) -> MotionExecutor | None:
        return self._executor

    @Slot(str)
    def set_model_path(self, path: str) -> None:
        """Guarda la ruta del modelo del robot para el jogging cartesiano (`D-95`).

        La aplicación avisa cuando carga (o cambia) el modelo del gemelo. El *backend* de cinemática no
        se construye aquí: se hace la primera vez que se necesita, dentro del hilo del trabajador, para
        no gastar memoria ni tiempo si nadie usa el modo cartesiano.
        """
        new_path = str(path or "")
        if new_path != self._model_path:
            self._model_path = new_path
            self._model_backend = None

    def _backend(self):
        """Modelo de cinemática del robot, construido una vez y reutilizado. ``None`` si no hay."""
        if self._model_backend is not None:
            return self._model_backend
        if not self._model_path:
            return None
        try:
            from reddobotics_core import create_backend

            self._model_backend = create_backend(self._model_path)
        except Exception as exc:  # noqa: BLE001 - sin modelo no hay cartesiano, y se dice
            self.failed.emit("RB-MOT-003", f"no se pudo cargar el modelo para la cinemática: {exc}")
            return None
        return self._model_backend

    # ------------------------------------------------------------------ ciclo de vida
    @Slot(str, int)
    def open(self, port: str, baud: int = DEFAULT_BAUD) -> None:
        """Abre el puerto, hace el handshake y deja la sesión lista."""
        self._close_quietly()
        self._port = port
        try:
            transport = SerialTransport(port, baudrate=baud)
            session = RobotSession(transport)
            session.connect()
            info = session.get_info()
            self._session = session
            self._executor = MotionExecutor(HRV2_CONFIG, session=session)
            self.log.emit(
                "RB-LNK-001",
                {
                    "model": info.model,
                    # Un chip sin programar responde con la serie vacía: se dice con palabras
                    # en lugar de dejar «serie ,» (medido con el robot real el 2026-10-28).
                    "serial": serial_label(info.serial),
                    "fw": f"{info.fw_major}.{info.fw_minor}.{info.fw_patch}",
                },
            )
            self.connected.emit(session.session_id)
            self.info_ready.emit(info)
            if info.calibrated:
                # Mismo camino que el botón «Leer del robot»: se registra y se **adopta** en el
                # ejecutor, para que la calibración guardada en la EEPROM habilite el movimiento
                # sin repetir el proceso (`CAL-03`).
                self.read_calibration()
        except BusyError as exc:
            # El firmware mantiene la sesión anterior: el HELLO se rechaza con BUSY mientras su
            # ventana de latido no expire. Es transitorio, y se dice qué hacer.
            self.failed.emit("RB-LNK-008", str(exc))
            self._close_quietly()
        except RobotError as exc:
            self.failed.emit("RB-LNK-004", str(exc))
            self._close_quietly()
        except Exception as exc:  # noqa: BLE001 - el puerto puede fallar de mil maneras
            self.failed.emit("RB-LNK-005", f"{type(exc).__name__}: {exc}")
            self._close_quietly()

    @Slot()
    def close(self) -> None:
        self._close_quietly()
        self.closed.emit()

    def _close_quietly(self) -> None:
        if self._session is not None:
            try:
                self._session.close()
            except Exception:  # noqa: BLE001 - cerrar nunca debe romper la aplicación
                pass
        self._session = None
        self._executor = None

    # ------------------------------------------------------------------ sondeo
    @Slot(bool)
    def set_servo_enable(self, enabled: bool) -> None:
        """«Habilitar robot» (`D-86`): pide al firmware dar o quitar el par de los servos.

        El firmware es la autoridad: si rechaza (sin calibración, sin sesión, emergencia, bus caído),
        se publica el estado **real** para que la interfaz no mienta con el botón.
        """
        if self._session is None:
            self.failed.emit("RB-UI-003", "sin sesión: no se puede habilitar el robot")
            return
        try:
            self._session.set_servo_enable(bool(enabled))
        except RobotError as exc:
            self.failed.emit("RB-MOT-005", str(exc))
            self.servo_enable_changed.emit(not bool(enabled))
            return
        self.log.emit("RB-MOT-005" if enabled else "RB-MOT-006", {})
        self.servo_enable_changed.emit(bool(enabled))

    @Slot(object)
    def set_bus_readings_ids(self, ids: object) -> None:
        """IDs de servo **por eje** que el asistente de calibración declara (``0`` = sin asignar).

        Con una lista no vacía, el trabajador empieza a leer posiciones del bus (``SERVO_SCAN``, solo
        lectura) para los ejes que ``STATUS`` no puede informar —robot sin IDs guardados— y las
        publica en `bus_positions_ready`. Lista vacía = se detiene (cierre del asistente). El
        barrido corre **en el hilo del trabajador** con su propio temporizador: hacerlo desde el hilo
        de la interfaz congelaría la ventana mientras se mueve el brazo.
        """
        try:
            values = tuple(int(value) for value in ids)  # type: ignore[union-attr]
        except (TypeError, ValueError):
            values = ()
        if values != self._bus_ids:
            self._bus_ids = values
            self._bus_positions = None  # el mapeo cambió: no se reutilizan lecturas de otro ID
        # **No** se arranca ningún temporizador de fondo: el barrido lo pide la aplicación en el mismo
        # hilo que sondea el estado. Medido el 2026-10-29: leer el bus desde este hilo mientras la
        # interfaz pedía estado desincronizó el puerto (peticiones y respuestas entrelazadas), se
        # perdió el heartbeat y el enlace quedó inservible hasta reconectar (`R-19`). El candado de
        # `RobotSession` deja ese fallo imposible, pero además el barrido se hace en un solo sitio.

    @Slot()
    def read_bus(self) -> None:
        """Lee la posición de los IDs declarados y la publica (solo lectura, no mueve nada).

        La llama la aplicación **en el mismo hilo** que sondea el estado, para que el puerto serie
        nunca reciba dos peticiones a la vez (`R-19`).
        """
        if self._session is None or not self._bus_ids:
            return
        try:
            ids = [int(value) for value in self._bus_ids if int(value) > 0]
            if not ids:
                # Sin IDs declarados no hay nada que leer: **no** se recorre 1..60 «por si acaso»
                # (`D-86`; ese barrido cuesta ~150 ms y aquí solo interesan los ejes del robot).
                self._bus_positions = {}
                self.bus_positions_ready.emit({})
                return
            response = self._session.servo_scan(ids)
        except RobotError as exc:
            # Diagnóstico de solo lectura: si falla se dice y se sigue. El asistente deja la fila en
            # «sin lectura» con su motivo; nunca se inventan posiciones.
            self.log.emit("RB-DIA-003", {"detail": f"lectura por bus: {exc}"})
            self._bus_positions = {}
            self.bus_positions_ready.emit({})
            return
        positions = {
            int(entry.servo_id): int(entry.position)
            for entry in response.entries
            if not is_no_reading(entry.position)
        }
        self._bus_positions = positions
        self.bus_positions_ready.emit(positions)

    @Slot()
    def poll(self) -> None:
        """Latido + telemetría. Se ejecuta en el hilo del trabajador, nunca en el de la interfaz."""
        if self._session is None:
            return
        try:
            if self._session.check_heartbeat_timeout():
                # El campo se rellena con el valor **real** configurado: antes llegaba la
                # plantilla «({timeout_ms} ms)» sin sustituir porque nadie exponía el número.
                self.log.emit("RB-SAF-006", {"timeout_ms": self._session.heartbeat_timeout_ms})
                self._close_quietly()
                self.closed.emit()
                return
            for session_event in self._session.drain_events():
                self.event.emit(session_event)
            self._session.pump(0.01)
            started = _now_ms()
            heartbeat = self._session.heartbeat()
            latency = _now_ms() - started
            status = self._session.get_status()
            self.status_ready.emit(status, latency)
            if heartbeat.emergency_level != status.emergency_level:
                self.log.emit("RB-SAF-002", {})
        except (TimeoutError_, TransportError, NoSessionError) as exc:
            # El robot dejó de responder o el firmware ya no reconoce la sesión: el enlace está
            # perdido. **No** es un rechazo de comando (`RB-SAF-004`): informar de un rechazo
            # mandaba al usuario a buscar un problema de límites cuando lo que había que hacer
            # era reconectar.
            self.failed.emit("RB-LNK-002", str(exc))
            self._close_quietly()
            self.closed.emit()
        except RobotError as exc:
            self.failed.emit("RB-SAF-004", str(exc))
        except Exception as exc:  # noqa: BLE001 - un fallo inesperado no debe matar el hilo
            self.failed.emit("RB-SAF-004", f"{type(exc).__name__}: {exc}")

    # ------------------------------------------------------------------ comandos
    @Slot(int, bool)
    def set_output(self, output_id: int, value: bool) -> None:
        if self._session is None:
            return
        try:
            self._session.set_output(output_id, value)
        except RobotError as exc:
            self.failed.emit("RB-SAF-004", f"SET_OUTPUT: {exc}")

    @Slot(int, int, int, int)
    def set_led(self, ring: int, red: int, green: int, blue: int) -> None:
        if self._session is None:
            return
        names = ("lower", "upper", "both")
        try:
            self._session.set_led(names[max(0, min(2, ring))], red, green, blue)
        except RobotError as exc:
            self.failed.emit("RB-SAF-004", f"SET_LED: {exc}")

    @Slot(bool)
    def set_stepper_enable(self, enable: bool) -> None:
        if self._session is None:
            return
        try:
            self._session.set_stepper_enable(enable)
        except RobotError as exc:
            self.failed.emit("RB-SAF-004", f"SET_STEPPER_ENABLE: {exc}")

    @Slot(int, int)
    def move_stepper(self, steps: int, speed_steps_s: int) -> None:
        if self._executor is None:
            return
        try:
            self._executor.send_stepper_move_rel(steps, speed_steps_s)
        except RobotError as exc:
            self.failed.emit("RB-SAF-004", f"STEPPER_MOVE_REL: {exc}")

    @Slot()
    def read_calibration(self) -> None:
        if self._session is None:
            return
        try:
            data = self._session.calibration_read()
            self.calibration_ready.emit(data)
            self.log.emit("RB-CAL-001", {"crc": f"0x{data.block_crc32:08X}"})
            self.adopt_calibration(data)
        except RobotError as exc:
            self.failed.emit("RB-CAL-003", str(exc))

    def adopt_calibration(self, data: object) -> CalibrationSet | None:
        """Convierte lo que el robot tiene guardado en la calibración **del ejecutor**.

        Es lo que hace cierto «la próxima vez que se conecte, la calibración ya se sabe»: el robot
        guarda el bloque en su EEPROM (`CAL-03`) y aquí se adopta para que el motor de movimiento
        pueda pasar de grados de usuario a counts. Solo se adopta si es **válida**; una calibración
        incoherente deja el movimiento bloqueado, no «casi habilitado» (`SAFE-14`).
        """
        if self._session is None or self._executor is None:
            return None
        names = tuple(spec.name for spec in HRV2_CONFIG.joints)
        candidate = calibration_from_protocol(data, robot=HRV2_CONFIG.name, names=names)  # type: ignore[arg-type]
        problems = candidate.violations(HRV2_CONFIG)
        if problems:
            self.failed.emit("RB-CAL-003", "; ".join(problems))
            return None
        self._executor.calibration = candidate
        # La escala servo↔eje vive por eje y sigue sin ratificar (`D-53`): se dice, no se calla.
        if not all(item.scale_ratified for item in candidate.joints):
            self.log.emit("RB-CAL-004", {})
        return candidate

    @Slot(object)
    def write_calibration(self, calibration: object) -> None:
        """Escribe la calibración en el robot y la **relee** para verificar (`CAL-02`).

        Recibe un `CalibrationSet` ya construido y validado por el núcleo: así la GUI no tiene su
        propia versión de las reglas y la escritura pasa por el **mismo** camino para el botón del
        panel y para el asistente (`03-code-quality-and-testing.md` §1).
        """
        if self._session is None or self._executor is None:
            return
        if not isinstance(calibration, CalibrationSet):
            self.failed.emit(
                "RB-CAL-003", "la escritura de calibración necesita un CalibrationSet"
            )
            return
        try:
            self._executor.write_calibration(calibration)
        except CalibrationError as exc:
            self.failed.emit("RB-CAL-003", str(exc))
            return
        except RobotError as exc:
            self.failed.emit("RB-CAL-003", str(exc))
            return
        stored = self._session.calibration_read()
        fingerprint = ",".join(
            f"{joint.min_counts}:{joint.max_counts}:{joint.zero_offset}:{joint.sign}"
            for joint in stored.joints
        )
        self.calibration_ready.emit(stored)
        self.log.emit("RB-CAL-002", {"hash": fingerprint[:48]})
        self.calibration_written.emit(stored)

    @Slot(int, float)
    def jog(self, joint_index: int, delta_deg: float) -> None:
        """Jogging real: planificar → compilar → subir → ejecutar, todo en este hilo."""
        if self._session is None or self._executor is None:
            return
        try:
            import numpy as np

            from reddobotics_core import deg

            current = self._current_user_rad()
            if current is None:
                self.failed.emit(
                    "RB-MOT-003", "sin posición real utilizable: no se hace jogging a ciegas"
                )
                return
            trajectory = self._executor.plan_jog(
                np.array(current, dtype=float), joint_index, deg(delta_deg)
            )
            program = self._executor.compile_program(
                trajectory, program_id=self._next_program_id()
            )
            self._executor.upload_program(program)
            self._executor.run_program()
            self.log.emit(
                "RB-MOT-001", {"joint": f"J{joint_index + 1}", "delta": f"{delta_deg:+.1f}°"}
            )
        except RobotError as exc:
            self.failed.emit("RB-MOT-003", str(exc))
        except Exception as exc:  # noqa: BLE001 - los límites y la planificación pueden fallar
            self.failed.emit("RB-MOT-003", f"{type(exc).__name__}: {exc}")

    @Slot(list, str)
    def move_to_joint_deg(self, joint_deg: list, description: str = "") -> None:
        """«Ir a punto» en hardware: planificar MoveJ → compilar → subir → ejecutar.

        Reutiliza el mismo camino que el jogging (motor compartido + EEPROM + RUN), así que las
        mismas validaciones de límites y de calibración aplican.
        """
        if self._session is None or self._executor is None:
            return
        try:
            import numpy as np

            current = self._current_user_rad()
            if current is None:
                self.failed.emit(
                    "RB-MOT-003", "sin posición real utilizable: no se mueve a ciegas"
                )
                return
            goal = np.radians(np.array([float(value) for value in joint_deg], dtype=float))
            trajectory = self._executor.plan_move_j(np.array(current, dtype=float), goal)
            program = self._executor.compile_program(
                trajectory, program_id=self._next_program_id()
            )
            self._executor.upload_program(program)
            self._executor.run_program()
            self.log.emit(
                "RB-MOT-002",
                {"kind": "MoveJ", "duration": f"{trajectory.duration_s:.2f}"},
            )
            if description:
                self.log.emit("RB-WPT-005", {"detail": description})
        except RobotError as exc:
            self.failed.emit("RB-MOT-003", str(exc))
        except Exception as exc:  # noqa: BLE001 - los límites y la planificación pueden fallar
            self.failed.emit("RB-MOT-003", f"{type(exc).__name__}: {exc}")

    @Slot(int, int, int)
    def jog_step(self, joint_index: int, delta_counts: int, speed_dps: int) -> None:
        """Un paso de jogging directo (`D-88`): sin programa ni EEPROM, para que sea continuo.

        El firmware valida el rango calibrado y el tope de velocidad del eje; si rechaza, el motivo
        llega al registro (no se reintenta a ciegas).
        """
        if self._session is None:
            return
        try:
            self._session.jog_step(int(joint_index), int(delta_counts), int(speed_dps))
        except RobotError as exc:
            self.failed.emit("RB-MOT-003", str(exc))
            return
        except Exception as exc:  # noqa: BLE001 - el paso puede fallar por límites o enlace
            self.failed.emit("RB-MOT-003", f"{type(exc).__name__}: {exc}")

    @Slot(str, float)
    @Slot(str, float, str)
    def cartesian_jog(
        self, axis: str, delta_value: float, reference_frame: str = "user"
    ) -> None:
        """Un paso de jogging en **coordenadas** (`D-95`): cinemática inversa y ejecución sin EEPROM."""
        self._run_cartesian_step(axis, delta_value, reference_frame=reference_frame, speed_pct=None, from_live=False)

    @Slot(str, float, str, object)
    def run_staged_cartesian(
        self,
        axis: str,
        delta_value: float,
        reference_frame: str = "user",
        speed_pct: object = None,
    ) -> None:
        """Movimiento cartesiano incremental desde Bloques en vivo, usando staging sin EEPROM."""
        self._run_cartesian_step(axis, delta_value, reference_frame=reference_frame, speed_pct=speed_pct, from_live=True)

    def _run_cartesian_step(
        self,
        axis: str,
        delta_value: float,
        *,
        reference_frame: str = "user",
        speed_pct: object = None,
        from_live: bool = False,
    ) -> None:
        """Planifica un desplazamiento cartesiano incremental y lo ejecuta en staging temporal."""
        import numpy as np

        from reddobotics_core import (
            CARTESIAN_ROTATION_AXES,
            HRV2_CONFIG,
            CoreError,
            jog_cartesian,
        )

        if self._session is None or self._executor is None:
            msg = "sin sesión: no se puede mover en cartesiano"
            self.failed.emit("RB-MOT-003", msg)
            if from_live:
                self.staged_move_failed.emit(msg)
            return
        backend = self._backend()
        if backend is None:
            msg = "sin modelo del robot: no se puede resolver la cinemática inversa"
            self.failed.emit("RB-MOT-003", msg)
            if from_live:
                self.staged_move_failed.emit(msg)
            return
        current_user = self._current_user_rad()
        if current_user is None:
            msg = "sin posición real utilizable: no se mueve a ciegas"
            self.failed.emit("RB-MOT-003", msg)
            if from_live:
                self.staged_move_failed.emit(msg)
            return
        key = str(axis).strip().upper()
        is_angular = key in CARTESIAN_ROTATION_AXES
        delta_internal = (
            float(np.radians(float(delta_value))) if is_angular else float(delta_value) / 1000.0
        )
        q_user = np.asarray(current_user, dtype=float)
        cfg = HRV2_CONFIG if speed_pct is None else HRV2_CONFIG.with_speed(int(speed_pct))
        try:
            trajectory = jog_cartesian(
                cfg,
                backend,
                HRV2_CONFIG.to_model(q_user),
                q_user,
                key,
                delta_internal,
                reference_frame=reference_frame,
                calibration=self._executor.calibration,
            )
            program = self._executor.compile_program(
                trajectory, program_id=self._next_program_id()
            )
            self._session.program_stage(program)
            self._session.program_run_staged()
        except RobotError as exc:
            self.failed.emit("RB-MOT-003", str(exc))
            if from_live:
                self.staged_move_failed.emit(str(exc))
            return
        except (CoreError, ValueError) as exc:  # noqa: BLE001 - IK, límites y topes pueden fallar
            msg = f"{type(exc).__name__}: {exc}"
            self.failed.emit("RB-MOT-003", msg)
            if from_live:
                self.staged_move_failed.emit(msg)
            return
        if from_live:
            duration_s = float(trajectory.points[-1].time_s) if trajectory.points else 0.0
            goal_deg = (
                tuple(float(v) for v in np.degrees(trajectory.points[-1].q_user_rad))
                if trajectory.points
                else ()
            )
            self.staged_move_planned.emit(duration_s, goal_deg)
            self.staged_move_started.emit()
        unit = "°" if is_angular else "mm"
        ref_label = "Herramienta" if str(reference_frame).lower() == "tool" else "Usuario"
        self.log.emit(
            "RB-MOT-007",
            {"axis": key, "delta": f"{float(delta_value):+.1f} {unit} ({ref_label})"},
        )

    @Slot(object, object, str)
    def run_staged_joints(
        self, joint_deg: object, speed_pct: object = None, description: str = ""
    ) -> None:
        """Ejecuta un MoveJ hacia ``joint_deg`` desde Bloques en vivo, en staging sin EEPROM."""
        import numpy as np

        if self._session is None or self._executor is None:
            msg = "sin sesión: no se puede mover el robot"
            self.failed.emit("RB-MOT-003", msg)
            self.staged_move_failed.emit(msg)
            return
        current = self._current_user_rad()
        if current is None:
            msg = "sin posición real utilizable: no se mueve a ciegas"
            self.failed.emit("RB-MOT-003", msg)
            self.staged_move_failed.emit(msg)
            return
        try:
            goal = np.radians(np.asarray(list(joint_deg), dtype=float))
            sp = None if speed_pct is None else int(speed_pct)
            trajectory = self._executor.plan_move_j(
                np.asarray(current, dtype=float), goal, speed_pct=sp
            )
            program = self._executor.compile_program(
                trajectory, program_id=self._next_program_id()
            )
            self._session.program_stage(program)
            self._session.program_run_staged()
        except RobotError as exc:
            self.failed.emit("RB-MOT-003", str(exc))
            self.staged_move_failed.emit(str(exc))
            return
        except Exception as exc:  # noqa: BLE001 - límites o planificación pueden fallar
            msg = f"{type(exc).__name__}: {exc}"
            self.failed.emit("RB-MOT-003", msg)
            self.staged_move_failed.emit(msg)
            return
        duration_s = float(trajectory.points[-1].time_s) if trajectory.points else 0.0
        goal_deg = tuple(float(v) for v in joint_deg)
        self.staged_move_planned.emit(duration_s, goal_deg)
        self.staged_move_started.emit()

    @Slot(int, float, object)
    def run_staged_single_joint(
        self, joint_index: int, goal_deg: float, speed_pct: object = None
    ) -> None:
        """Mueve una sola articulación al ángulo absoluto ``goal_deg`` en staging sin EEPROM."""
        import numpy as np

        if self._session is None or self._executor is None:
            msg = "sin sesión: no se puede mover el eje"
            self.failed.emit("RB-MOT-003", msg)
            self.staged_move_failed.emit(msg)
            return
        current = self._current_user_rad()
        if current is None:
            msg = "sin posición real utilizable: no se mueve a ciegas"
            self.failed.emit("RB-MOT-003", msg)
            self.staged_move_failed.emit(msg)
            return
        goal_user = list(np.degrees(np.asarray(current, dtype=float)))
        idx = int(joint_index)
        if not 0 <= idx < len(goal_user):
            msg = f"índice de eje inválido: {idx}"
            self.failed.emit("RB-MOT-003", msg)
            self.staged_move_failed.emit(msg)
            return
        goal_user[idx] = float(goal_deg)
        self.run_staged_joints(goal_user, speed_pct=speed_pct, description=f"J{idx + 1}={goal_deg:.1f}°")

    @Slot(object)
    def compile_sequence(self, parts: object) -> None:
        """Compila la secuencia de la interfaz en un programa y lo deja listo (`D-88`).

        `parts` son tramos ya resueltos por la aplicación: ``("move", joint_deg, duration_s)``,
        ``("wait", seconds)``, ``("output", output_id, level)`` (el gripper), ``("led", aro, r, g, b)``
        y ``("loop_start", n)``/``("loop_end",)`` del editor por bloques (`D-92`, `E8`). El movimiento
        se planifica en el **motor compartido** (``plan_sequence``) partiendo de la posición conocida
        del robot y encadenando cada punto con el anterior; los demás tramos se trasladan tal cual, que
        de interpretarlos ya se encarga el compilador. Así el panel de Programas, el editor por bloques
        y el sandbox de Python compilan el mismo programa a partir de los mismos tramos (`EDU-01`).
        """
        if self._executor is None:
            self.failed.emit("RB-PRG-003", "sin sesión: no se puede compilar la secuencia")
            return
        try:
            current = self._current_user_rad()
            if current is None:
                self.failed.emit(
                    "RB-PRG-003", "sin posición real utilizable: no se planifica a ciegas"
                )
                return
            planned = self._executor.plan_sequence(parts, current)
            program = self._executor.compile_sequence(
                planned, program_id=self._next_program_id()
            )
        except RobotError as exc:
            self.failed.emit("RB-PRG-003", str(exc))
            return
        except Exception as exc:  # noqa: BLE001 - planificación y límites pueden fallar
            self.failed.emit("RB-PRG-003", f"{type(exc).__name__}: {exc}")
            return
        self._compiled_program = program
        body = program.instructions_payload()
        self.log.emit(
            "RB-PRG-011",
            {
                "instructions": len(program.instructions),
                "bytes": len(body),
                "crc": f"0x{program.header().crc32:08X}",
            },
        )
        self.program_compiled.emit(
            {
                "program_id": program.program_id,
                "instructions": len(program.instructions),
                "bytes": len(body),
                "crc32": program.header().crc32,
            }
        )

    @Slot()
    def probe_compiled_program(self) -> None:
        """«Probar en el robot»: ejecuta la secuencia compilada **sin** escribir la EEPROM (`D-88`)."""
        if self._session is None or self._compiled_program is None:
            self.failed.emit("RB-PRG-003", "compila la secuencia antes de probarla en el robot")
            return
        try:
            self._session.program_stage(self._compiled_program)
            self._session.program_run_staged()
        except RobotError as exc:
            self.failed.emit("RB-PRG-003", str(exc))
            return
        program = self._compiled_program
        self.log.emit(
            "RB-PRG-012",
            {"instructions": len(program.instructions), "program_id": program.program_id},
        )

    @Slot()
    def upload_compiled_program(self) -> None:
        """«Subir a EEPROM»: guarda la secuencia compilada y verifica releyéndola (`MEM-03`)."""
        if self._executor is None or self._compiled_program is None:
            self.failed.emit("RB-PRG-003", "compila la secuencia antes de subirla")
            return
        try:
            stored = self._executor.upload_program(self._compiled_program)
        except RobotError as exc:
            self.failed.emit("RB-PRG-003", str(exc))
            return
        self.log.emit(
            "RB-PRG-001",
            {"program_id": stored.program_id, "bytes": stored.length,
             "crc": f"0x{stored.crc32:08X}"},
        )
        self.program_info.emit(stored)

    @Slot()
    def run_program(self) -> None:
        self._simple("run", "RB-PRG-004", {"program_id": self._program_id})

    @Slot()
    def pause_program(self) -> None:
        self._simple("pause", "RB-PRG-005", {})

    @Slot()
    def resume_program(self) -> None:
        self._simple("resume", "RB-PRG-006", {})

    @Slot()
    def stop_program(self) -> None:
        self._simple("stop", "RB-PRG-007", {})

    @Slot()
    def emergency_clear(self) -> None:
        if self._session is None:
            return
        try:
            self._session.emergency_clear()
            self.log.emit("RB-SAF-003", {})
        except RobotError as exc:
            self.failed.emit("RB-SAF-004", f"EMERGENCY_CLEAR: {exc}")

    @Slot()
    def selftest(self) -> None:
        if self._session is None:
            return
        try:
            report = self._session.selftest()
            self.log.emit("RB-DIA-001", {"passed": report[0], "failed": report[1]})
        except RobotError as exc:
            self.failed.emit("RB-DIA-001", str(exc))

    @Slot()
    def servo_scan(self) -> None:
        """Pregunta al robot **qué servos están transmitiendo** (`SERVO_SCAN`).

        Es un diagnóstico de solo lectura: no mueve nada. El resultado tipado (ID, modelo y posición
        de cada servo) se publica en `servo_scan_ready` para que la interfaz lo muestre en una
        ventana; el registro guarda el recuento.
        """
        if self._session is None:
            return
        try:
            response = self._session.servo_scan()
            count = int(getattr(response, "count", 0))
            self.log.emit("RB-DIA-002", {"count": count})
            if count < 6:
                self.log.emit("RB-DIA-003", {"detail": f"{count} de 6 servos responden"})
            self.servo_scan_ready.emit(response)
        except RobotError as exc:
            self.failed.emit("RB-DIA-003", str(exc))

    @Slot()
    def refresh_program_info(self) -> None:
        if self._session is None:
            return
        try:
            info = self._session.program_get_info()
            self._program_id = max(1, int(info.program_id))
            self.program_info.emit(info)
        except RobotError as exc:
            self.failed.emit("RB-PRG-003", str(exc))

    # ------------------------------------------------------------------ ayudas
    _program_id = 1

    def _next_program_id(self) -> int:
        """Identificador nuevo por ejecución: el firmware rechaza ``program_id = 0``."""
        self._program_id = (self._program_id % 0xFFFFFFFE) + 1
        return self._program_id

    def _simple(self, name: str, code: str, fields: dict) -> None:
        if self._session is None:
            return
        try:
            getattr(self._session, name)()
            self.log.emit(code, fields)
        except RobotError as exc:
            self.failed.emit("RB-SAF-004", f"{name.upper()}: {exc}")

    def _current_user_rad(self) -> list[float] | None:
        """Posición actual en radianes del **modelo del usuario**, o ``None`` si no se puede afirmar.

        Se devuelve ``None`` en vez de ceros cuando falta un servo o la calibración: mover a ciegas
        desde una posición inventada es exactamente lo que prohíbe `02-robot-safety.md`.
        """
        if self._session is None or self._executor is None:
            return None
        try:
            status = self._session.get_status()
        except RobotError:
            return None
        counts = [None if is_no_reading(value) else int(value) for value in status.joint_counts]
        if any(value is None for value in counts):
            return None
        calibration = self._executor.calibration
        if calibration is None or not calibration.is_valid(HRV2_CONFIG):
            return None
        try:
            return [float(value) for value in calibration.raw_to_user(counts)]
        except Exception:  # noqa: BLE001 - una calibración incoherente no debe mover nada
            return None


def _now_ms() -> float:
    """Reloj monotónico en milisegundos: las latencias se miden, no se estiman."""
    import time

    return time.monotonic() * 1000.0
