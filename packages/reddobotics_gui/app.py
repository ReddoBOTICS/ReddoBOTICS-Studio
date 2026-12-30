"""Aplicación: une pantallas, *shell* y trabajador de sesión.

* crea el `EventLog` compartido y registra en él **todo** lo que pasa;
* decide qué pantalla se muestra (splash → landing → conexión o shell);
* mueve la sesión a un hilo (`SessionWorker`) y conecta las señales de la interfaz a sus *slots*,
  que es lo que garantiza que la ventana nunca se congele por E/S serie;
* traduce el estado real (telemetría, emergencia, calibración) a la **política** de la interfaz.

No planifica ni valida movimiento: eso vive en el motor compartido (`MotionExecutor`) y, en última
instancia, en el firmware.
"""

from __future__ import annotations

import sys
import time
from dataclasses import replace
from pathlib import Path

import numpy as np
from PySide6.QtCore import QObject, QThread, QTimer, Signal, Slot
from PySide6.QtWidgets import QApplication, QFileDialog

from reddobotics_core import (
    HRV2_CONFIG,
    CalibrationError,
    CalibrationSet,
    JointCalibration,
    bundle_root,
    runtime_root,
)
from reddobotics_transport import calibration_from_protocol

from reddobotics.calls import CallError, calls_to_parts, calls_to_playback, describe_calls
from reddobotics_sandbox import build_request

from .blocks import (
    BlockError,
    BlockKind,
    default_blocks_workspace_path,
    load_workspace,
    save_workspace,
)
from .block_runner import BlockLiveRunner
from .calibration_wizard import CalibrationWizard, default_capture
from .python_sandbox import SandboxWorker
from .servo_scan import ServoScanDialog
from .event_log import EventLog
from .session_worker import SessionWorker
from .shell import MainWindow
from .simulation import SimulationPlayer
from .startup import ConnectionScreen, LandingScreen, SplashScreen, brand_logo_icon
from .telemetry import TelemetrySnapshot, serial_label
from .tokens import DEFAULT_THEME, build_qss
from .ui_policy import DISCONNECTED, OFFLINE, RobotUiState, UiMode, UiPolicy
from .data_state import DataState
from reddobotics_core import WaypointError, WaypointStore

__all__ = ["RobotApp", "main"]


POLL_INTERVAL_MS = 500
#: Cadencia del sondeo mientras el asistente de calibración está abierto. Se midió el enlace real
#: en ~8 ms de ida y vuelta, así que 100 ms deja margen de sobra para que la lectura se vea «en
#: vivo» sin cargar el puerto ni el latido (`RB_HEARTBEAT_TIMEOUT_MS` = 1750 ms).
CALIBRATION_POLL_MS = 100
#: Cadencia acelerada durante la ejecución en vivo de Bloques en PC para detectar fin de movimiento
#: y paradas de emergencia con baja latencia sin saturar el puerto serie.
LIVE_BLOCK_POLL_MS = 80
#: Intervalo mínimo entre lecturas del bus para la «Posición en vivo» del asistente. Con los IDs
#: declarados el barrido cuesta ~20 ms (el firmware sondea solo esos, `D-86`), así que se puede leer
#: al ritmo del sondeo sin ocupar el enlace; se deja un margen para no saturar (`D-82`).
BUS_READING_MIN_INTERVAL_S = 0.2
STALE_AFTER_S = 1.5   # por encima de esto el gemelo muestra "datos desactualizados"
MOVE_DURATION_S = 1.5  # duración de cada tramo al simular una secuencia (solo presentación)
#: Salida del gripper en el contrato de instrucciones (`workflow_format.md` §3): OUT1=1, OUT2=2,
#: GRIPPER_OUT=3. El panel de E/S la llama «Gripper OUT» (GPIO27, neumático ON/OFF).
GRIPPER_OUT_ID = 3


def default_calibrations_dir() -> Path:
    """Carpeta `Calibraciones/` junto al ejecutable o en la raíz del proyecto (`CAL-03`).

    La autoridad es la EEPROM del robot: si el archivo y el robot no coinciden, manda el robot.
    """
    return runtime_root() / "Calibraciones"


def default_saved_projects_root() -> Path:
    """Carpeta `Proyectos Guardados/` junto al ejecutable o en la raíz del proyecto."""
    return runtime_root() / "Proyectos Guardados"


def default_blocks_projects_root() -> Path:
    """Carpeta inicial para guardar y abrir programas de Bloques (`Proyectos Guardados/Bloques`)."""
    return default_saved_projects_root() / "Bloques"


def default_python_projects_root() -> Path:
    """Carpeta inicial para guardar y abrir scripts de Python (`Proyectos Guardados/Python`)."""
    return default_saved_projects_root() / "Python"


def ensure_saved_project_folders(root: str | Path | None = None) -> tuple[Path, Path]:
    """Crea `Proyectos Guardados/Bloques` y `Proyectos Guardados/Python` si no existen."""
    base = default_saved_projects_root() if root is None else Path(root)
    blocks_dir = base / "Bloques"
    python_dir = base / "Python"
    blocks_dir.mkdir(parents=True, exist_ok=True)
    python_dir.mkdir(parents=True, exist_ok=True)
    return blocks_dir, python_dir


def calibration_backup_name(calibration: CalibrationSet, when: str) -> str:
    """Nombre de archivo del respaldo, sin caracteres que el sistema no acepte."""
    serial = (calibration.serial or "sin-serie").replace(" ", "").replace(".", "")
    safe = "".join(character for character in serial if character.isalnum() or character in "-_")
    return f"{calibration.robot.lower()}_{safe or 'sin-serie'}_{when}.json"


def _enumerate_ports(lister=None) -> tuple:
    """Enumera los puertos serie con el enumerador inyectado o con el real.

    El único punto del proyecto que toca `pyserial` sigue siendo
    `reddobotics_transport.list_serial_ports`; aquí solo se elige cuál se usa, para que las
    pruebas puedan inyectar uno falso sin hardware.
    """
    if lister is not None:
        return tuple(lister())
    from reddobotics_transport import list_serial_ports

    return tuple(list_serial_ports())


class RobotApp(QObject):
    """Controlador de la aplicación de escritorio."""

    #: IDs de servo por eje que el asistente de calibración declara. Va **en cola** al trabajador
    #: (que vive en otro hilo) para que el barrido del bus ocurra fuera del hilo de la interfaz.
    bus_ids_for_worker = Signal(object)

    def __init__(
        self,
        argv: list[str] | None = None,
        theme: str = DEFAULT_THEME,
        port_lister=None,
        twin_factory=None,
        show_splash: bool = True,
        waypoints_path: str | Path | None = None,
        confirm_exit: bool = True,
        calibrations_dir: str | Path | None = None,
        blocks_workspace_path: str | Path | None = None,
        saved_projects_dir: str | Path | None = None,
    ) -> None:
        super().__init__()
        self._argv = argv if argv is not None else sys.argv
        self._theme = theme
        self._port_lister = port_lister
        self._twin_factory = twin_factory
        self._show_splash = show_splash
        self._confirm_exit = confirm_exit
        # La carpeta del respaldo local se puede inyectar para no tocar `Calibraciones/` en pruebas.

        self.log = EventLog()
        self.window: MainWindow | None = None
        self.splash: SplashScreen | None = None
        self.landing: LandingScreen | None = None
        self.connection: ConnectionScreen | None = None

        self._mode = OFFLINE
        self._snapshot: TelemetrySnapshot | None = None
        self._worker: SessionWorker | None = None
        self._thread: QThread | None = None
        #: Últimas posiciones leídas del bus por el trabajador (ID de servo → counts). Solo se usan
        #: para la lectura en vivo del asistente cuando el robot aún no tiene IDs guardados (`D-82`).
        self._bus_positions: dict[int, int] = {}
        #: Marca de tiempo de la última lectura del bus, para no pedirla más de lo necesario.
        self._last_bus_read_s = 0.0
        #: Estado confirmado del par de los servos («Habilitar robot», `D-86`).
        self._servos_enabled = False
        #: Se intentó cargar el modelo del repositorio una sola vez (no se reintenta en bucle).
        self._model_auto_attempted = False
        #: Secuencia compilada en la aplicación (`D-88`) y estado del jogging continuo.
        self._sequence_compiled = False
        #: Sandbox de Python (`E8`): el proceso que ejecuta el script y qué hacer cuando termine.
        self._python_worker: SandboxWorker | None = None
        self._python_probe_pending = False
        self._python_live_active = False
        self._python_live_hardware = False
        self._python_live_adapter: object | None = None
        self._python_live_speed_pct: int | None = None
        self._python_rpc_pending: dict | None = None
        self._python_rpc_timer = QTimer(self)
        self._python_rpc_timer.setInterval(25)
        self._python_rpc_timer.timeout.connect(self._on_python_rpc_tick)
        self._block_live_runner: BlockLiveRunner | None = None
        self._block_live_adapter: object | None = None
        self._block_live_hardware = False
        #: Estado visual actual de los aros RGB (inferior/izq. y superior/der.) para Bloques y Python.
        self._led_lower_rgb: tuple[int, int, int] = (0, 0, 0)
        self._led_upper_rgb: tuple[int, int, int] = (0, 0, 0)
        self._hw_led_events: list[tuple[float, int, int, int, int]] = []
        self._hw_led_cursor = 0
        self._hw_led_started_ms = 0.0
        self._hw_led_timer = QTimer(self)
        self._hw_led_timer.setInterval(40)
        self._hw_led_timer.timeout.connect(self._on_hw_led_tick)
        self._status_seq = 0
        #: Jogging continuo en curso: `("joint", índice, ±1)` o `("cartesian", eje, ±1)`, o ``None``.
        self._jog_hold: tuple[str, object, int] | None = None
        self._jog_timer = None
        self._jog_active = False
        self._timer = QTimer(self)
        self._timer.setInterval(POLL_INTERVAL_MS)
        self._timer.timeout.connect(self._poll)
        self._program_bytes: int | None = None
        self._local_emergency = False
        # Último puerto con el que se habló (o se intentó): lo usa «Reconectar» en Telemetría.
        # Nunca se adivina un puerto: sin este dato, reconectar avisa en vez de inventar.
        self._last_port = ""
        # INFO del robot: la telemetría lo necesita para decir modelo/serie/fw en cada muestra.
        self._last_info = None
        # Puntos guardados (posición con nombre) y reproductor de simulación del gemelo. La ruta se
        # puede inyectar para no tocar `assets/waypoints.json` en las pruebas.
        self._waypoints = WaypointStore(waypoints_path)
        self._waypoints.load()
        self._blocks_workspace_path: Path | None = (
            Path(blocks_workspace_path)
            if blocks_workspace_path is not None
            else (None if self._argv == ["test"] else default_blocks_workspace_path())
        )
        self._blocks_projects_dir, self._python_projects_dir = ensure_saved_project_folders(
            saved_projects_dir
        )
        self._sim_player: SimulationPlayer | None = None
        # Calibración leída del robot: es lo único que permite pasar counts a grados de usuario.
        self._calibration = None
        #: Última calibración **adoptada** (válida) y respaldo local (`Calibraciones/`, `CAL-03`).
        self._last_calibration: CalibrationSet | None = None
        self._calibrations_dir = (
            Path(calibrations_dir) if calibrations_dir is not None else default_calibrations_dir()
        )
        #: Asistente «Calibrar robot» (`CAL-01`). Mientras está abierto, el sondeo se acelera para
        #: que la lectura se vea en vivo; sigue habiendo **un solo** sondeo (`_timer` se para).
        self._wizard: CalibrationWizard | None = None
        self._wizard_timer = QTimer(self)
        self._wizard_timer.setInterval(CALIBRATION_POLL_MS)
        self._wizard_timer.timeout.connect(self._poll)

    # ------------------------------------------------------------------ pantallas
    def start(self) -> int:
        """Crea la aplicación Qt y arranca el flujo de pantallas."""
        from .icons import IconSet

        app = QApplication.instance() or QApplication(self._argv)
        app.setApplicationName("ReddoBOTICS Studio")
        app.setOrganizationName("ReddoBOTICS")
        app.setWindowIcon(brand_logo_icon(64))
        if self._show_splash:
            self.show_splash()
        else:
            self.show_landing()
        return app.exec()

    def show_splash(self) -> SplashScreen:
        self.splash = SplashScreen(self._theme)
        self.splash.set_status("Preparando el entorno…")
        self.splash.setFixedSize(720, 480)
        self.splash.show()
        QTimer.singleShot(1200, self.show_landing)
        return self.splash

    def show_landing(self) -> LandingScreen:
        if self.splash is not None:
            self.splash.close()
            self.splash = None
        self.landing = LandingScreen(self._theme)
        self.landing.connect_requested.connect(self.show_connection)
        self.landing.offline_requested.connect(self.start_offline)
        self.landing.theme_changed.connect(self.set_theme)
        self.landing.setFixedSize(880, 520)
        self.landing.show()
        return self.landing

    def show_connection(self) -> ConnectionScreen:
        if self.landing is not None:
            self.landing.hide()
        if self.connection is not None:
            self.connection.close()
            self.connection = None
        self.connection = ConnectionScreen(self._port_lister, self._theme, parent=self.window)
        self.connection.ports_refreshed.connect(self._on_ports_refreshed)
        self.connection.connect_requested.connect(self.connect_to_port)
        self.connection.cancel_requested.connect(self._on_cancel_connection)
        self.connection.rejected.connect(self._on_cancel_connection)
        self.connection.setFixedSize(640, 420)
        self.connection.show()
        return self.connection

    def start_offline(self) -> MainWindow:
        """Modo `OFFLINE_SIMULATION`: ninguna orden llega al robot."""
        self._mode = OFFLINE
        self.log.add("RB-UI-002", detail_fields={"mode": "SIMULACIÓN OFFLINE"})
        window = self._ensure_window()
        window.set_mode(OFFLINE, "sin robot · simulación")
        self._apply_policy()
        return window

    @Slot()
    def on_mode_switch_requested(self, *, confirmed: bool | None = None) -> bool:
        """Cambia entre simulación offline y robot físico tras confirmar con el usuario."""
        target_mode = OFFLINE if self._mode in (UiMode.CONNECTED, DISCONNECTED) else UiMode.CONNECTED
        if confirmed is None:
            if self.window is None:
                return False
            if not self.window.confirm_mode_switch(target_mode):
                return False
        elif not confirmed:
            return False

        if target_mode == OFFLINE:
            self.switch_to_offline()
            return True
        self._stop_blocks_live(send_stop=False)
        self._stop_python_live(send_stop=False)
        self._stop_hw_led_schedule()
        if self._sim_player is not None and self._sim_player.is_playing():
            self._sim_player.stop()
        self._reset_led_rings()
        self.show_connection()
        return True

    def switch_to_offline(self) -> MainWindow:
        """Cierra la sesión serie actual y pasa la ventana abierta a `SIMULACIÓN OFFLINE`."""
        was_connected = self._mode == UiMode.CONNECTED
        self._stop_blocks_live(send_stop=was_connected)
        self._stop_python_live(send_stop=was_connected)
        self._stop_hw_led_schedule()
        if self._sim_player is not None and self._sim_player.is_playing():
            self._sim_player.stop()
        self._reset_led_rings()
        self._timer.stop()
        self._timer.setInterval(POLL_INTERVAL_MS)
        self._wizard_timer.stop()
        if self._wizard is not None:
            self._wizard.close()
        if self._worker is not None:
            try:
                self._worker.close()
            except Exception:  # noqa: BLE001
                pass
        if self._thread is not None:
            self._thread.quit()
            self._thread.wait(2000)
            self._thread = None
            self._worker = None
        else:
            self._worker = None
        self._snapshot = None
        self._servos_enabled = False
        self._last_info = None
        self._program_bytes = None
        self._sequence_compiled = False
        self._calibration = None
        self._local_emergency = False
        self._mode = OFFLINE
        self.log.add("RB-UI-002", detail_fields={"mode": "SIMULACIÓN OFFLINE"})
        window = self._ensure_window()
        window.close_emergency_overlay()
        window.set_telemetry(None)
        window.set_program_usage(None)
        window.set_mode(OFFLINE, "sin robot · simulación")
        self._apply_policy()
        return window

    def _prepare_window(self) -> MainWindow:
        """Construye la ventana y la cablea **sin** mostrarla ni cerrar las pantallas de arranque.

        Se separa de `_ensure_window()` para poder pagar el coste de construcción (medido:
        3156 ms) **antes** de abrir la sesión serie, que es lo que exige el latido del firmware.
        """
        if self.window is None:
            self.window = MainWindow(
                self.log,
                twin_factory=self._twin_factory,
                theme=self._theme,
                confirm_exit=self._confirm_exit,
            )
            self._wire_window(self.window)
            self._restore_model()
        return self.window

    def _ensure_window(self) -> MainWindow:
        window = self._prepare_window()
        if self.landing is not None:
            self.landing.close()
            self.landing = None
        if self.connection is not None:
            self.connection.close()
            self.connection = None
        window.showMaximized()  # ventana maximizada (GUI-03)
        return window

    # ------------------------------------------------------------------ conexión
    def connect_to_port(self, port: str) -> None:
        """Abre el puerto y hace el handshake, **después** de preparar la vista.

        El orden importa y está medido: construir la ventana principal y (si la hay) cargar el
        modelo del gemelo bloquea el hilo de la interfaz **3156 ms** con el robot físico. Si eso
        ocurre con la sesión ya abierta, el PC deja de enviar latidos, el firmware cierra la
        sesión a los 1750 ms (`RB_HEARTBEAT_TIMEOUT_MS`) y la primera telemetría llega a un
        enlace muerto: el registro mostraba «Sesión establecida» y tres segundos después
        «Timeout de heartbeat». Preparar la ventana antes de abrir la sesión elimina ese hueco.

        El puerto **no** se toca desde el hilo de la interfaz en ningún otro sitio.
        """
        self._last_port = port
        if self.connection is not None:
            self.connection.set_status("PREPARANDO LA VISTA…", "ChipAttention")
        self._prepare_window()
        if self.connection is not None:
            self.connection.set_status(f"CONECTANDO A {port}…", "ChipAttention")
        self._start_worker()
        assert self._worker is not None
        self._worker.open(port, 115200)

    def _start_worker(self) -> None:
        if self._thread is not None:
            return
        thread = QThread()
        worker = SessionWorker()
        worker.moveToThread(thread)
        self._attach_worker(worker)
        thread.start()
        self._worker = worker
        self._thread = thread

    def _attach_worker(self, worker: SessionWorker) -> None:
        """Conecta las señales del trabajador a la aplicación.

        Separado de `_start_worker()` para poder probar el flujo completo **sin** puerto serie: las
        pruebas inyectan un trabajador con la sesión del *fake* de firmware y reutilizan este mismo
        cableado, en vez de repetirlo (y de que se desincronice).
        """
        worker.connected.connect(self._on_connected)
        worker.info_ready.connect(self._on_info)
        worker.status_ready.connect(self._on_status)
        worker.program_info.connect(self._on_program_info)
        worker.calibration_ready.connect(self._on_calibration)
        worker.calibration_written.connect(self._on_calibration_written)
        worker.servo_scan_ready.connect(self._on_servo_scan)
        # Lecturas del bus para el asistente: el trabajador las pide en **su** hilo (`D-82`).
        worker.bus_positions_ready.connect(self._on_bus_positions)
        worker.servo_enable_changed.connect(self._on_servo_enable_changed)
        worker.program_compiled.connect(self._on_program_compiled)
        if hasattr(worker, "staged_move_planned"):
            worker.staged_move_planned.connect(self._on_staged_move_planned)
        if hasattr(worker, "staged_move_started"):
            worker.staged_move_started.connect(self._on_staged_move_started)
        if hasattr(worker, "staged_move_failed"):
            worker.staged_move_failed.connect(self._on_staged_move_failed)
        self.bus_ids_for_worker.connect(worker.set_bus_readings_ids)
        worker.event.connect(self._on_session_event)
        worker.failed.connect(self._on_failed)
        worker.log.connect(self._on_worker_log)
        worker.closed.connect(self._on_closed)

    def worker(self) -> SessionWorker | None:
        return self._worker

    @Slot(object)
    def _on_connected(self, _session_id: object) -> None:
        self._mode = UiMode.CONNECTED
        window = self._ensure_window()
        window.set_mode(UiMode.CONNECTED)
        panel = window.panel("telemetry")
        if hasattr(panel, "set_port"):
            panel.set_port(self._last_port)  # habilita «Reconectar» con un puerto conocido
        self._timer.start()
        self._poll()

    @Slot(object)
    def _on_info(self, info: object) -> None:
        # Se guarda para que cada muestra de telemetría pueda decir de qué robot es, y para que
        # la serie vacía de un chip sin programar se muestre como texto y no como un hueco.
        self._last_info = info
        serial = serial_label(info.serial)
        identity = f"{info.model} · serie {serial}"
        if self.window is not None:
            self.window.set_mode(self._mode, identity)
            panel = self.window.panel("telemetry")
            if hasattr(panel, "set_port"):
                panel.set_port(self._last_port)
        if self.connection is not None:
            self.connection.set_identification(
                f"{info.model}\nserie {serial}\n"
                f"fabricado {info.mfg_date or '—'} en {info.mfg_place or '—'}\n"
                f"fw {info.fw_major}.{info.fw_minor}.{info.fw_patch} · protocolo v{info.proto_version}"
            )
            self.connection.set_status("CONECTADO", "ChipOk")

    @Slot(object, float)
    def _on_status(self, status: object, latency_ms: float) -> None:
        self._status_seq += 1
        self._snapshot = TelemetrySnapshot(
            status=status,
            # El `INFO` del handshake viaja con cada muestra: sin él, el panel de telemetría
            # nunca podía decir modelo, serie ni versión del firmware.
            info=self._last_info,
            received_at=time.monotonic(),
            latency_ms=latency_ms,
            port=None if self._worker is None else self._worker.port(),
        )
        if self.window is not None:
            self.window.set_telemetry(self._snapshot)
        # El asistente de calibración recibe cada muestra: sus barras siguen la posición real y el
        # mínimo/máximo se registran en cuanto llega. Las posiciones que `STATUS` no puede dar (robot
        # sin IDs guardados) las añade `_wizard_readings` desde la lectura del bus (`D-82`).
        readings = self._wizard_readings()
        if readings is not None and self._wizard is not None:
            self._wizard.set_readings(readings)
        self._apply_policy()

    @Slot(object)
    def _on_program_info(self, info: object) -> None:
        self._program_bytes = int(info.length) if info.valid else None
        if self.window is not None:
            self.window.set_program_usage(self._program_bytes)

    @Slot(object)
    def _on_calibration(self, data: object) -> None:
        """Guarda la calibración que se usará para traducir los `counts` de telemetría.

        Puede llegar como calibración del **núcleo** (lo normal: el trabajador adopta el bloque y
        publica el `CalibrationSet`) o como el mensaje del protocolo (al leer el robot). Se normaliza
        a la del núcleo: con el mensaje crudo, `counts_to_user` no existe y el gemelo se quedaba
        «sin posición» sin decir por qué (`D-86`).
        """
        from reddobotics_core import HRV2_CONFIG as _CONFIG
        from reddobotics_transport import calibration_from_protocol

        if data is not None and not hasattr(data, "counts_to_user"):
            data = calibration_from_protocol(
                data,
                robot=_CONFIG.name,
                names=tuple(spec.name for spec in _CONFIG.joints),
            )
        self._calibration = (
            data.with_direction(_CONFIG)
            if data is not None and hasattr(data, "with_direction")
            else data
        )  # mismo signo efectivo que MotionExecutor para telemetría y jogging continuo
        if self.window is None or not hasattr(data, "counts_to_user"):
            return
        self.window.panel("calibration").set_values(
            [
                (joint.min_counts, joint.max_counts, joint.zero_offset, joint.sign)
                for joint in data.joints
            ]
        )

    @Slot(object)
    def _on_session_event(self, event: object) -> None:
        name = getattr(event, "name", "")
        if name == "emergency":
            payload = getattr(event, "payload", None)
            self._on_emergency_changed(
                bool(getattr(payload, "latched", 0)), bool(getattr(payload, "level", 0))
            )
        elif name == "execute_request":
            if self.window is not None:
                self.window.show_execute_dialog("botón físico del robot")
                self.log.add("RB-SAF-008", detail_fields={"source": "botón físico"})
        elif name == "link_lost":
            self.log.add("RB-LNK-002", detail_fields={})
            self._on_closed()

    @Slot(str, str)
    def _on_failed(self, code: str, message: str) -> None:
        """Registra un fallo venido del trabajador.

        El trabajador manda **texto ya redactado**, no campos sueltos, así que el mismo texto
        honesto se coloca en los campos genéricos que usan las plantillas del catálogo
        (`{reason}`, `{detail}`, `{port}`) y, si el mensaje empieza por «COMANDO: motivo», el
        nombre real del comando va a `{command}`. Ningún campo se rellena con algo inventado: si
        un código nuevo necesitara otro campo, el registro diría cuál falta.
        """
        command = "comando"
        head, separator, _tail = message.partition(": ")
        if separator and len(head) <= 32 and " " not in head:
            command = head
        # Un fallo de compilación cancela la ejecución que estuviera esperando: el programa del script
        # de Python no se ejecuta a medias ni con el anterior.
        self._python_probe_pending = False
        fields = {
            "reason": message,
            "detail": message,
            "port": self._last_port,
            "command": command,
        }
        self.log.add(code, detail_fields=fields)
        if self._wizard is not None and code in ("RB-CAL-003", "RB-LNK-002", "RB-SAF-004"):
            # El asistente tiene que enterarse del fallo: si la escritura se rechazó, su botón no
            # puede quedarse diciendo «guardado».
            self._wizard.on_saved(False, f"{code}: {message}")
        if self.connection is not None:
            self.connection.set_busy(False)
            self.connection.set_status(f"FALLO: {message}", "ChipError")
        self._refresh_log_views()

    @Slot(str, dict)
    def _on_worker_log(self, code: str, fields: dict) -> None:
        self.log.add(code, detail_fields=fields)
        self._refresh_log_views()

    @Slot()
    def _on_closed(self) -> None:
        """La sesión se cerró: la interfaz deja de decir que está conectada.

        Defecto real (sesión de uso con el robot físico): tras perderse el enlace, la aplicación
        seguía mostrando «CONECTADO AL ROBOT» y ningún comando funcionaba, sin explicar por qué.
        Ahora el modo pasa a «sin conexión» y el panel de telemetría ofrece reconectar.
        """
        self._timer.stop()
        self._timer.setInterval(POLL_INTERVAL_MS)
        self._wizard_timer.stop()
        self._stop_blocks_live(send_stop=False)
        self._snapshot = None
        if self._mode == UiMode.CONNECTED:
            self._mode = DISCONNECTED
        if self._wizard is not None:
            # Sin sesión, las barras no pueden seguir diciendo «en vivo».
            self._wizard.close()
        if self.window is not None:
            self.window.set_telemetry(None)
            self.window.cancel_execute_dialog()  # la solicitud se cancela, no se ejecuta sola
            self.window.set_mode(self._mode)
            panel = self.window.panel("telemetry")
            if hasattr(panel, "set_port"):
                panel.set_port(self._last_port)
        self._apply_policy()

    # ------------------------------------------------------------------ enlace
    @Slot()
    def on_reconnect_requested(self) -> None:
        """Vuelve a abrir el último puerto conocido («Reconectar» en Telemetría)."""
        if not self._last_port:
            self.log.add("RB-LNK-003", detail_fields={})
            self._refresh_log_views()
            return
        self.connect_to_port(self._last_port)

    @Slot()
    def on_ports_refresh_requested(self) -> None:
        """Reenumera los puertos desde Telemetría. Solo enumera: **no** reconecta solo."""
        ports = _enumerate_ports(self._port_lister)
        self.log.add("RB-LNK-006", detail_fields={"count": len(ports)})
        present = None
        if self._last_port:
            present = any(getattr(port, "device", str(port)) == self._last_port for port in ports)
        if not ports:
            self.log.add("RB-LNK-003", detail_fields={})
        elif present is False:
            # Decir la verdad útil: el puerto que se estaba usando ya no está.
            self.log.add("RB-LNK-003", detail_fields={})
        if self.window is not None:
            panel = self.window.panel("telemetry")
            if hasattr(panel, "set_ports_result"):
                panel.set_ports_result(len(ports), present)
        self._refresh_log_views()

    def _on_ports_refreshed(self, count: int) -> None:
        self.log.add("RB-LNK-006", detail_fields={"count": count})
        if count == 0:
            self.log.add("RB-LNK-003", detail_fields={})

    def _on_cancel_connection(self) -> None:
        if self.connection is not None:
            self.connection.close()
            self.connection = None
        if self.landing is not None:
            self.landing.show()

    # ------------------------------------------------------------------ política
    def ui_state(self) -> RobotUiState:
        """Estado real de la interfaz, tal y como lo ve la política."""
        status = None if self._snapshot is None else self._snapshot.status
        age = None if self._snapshot is None else self._snapshot.age_s(time.monotonic())
        return RobotUiState(
            mode=self._mode,
            session_state="LOST" if self._snapshot is None else "OPERATIONAL",
            calibrated=bool(status.calibrated) if status is not None else False,
            emergency_latched=(
                bool(status.emergency_latched) if status is not None else self._local_emergency
            ),
            emergency_level=bool(status.emergency_level) if status is not None else False,
            program_valid=self._program_bytes is not None,
            sequence_compiled=self._sequence_compiled,
            program_running=bool(status is not None and status.state == 5),  # RUNNING
            program_paused=bool(status is not None and status.state == 6),   # PAUSED
            model_loaded=self._model_loaded(),
            telemetry_age_s=age,
        )

    def policy(self) -> UiPolicy:
        return UiPolicy(state=self.ui_state(), stale_after_s=STALE_AFTER_S)

    def _apply_policy(self) -> None:
        if self.window is None:
            return
        policy = self.policy()
        self.window.set_policy(policy)
        self.window.set_servo_enable_state(self._servos_enabled)
        self._apply_twin_positions(policy)
        if policy.requires_emergency_modal():
            self.window.show_emergency_overlay(not self.ui_state().emergency_level)
        else:
            self.window.close_emergency_overlay()

    def _apply_twin_positions(self, policy: UiPolicy | None = None) -> None:
        """Mueve el gemelo con la posición **real** de los servos (`D-86`).

        Es lo que hace útil el robot sin habilitar: mientras los servos están libres, se mueve el brazo
        a mano y el gemelo lo sigue. Se toma la posición de la telemetría + la calibración del robot
        (nunca se inventa) y solo se dibuja si el dato es de fiar; durante una simulación manda el
        reproductor y no se toca.
        """
        sim_playing = self._sim_player is not None and self._sim_player.is_playing()
        if self.window is None or sim_playing or self._is_twin_simulation_active():
            return
        policy = policy or self.policy()
        if policy.data_state() is not DataState.REAL:
            return  # sin dato fiable (o con modelo ausente) no se dibuja una pose inventada
        degrees = self._joint_deg_from_telemetry()
        if degrees is None:
            return
        from reddobotics_core import HRV2_CONFIG

        q_model = HRV2_CONFIG.to_model(np.radians(np.asarray(degrees, dtype=float)))
        self.window.twin.set_joint_positions(q_model, DataState.REAL, policy.twin_age_s())
        self._update_cartesian_position_label()

    def _load_default_model(self) -> bool:
        """Carga el modelo del robot incluido en el repositorio si no hay ninguno cargado.

        Petición del propietario: al conectar el robot el gemelo debe aparecer sin importar el URDF a
        mano. Se busca un paquete válido (con `manifest.json` y su URDF) en `assets/robot_models/`; si
        no hay ninguno, se registra el motivo y **no** se dibuja un modelo inventado. El gestor de
        modelos sigue disponible para elegir otro.
        """
        if self.window is None or self._model_loaded() or self._model_auto_attempted:
            return False
        self._model_auto_attempted = True
        from .model_manager import default_models_root, discover_model_packages

        roots: list[Path] = [default_models_root()]
        bundled = bundle_root() / "assets" / "robot_models"
        if bundled not in roots:
            roots.append(bundled)
        existing = [r for r in roots if r.is_dir()]
        if not existing:
            self.log.add("RB-MDL-003", detail_fields={"reason": f"no existe {roots[0]}"})
            return False
        for root in existing:
            for package in discover_model_packages(root):
                if self.load_model_package(package):
                    self.log.add(
                        "RB-MDL-005", detail_fields={"name": package.name, "mode": "automático"}
                    )
                    return True
        return False

    def _model_loaded(self) -> bool:
        """True si el gemelo tiene un modelo cargado.

        `model_path` es una **propiedad** del gemelo (no un método): llamarla como método fue un
        defecto real que solo apareció al ejecutar la aplicación, porque el gemelo falso de las
        pruebas la definía como método. La prueba de paridad del doble (`test_gui_shell`) evita que
        vuelva a pasar.
        """
        twin = None if self.window is None else self.window.twin
        if twin is None or not hasattr(twin, "model_path"):
            return False
        return twin.model_path is not None

    # ------------------------------------------------------------------ intenciones
    def _wire_window(self, window: MainWindow) -> None:
        """Conecta las señales del shell y de los paneles al trabajador (hilo aparte)."""
        window.theme_changed.connect(self.set_theme)
        window.emergency_requested.connect(self.on_emergency_requested)
        window.emergency_clear_requested.connect(self.on_emergency_clear)
        window.execute_answered.connect(self.on_execute_answered)
        window.disconnect_requested.connect(self.disconnect)
        window.mode_switch_requested.connect(self.on_mode_switch_requested)
        window.model_requested.connect(self.on_model_requested)
        window.servo_enable_toggled.connect(self.on_servo_enable_toggled)

        panels = window.panels
        panels["io"].output_requested.connect(
            lambda oid, value: self._to_worker("set_output", oid, value)
        )
        panels["stepper"].enable_requested.connect(
            lambda value: self._to_worker("set_stepper_enable", value)
        )
        panels["stepper"].move_requested.connect(
            lambda steps, speed: self._to_worker("move_stepper", steps, speed)
        )
        panels["rgb"].led_requested.connect(self.on_rgb_led_requested)
        panels["calibration"].read_requested.connect(lambda: self._to_worker("read_calibration"))
        # La tabla del panel entrega **números**; quien los convierte en una `CalibrationSet`
        # validada es la aplicación, en un solo sitio, y la escritura pasa por el mismo camino que
        # la del asistente (`CAL-02`).
        panels["calibration"].write_requested.connect(self.on_calibration_write_requested)
        panels["calibration"].wizard_requested.connect(self.on_calibration_wizard_requested)
        panels["jog"].jog_requested.connect(self.on_jog_requested)
        panels["jog"].jog_hold_started.connect(self.on_jog_hold_started)
        panels["jog"].jog_hold_stopped.connect(self.on_jog_hold_stopped)
        # Jogging cartesiano (`D-95`): mueve el extremo del brazo en X, Y o Z; mismo botón de mantener
        # pulsado y mismo criterio de tramos continuos que el articular.
        panels["jog"].cartesian_jog_requested.connect(self.on_cartesian_jog_requested)
        panels["jog"].cartesian_jog_hold_started.connect(self.on_cartesian_jog_hold_started)
        panels["jog"].stop_requested.connect(self.on_stop_requested)
        panels["jog"].waypoint_save_requested.connect(self.on_waypoint_save_requested)
        panels["jog"].go_home_requested.connect(self.on_go_home_requested)
        panels["waypoints"].jump_requested.connect(self.on_waypoint_jump_requested)
        panels["waypoints"].delete_requested.connect(self.on_waypoint_delete_requested)
        panels["coordinates"].read_current_requested.connect(
            self.on_coordinates_read_current_requested
        )
        panels["coordinates"].verify_requested.connect(self.on_coordinates_verify_requested)
        panels["coordinates"].move_requested.connect(self.on_coordinates_move_requested)
        panels["coordinates"].save_requested.connect(self.on_coordinates_save_requested)
        panels["programs"].run_requested.connect(lambda: self._to_worker("run_program"))
        panels["programs"].compile_requested.connect(self.on_program_compile_requested)
        panels["programs"].upload_requested.connect(
            lambda: self._to_worker("upload_compiled_program")
        )
        panels["programs"].probe_requested.connect(self.on_program_probe_requested)
        panels["programs"].pause_requested.connect(lambda: self._to_worker("pause_program"))
        panels["programs"].resume_requested.connect(lambda: self._to_worker("resume_program"))
        panels["programs"].stop_requested.connect(lambda: self._to_worker("stop_program"))
        panels["programs"].upload_requested.connect(lambda: self._to_worker("refresh_program_info"))
        panels["programs"].simulate_requested.connect(self.on_program_simulate_requested)
        panels["programs"].stop_simulation_requested.connect(self.on_program_stop_simulation_requested)
        panels["programs"].sequence_changed.connect(self.on_sequence_changed)
        # Editor por bloques (E8): compila al **mismo** programa y se prueba sin guardar (`EDU-01`,
        # `EDU-02`). El «sandbox» de bloques no ejecuta código: los bloques son datos.
        panels["blocks"].compile_requested.connect(self.on_blocks_compile_requested)
        panels["blocks"].probe_requested.connect(self.on_blocks_probe_requested)
        panels["blocks"].simulate_requested.connect(self.on_blocks_simulate_requested)
        panels["blocks"].stop_simulation_requested.connect(
            self.on_blocks_stop_requested
        )
        panels["blocks"].save_requested.connect(self.on_blocks_save_requested)
        panels["blocks"].load_requested.connect(self.on_blocks_load_requested)
        panels["blocks"].blocks_changed.connect(self.on_blocks_changed)
        if self._blocks_workspace_path is not None and self._blocks_workspace_path.is_file():
            try:
                panels["blocks"].set_workspace(load_workspace(self._blocks_workspace_path))
            except BlockError as exc:
                self.log.add("RB-EDU-002", detail_fields={"reason": str(exc)})
        # Sandbox de Python (E8): el script se ejecuta en un **proceso aparte** y solo construye el
        # programa. Los tres botones arrancan el mismo sandbox; lo que cambia es qué se hace después
        # con lo que el script pidió (`EDU-03`).
        panels["python"].check_requested.connect(lambda: self.on_python_requested("check"))
        panels["python"].simulate_requested.connect(lambda: self.on_python_requested("simulate"))
        panels["python"].execute_requested.connect(lambda: self.on_python_requested("execute"))
        panels["python"].stop_requested.connect(self.on_python_stop_requested)
        panels["python"].save_requested.connect(self.on_python_save_requested)
        panels["python"].load_requested.connect(self.on_python_load_requested)
        panels["python"].script_changed.connect(self.on_python_script_changed)
        panels["diagnostics"].selftest_requested.connect(lambda: self._to_worker("selftest"))
        panels["diagnostics"].servo_scan_requested.connect(lambda: self._to_worker("servo_scan"))
        # Enlace desde Telemetría: reconectar y reenumerar puertos sin volver a la pantalla de
        # inicio (petición del propietario tras usar el robot físico).
        panels["telemetry"].reconnect_requested.connect(self.on_reconnect_requested)
        panels["telemetry"].ports_refresh_requested.connect(self.on_ports_refresh_requested)
        panels["telemetry"].servo_scan_requested.connect(self.on_servo_scan_requested)

        window.grid_toggled.connect(self.on_grid_toggled)
        window.view_reset_requested.connect(self.on_view_reset_requested)
        window.twin_sync_requested.connect(self.on_twin_sync_requested)
        # El modelo del robot viene con el repositorio: se carga solo para no importarlo a mano.
        self._sync_led_indicators()
        self._load_default_model()
        self._refresh_waypoints()

    # ------------------------------------------------------------------ gemelo y puntos
    def on_grid_toggled(self, visible: bool) -> None:
        """Enciende o apaga la cuadrícula del gemelo (solo visualización)."""
        if self.window is not None and hasattr(self.window.twin, "set_grid_visible"):
            self.window.twin.set_grid_visible(visible)
            self.log.add("RB-UI-006", detail_fields={
                "detail": "cuadrícula activada" if visible else "cuadrícula oculta"
            })

    def on_view_reset_requested(self) -> None:
        """Vuelve al encuadre inicial de la cámara. No toca posiciones ni envía nada."""
        if self.window is not None and hasattr(self.window.twin, "reset_view"):
            self.window.twin.reset_view()
            self.log.add("RB-UI-007", detail_fields={})

    def on_twin_sync_requested(self) -> None:
        """Refresca la lectura de posiciones y sincroniza el gemelo digital con el robot."""
        if self._sim_player is not None and self._sim_player.is_playing():
            self._sim_player.stop()
        if self._block_live_runner is not None and not self._block_live_hardware:
            self._stop_blocks_live(send_stop=False)
        if self._python_live_active and not self._python_live_hardware:
            self._stop_python_live(send_stop=False)
        if self._mode == UiMode.CONNECTED and self._worker is not None:
            self._worker.poll()
            ids = self._bus_read_ids()
            if any(ids):
                self._worker.set_bus_readings_ids(ids)
                self._worker.read_bus()
            self._apply_twin_positions()
            self.log.add(
                "RB-UI-006",
                detail_fields={"detail": "gemelo sincronizado con la posición actual del robot"},
            )
            return
        self._update_cartesian_position_label()
        self.log.add(
            "RB-UI-006",
            detail_fields={"detail": "lectura de posiciones del gemelo actualizada"},
        )

    def current_joint_deg(self) -> tuple[float, ...] | None:
        """Posición actual en **grados de usuario**: del gemelo si hay modelo, si no de telemetría.

        Devuelve ``None`` cuando no hay de dónde leerla: nunca se inventa una posición.
        """
        twin = None if self.window is None else getattr(self.window, "twin", None)
        if twin is not None and getattr(twin, "model_path", None) is not None:
            q_model = twin.joint_positions() if hasattr(twin, "joint_positions") else None
            if q_model is not None:
                from reddobotics_core import HRV2_CONFIG

                return tuple(float(value) for value in np.degrees(HRV2_CONFIG.to_user(q_model)))
        return self._joint_deg_from_telemetry()

    def _joint_deg_from_telemetry(self) -> tuple[float, ...] | None:
        """Grados de usuario a partir de los `counts` de telemetría y la calibración del robot.

        Si el firmware informa un eje como «no disponible», **no** hay posición: devolver un cero
        sería presentar como medido algo que no lo está.
        """
        if self._snapshot is None or self._calibration is None:
            return None
        counts: list[int | None] = list(self._snapshot.joint_counts())
        # Con los servos **libres** (brazo movido a mano) manda la lectura del bus, que es más rápida
        # (~5 Hz frente a ~2 Hz del sondeo): era la causa del movimiento a tirones. Con los servos
        # rígidos se usa `STATUS`, que es el dato que el firmware ya tiene de sus ejes calibrados.
        prefer_bus = (not self._servos_enabled) or self._jog_active
        for index, joint in enumerate(getattr(self._calibration, "joints", ())):
            if index >= len(counts):
                continue
            if counts[index] is not None and not prefer_bus:
                continue
            position = self._bus_positions.get(int(getattr(joint, "servo_id", 0) or 0))
            if position is not None and 0 <= position <= 4095:
                counts[index] = int(position)
        if any(value is None for value in counts):
            return None
        try:
            q_user = self._calibration.counts_to_user([int(value) for value in counts])
        except Exception:  # noqa: BLE001 - calibración no aplicable: sin posición
            return None
        return tuple(float(value) for value in np.degrees(q_user))

    def _refresh_waypoints(self) -> None:
        """Vuelve a pintar los puntos en la barra lateral y en el selector de Programas."""
        if self.window is None:
            return
        message = ""
        if self._waypoints.last_error:
            message = (
                "No se pudo leer el archivo de puntos; se empieza con la lista vacía. "
                "No se ha sobrescrito nada."
            )
            self.log.add("RB-WPT-004", detail_fields={"reason": self._waypoints.last_error})
            self._waypoints.last_error = ""
        items = self._waypoints.waypoints()
        self.window.panels["waypoints"].set_waypoints(items, message)
        self.window.panels["programs"].set_waypoints(items)
        self.window.panels["blocks"].set_waypoints(items)
        self.window.panels["python"].set_waypoints(items)
        self._apply_policy()  # «Ir a» depende de que haya puntos

    def _save_waypoint_degrees(
        self, name: str, joint_deg: tuple[float, ...], *, clear_panel: str = "jog"
    ) -> bool:
        try:
            waypoint = self._waypoints.add(name, joint_deg)
        except (WaypointError, OSError) as exc:
            self.log.add("RB-WPT-003", detail_fields={"reason": str(exc)})
            return False
        self.log.add("RB-WPT-001", detail_fields={
            "name": waypoint.name,
            "angles": ", ".join(f"{value:+.1f}°" for value in waypoint.joint_deg),
        })
        if self.window is not None:
            panel = self.window.panels.get(clear_panel)
            if panel is not None and hasattr(panel, "clear_name"):
                panel.clear_name()
        self._refresh_waypoints()
        return True

    def on_waypoint_save_requested(self, name: str) -> None:
        """Guarda la posición actual con un nombre (dato de la aplicación, no del robot)."""
        joint_deg = self.current_joint_deg()
        if joint_deg is None:
            self.log.add("RB-WPT-003", detail_fields={
                "reason": "no hay posición que guardar: carga un modelo o conecta el robot"
            })
            return
        self._save_waypoint_degrees(name, tuple(float(v) for v in joint_deg), clear_panel="jog")

    def on_coordinates_read_current_requested(self) -> None:
        """Lee la pose TCP actual del modelo/robot y rellena el panel «Coordenadas»."""
        if self.window is None:
            return
        from reddobotics_core import matrix_to_rpy

        panel = self.window.panels["coordinates"]
        backend = getattr(self.window.twin, "backend", None)
        q_model = self._twin_model_rad()
        if backend is None or q_model is None:
            panel.set_verification_result(
                None, False, "Carga un modelo del robot con posición válida para leer el TCP"
            )
            return
        try:
            pose = backend.forward_kinematics(q_model)
            xyz_mm = pose.translation * 1000.0
            rx, ry, rz = np.degrees(matrix_to_rpy(pose.rotation))
        except Exception as exc:  # noqa: BLE001
            panel.set_verification_result(None, False, f"No se pudo leer la pose actual: {exc}")
            return
        panel.set_pose(xyz_mm[0], xyz_mm[1], xyz_mm[2], rx, ry, rz)

    def on_coordinates_verify_requested(self, payload: object) -> None:
        """Resuelve la cinemática inversa (IK) y comprueba alcance y límites articulares."""
        if self.window is None or not isinstance(payload, tuple) or len(payload) != 7:
            return
        import math
        from reddobotics_core import HRV2_CONFIG, IkOptions, Pose, rpy_to_matrix

        x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg, position_only = (
            float(payload[0]),
            float(payload[1]),
            float(payload[2]),
            float(payload[3]),
            float(payload[4]),
            float(payload[5]),
            bool(payload[6]),
        )
        panel = self.window.panels["coordinates"]
        backend = getattr(self.window.twin, "backend", None)
        if backend is None:
            panel.set_verification_result(
                None, False, "Carga primero un modelo del robot para calcular la cinemática inversa"
            )
            return
        target_rot = (
            None
            if position_only
            else rpy_to_matrix((math.radians(rx_deg), math.radians(ry_deg), math.radians(rz_deg)))
        )
        target = Pose.from_position([x_mm / 1000.0, y_mm / 1000.0, z_mm / 1000.0], target_rot)
        seed = self._twin_model_rad()
        options = IkOptions(
            tolerance_m=1e-3,
            tolerance_rad=math.radians(1.0),
            restarts=8,
            position_only=position_only,
        )
        try:
            result = backend.inverse_kinematics(target, seed=seed, options=options)
            q_user_rad = HRV2_CONFIG.to_user(np.asarray(result.q, dtype=float))
        except Exception as exc:  # noqa: BLE001
            panel.set_verification_result(None, False, f"Error calculando IK: {exc}")
            return

        err_mm = float(result.position_error_m) * 1000.0
        err_deg = float(math.degrees(result.orientation_error_rad))
        if not result.converged:
            detail = (
                f"Fuera de alcance o sin solución IK (error {err_mm:.1f} mm"
                + ("" if position_only else f", {err_deg:.1f}°")
                + ")"
            )
            panel.set_verification_result(None, False, detail)
            return
        violations = HRV2_CONFIG.violations_user(q_user_rad)
        if violations:
            panel.set_verification_result(
                None, False, f"Fuera de los límites de giro del robot: {violations[0]}"
            )
            return

        angles_deg = tuple(float(v) for v in np.degrees(q_user_rad))
        status_msg = (
            f"Dentro de rango · error {err_mm:.2f} mm"
            if position_only
            else f"Dentro de rango · error {err_mm:.2f} mm / {err_deg:.2f}°"
        )
        panel.set_verification_result(angles_deg, True, status_msg)
        self.log.add(
            "RB-SIM-001",
            detail_fields={"detail": f"IK verificado ({status_msg})"},
        )

    def on_coordinates_move_requested(self, joint_deg: object) -> None:
        """Lleva el gemelo o el robot conectado (por staging, sin EEPROM) a los ángulos IK."""
        try:
            vals = tuple(float(v) for v in joint_deg)  # type: ignore[union-attr]
        except TypeError:
            return
        if len(vals) != 6:
            return
        if self.policy().simulation:
            self.simulate_move_to(vals, "pose por coordenadas (IK)")
            return
        if not self.policy().can_jog():
            self.log.add(
                "RB-UI-003",
                detail_fields={"reason": self.policy().jog_reason() or "robot no listo para mover"},
            )
            return
        self._to_worker("run_staged_joints", vals, None, "pose por coordenadas (IK)")

    def on_coordinates_save_requested(self, name: str, joint_deg: object) -> None:
        """Guarda en `Puntos` la posición articular verificada desde el panel «Coordenadas»."""
        try:
            vals = tuple(float(v) for v in joint_deg)  # type: ignore[union-attr]
        except TypeError:
            return
        if len(vals) != 6:
            return
        self._save_waypoint_degrees(name, vals, clear_panel="coordinates")

    def on_waypoint_delete_requested(self, name: str) -> None:
        if self._waypoints.remove(name):
            self.log.add("RB-WPT-002", detail_fields={"name": name})
        else:
            self.log.add("RB-WPT-003", detail_fields={"reason": f"el punto {name!r} no existe"})
        self._refresh_waypoints()

    def on_waypoint_jump_requested(self, name: str) -> None:
        """Lleva el gemelo (o el robot) al punto guardado."""
        waypoint = self._waypoints.get(name)
        if waypoint is None:
            self.log.add("RB-WPT-003", detail_fields={"reason": f"el punto {name!r} no existe"})
            self._refresh_waypoints()
            return
        self._move_to_joint_deg(waypoint.joint_deg, f"punto {waypoint.name}")

    def on_go_home_requested(self) -> None:
        """Lleva las seis articulaciones a cero (el cero del usuario, no una pose inventada)."""
        self._move_to_joint_deg((0.0,) * 6, "cero de las seis articulaciones")

    def _move_to_joint_deg(self, joint_deg, description: str) -> None:
        """Punto común de «Ir a» y «Ir a cero»: simula en el gemelo o planifica en el robot."""
        if self.policy().simulation:
            self.simulate_move_to(joint_deg, description)
        else:
            self._to_worker("move_to_joint_deg", tuple(joint_deg), description)

    def _to_worker(self, name: str, *args) -> None:
        """Invoca un slot del trabajador **en su hilo** (conexión en cola implícita)."""
        if self._worker is None:
            self.log.add(
                "RB-UI-003", detail_fields={"reason": "no hay sesión: el comando no se envía"}
            )
            return
        getattr(self._worker, name)(*args)

    # ------------------------------------------------------------------ aros RGB (Bloques y Python)
    def on_rgb_led_requested(self, ring: int, red: int, green: int, blue: int) -> None:
        """Panel RGB manual: actualiza el indicador compartido y envía el comando al robot."""
        self._stop_hw_led_schedule()
        self._update_led_rings(ring, red, green, blue)
        self._to_worker("set_led", int(ring), int(red), int(green), int(blue))

    @Slot(int, int, int, int)
    def _update_led_rings(self, ring: int, red: int, green: int, blue: int) -> None:
        color = (
            max(0, min(255, int(red))),
            max(0, min(255, int(green))),
            max(0, min(255, int(blue))),
        )
        r_idx = int(ring)
        if r_idx == 0:
            self._led_lower_rgb = color
        elif r_idx == 1:
            self._led_upper_rgb = color
        else:
            self._led_lower_rgb = color
            self._led_upper_rgb = color
        self._sync_led_indicators()

    def _reset_led_rings(self) -> None:
        self._led_lower_rgb = (0, 0, 0)
        self._led_upper_rgb = (0, 0, 0)
        self._sync_led_indicators()

    def _sync_led_indicators(self) -> None:
        if self.window is None:
            return
        for key in ("blocks", "python"):
            panel = self.window.panels.get(key)
            if panel is not None and hasattr(panel, "set_rgb_rings"):
                panel.set_rgb_rings(self._led_lower_rgb, self._led_upper_rgb)

    def led_ring_colors(self) -> tuple[tuple[int, int, int], tuple[int, int, int]]:
        """Último color conocido de los aros (inferior/izq., superior/der.)."""
        return (self._led_lower_rgb, self._led_upper_rgb)

    def _start_hw_led_schedule(self, playback_steps) -> None:
        """Replica en el indicador los cambios de LED de un programa estático RBWF en ejecución."""
        self._stop_hw_led_schedule()
        events: list[tuple[float, int, int, int, int]] = []
        clock_ms = 0.0
        for step in playback_steps:
            kind = step[0]
            if kind == "wait":
                clock_ms += max(0.0, float(step[1]) * 1000.0)
            elif kind == "move":
                clock_ms += max(0.0, float(step[2]) * 1000.0)
            elif kind == "led":
                events.append((clock_ms, int(step[1]), int(step[2]), int(step[3]), int(step[4])))
        if not events:
            return
        self._hw_led_events = events
        self._hw_led_cursor = 0
        self._hw_led_started_ms = time.monotonic() * 1000.0
        self._on_hw_led_tick()
        if self._hw_led_cursor < len(self._hw_led_events):
            self._hw_led_timer.start()

    def _stop_hw_led_schedule(self) -> None:
        self._hw_led_timer.stop()
        self._hw_led_events = []
        self._hw_led_cursor = 0

    def _on_hw_led_tick(self) -> None:
        if not self._hw_led_events:
            self._hw_led_timer.stop()
            return
        elapsed = (time.monotonic() * 1000.0) - self._hw_led_started_ms
        while (
            self._hw_led_cursor < len(self._hw_led_events)
            and self._hw_led_events[self._hw_led_cursor][0] <= elapsed
        ):
            _, ring, red, green, blue = self._hw_led_events[self._hw_led_cursor]
            self._update_led_rings(ring, red, green, blue)
            self._hw_led_cursor += 1
        if self._hw_led_cursor >= len(self._hw_led_events):
            self._hw_led_timer.stop()

    # ------------------------------------------------------------------ simulación (offline)
    def _simulation_player(self) -> SimulationPlayer | None:
        if self.window is None:
            return None
        if self._sim_player is None:
            self._sim_player = SimulationPlayer(self.window.twin, self)
            self._sim_player.step_started.connect(
                lambda note: self.log.add("RB-SIM-001", detail_fields={"detail": note})
            )
            self._sim_player.led_changed.connect(self._update_led_rings)
            self._sim_player.active_path_changed.connect(self._on_simulation_active_path_changed)
            self._sim_player.finished.connect(self._on_simulation_finished)
        return self._sim_player

    @Slot(object)
    def _on_simulation_active_path_changed(self, path: object) -> None:
        if self._block_live_runner is not None and self._block_live_runner.is_running():
            return
        if self.window is not None:
            self.window.panels["blocks"].set_active_block_path(path)

    def simulate_jog(self, index: int, delta_deg: float) -> bool:
        """Jogging **simulado**: el motor compartido valida los límites y el gemelo se mueve.

        No se envía nada al robot ni hace falta calibración: no hay servo que mover. Los límites de
        producto se comprueban igual, porque el motor es el mismo que usa el hardware.
        """
        from reddobotics_core import HRV2_CONFIG, CoreError, deg, jog

        joint_deg = self.current_joint_deg()
        if joint_deg is None:
            self.log.add("RB-SIM-003", detail_fields={"reason": "no hay modelo cargado en el gemelo"})
            return False
        q_user = np.radians(np.asarray(joint_deg, dtype=float))
        try:
            trajectory = jog(HRV2_CONFIG, q_user, int(index), deg(float(delta_deg)))
        except (CoreError, ValueError) as exc:
            self.log.add("RB-MOT-003", detail_fields={"reason": f"{type(exc).__name__}: {exc}"})
            return False
        if trajectory.clamped or trajectory.limit_hits:
            self.log.add("RB-SAF-005", detail_fields={"detail": ", ".join(trajectory.limit_hits)})
        player = self._simulation_player()
        if player is None or not player.play_trajectory(trajectory.points):
            reason = player.last_error if player is not None else "sin ventana"
            self.log.add("RB-SIM-003", detail_fields={"reason": reason})
            return False
        self.log.add("RB-MOT-001", detail_fields={
            "joint": HRV2_CONFIG.joints[int(index)].name,
            "delta": f"{float(delta_deg):+.2f}° (SIMULADO en el gemelo)",
        })
        return True

    def simulate_move_to(self, joint_deg, description: str = "") -> bool:
        """Mueve el gemelo a una configuración concreta (punto guardado, cero, …)."""
        from reddobotics_core import HRV2_CONFIG, CoreError, ProfileOptions, move_j

        start_deg = self.current_joint_deg()
        if start_deg is None:
            self.log.add("RB-SIM-003", detail_fields={"reason": "no hay modelo cargado en el gemelo"})
            return False
        try:
            trajectory = move_j(
                HRV2_CONFIG,
                np.radians(np.asarray(start_deg, dtype=float)),
                np.radians(np.asarray(joint_deg, dtype=float)),
                options=ProfileOptions(),
            )
        except (CoreError, ValueError) as exc:
            self.log.add("RB-MOT-003", detail_fields={"reason": f"{type(exc).__name__}: {exc}"})
            return False
        player = self._simulation_player()
        if player is None or not player.play_trajectory(trajectory.points):
            reason = player.last_error if player is not None else "sin ventana"
            self.log.add("RB-SIM-003", detail_fields={"reason": reason})
            return False
        self.log.add("RB-SIM-001", detail_fields={
            "detail": f"{description or 'movimiento'} · {trajectory.duration_s:.2f} s"
        })
        return True

    def simulate_cartesian_jog(
        self, axis: str, delta_value: float, reference_frame: str | None = None
    ) -> bool:
        """Jogging **en coordenadas simulado**: cinemática inversa sobre el gemelo y animación.

        Se usa el mismo motor que en hardware (`jog_cartesian`), así que los topes de producto y los
        límites de velocidad se validan igual; lo que no hay es servo que mover. La pose de partida es
        la que está **dibujada** en el gemelo: no se inventa ninguna.
        """
        from reddobotics_core import (
            CARTESIAN_ROTATION_AXES,
            HRV2_CONFIG,
            CoreError,
            jog_cartesian,
        )

        backend = None if self.window is None else getattr(self.window.twin, "backend", None)
        q_model = self._twin_model_rad()
        if backend is None or q_model is None:
            self.log.add("RB-SIM-003", detail_fields={"reason": "no hay modelo cargado en el gemelo"})
            return False
        key = str(axis).strip().upper()
        ref = reference_frame or self._active_jog_reference_frame()
        is_angular = key in CARTESIAN_ROTATION_AXES
        delta_internal = (
            float(np.radians(float(delta_value))) if is_angular else float(delta_value) / 1000.0
        )
        q_user = np.asarray(HRV2_CONFIG.to_user(q_model), dtype=float)
        try:
            trajectory = jog_cartesian(
                HRV2_CONFIG,
                backend,
                q_model,
                q_user,
                key,
                delta_internal,
                reference_frame=ref,
            )
        except (CoreError, ValueError) as exc:
            self.log.add("RB-MOT-003", detail_fields={"reason": f"{type(exc).__name__}: {exc}"})
            return False
        player = self._simulation_player()
        if player is None or not player.play_trajectory(trajectory.points):
            reason = player.last_error if player is not None else "sin ventana"
            self.log.add("RB-SIM-003", detail_fields={"reason": reason})
            return False
        unit = "°" if is_angular else "mm"
        ref_label = "Herramienta" if ref == "tool" else "Usuario"
        self.log.add("RB-MOT-007", detail_fields={
            "axis": key,
            "delta": f"{float(delta_value):+.1f} {unit} ({ref_label}, SIMULADO en el gemelo)",
        })
        return True

    def _twin_model_rad(self):
        """Configuración dibujada en el gemelo (radianes del modelo), o ``None`` si no hay modelo."""
        if self.window is None:
            return None
        positions = getattr(self.window.twin, "joint_positions", lambda: None)()
        return None if positions is None else np.asarray(positions, dtype=float)

    def _active_jog_reference_frame(self) -> str:
        """Marco de referencia activo en el panel de jogging (``"user"`` o ``"tool"``)."""
        if self.window is None:
            return "user"
        panel = self.window.panels.get("jog")
        if panel is not None and hasattr(panel, "reference_frame"):
            return str(panel.reference_frame())
        return "user"

    def _update_cartesian_position_label(self) -> None:
        """Enseña las posiciones actuales de articulaciones y extremo en el panel de jogging.

        Sale del modelo cargado y de la configuración dibujada/leída: si no hay posición fiable, el
        panel dice «—» en vez de enseñar un número inventado.
        """
        if self.window is None:
            return
        from reddobotics_core import matrix_to_rpy

        panel = self.window.panels["jog"]
        if hasattr(panel, "set_joint_angles"):
            panel.set_joint_angles(self.current_joint_deg())
        backend = getattr(self.window.twin, "backend", None)
        q_model = self._twin_model_rad()
        if backend is None or q_model is None:
            panel.set_cartesian_pose(None, None)
            return
        try:
            pose = backend.forward_kinematics(q_model)
            xyz_mm = tuple(float(value) * 1000.0 for value in pose.translation)
            rpy_deg = tuple(float(np.degrees(value)) for value in matrix_to_rpy(pose.rotation))
        except Exception:  # noqa: BLE001 - sin dato fiable no se enseña una posición inventada
            panel.set_cartesian_pose(None, None)
            return
        panel.set_cartesian_pose(xyz_mm, rpy_deg)

    def on_jog_requested(self, index: int, delta_deg: float) -> None:
        """Jogging articular: simulado en offline, enviado al robot en modo conectado."""
        if self.policy().simulation:
            self.simulate_jog(index, delta_deg)
        else:
            self._to_worker("jog", index, delta_deg)

    def on_cartesian_jog_requested(
        self, axis: str, delta_value: float, reference_frame: str | None = None
    ) -> None:
        """Un paso en coordenadas: simulado en offline, planificado y enviado en modo conectado."""
        ref = reference_frame or self._active_jog_reference_frame()
        if self.policy().simulation:
            self.simulate_cartesian_jog(axis, delta_value, reference_frame=ref)
            return
        if not self.policy().can_jog():
            self.log.add("RB-UI-003", detail_fields={"reason": self.policy().jog_reason()})
            return
        self._to_worker("cartesian_jog", str(axis), float(delta_value), ref)

    #: Ritmo del movimiento continuo al mantener pulsado «+»/«−» (`D-88`). Con 120 ms y ~2° por paso
    #: son ~17 °/s: se ve fluido y sigue muy por debajo de los topes de software por eje.
    JOG_HOLD_MS = 120

    #: Tramo continuo del jogging cartesiano al mantener pulsado (`D-95`). Cada tramo es **una** orden
    #: compilada (un MoveJ) que el firmware interpola, así que dentro del tramo el movimiento se ve
    #: fluido; al soltar se manda STOP y el brazo se queda donde está. El valor es de operación (25 mm
    #: ≈ 0,3 s al 30 % de velocidad), no una medición: se ajusta aquí y se dice.
    JOG_CARTESIAN_CHUNK_MM = 25.0
    JOG_CARTESIAN_ROTATION_CHUNK_DEG = 10.0

    def on_jog_hold_started(self, index: int, sign: int) -> None:
        """«+»/«−» mantenido: mueve **de forma continua** en vez de a tirones (`D-88`)."""
        if not self.policy().can_jog():
            self.log.add("RB-UI-003", detail_fields={"reason": self.policy().jog_reason()})
            return
        self._jog_hold = ("joint", int(index), 1 if sign > 0 else -1)
        self._start_jog_timer()

    def on_cartesian_jog_hold_started(
        self, axis: str, sign: int, reference_frame: str | None = None
    ) -> None:
        """Mantener pulsado un eje en coordenadas: tramos continuos hasta soltar (`D-95`)."""
        if not self.policy().can_jog():
            self.log.add("RB-UI-003", detail_fields={"reason": self.policy().jog_reason()})
            return
        if not self.policy().state.model_loaded:
            self.log.add("RB-UI-003", detail_fields={
                "reason": "el jogging cartesiano necesita el modelo cargado (cinemática inversa)"
            })
            return
        ref = reference_frame or self._active_jog_reference_frame()
        self._jog_hold = ("cartesian", str(axis).strip().upper(), 1 if sign > 0 else -1, ref)
        self._start_jog_timer()

    def _start_jog_timer(self) -> None:
        """Arranca la repetición del jogging continuo (la comparten los dos modos)."""
        if self._jog_timer is None:
            from PySide6.QtCore import QTimer

            self._jog_timer = QTimer(self)
            self._jog_timer.setInterval(self.JOG_HOLD_MS)
            self._jog_timer.timeout.connect(self._on_jog_tick)
        self._on_jog_tick()  # primer paso inmediato: no se espera al primer tic
        self._jog_timer.start()

    def on_jog_hold_stopped(self) -> None:
        """Se soltó el botón: se deja de repetir y el movimiento en curso se **detiene**."""
        if self._jog_timer is not None:
            self._jog_timer.stop()
        mode = None if self._jog_hold is None else self._jog_hold[0]
        self._jog_hold = None
        if mode == "cartesian":
            # El tramo cartesiano es un movimiento **continuo**: al soltar hay que pararlo. El articular
            # no lo necesita: cada paso es un `JOG_STEP` corto que ya ha terminado.
            if self.policy().simulation:
                self.on_program_stop_simulation_requested()
            else:
                self._to_worker("stop_program")
            return
        self._apply_twin_positions()

    def _jog_hold_step_deg(self) -> float:
        """Grados por tic del jogging continuo: dos pasos por tic para que se note el movimiento."""
        if self.window is None:
            return 1.0
        try:
            return max(0.1, float(self.window.panels["jog"].step_deg()))
        except Exception:  # noqa: BLE001 - un panel sin paso no debe romper el jogging
            return 1.0

    def _on_jog_tick(self) -> None:
        """Un paso del jogging continuo, según el modo: articular (`JOG_STEP`) o cartesiano (`D-95`)."""
        if self._jog_hold is None:
            return
        mode = self._jog_hold[0]
        if mode == "cartesian":
            target = str(self._jog_hold[1])
            sign = int(self._jog_hold[2])
            ref = str(self._jog_hold[3]) if len(self._jog_hold) > 3 else self._active_jog_reference_frame()
            self._on_cartesian_jog_tick(target, sign, ref)
            return
        index = int(self._jog_hold[1])
        sign = int(self._jog_hold[2])
        step_deg = self._jog_hold_step_deg()
        if self.policy().simulation:
            self.simulate_jog(index, sign * step_deg)
            return
        if not self.policy().can_jog():
            self.on_jog_hold_stopped()
            self.log.add("RB-UI-003", detail_fields={"reason": self.policy().jog_reason()})
            return
        calibration = self._calibration
        if calibration is None:
            self.on_jog_hold_stopped()
            self.log.add("RB-UI-003", detail_fields={"reason": "sin calibración: no se mueve a ciegas"})
            return
        joint = calibration.joints[index]
        delta_counts = int(
            round(joint.sign * np.radians(sign * step_deg) * joint.counts_per_rad)
        )
        if delta_counts == 0:
            delta_counts = 1 if (sign * joint.sign) > 0 else -1
        # Velocidad pedida: llegar al paso dentro de un tic, para que el movimiento sea continuo.
        speed_dps = max(1, int(round(step_deg * 1000.0 / self.JOG_HOLD_MS)))
        self._jog_active = True
        self._to_worker("jog_step", index, delta_counts, speed_dps)

    def _on_cartesian_jog_tick(
        self, axis: str, sign: int, reference_frame: str | None = None
    ) -> None:
        """Un tramo del jogging en coordenadas continuo, **solo** cuando el anterior ha terminado.

        La señal no es un temporizador: en hardware es el **estado real** del robot (RUNNING mientras
        ejecuta, `D-95`) y en simulación, que el reproductor del gemelo haya acabado. Mandar otro
        programa a media ejecución reiniciaría el perfil y el movimiento se vería a tirones.
        """
        from reddobotics_core import CARTESIAN_ROTATION_AXES

        key = str(axis).strip().upper()
        ref = reference_frame or self._active_jog_reference_frame()
        chunk = (
            self.JOG_CARTESIAN_ROTATION_CHUNK_DEG
            if key in CARTESIAN_ROTATION_AXES
            else self.JOG_CARTESIAN_CHUNK_MM
        )
        delta_value = sign * chunk
        if self.policy().simulation:
            player = self._sim_player
            if player is not None and player.is_playing():
                return
            self.simulate_cartesian_jog(key, delta_value, reference_frame=ref)
            return
        if not self.policy().can_jog():
            self.on_jog_hold_stopped()
            self.log.add("RB-UI-003", detail_fields={"reason": self.policy().jog_reason()})
            return
        if self.policy().state.program_running:
            return  # el tramo anterior sigue moviéndose en el robot
        self._to_worker("cartesian_jog", key, delta_value, ref)

    def _on_jog_step_done(self) -> None:
        """El paso se envió: si ya no se mantiene el botón, se apaga la lectura rápida del gemelo."""
        if self._jog_hold is None:
            self._jog_active = False

    def on_stop_requested(self) -> None:
        """STOP del panel de jogging: corta la simulación o el programa del robot."""
        if self.policy().simulation:
            self.on_program_stop_simulation_requested()
        else:
            self._to_worker("stop_program")

    def on_program_compile_requested(self) -> None:
        """«Compilar»: construye la secuencia y la compila con el motor compartido (`D-88`).

        Antes el botón no estaba conectado a nada: pulsarlo no compilaba y, como «Ejecutar»/«Probar»
        dependen de que exista un programa compilado, quedaban deshabilitados sin explicación.
        """
        if self.window is None:
            return
        steps = self.window.panels["programs"].steps()
        if not steps:
            self.log.add("RB-PRG-003", detail_fields={"reason": "la secuencia está vacía"})
            return
        parts: list[tuple] = []
        for step in steps:
            if step[0] == "delay":
                parts.append(("wait", float(step[1]) / 1000.0))
                continue
            if step[0] == "gripper":
                # Salida 3 = GRIPPER OUT (`workflow_format.md` §3): la instrucción `OUTPUT_SET` la
                # ejecuta el firmware en orden con los movimientos.
                parts.append(("output", GRIPPER_OUT_ID, int(step[1])))
                continue
            waypoint = self._waypoints.get(step[1])
            if waypoint is None:
                self.log.add("RB-WPT-003", detail_fields={
                    "reason": f"el punto {step[1]!r} de la secuencia ya no existe: quítalo"
                })
                return
            parts.append(("move", tuple(float(v) for v in waypoint.joint_deg), MOVE_DURATION_S))
        self._to_worker("compile_sequence", parts)

    def on_program_probe_requested(self) -> None:
        """«Probar en el robot»: mueve la secuencia **sin** guardarla en la EEPROM (`D-88`)."""
        if not self.policy().can_probe():
            self.log.add("RB-PRG-003", detail_fields={
                "reason": self.policy().blocked_reason() or "sin secuencia compilada"
            })
            return
        self._to_worker("probe_compiled_program")

    def _on_program_compiled(self, summary: object) -> None:
        """Resumen del programa compilado: se muestra y habilita probar/subir/simular (`D-88`)."""
        self._sequence_compiled = True
        if self.window is not None and isinstance(summary, dict):
            text = "programa {program_id}: {instructions} instrucciones · {bytes} B · CRC {crc}".format(
                program_id=summary.get("program_id", 0),
                instructions=summary.get("instructions", 0),
                bytes=summary.get("bytes", 0),
                crc=f"0x{int(summary.get('crc32', 0)):08X}",
            )
            self.window.panels["programs"].set_compiled_summary(text)
            self.window.panels["blocks"].set_compiled_summary(
                f"{summary.get('instructions', 0)} inst. · {summary.get('bytes', 0)} B · CRC "
                f"0x{int(summary.get('crc32', 0)):08X}"
            )
        self._apply_policy()
        if self._python_probe_pending and isinstance(summary, dict):
            # El programa venía del script de Python: se ejecuta ya, sin escribir la EEPROM (`EDU-02`).
            self._python_probe_pending = False
            if self.window is not None:
                self.window.panels["python"].set_summary(
                    "{instructions} instrucción(es) · {bytes} B · CRC {crc} — ejecutando en el robot "
                    "(sin guardarlo)".format(
                        instructions=summary.get("instructions", 0),
                        bytes=summary.get("bytes", 0),
                        crc=f"0x{int(summary.get('crc32', 0)):08X}",
                    )
                )
            self._to_worker("probe_compiled_program")

    def on_program_simulate_requested(self) -> None:
        """Reproduce la secuencia construida sobre el gemelo (sin hardware)."""
        if self.window is None:
            return
        if not self.policy().can_simulate():
            self.log.add("RB-SIM-003", detail_fields={
                "reason": "la simulación necesita modo offline y un modelo cargado en el gemelo"
            })
            return
        steps = self.window.panels["programs"].steps()
        if not steps:
            self.log.add("RB-SIM-003", detail_fields={"reason": "la secuencia está vacía"})
            return
        playback = self._build_playback_steps(steps)
        if playback is None:
            return
        self._play_in_twin(playback, f"secuencia de {len(steps)} pasos ({len(playback)} tramos)")

    def _play_in_twin(self, playback, detail: str, *, step_paths=None) -> bool:
        """Reproduce unos tramos en el gemelo. Camino único para la secuencia y los bloques.

        No manda nada al robot: el gemelo es pantalla. Devuelve ``True`` si la reproducción arrancó.
        """
        from reddobotics_core import HRV2_CONFIG

        player = self._simulation_player()
        if player is None or not player.play_sequence(
            playback,
            lambda joint_deg: HRV2_CONFIG.to_model(np.radians(np.asarray(joint_deg, dtype=float))),
            step_paths=step_paths,
        ):
            reason = player.last_error if player is not None else "sin ventana"
            self.log.add("RB-SIM-003", detail_fields={"reason": reason})
            return False
        self.window.panels["programs"].set_simulating(True)
        self.window.panels["blocks"].set_simulating(True)
        self.log.add("RB-SIM-001", detail_fields={"detail": detail})
        return True

    def _build_playback_steps(self, steps):
        """Traduce los pasos de la interfaz a tramos reproducibles, resolviendo los puntos.

        Devuelve ``None`` si algún punto ya no existe: se avisa y **no** se simula una secuencia
        incompleta (silenciar el paso perdido sería mentir sobre lo que se reproduce).
        """
        playback: list[tuple] = []
        for step in steps:
            if step[0] == "delay":
                playback.append(("wait", float(step[1]) / 1000.0))
                continue
            if step[0] == "gripper":
                # El gemelo no tiene gripper que dibujar (`HW-09`): el paso se conserva en la
                # reproducción para que el recuento y el orden sean los reales, y el reproductor lo
                # deja pasar sin mover nada.
                playback.append(("output", int(step[1])))
                continue
            waypoint = self._waypoints.get(step[1])
            if waypoint is None:
                self.log.add("RB-WPT-003", detail_fields={
                    "reason": f"el punto {step[1]!r} de la secuencia ya no existe: quítalo"
                })
                return None
            playback.append(("move", waypoint.joint_deg, MOVE_DURATION_S))
        return playback

    def on_sequence_changed(self) -> None:
        """La secuencia se editó (punto, delay, gripper, reordenado…): queda en el registro."""
        if self.window is None:
            return
        steps = self.window.panels["programs"].steps()
        waypoints = sum(1 for step in steps if step[0] == "waypoint")
        grippers = sum(1 for step in steps if step[0] == "gripper")
        delays = len(steps) - waypoints - grippers
        self.log.add("RB-PRG-010", detail_fields={
            "detail": (
                f"{len(steps)} paso(s) · {waypoints} punto(s) · {delays} delay(s) · "
                f"{grippers} del gripper"
            )
        })

    def on_program_stop_simulation_requested(self) -> None:
        if self._sim_player is not None and self._sim_player.is_playing():
            self._sim_player.stop()
            self._on_simulation_finished()

    def on_blocks_stop_requested(self) -> None:
        """«Detener» en Bloques: corta simulación offline o ejecución en vivo desde PC."""
        was_hw = self._block_live_hardware
        self._stop_blocks_live(send_stop=was_hw)
        if self._sim_player is not None and self._sim_player.is_playing():
            self._sim_player.stop()
        self._on_simulation_finished()

    def _is_twin_simulation_active(self) -> bool:
        return bool(
            (
                self._block_live_runner is not None
                and self._block_live_runner.is_running()
                and not self._block_live_hardware
            )
            or (self._python_live_active and not self._python_live_hardware)
        )

    def _active_hardware_adapter(self) -> _HardwareLiveAdapter | None:
        if isinstance(self._block_live_adapter, _HardwareLiveAdapter):
            return self._block_live_adapter
        if isinstance(self._python_live_adapter, _HardwareLiveAdapter):
            return self._python_live_adapter
        return None

    def _on_simulation_finished(self) -> None:
        twin_live = self._is_twin_simulation_active()
        if self.window is not None:
            self.window.panels["programs"].set_simulating(False)
            if not twin_live:
                self.window.panels["blocks"].set_simulating(False)
                self.window.panels["blocks"].set_active_block_path(None)
                if not self._python_live_active:
                    self.window.panels["python"].set_running(False)
            if not (self._python_live_active and not self._python_live_hardware):
                self.window.panels["python"].set_running(False)
        if not twin_live and not self.policy().simulation:
            self._apply_twin_positions()
        # El gemelo se quedó en la posición actual o final: la etiqueta del extremo se actualiza con ella.
        self._update_cartesian_position_label()

    # ------------------------------------------------------------------ bloques (E8)
    def on_blocks_compile_requested(self) -> None:
        """«Compilar / Validar»: valida todos los bloques y compila RBWF si es estático."""
        if self.window is None:
            return
        panel = self.window.panels["blocks"]
        program = panel.program()
        if not program.blocks:
            self.log.add("RB-EDU-002", detail_fields={"reason": "el programa de bloques está vacío"})
            return
        problems = program.validate(
            panel.waypoint_degrees(), variables=panel.workspace().variables
        )
        if problems:
            self.log.add("RB-EDU-002", detail_fields={"reason": "; ".join(problems)})
            return
        if program.is_static_rbwf_compatible():
            try:
                parts = program.to_parts(panel.waypoint_degrees())
            except BlockError as exc:
                self.log.add("RB-EDU-002", detail_fields={"reason": str(exc)})
                return
            self._to_worker("compile_sequence", parts)
            return
        panel.set_compiled_summary("válido (en vivo desde PC)")
        self.log.add(
            "RB-EDU-001",
            detail_fields={
                "detail": (
                    f"válido para ejecución en vivo desde PC "
                    f"({program.instruction_count()} instrucción(es))"
                )
            },
        )
        self._apply_policy()

    def on_blocks_probe_requested(self) -> None:
        """«Probar en el robot»: ejecuta RBWF estático en staging o programa dinámico desde PC."""
        if self.window is None:
            return
        panel = self.window.panels["blocks"]
        program = panel.program()
        if program.is_static_rbwf_compatible():
            if not self.policy().can_probe():
                self.log.add("RB-PRG-003", detail_fields={
                    "reason": self.policy().blocked_reason() or "compila los bloques primero"
                })
                return
            self._to_worker("probe_compiled_program")
            try:
                playback = program.simulate_steps(panel.waypoint_degrees())
            except BlockError:
                playback = ()
            if playback:
                self._start_hw_led_schedule(playback)
            return
        if not self.policy().can_jog():
            self.log.add("RB-PRG-003", detail_fields={
                "reason": self.policy().blocked_reason()
                or "conecta y habilita el robot para ejecutar bloques desde PC"
            })
            return
        if not program.blocks:
            self.log.add("RB-EDU-002", detail_fields={"reason": "el programa de bloques está vacío"})
            return
        problems = program.validate(
            panel.waypoint_degrees(), variables=panel.workspace().variables
        )
        if problems:
            self.log.add("RB-EDU-002", detail_fields={"reason": "; ".join(problems)})
            return
        self._start_blocks_live(hardware=True)

    def on_blocks_simulate_requested(self) -> None:
        """«Simular en el gemelo»: reproduce los bloques (estáticos o dinámicos) sin tocar el robot."""
        if self.window is None:
            return
        if not self.policy().can_simulate():
            self.log.add("RB-SIM-003", detail_fields={
                "reason": "la simulación necesita modo offline y un modelo cargado en el gemelo"
            })
            return
        panel = self.window.panels["blocks"]
        program = panel.program()
        if not program.blocks:
            self.log.add("RB-SIM-003", detail_fields={"reason": "el programa de bloques está vacío"})
            return
        problems = program.validate(
            panel.waypoint_degrees(), variables=panel.workspace().variables
        )
        if problems:
            self.log.add("RB-SIM-003", detail_fields={"reason": "; ".join(problems)})
            return
        if program.is_static_rbwf_compatible():
            try:
                playback, step_paths = program.simulate_steps_with_paths(panel.waypoint_degrees())
            except BlockError as exc:
                self.log.add("RB-SIM-003", detail_fields={"reason": str(exc)})
                return
            self._play_in_twin(playback, f"bloques: {len(playback)} tramos", step_paths=step_paths)
            return
        self._start_blocks_live(hardware=False)

    def _start_blocks_live(self, *, hardware: bool) -> None:
        """Arranca :class:`BlockLiveRunner` para simulación o ejecución en vivo desde PC."""
        if self.window is None:
            return
        self._stop_blocks_live(send_stop=False)
        panel = self.window.panels["blocks"]
        ws = panel.workspace()
        program = ws.executable_program()
        adapter = _HardwareLiveAdapter(self) if hardware else _TwinLiveAdapter(self)
        runner = BlockLiveRunner(adapter, self)
        runner.variables_changed.connect(self._on_blocks_variables_changed)
        runner.active_block_changed.connect(panel.set_active_block_path)
        runner.finished.connect(self._on_blocks_live_finished)
        runner.failed.connect(self._on_blocks_live_failed)
        self._block_live_adapter = adapter
        self._block_live_runner = runner
        self._block_live_hardware = hardware
        if hardware:
            panel.set_running_live(True)
            if self._timer.isActive() or self._worker is not None:
                self._timer.setInterval(LIVE_BLOCK_POLL_MS)
            self.log.add("RB-PRG-012", detail_fields={"instructions": program.instruction_count(), "program_id": 0})
        else:
            panel.set_simulating(True)
            self.log.add(
                "RB-SIM-001",
                detail_fields={"detail": f"bloques en vivo ({program.instruction_count()} instrucción(es))"},
            )
        runner.start(program, panel.waypoint_degrees(), ws.variables)

    def _stop_blocks_live(self, *, send_stop: bool) -> None:
        runner = self._block_live_runner
        was_hw = self._block_live_hardware
        self._block_live_runner = None
        self._block_live_adapter = None
        self._block_live_hardware = False
        if runner is not None and runner.is_running():
            runner.stop()
        if send_stop and was_hw:
            self._to_worker("stop_program")
        if self.window is not None:
            self.window.panels["blocks"].set_running_live(False)
            self.window.panels["blocks"].set_simulating(False)
            self.window.panels["blocks"].set_active_block_path(None)
        if was_hw:
            self._timer.setInterval(POLL_INTERVAL_MS)

    @Slot(object)
    def _on_blocks_variables_changed(self, values: object) -> None:
        if self.window is not None and isinstance(values, dict):
            self.window.panels["blocks"].set_live_variables(values)

    @Slot()
    def _on_blocks_live_finished(self) -> None:
        was_hw = self._block_live_hardware
        self._block_live_runner = None
        self._block_live_adapter = None
        self._block_live_hardware = False
        if self.window is not None:
            self.window.panels["blocks"].set_running_live(False)
            self.window.panels["blocks"].set_simulating(False)
            self.window.panels["blocks"].set_active_block_path(None)
        if was_hw:
            self._timer.setInterval(POLL_INTERVAL_MS)
            self.log.add("RB-EDU-001", detail_fields={"detail": "ejecución en vivo finalizada"})
        else:
            if not self.policy().simulation:
                self._apply_twin_positions()
            self._update_cartesian_position_label()
            self.log.add("RB-SIM-001", detail_fields={"detail": "simulación en vivo finalizada"})

    @Slot(str)
    def _on_blocks_live_failed(self, reason: str) -> None:
        was_hw = self._block_live_hardware
        self._block_live_runner = None
        self._block_live_adapter = None
        self._block_live_hardware = False
        if self.window is not None:
            self.window.panels["blocks"].set_running_live(False)
            self.window.panels["blocks"].set_simulating(False)
            self.window.panels["blocks"].set_active_block_path(None)
        if was_hw:
            self._timer.setInterval(POLL_INTERVAL_MS)
            self.log.add("RB-PRG-003", detail_fields={"reason": reason})
        else:
            self.log.add("RB-SIM-003", detail_fields={"reason": reason})

    @Slot(float, object)
    def _on_staged_move_planned(self, duration_s: float, target_deg: object) -> None:
        adapter = self._active_hardware_adapter()
        if adapter is not None:
            adapter.on_move_planned(duration_s, target_deg)

    @Slot()
    def _on_staged_move_started(self) -> None:
        adapter = self._active_hardware_adapter()
        if adapter is not None:
            adapter.on_move_started()

    @Slot(str)
    def _on_staged_move_failed(self, reason: str) -> None:
        adapter = self._active_hardware_adapter()
        if adapter is not None:
            adapter.on_move_failed(reason)

    def on_blocks_changed(self) -> None:
        """El programa de bloques se editó: queda en el registro y se auto-guarda en sesión local."""
        if self.window is None:
            return
        panel = self.window.panels["blocks"]
        workspace = panel.workspace()
        program = workspace.executable_program()
        labels = program.labels()
        loops = sum(1 for _, text in labels if text.startswith("repetir"))
        loose = workspace.loose_block_count()
        detail = (
            f"{len(labels)} bloque(s) · {loops} bucle(s) · "
            f"{program.instruction_count()} instrucción(es)"
        )
        if loose:
            detail += f" · {loose} suelto(s)"
        self.log.add("RB-EDU-001", detail_fields={"detail": detail})
        if self._blocks_workspace_path is not None:
            try:
                save_workspace(self._blocks_workspace_path, workspace)
            except OSError:
                pass

    def on_blocks_save_requested(self, path: str | Path | None = None) -> Path | None:
        """Guarda el lienzo visual de bloques (incluidos bloques sueltos) en JSON local."""
        if self.window is None:
            return None
        panel = self.window.panels["blocks"]
        target = path
        if target is None:
            self._blocks_projects_dir.mkdir(parents=True, exist_ok=True)
            chosen, _ = QFileDialog.getSaveFileName(
                self.window,
                "Guardar programa de bloques",
                str(self._blocks_projects_dir / "programa_bloques.json"),
                "Programas de bloques (*.json)",
            )
            if not chosen:
                return None
            target = chosen
        try:
            saved = save_workspace(target, panel.workspace())
        except (OSError, BlockError) as exc:
            self.log.add("RB-EDU-002", detail_fields={"reason": str(exc)})
            return None
        if path is None:
            self._blocks_projects_dir = saved.parent
        self.log.add("RB-EDU-001", detail_fields={"detail": f"guardado en {saved.name}"})
        return saved

    def on_blocks_load_requested(self, path: str | Path | None = None) -> bool:
        """Carga un lienzo visual de bloques desde JSON local."""
        if self.window is None:
            return False
        panel = self.window.panels["blocks"]
        source = path
        if source is None:
            self._blocks_projects_dir.mkdir(parents=True, exist_ok=True)
            chosen, _ = QFileDialog.getOpenFileName(
                self.window,
                "Abrir programa de bloques",
                str(self._blocks_projects_dir),
                "Programas de bloques (*.json)",
            )
            if not chosen:
                return False
            source = chosen
        try:
            loaded = load_workspace(source)
        except BlockError as exc:
            self.log.add("RB-EDU-002", detail_fields={"reason": str(exc)})
            return False
        if path is None:
            self._blocks_projects_dir = Path(source).parent
        panel.set_workspace(loaded, record_undo=True)
        self.on_blocks_changed()
        return True

    # ------------------------------------------------------------------ sandbox de Python (E8)
    def on_python_requested(self, action: str) -> None:
        """Arranca el sandbox con el script del panel: comprobar (seco), simular o ejecutar en vivo."""
        if self.window is None:
            return
        panel = self.window.panels["python"]
        if panel.is_running():
            self.log.add(
                "RB-EDU-004", detail_fields={"reason": "el sandbox ya está ejecutando un script"}
            )
            return
        script = panel.script()
        if not script.strip():
            self.log.add("RB-EDU-004", detail_fields={"reason": "el script está vacío"})
            return
        blocked = self._python_blocked_reason(action)
        if blocked:
            self.log.add("RB-EDU-004", detail_fields={"reason": blocked})
            return

        live = action in ("simulate", "execute")
        hardware = action == "execute"
        if live:
            self._stop_blocks_live(send_stop=False)
            self._stop_python_live(send_stop=False)
            adapter: object = (
                _HardwareLiveAdapter(self)
                if hardware
                else _TwinLiveAdapter(self, inputs_source="python")
            )
            self._python_live_active = True
            self._python_live_hardware = hardware
            self._python_live_adapter = adapter
            self._python_live_speed_pct = None
            self._python_rpc_pending = None
            request = build_request(script, panel.waypoint_degrees(), mode="live")
            worker = SandboxWorker(request, timeout_ms=0, parent=self)
            worker.printed_line.connect(self._on_python_printed_line)
            worker.rpc_requested.connect(self._on_python_rpc_requested)
            if hardware:
                if self._timer.isActive() or self._worker is not None:
                    self._timer.setInterval(LIVE_BLOCK_POLL_MS)
                self.log.add("RB-PRG-012", detail_fields={"instructions": 0, "program_id": 0})
            else:
                self.log.add(
                    "RB-SIM-001",
                    detail_fields={"detail": "script de Python en vivo en el gemelo"},
                )
        else:
            request = build_request(
                script,
                panel.waypoint_degrees(),
                mode="check",
                sim_inputs=panel.simulated_inputs(),
                start_deg=self.current_joint_deg(),
            )
            worker = SandboxWorker(request, parent=self)

        self._python_worker = worker
        worker.finished.connect(
            lambda result, act=action: self._on_python_finished(act, result)
        )
        worker.failed.connect(lambda reason, act=action: self._on_python_failed(act, reason))
        panel.set_running(True)
        panel.set_summary("ejecutando en vivo…" if live else "comprobando el script…")
        panel.set_console([])
        worker.start()

    def _python_blocked_reason(self, action: str) -> str:
        """Motivo por el que no se puede hacer la acción pedida, o ``""`` si sí se puede."""
        policy = self.policy()
        if action == "execute":
            if policy.simulation or policy.state.program_running or policy.blocked_reason():
                return policy.blocked_reason() or "no hay robot preparado para ejecutar el programa"
            return ""
        if action == "simulate" and not policy.can_simulate():
            return policy.blocked_reason() or "la simulación necesita modo offline y modelo cargado"
        return ""

    @Slot(str)
    def _on_python_printed_line(self, line: str) -> None:
        if self.window is not None:
            self.window.panels["python"].append_console_line(line)

    @Slot(object)
    def _on_python_rpc_requested(self, payload: object) -> None:
        if not self._python_live_active or self._python_worker is None or not isinstance(payload, dict):
            return
        adapter = self._python_live_adapter
        if adapter is None:
            return
        rid = int(payload.get("rpc", 0))
        op = str(payload.get("op", ""))
        worker = self._python_worker
        try:
            if op == "position":
                pos = adapter.read_robot_pos()
                vals = [pos.get(f"J{i + 1}") for i in range(6)]
                if any(v is None for v in vals):
                    raise BlockError("sin posición articular disponible")
                worker.send_rpc_reply(rid, ok=True, value=[float(v) for v in vals])
                return
            if op == "tcp_position":
                worker.send_rpc_reply(rid, ok=True, value=adapter.read_robot_pos())
                return
            if op == "input":
                ch = int(payload["channel"])
                worker.send_rpc_reply(rid, ok=True, value=bool(adapter.read_inputs().get(ch, False)))
                return
            if op == "speed":
                pct = max(1, min(100, int(payload["percent"])))
                self._python_live_speed_pct = pct
                adapter.log_note(f"velocidad global fijada a {pct} %")
                worker.send_rpc_reply(rid, ok=True, value=None)
                return
            if op == "gripper":
                level = 1 if payload.get("closed", True) else 0
                adapter.set_output(GRIPPER_OUT_ID, level)
                adapter.log_note(f"gripper → {'ON' if level else 'OFF'}")
                worker.send_rpc_reply(rid, ok=True, value=None)
                return
            if op == "output":
                oid = int(payload["output_id"])
                level = 1 if payload.get("on", True) else 0
                adapter.set_output(oid, level)
                adapter.log_note(f"salida {oid} → {'ON' if level else 'OFF'}")
                worker.send_rpc_reply(rid, ok=True, value=None)
                return
            if op == "led":
                ring = int(payload.get("ring", 2))
                r, g, b = (int(v) for v in payload["rgb"])
                adapter.set_led(ring, r, g, b)
                adapter.log_note(f"LED aro {ring}: {r},{g},{b}")
                worker.send_rpc_reply(rid, ok=True, value=None)
                return
            if op == "stepper":
                steps = int(payload["steps"])
                spd = int(payload.get("speed_steps_s", 400))
                adapter.move_stepper(steps, spd)
                adapter.log_note(f"stepper {steps:+d} pasos a {spd} pasos/seg")
                worker.send_rpc_reply(rid, ok=True, value=None)
                return
            if op == "run":
                adapter.log_note("run() confirmado")
                worker.send_rpc_reply(rid, ok=True, value=None)
                return
            if op == "wait":
                ms = max(0.0, float(payload.get("seconds", 0.0)) * 1000.0)
                if ms <= 0.0:
                    worker.send_rpc_reply(rid, ok=True, value=None)
                    return
                self._python_rpc_pending = {
                    "id": rid,
                    "mode": "delay",
                    "deadline": time.monotonic() * 1000.0 + ms,
                }
                self._python_rpc_timer.start()
                return
            if op == "wait_input":
                ch = int(payload["channel"])
                expected = bool(payload.get("expected", True))
                if bool(adapter.read_inputs().get(ch, False)) == expected:
                    worker.send_rpc_reply(rid, ok=True, value=True)
                    return
                timeout_ms = max(1.0, float(payload.get("timeout_s", 5.0)) * 1000.0)
                self._python_rpc_pending = {
                    "id": rid,
                    "mode": "input",
                    "channel": ch,
                    "expected": expected,
                    "deadline": time.monotonic() * 1000.0 + timeout_ms,
                }
                self._python_rpc_timer.start()
                return
            own_speed = payload.get("speed_pct")
            sp = self._python_live_speed_pct if own_speed is None else int(own_speed)
            if op == "move_to":
                point_name = str(payload["point"])
                waypoints = self.window.panels["python"].waypoint_degrees() if self.window else {}
                if point_name not in waypoints:
                    raise BlockError(f"el punto «{point_name}» ya no existe")
                adapter.move_to_joints(tuple(float(v) for v in waypoints[point_name]), sp)
            elif op == "move_joints":
                adapter.move_to_joints(tuple(float(v) for v in payload["deg"]), sp)
            elif op == "move_joint":
                adapter.move_single_joint(int(payload["joint"]), float(payload["deg"]), sp)
            elif op == "move_cartesian":
                adapter.move_cartesian(
                    str(payload["axis"]),
                    float(payload["delta"]),
                    str(payload.get("frame", "user")),
                    sp,
                )
            else:
                raise BlockError(f"operación desconocida en sandbox: {op!r}")
            self._python_rpc_pending = {"id": rid, "mode": "motion"}
            self._python_rpc_timer.start()
        except Exception as exc:  # noqa: BLE001
            worker.send_rpc_reply(rid, ok=False, error=str(exc))

    @Slot()
    def _on_python_rpc_tick(self) -> None:
        if not self._python_live_active or self._python_rpc_pending is None:
            self._python_rpc_timer.stop()
            return
        pending = self._python_rpc_pending
        adapter = self._python_live_adapter
        worker = self._python_worker
        if adapter is None or worker is None:
            self._python_rpc_timer.stop()
            self._python_rpc_pending = None
            return
        mode = pending["mode"]
        rid = int(pending["id"])
        now_ms = time.monotonic() * 1000.0
        try:
            if self._python_live_hardware and not self.policy().can_jog():
                raise BlockError(self.policy().blocked_reason() or "enlace o habilitación perdidos")
            if mode == "delay":
                if now_ms < float(pending["deadline"]):
                    return
                self._python_rpc_pending = None
                self._python_rpc_timer.stop()
                worker.send_rpc_reply(rid, ok=True, value=None)
                return
            if mode == "motion":
                if adapter.is_moving():
                    return
                self._python_rpc_pending = None
                self._python_rpc_timer.stop()
                worker.send_rpc_reply(rid, ok=True, value=None)
                return
            if mode == "input":
                ch = int(pending["channel"])
                expected = bool(pending["expected"])
                if bool(adapter.read_inputs().get(ch, False)) == expected:
                    self._python_rpc_pending = None
                    self._python_rpc_timer.stop()
                    worker.send_rpc_reply(rid, ok=True, value=True)
                    return
                if now_ms >= float(pending["deadline"]):
                    self._python_rpc_pending = None
                    self._python_rpc_timer.stop()
                    worker.send_rpc_reply(
                        rid,
                        ok=False,
                        error=f"tiempo agotado esperando entrada {ch} == {'ALTO' if expected else 'BAJO'}",
                    )
        except Exception as exc:  # noqa: BLE001
            self._python_rpc_pending = None
            self._python_rpc_timer.stop()
            worker.send_rpc_reply(rid, ok=False, error=str(exc))

    def _stop_python_live(self, *, send_stop: bool) -> None:
        was_hw = self._python_live_hardware
        adapter = self._python_live_adapter
        self._python_rpc_timer.stop()
        self._python_rpc_pending = None
        self._python_live_active = False
        self._python_live_hardware = False
        self._python_live_adapter = None
        self._python_live_speed_pct = None
        if self._python_worker is not None:
            self._python_worker.cancel()
            self._python_worker = None
        if send_stop and adapter is not None:
            try:
                adapter.stop_motion()
            except Exception:  # noqa: BLE001
                pass
        if was_hw:
            self._timer.setInterval(POLL_INTERVAL_MS)

    def _on_python_finished(self, action: str, result) -> None:
        """El sandbox terminó: publica resultado/resumen y limpia el estado vivo si aplica."""
        if self.window is None:
            return
        panel = self.window.panels["python"]
        live = action in ("simulate", "execute")
        was_hw = self._python_live_hardware
        self._python_rpc_timer.stop()
        self._python_rpc_pending = None
        self._python_live_active = False
        self._python_live_hardware = False
        self._python_live_adapter = None
        self._python_live_speed_pct = None
        self._python_worker = None
        if was_hw:
            self._timer.setInterval(POLL_INTERVAL_MS)
        panel.set_running(False)

        if live:
            if not result.ok:
                panel.append_console_line(f"error → {result.reason}")
                if result.traceback:
                    for tb_line in result.traceback.splitlines():
                        panel.append_console_line(tb_line)
                panel.set_summary(f"el script falló: {result.reason}")
                self.log.add("RB-EDU-004", detail_fields={"reason": result.reason})
            else:
                self.log.add(
                    "RB-EDU-003",
                    detail_fields={"detail": f"ejecución Python completada en {result.duration_s:.3f} s"},
                )
                if was_hw:
                    panel.set_summary(f"ejecución en robot finalizada ({result.duration_s:.1f} s)")
                else:
                    panel.set_summary(f"simulación finalizada ({result.duration_s:.1f} s)")
            if not was_hw and not self.policy().simulation:
                self._apply_twin_positions()
            self._update_cartesian_position_label()
            return

        lines = [f"> {line}" for line in result.printed]
        lines += [
            f"{index}. {text}" for index, text in enumerate(describe_calls(result.calls), start=1)
        ]
        if not result.ok:
            lines.append(f"error → {result.reason}")
            if result.traceback:
                lines.extend(result.traceback.splitlines())
            panel.set_console(lines)
            panel.set_summary(f"el script falló: {result.reason}")
            self.log.add("RB-EDU-004", detail_fields={"reason": result.reason})
            return
        panel.set_console(lines)
        self.log.add("RB-EDU-003", detail_fields={
            "detail": f"{len(result.calls)} llamada(s) en {result.duration_s:.3f} s"
        })
        panel.set_summary(f"{len(result.calls)} llamada(s): nada enviado (solo comprobar)")

    def _simulate_python(self, result) -> None:
        """Reproduce en el gemelo el programa que construyó el script (bucles expandidos)."""
        if self.window is None:
            return
        panel = self.window.panels["python"]
        try:
            playback = calls_to_playback(
                result.calls, panel.waypoint_degrees(), start_deg=self._twin_user_degrees()
            )
        except CallError as exc:
            panel.set_summary(f"no se puede simular: {exc}")
            self.log.add("RB-SIM-003", detail_fields={"reason": str(exc)})
            return
        if not playback:
            panel.set_summary("el script no pide ningún movimiento")
            return
        if self._play_in_twin(playback, f"script de Python: {len(playback)} tramos"):
            panel.set_summary(f"simulando {len(playback)} tramo(s) en el gemelo")

    def _execute_python(self, result) -> None:
        """Ejecuta en el robot lo que construyó el script: **sin** escribir la EEPROM (`EDU-02`)."""
        if self.window is None:
            return
        panel = self.window.panels["python"]
        try:
            parts = calls_to_parts(result.calls, panel.waypoint_degrees())
        except CallError as exc:
            panel.set_summary(f"no se puede ejecutar: {exc}")
            self.log.add("RB-EDU-004", detail_fields={"reason": str(exc)})
            return
        if not any(part[0] in ("move", "move_joint") for part in parts):
            panel.set_summary("el script no pide ningún movimiento: no se envía nada")
            return
        self._python_probe_pending = True
        panel.set_summary("compilando el programa…")
        self._to_worker("compile_sequence", parts)

    def _twin_user_degrees(self):
        """Posición del gemelo en grados de usuario (o ``None``): resuelve un movimiento parcial.

        Se lee del gemelo y no del robot porque es lo que se está dibujando: si no hay posición
        fiable se devuelve ``None`` y el paso parcial se rechaza con el motivo, en vez de resolverse
        contra ceros inventados.
        """
        if self.window is None:
            return None
        positions = self.window.twin.joint_positions()
        if positions is None:
            return None
        try:
            model = np.asarray(positions, dtype=float)
            return tuple(float(value) for value in np.degrees(HRV2_CONFIG.to_user(model)))
        except Exception:  # noqa: BLE001 - sin posición fiable no se resuelve: se dice al simular
            return None

    def _on_python_failed(self, action: str, reason: str) -> None:
        """El sandbox no pudo dar resultado (timeout, proceso caído o protocolo roto)."""
        was_live = self._python_live_active
        self._stop_python_live(send_stop=was_live)
        if self.window is None:
            return
        panel = self.window.panels["python"]
        panel.set_running(False)
        panel.set_summary(f"el sandbox se detuvo: {reason}")
        self.log.add("RB-EDU-005", detail_fields={"reason": reason})

    def on_python_stop_requested(self) -> None:
        """«Detener»: mata el proceso del sandbox y para la reproducción o robot en marcha."""
        had_run = self._python_worker is not None or self._python_live_active
        self._stop_python_live(send_stop=True)
        if had_run:
            self.log.add("RB-EDU-005", detail_fields={"reason": "el usuario detuvo el script"})
        if self.window is not None:
            self.window.panels["python"].set_running(False)
            self.window.panels["python"].set_summary("detenido por el usuario")
        if self._sim_player is not None and self._sim_player.is_playing():
            self._sim_player.stop()
            self._on_simulation_finished()

    def on_python_script_changed(self) -> None:
        """El script cambió: lo que hubiera compilado deja de valer (no se guarda nada solo)."""
        if self.window is None:
            return
        panel = self.window.panels["python"]
        if not panel.is_running():
            panel.set_summary("sin ejecutar")

    def on_python_save_requested(self, path: str | Path | None = None) -> Path | None:
        """Guarda el script de Python en un archivo `.py` local (`Proyectos Guardados/Python`)."""
        if self.window is None:
            return None
        panel = self.window.panels["python"]
        target = path
        if target is None:
            self._python_projects_dir.mkdir(parents=True, exist_ok=True)
            chosen, _ = QFileDialog.getSaveFileName(
                self.window,
                "Guardar programa de Python",
                str(self._python_projects_dir / "programa_python.py"),
                "Scripts de Python (*.py)",
            )
            if not chosen:
                return None
            target = chosen
        target_path = Path(target)
        try:
            target_path.parent.mkdir(parents=True, exist_ok=True)
            target_path.write_text(panel.script(), encoding="utf-8")
        except OSError as exc:
            self.log.add("RB-EDU-004", detail_fields={"reason": str(exc)})
            return None
        if path is None:
            self._python_projects_dir = target_path.parent
        self.log.add("RB-EDU-003", detail_fields={"detail": f"guardado en {target_path.name}"})
        return target_path

    def on_python_load_requested(self, path: str | Path | None = None) -> bool:
        """Carga un script de Python desde un archivo `.py` local (`Proyectos Guardados/Python`)."""
        if self.window is None:
            return False
        panel = self.window.panels["python"]
        source = path
        if source is None:
            self._python_projects_dir.mkdir(parents=True, exist_ok=True)
            chosen, _ = QFileDialog.getOpenFileName(
                self.window,
                "Abrir programa de Python",
                str(self._python_projects_dir),
                "Scripts de Python (*.py)",
            )
            if not chosen:
                return False
            source = chosen
        source_path = Path(source)
        try:
            text = source_path.read_text(encoding="utf-8")
        except OSError as exc:
            self.log.add("RB-EDU-004", detail_fields={"reason": str(exc)})
            return False
        if path is None:
            self._python_projects_dir = source_path.parent
        panel.set_script(text)
        self.on_python_script_changed()
        self.log.add("RB-EDU-003", detail_fields={"detail": f"abierto {source_path.name}"})
        return True

    def set_theme(self, theme: str) -> None:
        """Cambia el tema en todas las ventanas **y actualiza su estado interno**.

        Detalle que costó un defecto real: antes solo se cambiaba la hoja de estilos
        (`setStyleSheet`), sin llamar a `apply_theme`. La ventana seguía creyendo que estaba en el
        tema anterior, así que el botón de la topbar calculaba siempre el mismo destino y **solo
        cambiaba una vez** (medido: tras la primera pulsación, `current_theme()` seguía en `dark`).
        """
        self._theme = theme
        for widget in (self.window, self.landing, self.connection, self.splash):
            if widget is None:
                continue
            if hasattr(widget, "apply_theme"):
                widget.apply_theme(theme)
            else:
                widget.setStyleSheet(build_qss(theme))
        self.log.add("RB-UI-001", detail_fields={"theme": theme})

    # ------------------------------------------------------------------ modelo
    def on_model_requested(self) -> None:
        """Abre el gestor de modelos (importar, validar, seleccionar) y carga el elegido."""
        from .model_manager import ModelManagerDialog, default_models_root

        dialog = ModelManagerDialog(default_models_root(), self.window)
        dialog.model_selected.connect(self.load_model_package)
        dialog.exec()

    def load_model_package(self, package: str | Path) -> bool:
        """Carga en el gemelo el URDF de un paquete importado y lo registra.

        Se lee el `manifest.json` del paquete para no adivinar el nombre del URDF; si no hay
        manifiesto, se dice el motivo y **no** se dibuja un modelo inventado.
        """
        if self.window is None:
            return False
        from reddobotics_core import ModelImportError, load_manifest

        package_dir = Path(package)
        try:
            manifest = load_manifest(package_dir)
        except (ModelImportError, OSError) as exc:
            self.log.add("RB-MDL-003", detail_fields={"reason": str(exc)})
            return False
        urdf = package_dir / str(manifest.get("urdf") or "model.urdf")
        if not urdf.is_file():
            self.log.add("RB-MDL-003", detail_fields={"reason": f"no se encuentra {urdf.name}"})
            return False
        try:
            # `load_model` devuelve (model_info, avisos, errores): los errores se **muestran**, no
            # se ocultan (contrato del gemelo, E4).
            info, warnings, errors = self.window.twin.load_model(urdf)
        except Exception as exc:  # noqa: BLE001 - un modelo roto no debe tumbar la aplicación
            self.log.add("RB-MDL-003", detail_fields={"reason": f"{type(exc).__name__}: {exc}"})
            return False
        name = str(manifest.get("display_name") or manifest.get("name") or package_dir.name)
        self._model_name = name
        self.window.set_model_name(name)
        self.log.add("RB-MDL-001", detail_fields={"name": name, "links": len(info.frames)})
        if warnings:
            self.log.add("RB-MDL-004", detail_fields={"detail": str(warnings[0])})
        if errors:
            self.log.add("RB-MDL-003", detail_fields={"reason": str(errors[0])})
            return False
        # El *worker* necesita el modelo para el jogging cartesiano (`D-95`): la cinemática inversa se
        # resuelve en **su** hilo, no en el de la interfaz. Sin sesión no hay a quién avisar (y no se
        # registra un fallo por eso).
        if self._worker is not None:
            self._to_worker("set_model_path", str(urdf))
        self._apply_policy()  # el gemelo pasa de "no disponible" a simulado/real
        self._update_cartesian_position_label()
        return True

    def model_name(self) -> str:
        return getattr(self, "_model_name", "")

    def _restore_model(self) -> None:
        """Recuerda el modelo ya cargado en esta sesión cuando se reconstruye el shell."""
        if self.window is None or not self.model_name():
            return
        self.window.set_model_name(self.model_name())

    def on_emergency_requested(self) -> None:
        """Botón de la interfaz: bloquea y pide parada controlada.

        **No** sustituye a la parada física: la emergencia real la corta el pulsador por hardware
        (`02-robot-safety.md` §2). Aquí se envía `STOP` y se bloquea la interfaz hasta rearmar.
        """
        self._local_emergency = True
        self._stop_blocks_live(send_stop=False)
        self._stop_hw_led_schedule()
        self._to_worker("stop_program")
        self.on_program_stop_simulation_requested()  # una simulación en curso también se corta
        self.log.add("RB-SAF-001", detail_fields={"source": "botón de la interfaz"})
        if self.window is not None:
            self.window.show_emergency_overlay(level_low=True)
        self._apply_policy()

    def on_emergency_clear(self) -> None:
        """Rearme deliberado (pulsación mantenida ~2 s) tras confirmar el brazo a mano."""
        self._local_emergency = False
        self._to_worker("emergency_clear")
        if self.window is not None:
            self.window.close_emergency_overlay()
        self.log.add("RB-SAF-003", detail_fields={})
        self._apply_policy()

    def on_execute_answered(self, confirmed: bool) -> None:
        if confirmed:
            self.log.add("RB-SAF-009", detail_fields={})
            self._to_worker("run_program")
        else:
            self.log.add("RB-SAF-010", detail_fields={"reason": "el operador dijo No"})

    def _on_emergency_changed(self, active: bool, level: bool) -> None:
        if active:
            self._stop_blocks_live(send_stop=False)
            self.log.add("RB-SAF-001", detail_fields={"source": "entrada GPIO39"})
            if self.window is not None:
                self.window.show_emergency_overlay(level_low=not level)
        elif not level:
            self.log.add("RB-SAF-002", detail_fields={})
            overlay = None if self.window is None else self.window.emergency_overlay()
            if overlay is not None:
                overlay.set_level_low(True)
        self._apply_policy()

    def disconnect(self) -> None:
        self._stop_hw_led_schedule()
        self._reset_led_rings()
        if self._worker is not None:
            self._worker.close()
        self.log.add("RB-LNK-007", detail_fields={})

    # ------------------------------------------------------------------ diagnóstico del bus
    @Slot()
    def on_servo_enable_toggled(self, enabled: bool) -> None:
        """«Habilitar robot» (`D-86`): pide dar o quitar el par de los servos.

        La interfaz solo refleja lo que el firmware confirme: si el comando se rechaza (sin
        calibración, sin sesión, emergencia), el botón vuelve a su sitio y el registro dice por qué.
        """
        if not self.policy().can_servo_enable():
            self.log.add("RB-UI-003", detail_fields={"reason": self.policy().blocked_reason()})
            if self.window is not None:
                self.window.set_servo_enable_state(self._servos_enabled)
            return
        self._to_worker("set_servo_enable", bool(enabled))

    def _on_servo_enable_changed(self, enabled: bool) -> None:
        """Estado **confirmado** por el robot: el botón no puede mentir."""
        self._servos_enabled = bool(enabled)
        if self.window is not None:
            self.window.set_servo_enable_state(self._servos_enabled)

    def on_servo_scan_requested(self) -> None:
        """«Servo SCAN»: pregunta al robot qué servos transmiten y abre la ventana con el estado."""
        if self._worker is None or not self._worker.is_connected():
            self.log.add(
                "RB-UI-003", detail_fields={"reason": "el barrido de servos necesita el robot"}
            )
            self._refresh_log_views()
            return
        self._worker.servo_scan()

    @Slot(object)
    def _on_servo_scan(self, response: object) -> None:
        """Reparte el resultado del barrido: al asistente si está abierto, si no en una ventana.

        Con el asistente de calibración abierto no se abre otra ventana encima: los IDs van
        directamente a sus filas, que es donde hacen falta para poder leer posiciones (`R-17`).
        """
        ids = tuple(response.ids()) if hasattr(response, "ids") else ()  # type: ignore[attr-defined]
        if self._wizard is not None:
            self._wizard.on_scan_result(ids)
            self._refresh_log_views()
            return
        dialog = ServoScanDialog(response, theme=self._theme, parent=self.window)  # type: ignore[arg-type]
        self._servo_scan_dialog = dialog
        self._refresh_log_views()
        dialog.exec()

    def servo_scan_dialog(self) -> ServoScanDialog | None:
        return getattr(self, "_servo_scan_dialog", None)

    # ------------------------------------------------------------------ calibración
    @Slot()
    def on_calibration_wizard_requested(self) -> None:
        """Abre «Calibrar robot» (`CAL-01`) y acelera el sondeo mientras esté abierto."""
        if self._worker is None or not self._worker.is_connected():
            self.log.add(
                "RB-UI-003",
                detail_fields={"reason": "el asistente de calibración necesita leer el robot"},
            )
            self._refresh_log_views()
            return
        if self._wizard is not None:
            self._wizard.show()
            self._wizard.raise_()
            return
        self._wizard = CalibrationWizard(
            # La captura canónica la define el asistente (J1–J5 sí, J6 no): una sola política.
            capture=default_capture(prefill=self._calibration_prefill()),
            theme=self._theme,
            parent=self.window,
        )
        self._wizard.save_requested.connect(self.on_calibration_save_requested)
        self._wizard.notice.connect(self._on_wizard_notice)
        self._wizard.closed.connect(self.on_calibration_wizard_closed)
        self._wizard.scan_requested.connect(self.on_servo_scan_requested)
        self._wizard.show()
        self.log.add("RB-CAL-007", detail_fields={"detail": "abierto; solo lectura, sin movimiento"})
        self._timer.stop()          # un solo sondeo: el rápido sustituye al normal
        self._wizard_timer.start()
        self._refresh_log_views()

    @Slot()
    def on_calibration_wizard_closed(self) -> None:
        self._wizard_timer.stop()
        self._wizard = None
        if self._mode == UiMode.CONNECTED:
            self._timer.start()     # vuelve la cadencia normal
        self.log.add("RB-CAL-007", detail_fields={"detail": "cerrado por el usuario"})
        self._refresh_log_views()

    @Slot(str, dict)
    def _on_wizard_notice(self, code: str, fields: dict) -> None:
        self.log.add(code, detail_fields=fields)
        self._refresh_log_views()

    @Slot(list)
    def on_calibration_write_requested(self, values: list) -> None:
        """La tabla del panel: de los números a una calibración validada y a la escritura."""
        try:
            calibration = self._calibration_from_values(values)
        except CalibrationError as exc:
            self.log.add("RB-CAL-003", detail_fields={"reason": str(exc), "detail": str(exc)})
            self._refresh_log_views()
            return
        self.on_calibration_save_requested(calibration)

    @Slot(object)
    def on_calibration_save_requested(self, calibration: object) -> None:
        """Envía la calibración al robot: se escribe, se relee y se verifica (`CAL-02`)."""
        if not isinstance(calibration, CalibrationSet):
            return
        if self._worker is None or not self._worker.is_connected():
            message = "sin sesión con el robot: la calibración no se puede escribir"
            self.log.add("RB-UI-003", detail_fields={"reason": message})
            if self._wizard is not None:
                self._wizard.on_saved(False, message)
            self._refresh_log_views()
            return
        self._last_calibration = calibration
        self._worker.write_calibration(calibration)

    @Slot(object)
    def _on_calibration_written(self, data: object) -> None:
        """El robot confirmó la escritura: se guarda el respaldo local y se avisa al asistente."""
        names = tuple(spec.name for spec in HRV2_CONFIG.joints)
        stored = calibration_from_protocol(  # type: ignore[arg-type]
            data, robot=HRV2_CONFIG.name, names=names
        )
        # El protocolo no lleva el número de serie en `CALIBRATION_DATA`: se conserva el que el
        # robot dijo en `INFO`, para que la copia local identifique de qué robot es (`CAL-03`).
        stored = replace(stored, serial=self._robot_serial())
        self._last_calibration = stored
        message = "Calibración guardada en el robot y verificada por relectura."
        path = self._write_calibration_backup(stored)
        if path is not None:
            message += f" Copia local: {path.name}."
        if self._wizard is not None:
            self._wizard.on_saved(True, message)
        self._apply_policy()
        self._refresh_log_views()

    def _calibration_prefill(self) -> CalibrationSet | None:
        """Valores previos para recalibrar: los del robot y, si no hay, el respaldo local.

        El orden importa (`CAL-03`): la EEPROM es la autoridad; el archivo solo rellena cuando el
        robot no tiene nada que conservar.
        """
        if self._last_calibration is not None and self._last_calibration.is_valid(HRV2_CONFIG):
            return self._last_calibration
        return self._read_calibration_backup()

    def _read_calibration_backup(self) -> CalibrationSet | None:
        """Último respaldo local legible, o ``None``. Un archivo corrupto **no** se usa."""
        directory = self._calibrations_dir
        if not directory.is_dir():
            return None
        files = sorted(directory.glob("*.json"))
        if not files:
            return None
        newest = files[-1]
        try:
            calibration = CalibrationSet.load_json(newest)
        except CalibrationError as exc:
            self.log.add(
                "RB-CAL-003",
                detail_fields={"reason": f"respaldo local ilegible: {exc}", "detail": str(exc)},
            )
            return None
        self.log.add(
            "RB-CAL-007", detail_fields={"detail": f"respaldo local cargado de {newest.name}"}
        )
        return calibration

    def _write_calibration_backup(self, calibration: CalibrationSet) -> Path | None:
        """Copia local en `Calibraciones/`. Nunca sustituye a la memoria del robot."""
        when = time.strftime("%Y%m%d-%H%M%S")
        try:
            self._calibrations_dir.mkdir(parents=True, exist_ok=True)
            path = self._calibrations_dir / calibration_backup_name(calibration, when)
            calibration.save_json(path)
        except (OSError, CalibrationError) as exc:
            self.log.add(
                "RB-CAL-003",
                detail_fields={
                    "reason": f"no se pudo guardar el respaldo local: {exc}",
                    "detail": str(exc),
                },
            )
            return None
        self.log.add("RB-CAL-006", detail_fields={"path": str(path)})
        return path

    def _calibration_from_values(self, values: list) -> CalibrationSet:
        """Convierte las filas de la tabla del panel en una calibración validada.

        Una sola implementación para el panel y el asistente: los dos acaban en el mismo
        `CalibrationSet` y en la misma escritura verificada.
        """
        if len(values) != HRV2_CONFIG.dof:
            raise CalibrationError(
                f"se esperaban {HRV2_CONFIG.dof} filas de eje, llegaron {len(values)}"
            )
        joints = []
        for spec, row in zip(HRV2_CONFIG.joints, values):
            minimum, maximum, zero, sign = (int(item) for item in row)
            joints.append(
                JointCalibration(
                    name=spec.name,
                    min_counts=minimum,
                    max_counts=maximum,
                    zero_offset=zero,
                    sign=sign,
                )
            )
        candidate = CalibrationSet(
            joints=tuple(joints),
            calibrated=True,
            robot=HRV2_CONFIG.name,
            serial=self._robot_serial(),
        )
        problems = candidate.violations(HRV2_CONFIG)
        if problems:
            raise CalibrationError(
                "la calibración de la tabla no es válida: " + "; ".join(problems)
            )
        return candidate

    def _robot_serial(self) -> str | None:
        serial = getattr(self._last_info, "serial", None)
        return str(serial) if serial else None

    def wizard(self) -> CalibrationWizard | None:
        return self._wizard

    # ------------------------------------------------------------------ sondeo
    def _poll(self) -> None:
        """Pide un ciclo de telemetría. El trabajo real ocurre en el hilo del trabajador."""
        if self._worker is None:
            return
        self._worker.poll()
        # La lectura del bus va **después** del sondeo y en este mismo hilo (`R-19`): los IDs que se
        # piden se fijan justo antes, en `_read_bus_if_due` (`D-82`, `D-86`).
        self._read_bus_if_due()
        if self._snapshot is not None and self._snapshot.is_stale(time.monotonic(), STALE_AFTER_S):
            self._apply_policy()  # el gemelo pasa a "datos desactualizados" por sí solo

    def _bus_read_ids(self) -> tuple[int, ...]:
        """IDs de servo que tiene sentido preguntar al bus: los del asistente o los calibrados.

        El asistente declara los suyos; fuera de él (por ejemplo para que el gemelo siga al robot
        mientras los servos están libres) se usan los guardados en la calibración. Nunca se inventan
        IDs: un eje sin ID se queda sin lectura.
        """
        declared = tuple(servo_id for servo_id in self._wizard_servo_ids() if servo_id)
        if declared:
            return declared
        calibration = self._calibration
        if calibration is None:
            return ()
        joints = getattr(calibration, "joints", ())
        return tuple(int(getattr(joint, "servo_id", 0) or 0) for joint in joints)

    def _read_bus_if_due(self) -> None:
        """Lee posiciones del bus con límite de frecuencia (`D-82`, `D-86`).

        Se hace **en este mismo hilo** (el que ya sondea el estado): el puerto serie no admite dos
        peticiones a la vez y leer el bus desde otro hilo desincronizó el enlace, se perdió el
        heartbeat y hubo que reconectar (`R-19`).

        Se lee en dos casos: mientras el asistente necesita posiciones que `STATUS` aún no da, y
        —aunque `STATUS` ya informe— mientras los servos estén **libres**, porque entonces el brazo se
        mueve a mano y el gemelo debe seguirlo con la fuente más fresca (el bus, a 5 Hz) en vez de
        esperar al sondeo de estado (~2 Hz), que es lo que producía el movimiento a tirones.
        """
        if self._worker is None:
            return
        ids = self._bus_read_ids()
        if not any(ids):
            return
        snapshot_lacks_readings = self._snapshot is not None and any(
            value is None for value in self._snapshot.joint_counts()
        )
        want_live_view = self._wizard is not None and (
            self._snapshot is None or snapshot_lacks_readings
        )
        want_smooth_twin = self._mode == UiMode.CONNECTED and (
            not self._servos_enabled or self._jog_active
        )
        if not (want_live_view or want_smooth_twin):
            return
        now = time.monotonic()
        if (now - self._last_bus_read_s) < BUS_READING_MIN_INTERVAL_S:
            return
        self._last_bus_read_s = now
        # Los IDs se fijan **directamente** en el trabajador (igual que el sondeo): el trabajador no
        # vive en otro hilo de verdad, así que una señal en cola podría aplicarse después de la
        # lectura y usar los IDs anteriores.
        self._worker.set_bus_readings_ids(ids)
        self._worker.read_bus()

    def _wizard_servo_ids(self) -> tuple[int, ...]:
        """IDs de servo declarados en el asistente abierto (vacío si no hay asistente)."""
        if self._wizard is None:
            return ()
        return tuple(self._wizard.servo_ids())

    def _wizard_readings(self) -> tuple[int | None, ...] | None:
        """Counts por eje para el asistente: los de `STATUS` y, donde falte, los leídos del bus.

        Por qué existe: el firmware informa de la posición de un eje **solo** si tiene su ID guardado
        en la calibración (`D-77`), así que antes de la primera calibración los seis ejes llegan como
        «sin lectura» y el asistente no podía capturar nada —ni, por tanto, guardar nunca— aunque el
        bus respondiera. El robot lee esas posiciones con `SERVO_SCAN` (solo lectura) en el hilo del
        trabajador; aquí solo se combinan los dos datos.
        """
        if self._wizard is None or self._snapshot is None:
            return None
        counts: list[int | None] = list(self._snapshot.joint_counts())
        ids = self._wizard_servo_ids()
        for index, servo_id in enumerate(ids[: len(counts)]):
            if counts[index] is not None or not servo_id:
                continue
            position = self._bus_positions.get(servo_id)
            if position is not None and 0 <= position <= 4095:
                counts[index] = int(position)
        return tuple(counts)

    @Slot(object)
    def _on_bus_positions(self, positions: object) -> None:
        """Posiciones leídas del bus por el trabajador (solo lectura, `D-82`)."""
        self._bus_positions = dict(positions) if isinstance(positions, dict) else {}
        readings = self._wizard_readings()
        if readings is not None and self._wizard is not None:
            # Se refresca en cuanto llega la lectura del bus (a su ritmo, ~5 Hz) sin esperar al
            # siguiente `STATUS`: la barra sigue el movimiento de la mano.
            self._wizard.set_readings(readings)
        # El gemelo también se refresca aquí: es la fuente rápida con los servos libres (`D-86`), y
        # sin esto esperaría al sondeo de estado y el movimiento se vería a tirones.
        self._apply_twin_positions()

    def _refresh_log_views(self) -> None:
        if self.window is None:
            return
        self.window.log_bar.refresh()
        from .log_view import LogView

        view = self.window.panel("diagnostics").findChild(LogView)
        if view is not None:
            view.refresh()

    # ------------------------------------------------------------------ cierre
    def shutdown(self) -> None:
        """Cierra el hilo del trabajador: la aplicación no deja hilos vivos."""
        self._timer.stop()
        self._wizard_timer.stop()
        self._stop_blocks_live(send_stop=False)
        self._stop_python_live(send_stop=False)
        if self._wizard is not None:
            self._wizard.close()
        if self._sim_player is not None:
            self._sim_player.stop()  # no dejar temporizadores vivos al salir
        if self._python_worker is not None:
            # El sandbox es un **proceso**: se mata al cerrar, para no dejar un script corriendo solo.
            self._python_worker.cancel()
            self._python_worker = None
        if self._worker is not None:
            self._worker.close()
        if self._thread is not None:
            self._thread.quit()
            self._thread.wait(2000)
            self._thread = None
            self._worker = None
        if self.window is not None and not self._confirm_exit:
            window = self.window
            self.window = None
            blocks_panel = window.panels.get("blocks")
            if blocks_panel is not None and hasattr(blocks_panel, "editor"):
                blocks_panel.editor.scene.clear()
            window.close()
            window.deleteLater()
            app = QApplication.instance()
            if app is not None:
                app.processEvents()


class _TwinLiveAdapter:
    """Adaptador de ejecución en vivo para simular bloques o Python sobre el gemelo 3D."""

    def __init__(self, app: RobotApp, inputs_source: str = "blocks") -> None:
        self._app = app
        self._inputs_source = str(inputs_source)

    def read_inputs(self) -> dict[int, bool]:
        if self._app.window is None:
            return {}
        return self._app.window.panels[self._inputs_source].simulated_inputs()

    def read_robot_pos(self) -> dict[str, float]:
        pos: dict[str, float] = {}
        deg = self._app.current_joint_deg()
        if deg is not None:
            for idx, val in enumerate(deg):
                pos[f"J{idx + 1}"] = float(val)
        if self._app.window is not None:
            backend = getattr(self._app.window.twin, "backend", None)
            q_model = self._app._twin_model_rad()
            if backend is not None and q_model is not None:
                try:
                    pose = backend.forward_kinematics(q_model)
                    pos["X"] = float(pose.translation[0]) * 1000.0
                    pos["Y"] = float(pose.translation[1]) * 1000.0
                    pos["Z"] = float(pose.translation[2]) * 1000.0
                except Exception:  # noqa: BLE001
                    pass
        return pos

    def is_moving(self) -> bool:
        player = self._app._sim_player
        return player is not None and player.is_playing()

    def move_to_joints(self, joint_deg: tuple[float, ...], speed_pct: int | None) -> None:
        from reddobotics_core import HRV2_CONFIG, CoreError, move_j

        current_deg = self._app.current_joint_deg()
        if current_deg is None:
            raise BlockError("sin modelo cargado para mover el gemelo")
        cfg = HRV2_CONFIG if speed_pct is None else HRV2_CONFIG.with_speed(int(speed_pct))
        try:
            trajectory = move_j(
                cfg,
                np.radians(np.asarray(current_deg, dtype=float)),
                np.radians(np.asarray(joint_deg, dtype=float)),
            )
        except (CoreError, ValueError) as exc:
            raise BlockError(str(exc)) from exc
        player = self._app._simulation_player()
        if player is None or not player.play_trajectory(trajectory.points):
            raise BlockError((player.last_error if player else "") or "no se pudo iniciar el tramo")

    def move_single_joint(self, joint_index: int, angle_deg: float, speed_pct: int | None) -> None:
        current_deg = self._app.current_joint_deg()
        if current_deg is None:
            raise BlockError("sin modelo cargado para mover el gemelo")
        goal = list(current_deg)
        if not 0 <= int(joint_index) < len(goal):
            raise BlockError(f"eje inválido J{int(joint_index) + 1}")
        goal[int(joint_index)] = float(angle_deg)
        self.move_to_joints(tuple(goal), speed_pct)

    def move_cartesian(self, axis: str, delta: float, frame: str, speed_pct: int | None) -> None:
        if abs(float(delta)) < 1e-9:
            return
        from reddobotics_core import CARTESIAN_ROTATION_AXES, HRV2_CONFIG, CoreError, jog_cartesian

        if self._app.window is None:
            raise BlockError("sin ventana para simulación cartesiana")
        backend = getattr(self._app.window.twin, "backend", None)
        if backend is None:
            raise BlockError("sin modelo cinemático cargado en el gemelo")
        current_deg = self._app.current_joint_deg()
        if current_deg is None:
            raise BlockError("sin posición actual del gemelo")
        key = str(axis).strip().upper()
        delta_internal = (
            float(np.radians(float(delta)))
            if key in CARTESIAN_ROTATION_AXES
            else float(delta) / 1000.0
        )
        q_user = np.radians(np.asarray(current_deg, dtype=float))
        cfg = HRV2_CONFIG if speed_pct is None else HRV2_CONFIG.with_speed(int(speed_pct))
        try:
            trajectory = jog_cartesian(
                cfg,
                backend,
                HRV2_CONFIG.to_model(q_user),
                q_user,
                key,
                delta_internal,
                reference_frame=frame,
            )
        except (CoreError, ValueError) as exc:
            raise BlockError(str(exc)) from exc
        player = self._app._simulation_player()
        if player is None or not player.play_trajectory(trajectory.points):
            raise BlockError((player.last_error if player else "") or "no se pudo iniciar el tramo")

    def set_output(self, output_id: int, level: int) -> None:
        self.log_note(f"simulación: salida {output_id} → {'ON' if level else 'OFF'}")

    def set_led(self, ring: int, red: int, green: int, blue: int) -> None:
        self._app._update_led_rings(ring, red, green, blue)
        self.log_note(f"simulación: LED aro {ring} ({red},{green},{blue})")

    def move_stepper(self, steps: int, speed_steps_s: int) -> None:
        self.log_note(f"simulación: stepper {steps:+d} pasos a {speed_steps_s} pasos/seg")

    def log_note(self, message: str) -> None:
        self._app.log.add("RB-SIM-001", detail_fields={"detail": message})

    def stop_motion(self) -> None:
        if self._app._sim_player is not None and self._app._sim_player.is_playing():
            self._app._sim_player.stop()


class _HardwareLiveAdapter:
    """Adaptador de ejecución en vivo desde PC sobre el robot conectado (sin EEPROM)."""

    _TARGET_TOL_DEG = 2.0
    _MOTION_STEP_DEG = 0.3
    _SETTLE_QUIET_S = 0.25
    _MAX_SETTLE_TAIL_S = 2.0

    def __init__(self, app: RobotApp) -> None:
        self._app = app
        self._move_in_flight = False
        self._dispatch_status_seq = -1
        self._rejected_reason = ""
        self._planned_duration_s = 0.0
        self._min_done_at = 0.0
        self._max_done_at = 0.0
        self._target_deg: tuple[float, ...] | None = None
        self._last_obs_deg: tuple[float, ...] | None = None
        self._last_motion_at = 0.0
        self._last_obs_seq = -1

    def _begin_move(self) -> None:
        self._rejected_reason = ""
        self._move_in_flight = True
        self._planned_duration_s = 0.0
        self._min_done_at = 0.0
        self._max_done_at = 0.0
        self._target_deg = None
        self._last_obs_deg = None
        self._last_motion_at = 0.0
        self._last_obs_seq = -1
        self._dispatch_status_seq = self._app._status_seq

    def on_move_planned(self, duration_s: float, target_deg: object) -> None:
        self._planned_duration_s = max(0.0, float(duration_s))
        try:
            vals = tuple(float(v) for v in target_deg)  # type: ignore[union-attr]
        except TypeError:
            vals = ()
        self._target_deg = vals if len(vals) == 6 else None

    def on_move_started(self) -> None:
        now = time.monotonic()
        self._move_in_flight = False
        self._dispatch_status_seq = self._app._status_seq
        self._min_done_at = now + self._planned_duration_s
        self._max_done_at = self._min_done_at + max(
            self._MAX_SETTLE_TAIL_S, self._planned_duration_s * 0.75
        )
        self._last_obs_deg = self._app._joint_deg_from_telemetry()
        self._last_motion_at = self._min_done_at
        self._last_obs_seq = self._app._status_seq

    def on_move_failed(self, reason: str) -> None:
        self._move_in_flight = False
        self._rejected_reason = reason

    def read_inputs(self) -> dict[int, bool]:
        snap = self._app._snapshot
        if snap is None:
            return {}
        by_name = {"IN1": 1, "IN2": 2, "GRIPPER_IN": 3}
        out: dict[int, bool] = {}
        for name, val in snap.io_lines():
            if name in by_name:
                out[by_name[name]] = bool(val)
        return out

    def read_robot_pos(self) -> dict[str, float]:
        pos: dict[str, float] = {}
        deg = self._app._joint_deg_from_telemetry() or self._app.current_joint_deg()
        if deg is not None:
            for idx, val in enumerate(deg):
                pos[f"J{idx + 1}"] = float(val)
            if self._app.window is not None:
                backend = getattr(self._app.window.twin, "backend", None)
                if backend is not None:
                    try:
                        from reddobotics_core import HRV2_CONFIG

                        q_model = HRV2_CONFIG.to_model(np.radians(np.asarray(deg, dtype=float)))
                        pose = backend.forward_kinematics(q_model)
                        pos["X"] = float(pose.translation[0]) * 1000.0
                        pos["Y"] = float(pose.translation[1]) * 1000.0
                        pos["Z"] = float(pose.translation[2]) * 1000.0
                    except Exception:  # noqa: BLE001
                        pass
        return pos

    def is_moving(self) -> bool:
        if self._rejected_reason:
            msg = self._rejected_reason
            self._rejected_reason = ""
            raise BlockError(msg)
        if not self._app.policy().can_jog():
            raise BlockError(self._app.policy().blocked_reason() or "enlace o habilitación perdidos")
        if self._move_in_flight:
            return True
        if self._app._status_seq <= self._dispatch_status_seq:
            return True
        now = time.monotonic()
        if now < self._min_done_at:
            return True
        snap = self._app._snapshot
        if snap is not None and snap.status is not None and snap.status.state == 5:
            return True
        # Firmware ya salió de RUNNING (o es anterior a D-95): verifica llegada o reposo estable.
        seq = self._app._status_seq
        if seq != self._last_obs_seq:
            deg = self._app._joint_deg_from_telemetry()
            if deg is not None:
                if self._last_obs_deg is not None and max(
                    abs(a - b) for a, b in zip(deg, self._last_obs_deg)
                ) > self._MOTION_STEP_DEG:
                    self._last_motion_at = now
                self._last_obs_deg = tuple(float(v) for v in deg)
            self._last_obs_seq = seq
        if now >= self._max_done_at:
            return False
        if self._target_deg is not None and self._last_obs_deg is not None:
            err = max(abs(a - b) for a, b in zip(self._last_obs_deg, self._target_deg))
            if err <= self._TARGET_TOL_DEG:
                return False
            if now < self._min_done_at + self._SETTLE_QUIET_S:
                return True
            if now - self._last_motion_at < self._SETTLE_QUIET_S:
                return True
        return False

    def move_to_joints(self, joint_deg: tuple[float, ...], speed_pct: int | None) -> None:
        self._begin_move()
        self._app._to_worker(
            "run_staged_joints",
            tuple(float(v) for v in joint_deg),
            speed_pct,
            "Bloques en vivo",
        )

    def move_single_joint(self, joint_index: int, angle_deg: float, speed_pct: int | None) -> None:
        self._begin_move()
        self._app._to_worker(
            "run_staged_single_joint",
            int(joint_index),
            float(angle_deg),
            speed_pct,
        )

    def move_cartesian(self, axis: str, delta: float, frame: str, speed_pct: int | None) -> None:
        if abs(float(delta)) < 1e-9:
            return
        self._begin_move()
        self._app._to_worker(
            "run_staged_cartesian",
            str(axis),
            float(delta),
            str(frame),
            speed_pct,
        )

    def set_output(self, output_id: int, level: int) -> None:
        self._app._to_worker("set_output", int(output_id), bool(level))

    def set_led(self, ring: int, red: int, green: int, blue: int) -> None:
        self._app._update_led_rings(ring, red, green, blue)
        self._app._to_worker("set_led", int(ring), int(red), int(green), int(blue))

    def move_stepper(self, steps: int, speed_steps_s: int) -> None:
        self._app._to_worker("move_stepper", int(steps), int(speed_steps_s))

    def log_note(self, message: str) -> None:
        self._app.log.add("RB-EDU-001", detail_fields={"detail": message})

    def stop_motion(self) -> None:
        self._app._to_worker("stop_program")


def install_excepthook(app: RobotApp) -> None:
    """Registra los fallos no controlados en el *system log* y los muestra en la consola.

    Existe por un motivo concreto: durante E7 la aplicación se cerraba sin dejar ni una línea de
    traza, y depurar eso a ciegas costó tiempo. Con esto, un fallo inesperado **siempre** deja
    constancia (código de evento + traza), en lugar de desaparecer sin explicación.
    """
    import traceback

    def hook(exc_type, exc_value, exc_tb) -> None:
        if issubclass(exc_type, KeyboardInterrupt):
            sys.__excepthook__(exc_type, exc_value, exc_tb)
            return
        detail = "".join(traceback.format_exception(exc_type, exc_value, exc_tb))
        sys.stderr.write(detail)
        sys.stderr.flush()
        try:
            app.log.add("RB-UI-008", detail_fields={
                "detail": f"{exc_type.__name__}: {exc_value}",
                "trace": detail.strip().splitlines()[-1],
            })
            if app.window is not None:
                app._refresh_log_views()  # noqa: SLF001 - es la misma clase
        except Exception:  # noqa: BLE001 - registrar un fallo no puede provocar otro
            pass

    sys.excepthook = hook


def main(argv: list[str] | None = None) -> int:
    """Entrada de la aplicación de escritorio."""
    app = RobotApp(argv=argv)
    install_excepthook(app)
    return app.start()