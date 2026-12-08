"""Biblioteca de Python del HRV2: la API con la que se escribe un programa (`E8`).

``from reddobotics import HRV2``

Este paquete es la **fachada** entre quien escribe un programa y el motor que ya existe
(`reddobotics_core` + `reddobotics_transport`). No reimplementa nada: traduce llamadas legibles
(``robot.move_to("Punto1")``) a los mismos tramos que produce el editor por bloques y los compila con
el **mismo** motor (`MotionExecutor.plan_sequence` + `compile_sequence`), así que el panel de
Programas, el editor por bloques y un script de Python generan el mismo `RBWF` (`EDU-01`).

**Cómo funciona un script** (importante, y distinto de «cada línea se mueve ya»): las llamadas de
movimiento **construyen** el programa —como los bloques— y el robot se mueve cuando el script pide
ejecutarlo. El motivo no es estético: quien secuencia y temporiza es el **firmware** (`02-robot-safety.md`
§8), que ejecuta instrucciones ya compiladas; el PC no puede mandar «ve a este punto» y esperar sin
inventarse los tiempos. Así que::

    robot = HRV2.connect("COM5")      # o HRV2.simulated(...) o el sandbox
    robot.move_to("Punto1")           # añade un movimiento al programa
    robot.gripper(closed=True)        # añade una instrucción de salida
    robot.run()                       # ahora sí: se sube al *staging* y se ejecuta

**Tres modos, la misma API** (lo usa el sandbox para ejecutar el script sin robot):

* ``live`` — ``connect()``: sesión real; ``run()`` sube al *staging* y ejecuta; ``upload()`` escribe la
  EEPROM (acción explícita, `EDU-02`).
* ``simulated`` — ``simulated()``: planifica y valida, **no envía** nada.
* ``record`` — ``recording()``: no hay robot; las llamadas se **graban** para que la aplicación las
  compile con su sesión (es lo que hace el sandbox educativo en un proceso aparte).

Lo que esta API **no** permite, a propósito: escribir la EEPROM desde un script del sandbox
(`upload()` falla en modo grabación), saltarse la calibración, cambiar límites ni hablar con el bus de
servos. El detalle está en `docs/architecture/python_api.md`.

Requisitos: `EDU-01`..`EDU-05`, `SAFE-09`, `SAFE-14`, `MEM-03`.
"""

from __future__ import annotations

import math

import numpy as np

from reddobotics_core import HRV2_CONFIG, CalibrationSet, RobotConfig, deg
from reddobotics_core.waypoints import WaypointStore
from reddobotics_protocol.workflow import OUTPUT_GRIPPER, OUTPUT_IDS
from reddobotics_transport import MotionExecutor, RobotSession, SerialTransport
from reddobotics_transport.errors import RobotError

from .calls import (
    MAX_SIMULATED_TRACKS,
    MOVE_DURATION_S,
    CallError,
    calls_to_parts,
    calls_to_playback,
    describe_calls,
    normalize_calls,
)

__all__ = [
    "MODES",
    "HRV2",
    "ScriptError",
    "install_sandbox_recorder",
]

#: Modos de la fachada: sesión real, simulación sin envío y grabación (sandbox).
MODES = ("live", "simulated", "record")

_RINGS = {"lower": 0, "upper": 1, "both": 2}

#: Robot que devolverán ``connect()``/``simulated()`` mientras corre el sandbox. Se instala desde
#: `reddobotics_sandbox` para que un script escrito para el robot se pueda ejecutar **sin** robot: el
#: script no cambia, cambia el backend.
_SANDBOX_RECORDER: "HRV2 | None" = None


def install_sandbox_recorder(robot: "HRV2") -> None:
    """Hace que ``HRV2.connect()`` devuelva ``robot`` (lo usa el sandbox; no es API de usuario)."""
    global _SANDBOX_RECORDER
    _SANDBOX_RECORDER = robot


class ScriptError(RuntimeError):
    """La llamada no se puede hacer así, o no existe en este modo (p. ej. leer el robot sin robot)."""


def _speed(speed_pct: int | None) -> int | None:
    """Multiplicador de un movimiento: ``None`` (el de la configuración) o 1..100."""
    if speed_pct is None:
        return None
    value = int(speed_pct)
    if not 1 <= value <= 100:
        raise ScriptError(f"speed_pct: {speed_pct} % está fuera de 1..100 (solo puede reducir)")
    return value


def _six(values) -> tuple[float, ...]:
    """Seis ángulos. Menos de seis es error explícito: no se rellena lo que falta con ceros."""
    if hasattr(values, "joint_deg"):
        values = values.joint_deg
    try:
        items = [float(value) for value in values]
    except TypeError as exc:
        raise ScriptError(f"se esperaban seis ángulos en grados, llegó {values!r}") from exc
    if len(items) != 6:
        raise ScriptError(f"se esperaban seis ángulos, llegaron {len(items)}: {values!r}")
    return tuple(items)


def _pretty_joints(message: str) -> str:
    """«joint_3» → «J3»: el alumno escribe J1..J6, y el mensaje debe hablar su idioma.

    El nombre del eje en el modelo es ``joint_1``… (viene del URDF); traducirlo en el mensaje evita
    que un error de límites parezca referirse a otra cosa.
    """
    for index in range(1, 7):
        message = message.replace(f"joint_{index}", f"J{index}")
    return message


def _joint_index(joint) -> int:
    """``"J1"``/``"j1"``/``1``/``0`` → índice ``0..5``. El usuario numera desde 1 (`J1`)."""
    if isinstance(joint, bool):
        raise ScriptError(f"articulación inválida: {joint!r}")
    if isinstance(joint, int):
        index = joint - 1 if joint >= 1 else joint
    elif isinstance(joint, str):
        text = joint.strip().upper().lstrip("J")
        if not text.isdigit():
            raise ScriptError(f"articulación inválida: {joint!r}; usa «J1»..«J6» o 1..6")
        index = int(text) - 1
    else:
        raise ScriptError(f"articulación inválida: {joint!r}; usa «J1»..«J6» o 1..6")
    if not 0 <= index <= 5:
        raise ScriptError(f"articulación fuera de rango: {joint!r}; usa «J1»..«J6» o 1..6")
    return index


def _input_channel(channel) -> int:
    if isinstance(channel, bool):
        raise ScriptError(f"entrada inválida: {channel!r}; usa 1 (IN1), 2 (IN2) o 3 (GRIPPER_IN)")
    if isinstance(channel, str):
        key = channel.strip().upper()
        mapping = {"IN1": 1, "1": 1, "IN2": 2, "2": 2, "GRIPPER": 3, "GRIPPER_IN": 3, "3": 3}
        if key in mapping:
            return mapping[key]
        raise ScriptError(f"entrada inválida: {channel!r}; usa IN1/1, IN2/2 o GRIPPER_IN/3")
    cid = int(channel)
    if cid not in (1, 2, 3):
        raise ScriptError(f"entrada inválida: {channel!r}; usa 1 (IN1), 2 (IN2) o 3 (GRIPPER_IN)")
    return cid


def _output_channel(channel) -> int:
    if isinstance(channel, bool):
        raise ScriptError(f"salida inválida: {channel!r}; usa 1 (OUT1), 2 (OUT2) o 3 (GRIPPER_OUT)")
    if isinstance(channel, str):
        key = channel.strip().upper()
        mapping = {"OUT1": 1, "1": 1, "OUT2": 2, "2": 2, "GRIPPER": 3, "GRIPPER_OUT": 3, "3": 3}
        if key in mapping:
            return mapping[key]
        raise ScriptError(f"salida inválida: {channel!r}; usa OUT1/1, OUT2/2 o GRIPPER_OUT/3")
    oid = int(channel)
    if oid not in OUTPUT_IDS:
        raise ScriptError(f"salida inválida: {channel!r}; usa 1 (OUT1), 2 (OUT2) o 3 (gripper)")
    return oid


def _parse_color(value) -> tuple[int, int, int]:
    """``"#FFC000"`` o ``(255, 192, 0)`` → ``(r, g, b)`` de 0 a 255."""
    if isinstance(value, str):
        text = value.strip().lstrip("#")
        if len(text) == 3:
            text = "".join(channel * 2 for channel in text)
        if len(text) != 6:
            raise ScriptError(f"color inválido: {value!r}; usa «#RRGGBB»")
        try:
            numbers = [int(text[index : index + 2], 16) for index in (0, 2, 4)]
        except ValueError as exc:
            raise ScriptError(f"color inválido: {value!r}; usa «#RRGGBB»") from exc
        return numbers[0], numbers[1], numbers[2]
    if isinstance(value, (tuple, list)) and len(value) == 3:
        numbers = []
        for channel in value:
            number = int(channel)
            if not 0 <= number <= 255:
                raise ScriptError(f"color fuera de 0..255: {value!r}")
            numbers.append(number)
        return numbers[0], numbers[1], numbers[2]
    raise ScriptError(f"color inválido: {value!r}; usa «#RRGGBB» o (r, g, b)")



def _load_waypoints(path=None) -> dict:
    """Puntos guardados como ``nombre → grados``. Un archivo ilegible deja el mapa vacío.

    Los puntos son datos de la aplicación, así que un JSON corrupto no puede impedir que un script
    arranque: se avisa por la ausencia del punto cuando se use, no reventando al importar.
    """
    store = WaypointStore(path)
    store.load()
    return {waypoint.name: waypoint.joint_deg for waypoint in store.waypoints()}


def _pick_port() -> str:
    """Sin ``port``: si hay **un** puerto serie se usa; si hay varios o ninguno, se dice cuáles hay.

    Adivinar el puerto es la clase de atajo que acaba moviendo el robot equivocado, así que no se
    adivina: se falla con la lista delante (`GUI-21`).
    """
    from reddobotics_transport import list_serial_ports

    ports = list(list_serial_ports())
    if len(ports) == 1:
        return ports[0].device
    if not ports:
        raise ScriptError("no hay ningún puerto serie: pasa port=\"COM…\" o usa HRV2.simulated()")
    names = ", ".join(port.device for port in ports)
    raise ScriptError(f"hay varios puertos serie ({names}): indica cuál, port=\"COM…\"")


class HRV2:
    """Robot HRV2 visto desde un script. Se crea con `connect`, `simulated` o `recording`.

    Todas las llamadas de movimiento **añaden al programa**; el robot se mueve al llamar a `run()`.
    """

    def __init__(
        self,
        *,
        mode: str,
        config: RobotConfig = HRV2_CONFIG,
        calibration: CalibrationSet | None = None,
        session: RobotSession | None = None,
        executor: MotionExecutor | None = None,
        waypoints: dict | None = None,
        start_deg: tuple[float, ...] | None = None,
        live_bridge=None,
        sim_inputs: dict[int, bool] | None = None,
    ) -> None:
        if mode not in MODES:
            raise ScriptError(f"modo desconocido: {mode!r}; usa uno de {MODES}")
        self.mode = mode
        self.config = config
        self.session = session
        self.executor = executor
        self.info = session.info if session is not None else None
        self.start_deg = None if start_deg is None else tuple(float(v) for v in start_deg)
        self._waypoints = dict(waypoints or {})
        self._calls: list[dict] = []
        self._speed_pct: int | None = None
        self._execution_requested = False
        self._calibration = calibration
        self._live_bridge = live_bridge
        self._sim_inputs: dict[int, bool] = {
            int(k): bool(v) for k, v in (sim_inputs or {}).items()
        }
        self._record_deg: list[float] | None = (
            [float(v) for v in start_deg] if start_deg is not None else None
        )
        self._repeat_capture_stack: list[list[dict]] = []
        self.calibration_error = ""
        if calibration is not None and executor is not None:
            executor.calibration = calibration

    @classmethod
    def connect(
        cls,
        port: str | None = None,
        *,
        transport=None,
        baud: int = 115200,
        calibration: CalibrationSet | None = None,
        waypoints_path=None,
        speed_pct: int | None = None,
        start_deg=None,
        timeout_ms: int | None = None,
    ) -> "HRV2":
        """Abre el robot de verdad: puerto serie, *handshake*, `INFO` y calibración del robot.

        ``transport`` existe para pruebas y para quien ya tiene un enlace montado (p. ej. el *loopback*
        contra la placa simulada); con él no se abre ningún puerto.
        """
        if _SANDBOX_RECORDER is not None:
            # Dentro del sandbox no se abre nada: el script se ejecuta contra el grabador.
            return _SANDBOX_RECORDER
        if transport is None:
            transport = SerialTransport(port or _pick_port(), baudrate=baud)
        session = RobotSession(transport)
        session.connect(timeout_ms)
        info = session.get_info()
        config = HRV2_CONFIG if speed_pct is None else HRV2_CONFIG.with_speed(int(speed_pct))
        robot = cls(
            mode="live",
            config=config,
            session=session,
            executor=MotionExecutor(config, session=session),
            waypoints=_load_waypoints(waypoints_path),
            start_deg=start_deg,
        )
        robot.info = info
        if calibration is not None:
            robot.executor.calibration = calibration
        elif info.calibrated:
            # Mismo camino que el botón «Leer del robot»: la EEPROM es la autoridad (`CAL-03`). Si la
            # calibración guardada no sirve, el robot **sigue conectado** (para poder recalibrarlo) y
            # el motivo queda en `calibration_error`; moverse fallará con ese motivo delante.
            try:
                robot.read_calibration()
            except ScriptError:
                pass
        return robot


    @classmethod
    def simulated(
        cls,
        *,
        calibration: CalibrationSet | None = None,
        start_deg=(0.0,) * 6,
        waypoints_path=None,
        speed_pct: int | None = None,
    ) -> "HRV2":
        """Robot **simulado**: planifica y valida, pero no envía nada.

        La posición de partida son los ceros de la calibración salvo que se indique otra: es una
        simulación, no una lectura del robot, y así queda dicho en vez de aparentar que se sabe dónde
        está el brazo.
        """
        config = HRV2_CONFIG if speed_pct is None else HRV2_CONFIG.with_speed(int(speed_pct))
        return cls(
            mode="simulated",
            config=config,
            calibration=calibration,
            executor=MotionExecutor(config, calibration=calibration),
            waypoints=_load_waypoints(waypoints_path),
            start_deg=start_deg,
        )

    @classmethod
    def recording(
        cls,
        *,
        waypoints=None,
        config: RobotConfig = HRV2_CONFIG,
        start_deg=None,
        sim_inputs=None,
    ) -> "HRV2":
        """Sin robot: **graba** las llamadas. Es lo que usa el sandbox para comprobar un script."""
        return cls(
            mode="record",
            config=config,
            waypoints=waypoints,
            start_deg=start_deg,
            sim_inputs=sim_inputs,
        )

    @classmethod
    def live_sandbox(
        cls,
        bridge,
        *,
        waypoints=None,
        config: RobotConfig = HRV2_CONFIG,
    ) -> "HRV2":
        """Sandbox en vivo por IPC: ejecuta cada llamada paso a paso en la aplicación PC."""
        return cls(mode="record", config=config, waypoints=waypoints, live_bridge=bridge)

    # ------------------------------------------------------------------ ciclo
    def close(self) -> None:
        """Cierra la sesión de forma ordenada. Al salir de un ``with`` se llama solo."""
        if self.session is not None:
            try:
                self.session.close()
            except Exception:  # noqa: BLE001 - cerrar nunca debe romper el script
                pass
        self.session = None
        self.executor = None

    def __enter__(self) -> "HRV2":
        return self

    def __exit__(self, exc_type, exc, tb) -> bool:
        self.close()
        return False

    @property
    def connected(self) -> bool:
        """Hay sesión viva con el robot (en grabación y simulación, ``False``)."""
        return self.session is not None and self.session.connected

    def _require_robot(self, feature: str) -> RobotSession:
        """Para lo que **exige** robot (leer estado, jogging): en grabación se dice con palabras."""
        if self.session is None or not self.session.connected:
            raise ScriptError(
                f"{feature} necesita robot conectado: en el sandbox el script solo construye el "
                "programa (usa HRV2.connect() desde VS Code o simula la secuencia)"
            )
        return self.session

    # ------------------------------------------------------------------ lectura
    def status(self):
        """Estado real del robot. Sin sesión no se inventa: se falla con el motivo."""
        return self._require_robot("leer el estado").get_status()

    def position(self, unit: str = "deg") -> tuple[float, ...]:
        """Posición de las seis articulaciones en la unidad pedida (``"deg"`` o ``"rad"``)."""
        if self._live_bridge is not None:
            raw_deg = self._live_bridge("position")
            angles_deg = tuple(float(v) for v in raw_deg)
            if unit == "deg":
                return angles_deg
            if unit == "rad":
                return tuple(math.radians(v) for v in angles_deg)
            raise ScriptError(f"unidad desconocida: {unit!r}; usa \"deg\" o \"rad\"")
        if self.mode == "record":
            deg_vals = tuple(self._record_deg or (0.0,) * 6)
            if unit == "deg":
                return deg_vals
            if unit == "rad":
                return tuple(math.radians(v) for v in deg_vals)
            raise ScriptError(f"unidad desconocida: {unit!r}; usa \"deg\" o \"rad\"")
        session = self._require_robot("leer la posición")
        status = session.get_status()
        calibration = self.executor.calibration if self.executor is not None else None
        if calibration is None:
            raise ScriptError(
                "no se puede convertir counts a ángulos: "
                + (self.calibration_error or "no hay calibración cargada")
            )
        counts = [int(value) for value in status.joint_counts]
        angles = [float(value) for value in calibration.raw_to_user(counts)]
        if unit == "rad":
            return tuple(angles)
        if unit == "deg":
            return tuple(math.degrees(value) for value in angles)
        raise ScriptError(f"unidad desconocida: {unit!r}; usa \"deg\" o \"rad\"")

    def tcp_position(self) -> dict[str, float]:
        """Lectura de ejes y TCP (``X, Y, Z, J1..J6``) en vivo o simulada."""
        if self._live_bridge is not None:
            raw = self._live_bridge("tcp_position")
            return {str(k): float(v) for k, v in dict(raw).items()}
        if self.mode == "record":
            deg_vals = self.position("deg")
            out = {f"J{i + 1}": float(v) for i, v in enumerate(deg_vals)}
            out.update({"X": 0.0, "Y": 0.0, "Z": 0.0})
            return out
        deg_vals = self.position("deg")
        return {f"J{i + 1}": float(v) for i, v in enumerate(deg_vals)}

    def read_calibration(self) -> CalibrationSet:
        """Lee la calibración guardada en el robot y la adopta **si es válida** (`CAL-03`, `SAFE-14`).

        Una calibración que no encaja con los topes de producto **no** se adopta: se dice con palabras
        y el movimiento queda bloqueado, en vez de quedar «casi habilitado».
        """
        from reddobotics_transport import calibration_from_protocol

        session = self._require_robot("leer la calibración")
        names = tuple(spec.name for spec in self.config.joints)
        calibration = calibration_from_protocol(
            session.calibration_read(), robot=self.config.name, names=names
        )
        problems = calibration.violations(self.config)
        if problems:
            self.calibration_error = "; ".join(problems)
            raise ScriptError("la calibración del robot no es válida: " + self.calibration_error)
        self.calibration_error = ""
        if self.executor is not None:
            self.executor.calibration = calibration
        else:
            self._calibration = calibration
        return calibration

    # -------------------------------------------------------------- movimiento
    def _record(self, kind: str, **fields) -> dict:
        """Guarda o ejecuta en vivo una llamada de robot."""
        call = {"kind": kind, **fields}
        if self._live_bridge is not None:
            if kind not in ("loop_start", "loop_end"):
                if self._repeat_capture_stack:
                    self._repeat_capture_stack[-1].append(dict(call))
                self._live_bridge(kind, **fields)
            return call
        if kind == "move_joints":
            self._record_deg = [float(v) for v in fields["deg"]]
        elif kind == "move_to":
            pts = self._waypoints.get(fields["point"])
            if pts is not None:
                self._record_deg = [float(v) for v in pts]
        elif kind == "move_joint":
            base = list(self._record_deg or (0.0,) * 6)
            base[int(fields["joint"])] = float(fields["deg"])
            self._record_deg = base
        self._calls.append(call)
        return call

    def _check_limits(self, degrees, what: str) -> None:
        problems = self.config.violations_user([math.radians(float(v)) for v in degrees])
        if problems:
            raise ScriptError(f"{what}: {_pretty_joints(problems[0])}")

    def move_joint(self, joint, degrees, *, speed_pct: int | None = None) -> None:
        """Añade al programa un movimiento de **una** articulación (MoveJ); el resto no se toca.

        Los otros cinco ejes se quedan en el objetivo anterior del programa y, si este es el primer
        movimiento, en la posición que tengan al ejecutar. Solo se puede validar el eje que se mueve:
        de los demás no se sabe el valor, y no se inventa.
        """
        index = _joint_index(joint)
        value = float(degrees)
        problems = self.config.violations_joint(index, math.radians(value))
        if problems:
            raise ScriptError(_pretty_joints(problems[0]))
        self._record("move_joint", joint=index, deg=value, speed_pct=_speed(speed_pct))

    def move_joints(self, angles_deg, *, speed_pct: int | None = None) -> None:
        """Añade al programa un MoveJ **sincronizado** de las seis articulaciones (grados)."""
        values = _six(angles_deg)
        self._check_limits(values, "move_joints")
        self._record("move_joints", deg=list(values), speed_pct=_speed(speed_pct))

    def move_to(self, point, *, speed_pct: int | None = None) -> None:
        """Añade al programa un movimiento a un **punto guardado** (por nombre o por ``Waypoint``)."""
        degrees = getattr(point, "joint_deg", None)
        if degrees is not None:
            # Un `Waypoint` ya trae los seis ángulos: se trata como un MoveJ a esos ángulos.
            self.move_joints(degrees, speed_pct=speed_pct)
            return
        name = str(point)
        if name not in self._waypoints:
            known = ", ".join(sorted(self._waypoints)) or "no hay ninguno guardado"
            raise ScriptError(f"el punto «{name}» no está guardado (puntos: {known})")
        self._record("move_to", point=name, speed_pct=_speed(speed_pct))

    def move_linear(self, x, y, z, rx=0.0, ry=0.0, rz=0.0, *, frame=None, speed_pct=None) -> None:
        """**PLANIFICADO**: MoveL del TCP necesita herramienta y cinemática inversa por muestra."""
        raise ScriptError(
            "move_linear todavía no está implementado (PLANIFICADO en docs/architecture/"
            "python_api.md): usa move_to o move_joints"
        )

    def move_cartesian(
        self, axis: str, delta: float, frame: str = "user", *, speed_pct: int | None = None
    ) -> None:
        """Desplazamiento cartesiano incremental (X/Y/Z en mm, RX/RY/RZ en grados)."""
        ax = str(axis).strip().upper()
        if ax not in ("X", "Y", "Z", "RX", "RY", "RZ"):
            raise ScriptError(f"eje cartesiano inválido: {axis!r}; usa X, Y, Z, RX, RY o RZ")
        fr = str(frame).strip().lower()
        if fr not in ("user", "tool"):
            raise ScriptError(f"marco inválido: {frame!r}; usa 'user' o 'tool'")
        self._record(
            "move_cartesian",
            axis=ax,
            delta=float(delta),
            frame=fr,
            speed_pct=_speed(speed_pct),
        )

    def jog(self, joint, degrees, *, speed_pct: int | None = None) -> None:
        """Movimiento **relativo** de un eje."""
        index = _joint_index(joint)
        if self._live_bridge is not None:
            current = self.position("deg")
            target = float(current[index]) + float(degrees)
            self.move_joint(index, target, speed_pct=speed_pct)
            return
        current = self._current_user_rad()
        if current is None:
            raise ScriptError(
                "el jogging necesita robot y posición real utilizable: no se mueve a ciegas"
            )
        assert self.executor is not None
        trajectory = self.executor.plan_jog(
            np.array(current, dtype=float),
            index,
            math.radians(float(degrees)),
            speed_pct=_speed(speed_pct),
        )
        program = self.executor.compile_program(trajectory, program_id=1)
        session = self._require_robot("el jogging")
        session.program_stage(program)
        session.program_run_staged()

    def wait(self, seconds: float) -> None:
        """Añade una espera al programa (instrucción `WAIT_MS`, con su tiempo real)."""
        value = float(seconds)
        if not 0.0 <= value <= 600.0:
            raise ScriptError(f"wait: {value} s está fuera de 0..600")
        self._record("wait", seconds=value)

    def speed(self, percent: int) -> None:
        """Fija el **multiplicador global** (1..100) de los movimientos siguientes.

        Solo puede **reducir** los topes individuales por eje (`SAFE-04`); pedir 150 % es un error, no
        una promesa de ir más rápido.
        """
        value = int(percent)
        if not 1 <= value <= 100:
            raise ScriptError(
                f"speed: {percent} % está fuera de 1..100 (el multiplicador solo reduce)"
            )
        self._speed_pct = value
        self._record("speed", percent=value)

    # ------------------------------------------------------------- periféricos
    def gripper(self, closed: bool = True) -> None:
        """Añade al programa el encendido (``True``) o apagado (``False``) de `GRIPPER_OUT`."""
        self._record("gripper", closed=bool(closed))

    def output(self, channel, on: bool = True) -> None:
        """Activa o desactiva una salida digital: ``1``/``"OUT1"``, ``2``/``"OUT2"``, ``3``/``"GRIPPER_OUT"``."""
        output_id = _output_channel(channel)
        if output_id == OUTPUT_GRIPPER:
            self._record("gripper", closed=bool(on))
        else:
            self._record("output", output_id=output_id, on=bool(on))

    def input(self, channel) -> bool:
        """Lee una entrada digital: ``1``/``"IN1"``, ``2``/``"IN2"``, ``3``/``"GRIPPER_IN"``."""
        channel_id = _input_channel(channel)
        if self._live_bridge is not None:
            return bool(self._live_bridge("input", channel=channel_id))
        if self.mode == "record":
            return bool(self._sim_inputs.get(channel_id, False))
        status = self.status()
        return bool((int(status.io_inputs) >> (channel_id - 1)) & 1)

    def wait_input(self, channel, expected: bool = True, timeout_s: float = 5.0) -> bool:
        """Espera a que la entrada alcance ``expected`` (o agota ``timeout_s``)."""
        channel_id = _input_channel(channel)
        timeout = float(timeout_s)
        if not 0.0 <= timeout <= 600.0:
            raise ScriptError(f"wait_input: {timeout} s está fuera de 0..600")
        if self._live_bridge is not None:
            return bool(
                self._live_bridge(
                    "wait_input",
                    channel=channel_id,
                    expected=bool(expected),
                    timeout_s=timeout,
                )
            )
        self._record(
            "wait_input",
            channel=channel_id,
            expected=bool(expected),
            timeout_s=timeout,
        )
        return True

    def led(self, color, *, ring: str = "both") -> None:
        """Añade al programa el color estático de los aros: ``"lower"``, ``"upper"`` o ``"both"``."""
        if ring not in _RINGS:
            raise ScriptError(f"aro inválido: {ring!r}; usa \"lower\", \"upper\" o \"both\"")
        red, green, blue = _parse_color(color)
        self._record("led", ring=_RINGS[ring], rgb=[red, green, blue])

    def stepper(self, steps: int, *, speed_steps_s: int = 400) -> None:
        """Mueve el stepper ``steps`` pasos relativos a ``speed_steps_s`` pasos/s."""
        steps_i = int(steps)
        speed_i = int(speed_steps_s)
        if steps_i == 0:
            raise ScriptError("stepper: los pasos no pueden ser 0")
        if not 1 <= speed_i <= 5000:
            raise ScriptError(f"stepper: velocidad {speed_i} pasos/s fuera de 1..5000")
        if self._live_bridge is not None or self.mode == "record":
            self._record("stepper", steps=steps_i, speed_steps_s=speed_i)
            return
        self._require_robot("mover el stepper")
        assert self.executor is not None
        self.executor.send_stepper_move_rel(steps_i, speed_i)

    def stepper_enable(self, on: bool = True) -> None:
        """Da o quita el par del driver del stepper (acción inmediata, no de programa)."""
        self._require_robot("habilitar el stepper").set_stepper_enable(bool(on))

    # ------------------------------------------------------------------ programa
    def repeat(self, times: int) -> "_Repeat":
        """Repite **una vez** lo que se escriba dentro, con el bucle del formato (`LOOP_START`).

        Se usa como ``with robot.repeat(3):``. El cuerpo se ejecuta una vez mientras se graba y el
        firmware lo repite: es el mismo camino que el bloque «repetir» del editor, y por eso una
        repetición de 1000 vueltas no multiplica el tamaño del programa.

        Un ``for`` de Python también vale, pero **desenrolla**: cada vuelta añade instrucciones, y si
        el programa pasa de `MAX_INSTRUCTIONS` se rechaza con el motivo (es un límite del formato).
        """
        return _Repeat(self, int(times))

    def calls(self) -> list[dict]:
        """Las llamadas grabadas, tal cual (JSON): es lo que cruza el proceso del sandbox."""
        return [dict(call) for call in self._calls]

    def describe(self) -> list[str]:
        """Una línea legible por llamada, para la consola y el registro."""
        return describe_calls(self._calls)

    @property
    def execution_requested(self) -> bool:
        """El script pidió ejecutar (``run()``/``probe()``). El sandbox lo usa para decidir."""
        return self._execution_requested

    def parts(self):
        """Los tramos que compila el motor, ya resueltos desde los puntos guardados."""
        return calls_to_parts(self._calls, self._waypoints)

    def playback(self, start_deg=None) -> list[tuple]:
        """Los pasos del gemelo (bucles expandidos), para simular sin robot."""
        return calls_to_playback(self._calls, self._waypoints, start_deg=start_deg)



    def program(self, program_id: int = 1):
        """Compila lo que llevan las llamadas y devuelve el `Program` (`RBWF`) sin enviarlo."""
        return self._compile(program_id=program_id)

    def run(self, program=None):
        """Ejecuta el programa **sin guardarlo** en la EEPROM (*staging*, `D-88`): el camino del alumno.

        Con ``program`` se ejecuta ese; sin argumento, el que han construido las llamadas del script.
        Devuelve el `Program` ejecutado (o ``None`` en modo grabación, donde no hay robot ni
        calibración con la que compilar).
        """
        self._execution_requested = True
        if self.mode == "record":
            # El sandbox solo construye: quien decide ejecutar es la aplicación, con su sesión.
            self._record("run")
            return None
        program = program if program is not None else self._compile()
        if self.mode == "simulated":
            # Se planifica y se compila (validando límites y tamaño), pero no se envía nada.
            return program
        session = self._require_robot("ejecutar el programa")
        session.program_stage(program)
        session.program_run_staged()
        return program

    def probe(self, program=None):
        """Igual que `run`: probar en el robot sin escribir la EEPROM (`D-88`)."""
        return self.run(program)

    def upload(self, program=None):
        """Guarda el programa en la EEPROM y **verifica la relectura** (`MEM-03`, `EDU-02`).

        Es la única forma de que un programa quede almacenado, y por eso **no** existe en el sandbox:
        desde un script de alumno se prueba en el robot, y guardar es una acción explícita aparte.
        """
        if self.mode == "record":
            raise ScriptError(
                "guardar en la EEPROM no está permitido desde el sandbox (EDU-02): ejecuta el "
                "programa desde el panel de Programas de la aplicación"
            )
        program = program if program is not None else self._compile()
        if self.mode == "simulated":
            raise ScriptError("no hay robot: no se puede guardar un programa en la EEPROM")
        assert self.executor is not None
        return self.executor.upload_program(program)

    def run_stored(self):
        """Arranca el programa **guardado** en el robot (`RUN`), sin subir nada."""
        self._execution_requested = True
        return self._require_robot("ejecutar el programa guardado").run()

    def home(self) -> None:
        """Añade al programa el movimiento a los **ceros de la calibración** (0° en cada eje)."""
        self.move_joints((0.0,) * 6)

    def stop(self) -> None:
        """Parada controlada: la próxima ejecución empieza por la primera instrucción (`SAFE-17`)."""
        self._require_robot("parar").stop()

    def pause(self) -> None:
        """Pausa en el límite de instrucción (solo con sesión PC, `D-39`)."""
        self._require_robot("pausar").pause()

    def resume(self) -> None:
        """Reanuda desde el *checkpoint* válido guardado por `pause()`."""
        self._require_robot("reanudar").resume()

    def emergency_clear(self) -> None:
        """Rearma tras una emergencia. El **robot** decide: exige que la entrada esté liberada."""
        self._require_robot("rearmar la emergencia").emergency_clear()

    # ------------------------------------------------------------------ interno
    def _current_user_rad(self) -> list[float] | None:
        """Posición actual en radianes del modelo del usuario, o ``None`` si no se puede afirmar.

        Se devuelve ``None`` en vez de ceros cuando falta un servo o la calibración: planificar desde
        una posición inventada es lo que prohíbe `02-robot-safety.md` §3.
        """
        if self.session is None or self.executor is None or not self.session.connected:
            return None
        try:
            status = self.session.get_status()
        except RobotError:
            return None
        calibration = self.executor.calibration
        if calibration is None:
            return None
        try:
            counts = [int(value) for value in status.joint_counts]
            return [float(value) for value in calibration.raw_to_user(counts)]
        except Exception:  # noqa: BLE001 - una calibración incoherente no debe mover nada
            return None

    def _start_deg(self) -> tuple[float, ...]:
        """Posición de partida en grados: la del robot si la hay, si no la declarada al crear."""
        current = self._current_user_rad()
        if current is not None:
            return tuple(math.degrees(value) for value in current)
        if self.start_deg is None:
            raise ScriptError(
                "no se sabe la posición de partida: conecta al robot (o crea el robot simulado con "
                "start_deg) para compilar el programa"
            )
        return tuple(self.start_deg)

    def _compile(self, program_id: int = 1):
        """Planifica y compila lo grabado. Necesita calibración y posición de partida."""
        if self.executor is None:
            raise ScriptError("no hay motor de movimiento: este robot solo graba llamadas")
        if self.calibration_error:
            raise ScriptError("no se puede mover: " + self.calibration_error)
        planned = self.executor.plan_sequence(self.parts(), list(np.radians(self._start_deg())))
        return self.executor.compile_sequence(planned, program_id=program_id)


class _Repeat:
    """Context manager de ``robot.repeat(n)``: abre y cierra el bucle del formato.

    El cuerpo se ejecuta **una vez** mientras se graba; quien repite es el firmware. El cierre emite
    `LOOP_END` aunque el cuerpo lance una excepción: un script con error no debe dejar un bucle
    abierto en la lista de llamadas (el compilador rechazaría el programa con un motivo confuso en vez
    de señalar el error real del script).
    """

    def __init__(self, robot: HRV2, times: int) -> None:
        if not 1 <= times <= 65_534:
            raise ScriptError(f"repeat: {times} vueltas está fuera de 1..65534")
        self._robot = robot
        self._times = times

    def __enter__(self) -> "_Repeat":
        if self._robot._live_bridge is not None:
            self._robot._repeat_capture_stack.append([])
        else:
            self._robot._record("loop_start", count=self._times)
        return self

    def __exit__(self, exc_type, exc, tb) -> bool:
        if self._robot._live_bridge is not None:
            captured = self._robot._repeat_capture_stack.pop()
            if exc_type is None and self._times > 1 and captured:
                for _ in range(self._times - 1):
                    for call in captured:
                        kind = call["kind"]
                        fields = {k: v for k, v in call.items() if k != "kind"}
                        self._robot._record(kind, **fields)
        else:
            self._robot._record("loop_end")
        return False

