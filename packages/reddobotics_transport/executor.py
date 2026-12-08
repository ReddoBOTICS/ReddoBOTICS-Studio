"""Ejecutor de movimiento: barrera local del PC y puente entre el motor y el protocolo.

**Reglas que implementa** (`02-robot-safety.md` §1 y §3, `SAFE-09`, `SAFE-14`):

* la **simulación está siempre disponible**: planificar no necesita robot ni calibración;
* el **envío físico** exige sesión viva, calibración válida y ausencia de emergencia, y se
  comprueba **antes** de gastar un *round-trip* (`require_ready`);
* el firmware sigue siendo la **autoridad final**: un `NACK` se traduce a error tipado y **no** se
  reintenta a ciegas (`SAFE-18`).

**Qué NO hace en E5:** subir programas. El protocolo v1 todavía no define la subida de programas
(es E6), así que `upload_program` falla con un mensaje explícito en vez de fingir un envío. Lo que
sí existe hoy en v1 es el camino físico del stepper, que ya exige calibración, y la escritura de
calibración con **verificación de lectura posterior** (`CAL-02`).

Requisitos: `SAFE-09`, `SAFE-14`, `SAFE-18`, `CAL-02`, `CAL-03`, `MODEL-11`.
"""

from __future__ import annotations

from dataclasses import replace

import numpy as np

from reddobotics_core import (
    CalibrationError,
    CalibrationSet,
    JointCalibration,
    RobotConfig,
    Trajectory,
)
from reddobotics_core.calibration import counts_per_rad_from_rev
from reddobotics_core.motion import jog as plan_jog
from reddobotics_core.motion import move_j as plan_move_j
from reddobotics_core.motion import move_l as plan_move_l
from reddobotics_core.types import CoreError, Pose
from reddobotics_protocol.messages import Ack, CalibrationData, CalibrationJoint, ProgramInfo
from reddobotics_protocol.workflow import (
    MAX_INSTRUCTIONS,
    OUTPUT_GRIPPER,
    Instruction,
    Program,
    end,
    led_static,
    loop_end,
    loop_start,
    move_joints_sync,
    output_set,
    stepper_move_rel,
    wait_input,
    wait_ms,
)

from .errors import NoSessionError
from .session import RobotSession

__all__ = [
    "MotionExecutor",
    "calibration_from_protocol",
    "calibration_scale",
    "calibration_servo_ids",
    "calibration_to_protocol",
]

def calibration_to_protocol(calibration: CalibrationSet) -> list[CalibrationJoint]:
    """``CalibrationSet`` → los seis ``CalibrationJoint`` que viajan en `CALIBRATION_WRITE`."""
    return [
        CalibrationJoint(
            min_counts=int(item.min_counts),
            max_counts=int(item.max_counts),
            zero_offset=int(item.zero_offset),
            sign=int(item.sign),
        )
        for item in calibration.joints
    ]


def calibration_servo_ids(calibration: CalibrationSet) -> list[int]:
    """IDs de servo por eje tal y como los espera el protocolo v2 (`0` = sin provisionar)."""
    return [int(item.servo_id) for item in calibration.joints]


def calibration_scale(calibration: CalibrationSet) -> list[int]:
    """``counts_per_rev`` por eje; ``0`` declara «escala sin ratificar» (`CAL-04`)."""
    return [int(item.counts_per_rev) for item in calibration.joints]


def calibration_from_protocol(
    data: CalibrationData,
    *,
    robot: str = "HRV2",
    names: tuple[str, ...] | None = None,
    counts_per_rad: float | None = None,
    scale_ratified: bool = False,
) -> CalibrationSet:
    """``CALIBRATION_DATA`` → ``CalibrationSet`` (lo que lee una GUI nueva sin recalibrar, `CAL-03`).

    Los **IDs de servo** y la **escala** vienen del propio robot (protocolo v2): si el eje trae
    `counts_per_rev > 0`, la escala está ratificada y se usa la del robot; si trae `0`, se mantiene
    la nominal y el eje queda marcado como no ratificado (`CAL-04`). ``counts_per_rad`` y
    ``scale_ratified`` explícitos solo se usan cuando el robot no dice nada (compatibilidad con
    llamadas de prueba).
    """
    ids = data.servo_ids if len(data.servo_ids) == len(data.joints) else (0,) * len(data.joints)
    scale = (
        data.counts_per_rev
        if len(data.counts_per_rev) == len(data.joints)
        else (0,) * len(data.joints)
    )
    joints = tuple(
        JointCalibration.from_counts_per_rev(
            int(scale[index]) if int(scale[index]) > 0 else 0,
            name=(names[index] if names is not None else f"joint_{index + 1}"),
            min_counts=int(item.min_counts),
            max_counts=int(item.max_counts),
            zero_offset=int(item.zero_offset),
            sign=int(item.sign),
            servo_id=int(ids[index]),
            **(
                {"counts_per_rad": counts_per_rad, "scale_ratified": scale_ratified}
                if int(scale[index]) <= 0 and counts_per_rad is not None
                else {}
            ),
        )
        for index, item in enumerate(data.joints)
    )
    return CalibrationSet(
        joints=joints,
        calibrated=bool(data.calibrated),
        robot=robot,
        serial=None,
    )


def _as_tuples(joints) -> list[tuple]:
    """Comparación de calibración por valores, sin depender de la identidad de los objetos."""
    return [(item.min_counts, item.max_counts, item.zero_offset, item.sign) for item in joints]


class MotionExecutor:
    """Compone configuración, calibración y sesión. No duplica validaciones: las reutiliza."""

    def __init__(
        self,
        config: RobotConfig,
        *,
        calibration: CalibrationSet | None = None,
        session: RobotSession | None = None,
    ) -> None:
        self.config = config
        self._calibration: CalibrationSet | None = None
        self.calibration = calibration
        self.session = session

    # ------------------------------------------------------------- calibración
    @property
    def calibration(self) -> CalibrationSet | None:
        """Calibración **con el sentido de giro de producto ya aplicado** (`D-92`).

        Es la que ven el perfilado, la compilación y el jogging: un solo punto para el signo, así que
        ningún camino del código puede quedarse con el signo sin corregir.
        """
        return self._calibration

    @calibration.setter
    def calibration(self, value: CalibrationSet | None) -> None:
        """Adopta una calibración del robot y le compone el sentido de giro de producto.

        Lo que se **escribe** en el robot o en la copia local no pasa por aquí: se envía el montaje
        declarado tal cual (`CAL-03`, la EEPROM es la autoridad). La composición solo afecta a la
        calibración en memoria con la que se mueve.
        """
        self._calibration = None if value is None else value.with_direction(self.config)

    # ------------------------------------------------------------ planificación
    def plan_move_j(self, q_start_user, q_goal_user, *, speed_pct: int | None = None, **kwargs):
        """MoveJ planificado. Disponible sin robot y sin calibración (simulación).

        La calibración del ejecutor se inyecta para que la trayectoria ya salga con counts; si no
        hay calibración, la trayectoria es válida para simular pero no se puede compilar.

        ``speed_pct`` es el **multiplicador global** aplicado solo a este tramo: puede reducir, nunca
        elevar los topes por eje (`SAFE-04`). Lo usan los scripts que piden «más despacio» en un
        movimiento concreto; el resto de tramos siguen con el multiplicador de la configuración.
        """
        kwargs.setdefault("calibration", self.calibration)
        config = self.config if speed_pct is None else self.config.with_speed(int(speed_pct))
        return plan_move_j(config, q_start_user, q_goal_user, **kwargs)

    def plan_sequence(self, parts, q_start_user, **kwargs) -> list[tuple]:
        """Convierte los tramos con **grados** en tramos con trayectorias, encadenando los puntos.

        Es el paso que comparten el panel de Programas, el editor por bloques y el sandbox de Python
        (`E8`): los tres entregan grados y aquí se decide la trayectoria de cada movimiento, partiendo
        de la posición anterior. Vive en un solo sitio para que los tres caminos compilen
        **exactamente** el mismo programa (`EDU-01`), y no para que cada panel planifique a su manera.

        Los tramos que no son movimientos (`wait`, `output`, `led`, bucles) se copian tal cual: quien
        los interprete es el compilador (`compile_sequence`), no este método.
        """
        planned: list[tuple] = []
        current = [float(value) for value in q_start_user]
        for part in parts:
            if part[0] == "move_joint":
                # Movimiento **parcial**: se mueve un eje y los otros cinco se quedan como estaban en
                # el objetivo anterior. Aquí, y solo aquí, se sabe cuáles eran.
                index = int(part[1])
                current[index] = float(np.radians(float(part[2])))
                speed_pct = part[3] if len(part) > 3 and part[3] is not None else None
                trajectory = self.plan_move_j(
                    np.array(current, dtype=float),
                    np.asarray(current, dtype=float),
                    speed_pct=speed_pct,
                    **kwargs,
                )
                planned.append(("move", trajectory))
                continue
            if part[0] != "move":
                planned.append(tuple(part))
                continue
            goal = np.radians(np.asarray(part[1], dtype=float))
            speed_pct = part[3] if len(part) > 3 and part[3] is not None else None
            trajectory = self.plan_move_j(
                np.array(current, dtype=float), goal, speed_pct=speed_pct, **kwargs
            )
            planned.append(("move", trajectory))
            current = [float(value) for value in goal]
        return planned

    def plan_move_l(self, backend, start_pose: Pose, goal_pose: Pose, q_start_model, **kwargs):
        """MoveL planificado. Exige herramienta configurada (`D-42`), no robot."""
        kwargs.setdefault("calibration", self.calibration)
        return plan_move_l(
            self.config, backend, start_pose, goal_pose, q_start_model, **kwargs
        )

    def plan_jog(self, q_current_user, joint, delta_rad, *, speed_pct: int | None = None, **kwargs):
        """Jogging planificado (directo y reactivo, con los topes de `SAFE-01`)."""
        kwargs.setdefault("calibration", self.calibration)
        config = self.config if speed_pct is None else self.config.with_speed(int(speed_pct))
        return plan_jog(config, q_current_user, joint, delta_rad, **kwargs)

    # ------------------------------------------------------------------ barrera
    def calibration_ready(self) -> bool:
        """La calibración es válida **y** coherente con los topes de producto (`CAL-02`)."""
        if self.calibration is None:
            return False
        return self.calibration.is_valid(self.config)

    def require_ready(self) -> None:
        """Barrera local antes de cualquier envío físico (`SAFE-09`, `SAFE-14`).

        Se comprueba en el PC para no gastar un *round-trip*, pero **no** sustituye al firmware: si
        el robot rechaza el comando, el error llega igualmente y no se reintenta.
        """
        if self.session is None:
            raise NoSessionError("no session: physical commands need a live PC session")
        if not self.session.connected:
            raise NoSessionError("session is not connected")
        problems = (
            self.calibration.violations(self.config)
            if self.calibration is not None
            else ["no calibration has been loaded"]
        )
        if problems:
            from .errors import NotCalibratedError

            raise NotCalibratedError(
                "physical commands are blocked without a valid calibration: " + "; ".join(problems)
            )
        if self.session.emergency_active:
            from .errors import EmergencyActiveError

            raise EmergencyActiveError(
                "emergency is active: physical commands are blocked until it is cleared"
            )

    # ------------------------------------------------------------------ protocolo
    def write_calibration(self, calibration: CalibrationSet | None = None) -> Ack:
        """Escribe la calibración y **verifica la lectura posterior** (`CAL-02`).

        Si lo que devuelve el robot no coincide con lo enviado, se lanza `CalibrationError`: la
        calibración es el dato con el que se convierte un ángulo en counts, así que "casi bien" no
        sirve.
        """
        candidate = calibration or self.calibration
        if candidate is None:
            raise CalibrationError("there is no calibration to write")
        problems = candidate.violations(self.config)
        if problems:
            raise CalibrationError(
                "refusing to write an invalid calibration: " + "; ".join(problems)
            )
        if self.session is None or not self.session.connected:
            raise NoSessionError("writing calibration needs a live session")
        payload = calibration_to_protocol(candidate)
        ack = self.session.calibration_write(
            payload,
            servo_ids=calibration_servo_ids(candidate),
            counts_per_rev=calibration_scale(candidate),
            calibrated=True,
        )
        read_back = self.session.calibration_read()
        if _as_tuples(read_back.joints) != _as_tuples(payload):
            raise CalibrationError(
                "read-back mismatch: the robot stored a different calibration than the one sent"
            )
        self.calibration = replace(candidate, calibrated=True)
        return ack

    def send_stepper_move_rel(self, steps: int, speed_steps_s: int) -> Ack:
        """Camino físico del stepper en v1: exige sesión y calibración (`SAFE-14`)."""
        self.require_ready()
        assert self.session is not None
        return self.session.stepper_move_rel(steps, speed_steps_s)

    def compile_program(self, trajectory: Trajectory, *, program_id: int = 1) -> Program:
        """Traduce una trayectoria a un programa `RBWF` v1 (`MOVE_JOINTS_SYNC` + `END`).

        Requiere calibración (los counts salen de ella) y respeta el límite de instrucciones del
        formato (`D-26`). La subida del programa al robot es E6: aquí se compila, no se envía.
        """
        if not self.calibration_ready():
            problems = (
                self.calibration.violations(self.config)
                if self.calibration is not None
                else ["no calibration has been loaded"]
            )
            raise CalibrationError(
                "compiling servo counts needs a valid calibration: " + "; ".join(problems)
            )
        segments = trajectory.segments()
        instructions: list[Instruction] = [
            move_joints_sync(counts, duration_ms) for counts, duration_ms in segments
        ]
        instructions.append(end())
        if len(instructions) > MAX_INSTRUCTIONS:
            raise CoreError(
                f"the trajectory needs {len(instructions)} instructions and the format allows "
                f"{MAX_INSTRUCTIONS} (D-26): split the move or raise max_segment_ms"
            )
        return Program(program_id=program_id, instructions=tuple(instructions))

    def compile_sequence(self, parts, *, program_id: int = 1) -> Program:
        """Traduce una **secuencia** (movimientos, esperas, salidas, color y bucles) a un `RBWF`.

        Cada tramo es:

        * ``("move", trajectory)`` — un movimiento planificado (se trocea según su tipo: `D-92`);
        * ``("wait", seconds)`` — una espera;
        * ``("output", output_id, level)`` — una salida digital (`1` OUT1, `2` OUT2, `3` GRIPPER_OUT);
        * ``("led", ring, red, green, blue)`` — color estático de los aros (`LED_STATIC`);
        * ``("loop_start", count)`` / ``("loop_end",)`` — un bloque repetido `count` veces.

        Existe porque un programa no es una sola trayectoria: la secuencia del panel de Programas tiene
        puntos, delays y el gripper (`D-88`/`D-92`), y el editor por bloques (`E8`) añade color y
        repeticiones **al mismo formato** (`EDU-01`). Las reglas de validación son las mismas que en
        :meth:`compile_program`.
        """
        if not self.calibration_ready():
            problems = (
                self.calibration.violations(self.config)
                if self.calibration is not None
                else ["no calibration has been loaded"]
            )
            raise CalibrationError(
                "compiling servo counts needs a valid calibration: " + "; ".join(problems)
            )
        instructions: list[Instruction] = []
        for part in parts:
            kind = part[0]
            if kind == "wait":
                instructions.append(wait_ms(max(1, int(round(float(part[1]) * 1000.0)))))
                continue
            if kind == "output":
                instructions.append(output_set(int(part[1]), int(part[2])))
                continue
            if kind == "wait_input":
                if len(part) != 4:
                    raise CoreError(
                        "wait_input step requires (input_id, expected_level, timeout_ms)"
                    )
                instructions.append(wait_input(int(part[1]), int(part[2]), int(part[3])))
                continue
            if kind == "stepper":
                if len(part) != 3:
                    raise CoreError("stepper step requires (steps, speed_steps_s)")
                instructions.append(stepper_move_rel(int(part[1]), int(part[2])))
                continue
            if kind == "led":
                instructions.append(
                    led_static(int(part[1]), 0, int(part[2]), int(part[3]), int(part[4]))
                )
                continue
            if kind == "loop_start":
                instructions.append(loop_start(int(part[1])))
                continue
            if kind == "loop_end":
                instructions.append(loop_end())
                continue
            if kind != "move":
                raise CoreError(
                    f"unknown sequence step {kind!r}: move, wait, output, wait_input, stepper, "
                    "led, loop_start or loop_end"
                )
            instructions.extend(
                move_joints_sync(counts, duration_ms) for counts, duration_ms in part[1].segments()
            )
        instructions.append(end())
        if len(instructions) > MAX_INSTRUCTIONS:
            raise CoreError(
                f"the sequence needs {len(instructions)} instructions and the format allows "
                f"{MAX_INSTRUCTIONS} (D-26): split the sequence"
            )
        return Program(program_id=program_id, instructions=tuple(instructions))

    def upload_program(self, program: Program, chunk_size: int | None = None) -> ProgramInfo:
        """Sube el programa al robot y **verifica lo que quedó almacenado** (`MEM-03`, E6).

        Se comprueba primero que hay sesión, calibración válida y ausencia de emergencia: subir un
        programa no mueve nada, pero el robot solo lo ejecutará calibrado y el firmware rechaza la
        subida sin sesión. Después se delega en la sesión, que hace el *staging* A/B y confirma el
        CRC leído.
        """
        self.require_ready()
        assert self.session is not None
        if chunk_size is None:
            return self.session.program_upload(program)
        return self.session.program_upload(program, chunk_size=chunk_size)

    def run_program(self) -> Ack:
        """Arranca el programa almacenado. Requiere calibración (`SAFE-14`) y no mover por sí solo."""
        self.require_ready()
        assert self.session is not None
        return self.session.run()

    def stop_program(self) -> Ack:
        """STOP: parada controlada; la próxima ejecución empieza en el primer comando (`SAFE-17`)."""
        if self.session is None:
            raise NoSessionError("no session: STOP needs a live PC session")
        return self.session.stop()

    def pause_program(self) -> Ack:
        """PAUSE con *checkpoint* en RAM. Solo existe con sesión PC (`D-39`)."""
        if self.session is None:
            raise NoSessionError("no session: PAUSE needs a live PC session")
        return self.session.pause()

    def resume_program(self) -> Ack:
        """RESUME desde el *checkpoint* válido guardado por PAUSE."""
        self.require_ready()
        assert self.session is not None
        return self.session.resume()