"""Intérprete paso a paso en vivo para bloques con variables, expresiones y condicionales.

Se ejecuta en el hilo de eventos mediante un `QTimer` no bloqueante (igual que `SimulationPlayer`)
con tope de operaciones puras por tick, de forma que ni un ``Por siempre`` ni un ``Mientras``
congelan la interfaz ni bloquean la lectura de parada de emergencia.

* En **simulación offline**: lee entradas virtuales (`IN1/IN2/GRIPPER_IN`), evalúa variables y
  mueve el gemelo 3D paso a paso validando topes con `MotionExecutor`.
* En **hardware conectado**: ejecuta cada movimiento por *staging* en RAM (`program_stage` +
  `program_run_staged`) y salidas/LED/stepper por comandos directos, **sin tocar la EEPROM** y
  **sin modificar el firmware**, respetando `STOP`, pérdida de enlace y emergencia `GPIO39`.
"""

from __future__ import annotations

from dataclasses import dataclass
import time
from typing import Protocol

from PySide6.QtCore import QObject, QTimer, Signal

from .blocks import (
    INPUT_CHANNELS,
    MAX_REPEAT,
    MAX_STEPPER_SPEED,
    MAX_WAIT_MS,
    OUTPUT_CHANNELS,
    Block,
    BlockError,
    BlockKind,
    BlockProgram,
    eval_expr,
)

__all__ = ["BlockLiveRunner", "LiveRunnerAdapter"]

TICK_MS = 25
MAX_PURE_OPS_PER_TICK = 64


class LiveRunnerAdapter(Protocol):
    """Puerto de E/S y movimiento desacoplado para poder correr en gemelo, robot o pruebas."""

    def read_inputs(self) -> dict[int, bool]: ...
    def read_robot_pos(self) -> dict[str, float]: ...
    def is_moving(self) -> bool: ...
    def move_to_joints(self, joint_deg: tuple[float, ...], speed_pct: int | None) -> None: ...
    def move_single_joint(self, joint_index: int, angle_deg: float, speed_pct: int | None) -> None: ...
    def move_cartesian(self, axis: str, delta: float, frame: str, speed_pct: int | None) -> None: ...
    def set_output(self, output_id: int, level: int) -> None: ...
    def set_led(self, ring: int, red: int, green: int, blue: int) -> None: ...
    def move_stepper(self, steps: int, speed_steps_s: int) -> None: ...
    def log_note(self, message: str) -> None: ...
    def stop_motion(self) -> None: ...


@dataclass
class _ExecFrame:
    blocks: tuple[Block, ...]
    path: tuple = ()
    index: int = 0
    loop_kind: BlockKind | None = None
    remaining: int = 0
    condition: object = None


class BlockLiveRunner(QObject):
    """Ejecuta un :class:`BlockProgram` paso a paso en PC (simulación o hardware)."""

    finished = Signal()
    failed = Signal(str)
    variables_changed = Signal(object)
    active_block_changed = Signal(object)

    def __init__(self, adapter: LiveRunnerAdapter, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self._adapter = adapter
        self._timer = QTimer(self)
        self._timer.setInterval(TICK_MS)
        self._timer.timeout.connect(self._tick)
        self._running = False
        self._waypoints: dict[str, tuple[float, ...]] = {}
        self._variables: dict[str, float] = {}
        self._frames: list[_ExecFrame] = []
        self._speed_pct: int | None = None
        self._wait_mode: str = ""  # "", "delay", "motion", "input"
        self._deadline_ms: float = 0.0
        self._wait_input_target: tuple[int, int] = (1, 1)

    def is_running(self) -> bool:
        return self._running

    def variables(self) -> dict[str, float]:
        return dict(self._variables)

    def start(
        self,
        program: BlockProgram,
        waypoints: dict[str, tuple[float, ...]],
        variable_names: tuple[str, ...] = (),
    ) -> None:
        self.stop(stop_robot=False)
        self._waypoints = {k: tuple(float(v) for v in degs) for k, degs in waypoints.items()}
        self._variables = {name: 0.0 for name in variable_names}
        self._frames = [_ExecFrame(blocks=program.blocks, path=(), index=0)]
        self._speed_pct = None
        self._wait_mode = ""
        self._running = True
        self.variables_changed.emit(dict(self._variables))
        self.active_block_changed.emit(None)
        self._timer.start()
        self._tick()

    def stop(self, *, stop_robot: bool = True) -> None:
        was_running = self._running
        self._running = False
        self._timer.stop()
        self._frames = []
        self._wait_mode = ""
        self.active_block_changed.emit(None)
        if stop_robot and was_running:
            try:
                self._adapter.stop_motion()
            except Exception:  # noqa: BLE001
                pass

    def _eval(self, expr) -> float | bool:
        return eval_expr(
            expr,
            self._variables,
            inputs=self._adapter.read_inputs(),
            robot_pos=self._adapter.read_robot_pos(),
        )

    def _fail(self, reason: str) -> None:
        self._running = False
        self._timer.stop()
        self._frames = []
        self._wait_mode = ""
        self.active_block_changed.emit(None)
        self.failed.emit(reason)

    def _tick(self) -> None:
        if not self._running:
            return
        now_ms = time.monotonic() * 1000.0

        # 1. Resolver esperas activas sin bloquear la GUI.
        if self._wait_mode == "delay":
            if now_ms < self._deadline_ms:
                return
            self._wait_mode = ""
        elif self._wait_mode == "motion":
            try:
                moving = self._adapter.is_moving()
            except Exception as exc:  # noqa: BLE001
                self._fail(str(exc))
                return
            if moving:
                return
            self._wait_mode = ""
        elif self._wait_mode == "input":
            ch, expected = self._wait_input_target
            try:
                matched = bool(self._adapter.read_inputs().get(ch, False)) == bool(expected)
            except Exception as exc:  # noqa: BLE001
                self._fail(str(exc))
                return
            if matched:
                self._wait_mode = ""
            elif now_ms >= self._deadline_ms:
                ch_name = INPUT_CHANNELS.get(ch, f"IN{ch}")
                self._fail(f"tiempo agotado esperando {ch_name} == {'ALTO' if expected else 'BAJO'}")
                return
            else:
                return

        # 2. Avanzar instrucciones hasta topar con una acción asíncrona o el límite de ops/tick.
        ops = 0
        while self._running and ops < MAX_PURE_OPS_PER_TICK:
            if not self._frames:
                self._running = False
                self._timer.stop()
                self.active_block_changed.emit(None)
                self.finished.emit()
                return

            frame = self._frames[-1]
            if frame.index >= len(frame.blocks):
                if frame.loop_kind is BlockKind.REPEAT and frame.remaining > 1:
                    frame.remaining -= 1
                    frame.index = 0
                    ops += 1
                    continue
                if frame.loop_kind is BlockKind.FOREVER:
                    frame.index = 0
                    ops += 1
                    continue
                if frame.loop_kind is BlockKind.WHILE:
                    try:
                        cond_ok = bool(self._eval(frame.condition))
                    except Exception as exc:  # noqa: BLE001
                        self._fail(str(exc))
                        return
                    if cond_ok:
                        frame.index = 0
                        ops += 1
                        continue
                self._frames.pop()
                continue

            block_path = frame.path + (frame.index,)
            block = frame.blocks[frame.index]
            frame.index += 1
            ops += 1
            self.active_block_changed.emit(block_path)

            try:
                paused = self._execute_block(block, block_path, now_ms)
            except Exception as exc:  # noqa: BLE001
                self._fail(str(exc))
                return
            if paused:
                return

    def _execute_block(self, block: Block, block_path: tuple, now_ms: float) -> bool:
        """Ejecuta un bloque. Devuelve True si queda esperando (movimiento/tiempo/entrada)."""
        kind = block.kind

        if kind is BlockKind.SET_VAR:
            name = str(block.params[0])
            self._variables[name] = float(self._eval(block.params[1]))
            self.variables_changed.emit(dict(self._variables))
            return False

        if kind is BlockKind.CHANGE_VAR:
            name = str(block.params[0])
            current = float(self._variables.get(name, 0.0))
            self._variables[name] = current + float(self._eval(block.params[1]))
            self.variables_changed.emit(dict(self._variables))
            return False

        if kind is BlockKind.SET_SPEED:
            pct = max(1, min(100, int(round(float(self._eval(block.params[0]))))))
            self._speed_pct = pct
            self._adapter.log_note(f"velocidad global fijada a {pct} %")
            return False

        if kind is BlockKind.IF:
            if bool(self._eval(block.params[0])) and block.children:
                self._frames.append(_ExecFrame(blocks=block.children, path=block_path))
            return False

        if kind is BlockKind.IF_ELSE:
            cond = bool(self._eval(block.params[0]))
            branch = block.children if cond else block.else_children
            branch_path = block_path if cond else block_path + ("else",)
            if branch:
                self._frames.append(_ExecFrame(blocks=branch, path=branch_path))
            return False

        if kind is BlockKind.REPEAT:
            count = max(0, min(MAX_REPEAT, int(round(float(self._eval(block.params[0]))))))
            if count > 0 and block.children:
                self._frames.append(
                    _ExecFrame(
                        blocks=block.children,
                        path=block_path,
                        loop_kind=BlockKind.REPEAT,
                        remaining=count,
                    )
                )
            return False

        if kind is BlockKind.WHILE:
            if bool(self._eval(block.params[0])) and block.children:
                self._frames.append(
                    _ExecFrame(
                        blocks=block.children,
                        path=block_path,
                        loop_kind=BlockKind.WHILE,
                        condition=block.params[0],
                    )
                )
            return False

        if kind is BlockKind.FOREVER:
            if block.children:
                self._frames.append(
                    _ExecFrame(blocks=block.children, path=block_path, loop_kind=BlockKind.FOREVER)
                )
            return False

        if kind is BlockKind.WAIT:
            ms = max(1, min(MAX_WAIT_MS, int(round(float(self._eval(block.params[0]))))))
            self._deadline_ms = now_ms + ms
            self._wait_mode = "delay"
            return True

        if kind is BlockKind.WAIT_INPUT:
            ch = int(block.params[0])
            expected = int(block.params[1])
            timeout_ms = max(1, min(MAX_WAIT_MS, int(round(float(self._eval(block.params[2]))))))
            if bool(self._adapter.read_inputs().get(ch, False)) == bool(expected):
                return False
            self._wait_input_target = (ch, expected)
            self._deadline_ms = now_ms + timeout_ms
            self._wait_mode = "input"
            return True

        if kind is BlockKind.GRIPPER:
            level = int(block.params[0])
            self._adapter.set_output(3, level)
            self._adapter.log_note(f"gripper → {'ON' if level else 'OFF'}")
            return False

        if kind is BlockKind.OUTPUT:
            oid = int(block.params[0])
            level = int(block.params[1])
            self._adapter.set_output(oid, level)
            self._adapter.log_note(f"{OUTPUT_CHANNELS.get(oid, oid)} → {'ON' if level else 'OFF'}")
            return False

        if kind is BlockKind.LED:
            ring, r, g, b = (int(v) for v in block.params)
            self._adapter.set_led(ring, r, g, b)
            self._adapter.log_note(f"LED aro {ring}: {r},{g},{b}")
            return False

        if kind is BlockKind.STEPPER:
            steps = int(round(float(self._eval(block.params[0]))))
            if steps == 0:
                raise BlockError("los pasos del stepper no pueden ser 0")
            speed = max(1, min(MAX_STEPPER_SPEED, int(round(float(self._eval(block.params[1]))))))
            self._adapter.move_stepper(steps, speed)
            self._adapter.log_note(f"stepper {steps:+d} pasos a {speed} pasos/seg")
            return False

        if kind is BlockKind.MOVE_TO_POINT:
            point_name = str(block.params[0])
            if point_name not in self._waypoints:
                raise BlockError(f"el punto «{point_name}» ya no existe")
            self._adapter.move_to_joints(self._waypoints[point_name], self._speed_pct)
            self._wait_mode = "motion"
            return True

        if kind is BlockKind.MOVE_JOINT:
            joint_idx = int(block.params[0])
            angle_deg = float(self._eval(block.params[1]))
            self._adapter.move_single_joint(joint_idx, angle_deg, self._speed_pct)
            self._wait_mode = "motion"
            return True

        if kind is BlockKind.MOVE_CARTESIAN:
            axis = str(block.params[0]).upper()
            delta = float(self._eval(block.params[1]))
            frame = str(block.params[2]).lower()
            self._adapter.move_cartesian(axis, delta, frame, self._speed_pct)
            self._wait_mode = "motion"
            return True

        return False
