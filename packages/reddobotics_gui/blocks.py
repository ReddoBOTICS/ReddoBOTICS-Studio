"""Editor por bloques: modelo, validación y traducción al **mismo** formato intermedio (`E8`).

`EDU-01` exige que el editor por bloques produzca el mismo formato intermedio de secuencia que el
compilador de programas, y aquí se cumple **por construcción**: los bloques se traducen a los mismos
`parts` que produce la secuencia del panel de Programas y se compilan con
`MotionExecutor.compile_sequence`, así que el programa resultante es un `RBWF` idéntico (mismos
opcodes, misma validación, mismo CRC) y se ejecuta por el mismo camino del robot.

**Los bloques son datos, no código** (`EDU-03`, `EDU-04`): no hay nada que interpretar ni que ejecutar
en el hilo de la interfaz, así que el «sandbox» de bloques no puede bloquear la GUI ni saltarse
ninguna validación —el movimiento lo planifica el motor compartido y el firmware sigue siendo la
autoridad— y **no hay camino a la EEPROM**: la única forma de guardar un programa es «Subir a EEPROM»
en el panel de Programas, que es una acción aparte y explícita (`EDU-02`).

Módulo **puro**: no importa Qt, no toca el robot y no hace E/S, así que se prueba sin interfaz y sin
hardware. Las reglas de cada bloque citan el contrato (`docs/architecture/workflow_format.md`).
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from enum import Enum
import json
from pathlib import Path

from reddobotics_core import runtime_root
from reddobotics_protocol.workflow import MAX_INSTRUCTIONS, OUTPUT_GRIPPER, OUTPUT_IDS

__all__ = [
    "Block",
    "BlockError",
    "BlockKind",
    "BlockProgram",
    "BlockWorkspace",
    "CARTESIAN_AXES",
    "CARTESIAN_FRAMES",
    "COMPARE_OPS",
    "CONTAINER_BLOCK_KINDS",
    "CanvasStack",
    "Expr",
    "ExprKind",
    "INPUT_CHANNELS",
    "JOINT_COUNT",
    "LED_RINGS",
    "LOGIC_OPS",
    "MATH_OPS",
    "MAX_LOOP_DEPTH",
    "MAX_REPEAT",
    "MAX_SIMULATED_TRACKS",
    "MAX_STEPPER_SPEED",
    "MAX_WAIT_MS",
    "MOVE_DURATION_S",
    "OUTPUT_CHANNELS",
    "ROBOT_POS_AXES",
    "STATIC_RBWF_KINDS",
    "blocks_at",
    "default_blocks_workspace_path",
    "default_workspace",
    "empty_program",
    "eval_expr",
    "expr_compare",
    "expr_const",
    "expr_from_dict",
    "expr_input_high",
    "expr_label",
    "expr_logic",
    "expr_math",
    "expr_random",
    "expr_robot_pos",
    "expr_to_dict",
    "expr_var",
    "insert_block",
    "load_workspace",
    "remove_last_block",
    "save_workspace",
]

#: Duración con la que se **pide** cada movimiento de bloque (segundos). Es la misma referencia que
#: usa la secuencia del panel de Programas: el motor de movimiento recalcula la duración real según
#: los topes de velocidad (`SAFE-03` escalados por `SAFE-04`), esto es solo el punto de partida.
MOVE_DURATION_S = 1.5

#: Repeticiones máximas de un bloque «repetir». El contrato de `LOOP_START` admite 1..65534
#: (`0`/`0xFFFF` significan «infinito» y exigen marca explícita): aquí **no** se ofrece un bucle sin
#: fin, porque un programa de clase debe poder estimarse y terminar solo (y el alumno siempre puede
#: poner un número grande). Queda declarado como limitación del editor.
MAX_REPEAT = 65_534

#: Profundidad máxima de bucles anidados: la misma que valida el firmware (`workflow::kMaxLoopDepth`).
MAX_LOOP_DEPTH = 4

#: Tope de tramos que se **expanden** al simular en el gemelo. El gemelo reproduce paso a paso y no
#: tiene bucles propios, así que un «repetir 60000 veces» generaría una lista imposible: por encima de
#: este tope se rechaza la simulación con el motivo escrito, en vez de fingir que se reproduce entera.
MAX_SIMULATED_TRACKS = 600

#: Aros de LED del contrato (`workflow_format.md` §3, `LED_STATIC`): 0 inferior, 1 superior, 2 ambos.
LED_RINGS = {0: "aro inferior", 1: "aro superior", 2: "ambos aros"}

#: Milisegundos máximos de una espera (`WAIT_MS` del contrato: 1..600000).
MAX_WAIT_MS = 600_000

#: Velocidad máxima del stepper (`STEPPER_MOVE_REL` del contrato: 1..20000 pasos/s).
MAX_STEPPER_SPEED = 20_000

#: Canales digitales de salida y entrada del HRV2 (`workflow_format.md` §3).
OUTPUT_CHANNELS = {1: "OUT1", 2: "OUT2", 3: "GRIPPER_OUT"}
INPUT_CHANNELS = {1: "IN1", 2: "IN2", 3: "GRIPPER_IN"}
JOINT_COUNT = 6
CARTESIAN_AXES = ("X", "Y", "Z", "RX", "RY", "RZ")
CARTESIAN_FRAMES = ("user", "tool")
ROBOT_POS_AXES = ("J1", "J2", "J3", "J4", "J5", "J6", "X", "Y", "Z")
MATH_OPS = ("+", "-", "*", "/", "mod")
COMPARE_OPS = ("=", "!=", "<", "<=", ">", ">=")
LOGIC_OPS = ("and", "or", "not")


class BlockError(ValueError):
    """Bloque mal formado, programa inválido o traducción imposible (por ejemplo, un punto borrado)."""


# --------------------------------------------------------------------------- expresiones (números / booleanos)
class ExprKind(str, Enum):
    """Tipos de expresión encajable (reporteros numéricos y condiciones booleanas)."""

    CONST = "const"
    VAR = "var"
    MATH = "math"
    RANDOM = "random"
    ROBOT_POS = "robot_pos"
    INPUT_HIGH = "input_high"
    COMPARE = "compare"
    LOGIC = "logic"


@dataclass(frozen=True)
class Expr:
    """Árbol de expresión inmutable encajable en huecos numéricos o booleanos."""

    kind: ExprKind
    value: float = 0.0
    name: str = ""
    op: str = ""
    left: object = None
    right: object = None
    channel: int = 1
    axis: str = "J1"

    def __post_init__(self) -> None:
        if not isinstance(self.kind, ExprKind):
            raise BlockError(f"tipo de expresión desconocido: {self.kind!r}")
        if self.kind is ExprKind.VAR and not str(self.name).strip():
            raise BlockError("la referencia a variable necesita un nombre")
        if self.kind is ExprKind.MATH and self.op not in MATH_OPS:
            raise BlockError(f"operación matemática desconocida: {self.op!r}")
        if self.kind is ExprKind.COMPARE and self.op not in COMPARE_OPS:
            raise BlockError(f"comparación desconocida: {self.op!r}")
        if self.kind is ExprKind.LOGIC and self.op not in LOGIC_OPS:
            raise BlockError(f"operador lógico desconocido: {self.op!r}")
        if self.kind is ExprKind.INPUT_HIGH and int(self.channel) not in INPUT_CHANNELS:
            raise BlockError(f"canal de entrada inválido: {self.channel!r}")
        if self.kind is ExprKind.ROBOT_POS and str(self.axis).upper() not in ROBOT_POS_AXES:
            raise BlockError(f"eje de lectura desconocido: {self.axis!r}")

    def is_boolean(self) -> bool:
        return self.kind in (ExprKind.INPUT_HIGH, ExprKind.COMPARE, ExprKind.LOGIC)


def expr_const(value: float) -> Expr:
    return Expr(kind=ExprKind.CONST, value=float(value))


def expr_var(name: str) -> Expr:
    return Expr(kind=ExprKind.VAR, name=str(name).strip())


def expr_math(op: str, left, right) -> Expr:
    return Expr(kind=ExprKind.MATH, op=str(op), left=left, right=right)


def expr_random(low, high) -> Expr:
    return Expr(kind=ExprKind.RANDOM, left=low, right=high)


def expr_robot_pos(axis: str) -> Expr:
    return Expr(kind=ExprKind.ROBOT_POS, axis=str(axis).upper())


def expr_input_high(channel: int) -> Expr:
    return Expr(kind=ExprKind.INPUT_HIGH, channel=int(channel))


def expr_compare(op: str, left, right) -> Expr:
    return Expr(kind=ExprKind.COMPARE, op=str(op), left=left, right=right)


def expr_logic(op: str, left, right=None) -> Expr:
    return Expr(kind=ExprKind.LOGIC, op=str(op), left=left, right=right)


def expr_label(node) -> str:
    """Representación textual breve para depuración, trazas y etiquetas."""
    if node is None:
        return "<condición>"
    if not isinstance(node, Expr):
        if isinstance(node, float) and node.is_integer():
            return str(int(node))
        return str(node)
    if node.kind is ExprKind.CONST:
        return str(int(node.value)) if float(node.value).is_integer() else f"{node.value:g}"
    if node.kind is ExprKind.VAR:
        return node.name
    if node.kind is ExprKind.MATH:
        return f"({expr_label(node.left)} {node.op} {expr_label(node.right)})"
    if node.kind is ExprKind.RANDOM:
        return f"aleatorio({expr_label(node.left)}..{expr_label(node.right)})"
    if node.kind is ExprKind.ROBOT_POS:
        return f"pos({node.axis})"
    if node.kind is ExprKind.INPUT_HIGH:
        return f"{INPUT_CHANNELS[int(node.channel)]}==ALTO"
    if node.kind is ExprKind.COMPARE:
        return f"({expr_label(node.left)} {node.op} {expr_label(node.right)})"
    if node.op == "not":
        return f"NO({expr_label(node.left)})"
    op_es = "Y" if node.op == "and" else "O"
    return f"({expr_label(node.left)} {op_es} {expr_label(node.right)})"


def eval_expr(
    node,
    variables: dict[str, float],
    *,
    inputs: dict[int, bool] | None = None,
    robot_pos: dict[str, float] | None = None,
    rng=None,
) -> float | bool:
    """Evalúa una expresión numérica o booleana en un entorno de ejecución dado."""
    if node is None:
        raise BlockError("falta encajar una condición booleana en el hueco")
    if not isinstance(node, Expr):
        return float(node)
    if node.kind is ExprKind.CONST:
        return float(node.value)
    if node.kind is ExprKind.VAR:
        if node.name not in variables:
            return 0.0
        return float(variables[node.name])
    if node.kind is ExprKind.ROBOT_POS:
        if robot_pos is None:
            return 0.0
        return float(robot_pos.get(node.axis, 0.0))
    if node.kind is ExprKind.INPUT_HIGH:
        return bool((inputs or {}).get(int(node.channel), False))
    if node.kind is ExprKind.RANDOM:
        import random as _random

        low_f = float(eval_expr(node.left, variables, inputs=inputs, robot_pos=robot_pos, rng=rng))
        high_f = float(eval_expr(node.right, variables, inputs=inputs, robot_pos=robot_pos, rng=rng))
        lo, hi = (low_f, high_f) if low_f <= high_f else (high_f, low_f)
        gen = rng if rng is not None else _random
        if lo.is_integer() and hi.is_integer():
            return float(gen.randint(int(lo), int(hi)))
        return float(gen.uniform(lo, hi))
    if node.kind is ExprKind.MATH:
        a = float(eval_expr(node.left, variables, inputs=inputs, robot_pos=robot_pos, rng=rng))
        b = float(eval_expr(node.right, variables, inputs=inputs, robot_pos=robot_pos, rng=rng))
        if node.op == "+":
            return a + b
        if node.op == "-":
            return a - b
        if node.op == "*":
            return a * b
        if node.op == "/":
            if abs(b) < 1e-12:
                raise BlockError("división entre cero en expresión matemática")
            return a / b
        if abs(b) < 1e-12:
            raise BlockError("módulo entre cero en expresión matemática")
        return a % b
    if node.kind is ExprKind.COMPARE:
        a = float(eval_expr(node.left, variables, inputs=inputs, robot_pos=robot_pos, rng=rng))
        b = float(eval_expr(node.right, variables, inputs=inputs, robot_pos=robot_pos, rng=rng))
        if node.op == "=":
            return abs(a - b) < 1e-9
        if node.op == "!=":
            return abs(a - b) >= 1e-9
        if node.op == "<":
            return a < b
        if node.op == "<=":
            return a <= b
        if node.op == ">":
            return a > b
        return a >= b
    # LOGIC
    left_b = bool(eval_expr(node.left, variables, inputs=inputs, robot_pos=robot_pos, rng=rng))
    if node.op == "not":
        return not left_b
    if node.op == "and":
        return left_b and bool(
            eval_expr(node.right, variables, inputs=inputs, robot_pos=robot_pos, rng=rng)
        )
    return left_b or bool(
        eval_expr(node.right, variables, inputs=inputs, robot_pos=robot_pos, rng=rng)
    )


def expr_to_dict(node):
    if not isinstance(node, Expr):
        return node
    payload: dict = {"__expr__": node.kind.value}
    if node.kind is ExprKind.CONST:
        payload["value"] = float(node.value)
    elif node.kind is ExprKind.VAR:
        payload["name"] = node.name
    elif node.kind in (ExprKind.MATH, ExprKind.COMPARE):
        payload["op"] = node.op
        payload["left"] = expr_to_dict(node.left)
        payload["right"] = expr_to_dict(node.right)
    elif node.kind is ExprKind.RANDOM:
        payload["left"] = expr_to_dict(node.left)
        payload["right"] = expr_to_dict(node.right)
    elif node.kind is ExprKind.ROBOT_POS:
        payload["axis"] = node.axis
    elif node.kind is ExprKind.INPUT_HIGH:
        payload["channel"] = int(node.channel)
    elif node.kind is ExprKind.LOGIC:
        payload["op"] = node.op
        payload["left"] = expr_to_dict(node.left)
        if node.op != "not":
            payload["right"] = expr_to_dict(node.right)
    return payload


def expr_from_dict(data):
    if not isinstance(data, dict) or "__expr__" not in data:
        return data
    kind = ExprKind(str(data["__expr__"]))
    if kind is ExprKind.CONST:
        return expr_const(float(data.get("value", 0.0)))
    if kind is ExprKind.VAR:
        return expr_var(str(data.get("name", "")))
    if kind is ExprKind.MATH:
        return expr_math(str(data["op"]), expr_from_dict(data["left"]), expr_from_dict(data["right"]))
    if kind is ExprKind.RANDOM:
        return expr_random(expr_from_dict(data["left"]), expr_from_dict(data["right"]))
    if kind is ExprKind.ROBOT_POS:
        return expr_robot_pos(str(data.get("axis", "J1")))
    if kind is ExprKind.INPUT_HIGH:
        return expr_input_high(int(data.get("channel", 1)))
    if kind is ExprKind.COMPARE:
        return expr_compare(str(data["op"]), expr_from_dict(data["left"]), expr_from_dict(data["right"]))
    return expr_logic(
        str(data["op"]),
        expr_from_dict(data["left"]),
        expr_from_dict(data["right"]) if data.get("right") is not None else None,
    )


class BlockKind(str, Enum):
    """Tipos de bloque disponibles (estáticos RBWF + dinámicos para ejecución en PC)."""

    MOVE_TO_POINT = "move_to_point"    # → MOVE_JOINTS_SYNC (a un punto guardado)
    WAIT = "wait"                      # → WAIT_MS
    GRIPPER = "gripper"                # → OUTPUT_SET (salida 3 = GRIPPER_OUT)
    OUTPUT = "output"                  # → OUTPUT_SET (salida 1..3)
    WAIT_INPUT = "wait_input"          # → WAIT_INPUT (entrada 1..3, nivel 0|1, timeout ms)
    STEPPER = "stepper"                # → STEPPER_MOVE_REL (pasos ±, velocidad pasos/s)
    LED = "led"                        # → LED_STATIC
    REPEAT = "repeat"                  # → LOOP_START + cuerpo + LOOP_END
    # --- Bloques de curso ejecutados en vivo desde la PC (sin tocar firmware ni EEPROM) ---
    SET_VAR = "set_var"                # Fijar [var] a [valor]
    CHANGE_VAR = "change_var"          # Cambiar [var] por [delta]
    MOVE_JOINT = "move_joint"          # Mover eje [J1..J6] a [grados]
    MOVE_CARTESIAN = "move_cartesian"  # Desplazar [X..RZ] [delta] en [user/tool]
    SET_SPEED = "set_speed"            # Fijar velocidad [1..100 %]
    IF = "if"                          # Si <cond> entonces ...
    IF_ELSE = "if_else"                # Si <cond> entonces ... sino ...
    WHILE = "while"                    # Mientras <cond> hacer ...
    FOREVER = "forever"                # Por siempre ...


STATIC_RBWF_KINDS = (
    BlockKind.MOVE_TO_POINT,
    BlockKind.WAIT,
    BlockKind.GRIPPER,
    BlockKind.OUTPUT,
    BlockKind.WAIT_INPUT,
    BlockKind.STEPPER,
    BlockKind.LED,
    BlockKind.REPEAT,
)
CONTAINER_BLOCK_KINDS = (
    BlockKind.REPEAT,
    BlockKind.IF,
    BlockKind.IF_ELSE,
    BlockKind.WHILE,
    BlockKind.FOREVER,
)


def _is_numeric_operand(value) -> bool:
    if isinstance(value, bool):
        return False
    if isinstance(value, (int, float)):
        return True
    return isinstance(value, Expr) and not value.is_boolean()


def _is_boolean_operand(value) -> bool:
    return value is None or (isinstance(value, Expr) and value.is_boolean())


@dataclass(frozen=True)
class Block:
    """Un bloque del programa. ``params`` depende del tipo; ``children`` y ``else_children`` son ramas."""

    kind: BlockKind
    params: tuple = ()
    children: tuple["Block", ...] = ()
    else_children: tuple["Block", ...] = ()

    def __post_init__(self) -> None:
        if not isinstance(self.kind, BlockKind):
            raise BlockError(f"tipo de bloque desconocido: {self.kind!r}")
        if self.kind not in CONTAINER_BLOCK_KINDS and self.children:
            raise BlockError(f"«{self.kind.value}» no admite bloques dentro")
        if self.kind is not BlockKind.IF_ELSE and self.else_children:
            raise BlockError(f"«{self.kind.value}» no admite rama «sino»")
        _check_params(self)

    # ------------------------------------------------------------------ interfaz
    def label(self) -> str:
        """Texto de una línea para descripción, registros y diagnóstico."""
        if self.kind is BlockKind.MOVE_TO_POINT:
            return f"mover a «{self.params[0]}»"
        if self.kind is BlockKind.WAIT:
            return f"esperar {expr_label(self.params[0])} ms"
        if self.kind is BlockKind.GRIPPER:
            return "gripper: encender" if int(self.params[0]) else "gripper: apagar"
        if self.kind is BlockKind.OUTPUT:
            channel = OUTPUT_CHANNELS[int(self.params[0])]
            return f"salida {channel}: {'ON' if int(self.params[1]) else 'OFF'}"
        if self.kind is BlockKind.WAIT_INPUT:
            channel = INPUT_CHANNELS[int(self.params[0])]
            level = "ALTO" if int(self.params[1]) else "BAJO"
            return f"esperar {channel} == {level} ({expr_label(self.params[2])} ms)"
        if self.kind is BlockKind.STEPPER:
            steps = self.params[0]
            s_txt = f"{int(steps):+d}" if isinstance(steps, (int, float)) else expr_label(steps)
            return f"mover stepper {s_txt} pasos a {expr_label(self.params[1])} pasos/seg"
        if self.kind is BlockKind.LED:
            ring, red, green, blue = self.params
            return f"LED {LED_RINGS[int(ring)]}: {int(red)},{int(green)},{int(blue)}"
        if self.kind is BlockKind.REPEAT:
            return f"repetir {expr_label(self.params[0])} veces:"
        if self.kind is BlockKind.SET_VAR:
            return f"fijar {self.params[0]} a {expr_label(self.params[1])}"
        if self.kind is BlockKind.CHANGE_VAR:
            return f"sumar a {self.params[0]} {expr_label(self.params[1])}"
        if self.kind is BlockKind.MOVE_JOINT:
            return f"mover J{int(self.params[0]) + 1} a {expr_label(self.params[1])}°"
        if self.kind is BlockKind.MOVE_CARTESIAN:
            unit = "°" if str(self.params[0]).upper() in ("RX", "RY", "RZ") else "mm"
            frame = "Herramienta" if str(self.params[2]) == "tool" else "Usuario"
            return f"desplazar {self.params[0]} {expr_label(self.params[1])} {unit} ({frame})"
        if self.kind is BlockKind.SET_SPEED:
            return f"fijar velocidad {expr_label(self.params[0])} %"
        if self.kind is BlockKind.IF:
            return f"si {expr_label(self.params[0])} entonces:"
        if self.kind is BlockKind.IF_ELSE:
            return f"si {expr_label(self.params[0])} entonces / sino:"
        if self.kind is BlockKind.WHILE:
            return f"mientras {expr_label(self.params[0])} hacer:"
        return "por siempre:"

    def with_params(self, **changes) -> "Block":
        """Copia con parámetros cambiados (el bloque es inmutable)."""
        params = list(self.params)
        for name, value in changes.items():
            params[PARAM_INDEX[self.kind][name]] = value
        return Block(
            kind=self.kind,
            params=tuple(params),
            children=self.children,
            else_children=self.else_children,
        )


#: Índice de cada parámetro con nombre dentro de ``Block.params``.
PARAM_INDEX = {
    BlockKind.MOVE_TO_POINT: {"point": 0},
    BlockKind.WAIT: {"milliseconds": 0},
    BlockKind.GRIPPER: {"level": 0},
    BlockKind.OUTPUT: {"output_id": 0, "level": 1},
    BlockKind.WAIT_INPUT: {"input_id": 0, "level": 1, "timeout_ms": 2},
    BlockKind.STEPPER: {"steps": 0, "speed_steps_s": 1},
    BlockKind.LED: {"ring": 0, "red": 1, "green": 2, "blue": 3},
    BlockKind.REPEAT: {"count": 0},
    BlockKind.SET_VAR: {"name": 0, "value": 1},
    BlockKind.CHANGE_VAR: {"name": 0, "delta": 1},
    BlockKind.MOVE_JOINT: {"joint": 0, "angle_deg": 1},
    BlockKind.MOVE_CARTESIAN: {"axis": 0, "delta": 1, "frame": 2},
    BlockKind.SET_SPEED: {"speed_pct": 0},
    BlockKind.IF: {"condition": 0},
    BlockKind.IF_ELSE: {"condition": 0},
    BlockKind.WHILE: {"condition": 0},
    BlockKind.FOREVER: {},
}


def _check_params(block: Block) -> None:
    """Valida los parámetros estáticos al construir el bloque."""
    kind = block.kind
    params = block.params
    if kind is BlockKind.MOVE_TO_POINT:
        if len(params) != 1 or not str(params[0]).strip():
            raise BlockError("«mover a punto» necesita el nombre de un punto guardado")
        return
    if kind is BlockKind.WAIT:
        if len(params) != 1 or not _is_numeric_operand(params[0]):
            raise BlockError(f"«esperar» requiere una duración válida: {params!r}")
        if not isinstance(params[0], Expr) and not 1 <= int(params[0]) <= MAX_WAIT_MS:
            raise BlockError(f"la espera debe estar entre 1 y {MAX_WAIT_MS} ms, recibido {params!r}")
        return
    if kind is BlockKind.GRIPPER:
        if len(params) != 1 or int(params[0]) not in (0, 1):
            raise BlockError(f"el gripper solo admite encender (1) o apagar (0), recibido {params!r}")
        return
    if kind is BlockKind.OUTPUT:
        if len(params) != 2 or int(params[0]) not in OUTPUT_IDS or int(params[1]) not in (0, 1):
            raise BlockError(f"salida inválida (canal 1..3 y nivel 0|1): {params!r}")
        return
    if kind is BlockKind.WAIT_INPUT:
        if (
            len(params) != 3
            or int(params[0]) not in INPUT_CHANNELS
            or int(params[1]) not in (0, 1)
            or not _is_numeric_operand(params[2])
        ):
            raise BlockError(f"«esperar entrada» requiere canal 1..3, nivel 0|1 y espera: {params!r}")
        if not isinstance(params[2], Expr) and not 1 <= int(params[2]) <= MAX_WAIT_MS:
            raise BlockError(
                f"espera en «esperar entrada» fuera de 1..{MAX_WAIT_MS} ms: {params!r}"
            )
        return
    if kind is BlockKind.STEPPER:
        if (
            len(params) != 2
            or not _is_numeric_operand(params[0])
            or not _is_numeric_operand(params[1])
        ):
            raise BlockError(f"«mover stepper» requiere (pasos, velocidad): {params!r}")
        if not isinstance(params[0], Expr):
            steps = int(params[0])
            if steps == 0 or not -2_147_483_648 <= steps <= 2_147_483_647:
                raise BlockError(f"los pasos del stepper deben ser distintos de 0 (i32): {steps}")
        if not isinstance(params[1], Expr):
            speed = int(params[1])
            if not 1 <= speed <= MAX_STEPPER_SPEED:
                raise BlockError(f"velocidad de stepper fuera de 1..{MAX_STEPPER_SPEED} p/s: {speed}")
        return
    if kind is BlockKind.LED:
        if len(params) != 4:
            raise BlockError("el bloque de color necesita aro y tres componentes")
        ring, red, green, blue = (int(value) for value in params)
        if ring not in LED_RINGS:
            raise BlockError(f"aro fuera de 0..2: {ring}")
        for component in (red, green, blue):
            if not 0 <= component <= 255:
                raise BlockError(f"componente de color fuera de 0..255: {component}")
        return
    if kind is BlockKind.REPEAT:
        if len(params) != 1 or not _is_numeric_operand(params[0]):
            raise BlockError(f"«repetir» requiere un número o expresión: {params!r}")
        if not isinstance(params[0], Expr) and not 1 <= int(params[0]) <= MAX_REPEAT:
            raise BlockError(f"«repetir» admite 1..{MAX_REPEAT} veces, recibido {params!r}")
        return
    if kind in (BlockKind.SET_VAR, BlockKind.CHANGE_VAR):
        if len(params) != 2 or not str(params[0]).strip() or not _is_numeric_operand(params[1]):
            raise BlockError(f"bloque de variable inválido: {params!r}")
        return
    if kind is BlockKind.MOVE_JOINT:
        if (
            len(params) != 2
            or not 0 <= int(params[0]) < JOINT_COUNT
            or not _is_numeric_operand(params[1])
        ):
            raise BlockError(f"«mover eje» requiere eje 0..5 y ángulo: {params!r}")
        return
    if kind is BlockKind.MOVE_CARTESIAN:
        if (
            len(params) != 3
            or str(params[0]).upper() not in CARTESIAN_AXES
            or not _is_numeric_operand(params[1])
            or str(params[2]).lower() not in CARTESIAN_FRAMES
        ):
            raise BlockError(f"«desplazar cartesiano» inválido: {params!r}")
        return
    if kind is BlockKind.SET_SPEED:
        if len(params) != 1 or not _is_numeric_operand(params[0]):
            raise BlockError(f"«fijar velocidad» requiere un porcentaje: {params!r}")
        if not isinstance(params[0], Expr) and not 1 <= int(params[0]) <= 100:
            raise BlockError(f"la velocidad debe estar entre 1 y 100 %, recibido {params!r}")
        return
    if kind in (BlockKind.IF, BlockKind.IF_ELSE, BlockKind.WHILE):
        if len(params) != 1 or not _is_boolean_operand(params[0]):
            raise BlockError(f"«{kind.value}» requiere una condición booleana: {params!r}")
        return
    if kind is BlockKind.FOREVER and params:
        raise BlockError("«por siempre» no lleva parámetros")



@dataclass(frozen=True)
class BlockProgram:
    """Secuencia de bloques (con bucles anidados) lista para traducir y compilar."""

    blocks: tuple[Block, ...] = ()

    # ------------------------------------------------------------------ validación
    def is_static_rbwf_compatible(self) -> bool:
        """True si todo el árbol puede compilarse directamente a un único `RBWF v1` sin PC."""
        return bool(self.blocks) and _blocks_are_static_rbwf(self.blocks)

    def validate(self, waypoint_names, *, variables=None) -> list[str]:
        """Problemas encontrados, en texto (lista vacía ⇒ el programa es válido).

        Comprueba lo que la interfaz puede saber **antes** de tocar el motor: que los puntos
        referenciados existen, que las expresiones y variables sean coherentes y, en programas
        estáticos `RBWF v1`, que la profundidad de bucles (`MAX_LOOP_DEPTH`) y el tamaño
        (`MAX_INSTRUCTIONS`) cumplan el formato del firmware.
        """
        names = set(waypoint_names)
        var_names = None if variables is None else set(variables)
        problems: list[str] = []
        static_mode = _blocks_are_static_rbwf(self.blocks)
        _collect_problems(
            self.blocks,
            names,
            problems,
            depth=0,
            enforce_rbwf_limits=static_mode,
            var_names=var_names,
        )
        if static_mode:
            count = self.instruction_count()
            if count > MAX_INSTRUCTIONS:
                problems.append(
                    f"el programa ocupa {count} instrucciones y el formato admite {MAX_INSTRUCTIONS}: "
                    "usa un bloque «repetir» en vez de copiar pasos"
                )
        return problems

    def instruction_count(self) -> int:
        """Instrucciones/bloques del programa (en RBWF un bucle cuenta su cuerpo una vez)."""
        total = 0
        stack = [self.blocks]
        while stack:
            for block in stack.pop():
                total += 1
                if block.kind is BlockKind.REPEAT:
                    total += 1  # LOOP_END
                    stack.append(block.children)
                elif block.kind in CONTAINER_BLOCK_KINDS:
                    stack.append(block.children)
                    if block.else_children:
                        stack.append(block.else_children)
        return total

    # ------------------------------------------------------------------ traducción
    def to_parts(self, waypoints, duration_s: float = MOVE_DURATION_S) -> list[tuple]:
        """Traduce bloques estáticos a los tramos de `MotionExecutor.compile_sequence` (`EDU-01`)."""
        if self.blocks and not self.is_static_rbwf_compatible():
            raise BlockError(
                "este programa usa variables, expresiones o condicionales y se ejecuta en vivo desde la PC"
            )
        parts: list[tuple] = []
        _emit_parts(self.blocks, dict(waypoints), float(duration_s), parts)
        return parts

    def simulate_steps(self, waypoints, duration_s: float = MOVE_DURATION_S) -> list[tuple]:
        """Tramos para el gemelo (solo bloques estáticos; los dinámicos usan `BlockLiveRunner`)."""
        steps, _paths = self.simulate_steps_with_paths(waypoints, duration_s=duration_s)
        return steps

    def simulate_steps_with_paths(
        self, waypoints, duration_s: float = MOVE_DURATION_S
    ) -> tuple[list[tuple], list[tuple]]:
        """Tramos para el gemelo junto con la ruta del bloque origen para resaltado visual."""
        if self.blocks and not self.is_static_rbwf_compatible():
            raise BlockError(
                "los bloques con variables o condicionales se simulan con el intérprete en vivo"
            )
        steps: list[tuple] = []
        paths: list[tuple] = []
        _expand_simulation(
            self.blocks,
            dict(waypoints),
            float(duration_s),
            steps,
            copies=1,
            parent_path=(),
            paths=paths,
        )
        return steps, paths

    # ------------------------------------------------------------------ interfaz
    def labels(self) -> list[tuple[int, str]]:
        """``(sangría, texto)`` por bloque, para pintar la lista con los bucles indentados."""
        out: list[tuple[int, str]] = []
        _collect_labels(self.blocks, out, depth=0)
        return out


def empty_program() -> BlockProgram:
    """Programa de bloques vacío (el punto de partida del editor)."""
    return BlockProgram(blocks=())


# --------------------------------------------------------------------------- edición
# El editor mantiene el programa como un **árbol**: un bucle no puede quedar abierto sin cerrar, así
# que un programa mal formado es imposible de construir desde la interfaz (`EDU-01`). El «camino»
# (`path`) es la lista de índices de los bucles abiertos: `()` es el nivel raíz.


def blocks_at(program: BlockProgram, path) -> tuple[Block, ...]:
    """Bloques del nivel indicado por ``path`` (índices de contenedores anidados)."""
    blocks = program.blocks
    for index in path:
        if index >= len(blocks) or blocks[index].kind not in CONTAINER_BLOCK_KINDS:
            raise BlockError(f"camino de bucles inválido: {tuple(path)!r}")
        blocks = blocks[index].children
    return blocks


def insert_block(program: BlockProgram, path, block: Block) -> BlockProgram:
    """Añade ``block`` al final del nivel ``path`` (dentro del último bucle abierto)."""
    return replace(program, blocks=_rebuild(program.blocks, tuple(path), lambda items: items + [block]))


def remove_last_block(program: BlockProgram, path) -> BlockProgram:
    """Quita el último bloque del nivel ``path``. Si el nivel está vacío, no cambia nada."""

    def drop(items: list[Block]) -> list[Block]:
        if items:
            items.pop()
        return items

    return replace(program, blocks=_rebuild(program.blocks, tuple(path), drop))


def _rebuild(blocks, path, mutate):
    """Aplica ``mutate`` a la lista de bloques del nivel ``path`` y reconstruye el árbol."""
    if not path:
        return tuple(mutate(list(blocks)))
    index = path[0]
    if index >= len(blocks) or blocks[index].kind not in CONTAINER_BLOCK_KINDS:
        raise BlockError(f"camino de bucles inválido: {path!r}")
    children = _rebuild(blocks[index].children, path[1:], mutate)
    updated = list(blocks)
    updated[index] = replace(blocks[index], children=children)
    return tuple(updated)



def _blocks_are_static_rbwf(blocks: tuple[Block, ...]) -> bool:
    for block in blocks:
        if block.kind not in STATIC_RBWF_KINDS:
            return False
        if any(isinstance(param, Expr) for param in block.params):
            return False
        if block.children and not _blocks_are_static_rbwf(block.children):
            return False
        if block.else_children:
            return False
    return True


def _collect_expr_problems(node, problems: list[str], var_names: set[str] | None) -> None:
    if not isinstance(node, Expr):
        return
    if node.kind is ExprKind.VAR and var_names is not None and node.name not in var_names:
        problems.append(f"la variable «{node.name}» no existe en el panel")
    if node.kind is ExprKind.MATH and node.op in ("/", "mod"):
        if not isinstance(node.right, Expr) and abs(float(node.right)) < 1e-12:
            problems.append("no se puede dividir entre cero en una expresión")
    if node.kind is ExprKind.LOGIC:
        if node.left is None or (node.op != "not" and node.right is None):
            problems.append("falta encajar una condición dentro de la ficha lógica")
    _collect_expr_problems(node.left, problems, var_names)
    _collect_expr_problems(node.right, problems, var_names)


def _collect_problems(
    blocks,
    names: set[str],
    problems: list[str],
    depth: int,
    *,
    enforce_rbwf_limits: bool = True,
    var_names: set[str] | None = None,
) -> None:
    for index, block in enumerate(blocks):
        if block.kind is BlockKind.MOVE_TO_POINT and str(block.params[0]) not in names:
            problems.append(
                f"el bloque {index + 1} mueve a «{block.params[0]}», que ya no está guardado"
            )
        if block.kind in (BlockKind.IF, BlockKind.IF_ELSE, BlockKind.WHILE) and block.params[0] is None:
            problems.append(
                f"el bloque {index + 1} («{block.kind.value}») necesita una condición en su hueco"
            )
        if block.kind in (BlockKind.SET_VAR, BlockKind.CHANGE_VAR) and var_names is not None:
            if str(block.params[0]) not in var_names:
                problems.append(f"la variable «{block.params[0]}» no existe en el panel")
        for param in block.params:
            _collect_expr_problems(param, problems, var_names)
        if block.kind is BlockKind.REPEAT and enforce_rbwf_limits:
            if depth + 1 > MAX_LOOP_DEPTH:
                problems.append(f"los bucles solo pueden anidarse hasta {MAX_LOOP_DEPTH} niveles")
                continue
            _collect_problems(
                block.children,
                names,
                problems,
                depth + 1,
                enforce_rbwf_limits=enforce_rbwf_limits,
                var_names=var_names,
            )
        elif block.kind in CONTAINER_BLOCK_KINDS:
            if depth + 1 > 16:
                problems.append("demasiados bloques anidados (máximo 16 niveles)")
                continue
            _collect_problems(
                block.children,
                names,
                problems,
                depth + 1,
                enforce_rbwf_limits=enforce_rbwf_limits,
                var_names=var_names,
            )
            if block.else_children:
                _collect_problems(
                    block.else_children,
                    names,
                    problems,
                    depth + 1,
                    enforce_rbwf_limits=enforce_rbwf_limits,
                    var_names=var_names,
                )


def _collect_labels(blocks, out: list[tuple[int, str]], depth: int) -> None:
    for block in blocks:
        out.append((depth, block.label()))
        if block.kind in CONTAINER_BLOCK_KINDS:
            _collect_labels(block.children, out, depth + 1)
            if block.else_children:
                out.append((depth, "sino:"))
                _collect_labels(block.else_children, out, depth + 1)


def _emit_parts(blocks, waypoints: dict, duration_s: float, parts: list[tuple]) -> None:
    """Bloques → los tramos que compila `MotionExecutor.compile_sequence` (mismo formato, `EDU-01`)."""
    for block in blocks:
        if block.kind is BlockKind.MOVE_TO_POINT:
            degrees = waypoints.get(str(block.params[0]))
            if degrees is None:
                raise BlockError(
                    f"el punto «{block.params[0]}» ya no existe: quita el bloque o vuelve a guardarlo"
                )
            parts.append(("move", tuple(float(value) for value in degrees), duration_s))
        elif block.kind is BlockKind.WAIT:
            parts.append(("wait", int(block.params[0]) / 1000.0))
        elif block.kind is BlockKind.GRIPPER:
            parts.append(("output", OUTPUT_GRIPPER, int(block.params[0])))
        elif block.kind is BlockKind.OUTPUT:
            parts.append(("output", int(block.params[0]), int(block.params[1])))
        elif block.kind is BlockKind.WAIT_INPUT:
            parts.append(
                ("wait_input", int(block.params[0]), int(block.params[1]), int(block.params[2]))
            )
        elif block.kind is BlockKind.STEPPER:
            parts.append(("stepper", int(block.params[0]), int(block.params[1])))
        elif block.kind is BlockKind.LED:
            ring, red, green, blue = (int(value) for value in block.params)
            parts.append(("led", ring, red, green, blue))
        else:  # REPEAT
            parts.append(("loop_start", int(block.params[0])))
            _emit_parts(block.children, waypoints, duration_s, parts)
            parts.append(("loop_end",))


def _expand_simulation(
    blocks,
    waypoints: dict,
    duration_s: float,
    steps: list[tuple],
    copies: int,
    *,
    parent_path: tuple = (),
    paths: list[tuple] | None = None,
) -> None:
    """Expande los bucles para el reproductor del gemelo, con tope (`MAX_SIMULATED_TRACKS`).

    El bucle repite el **cuerpo completo** en orden (`mover, esperar, mover, esperar…`), no cada
    bloque por separado: es lo que hace el firmware al ejecutarlo, y el gemelo tiene que contar la
    misma historia. Un cuerpo vacío no produce nada y no se itera.
    """
    if copies <= 0 or not blocks:
        return
    for _ in range(copies):
        for idx, block in enumerate(blocks):
            block_path = parent_path + (idx,)
            if block.kind is BlockKind.REPEAT:
                _expand_simulation(
                    block.children,
                    waypoints,
                    duration_s,
                    steps,
                    int(block.params[0]),
                    parent_path=block_path,
                    paths=paths,
                )
                continue
            if block.kind is BlockKind.MOVE_TO_POINT:
                degrees = waypoints.get(str(block.params[0]))
                if degrees is None:
                    raise BlockError(
                        f"el punto «{block.params[0]}» ya no existe: quita el bloque o vuelve a "
                        "guardarlo"
                    )
                marker: tuple = ("move", tuple(float(value) for value in degrees), duration_s)
            elif block.kind is BlockKind.WAIT:
                marker = ("wait", int(block.params[0]) / 1000.0)
            elif block.kind is BlockKind.GRIPPER:
                marker = ("output", int(block.params[0]))
            elif block.kind is BlockKind.OUTPUT:
                marker = ("output_ch", int(block.params[0]), int(block.params[1]))
            elif block.kind is BlockKind.WAIT_INPUT:
                marker = ("wait_input", int(block.params[0]), int(block.params[1]), int(block.params[2]))
            elif block.kind is BlockKind.STEPPER:
                marker = ("stepper", int(block.params[0]), int(block.params[1]))
            else:  # LED: el gemelo no pinta los aros, pero el paso se conserva en la reproducción
                marker = ("led",) + tuple(int(value) for value in block.params)
            steps.append(marker)
            if paths is not None:
                paths.append(block_path)
            if len(steps) > MAX_SIMULATED_TRACKS:
                raise BlockError(
                    f"la simulación tendría más de {MAX_SIMULATED_TRACKS} tramos: baja las "
                    "repeticiones para verla en el gemelo (en el robot sí se ejecuta completa)"
                )


# --------------------------------------------------------------------------- lienzo y persistencia
@dataclass(frozen=True)
class CanvasStack:
    """Una pila de bloques colocada en el lienzo visual en ``(x, y)``.

    Si ``is_start`` es True representa el bloque sombrero «Iniciar ejecución» y su cadena debajo;
    las pilas con ``is_start=False`` son bloques sueltos que permanecen en el lienzo pero **no**
    forman parte del programa compilado.
    """

    stack_id: str
    x: float
    y: float
    is_start: bool = False
    blocks: tuple[Block, ...] = ()


@dataclass(frozen=True)
class BlockWorkspace:
    """Estado completo del lienzo de bloques (raíz, bloques sueltos, posiciones y variables)."""

    stacks: tuple[CanvasStack, ...] = ()
    variables: tuple[str, ...] = ()

    def start_stack(self) -> CanvasStack | None:
        for stack in self.stacks:
            if stack.is_start:
                return stack
        return None

    def executable_program(self) -> BlockProgram:
        """Solo la cadena conectada bajo «Iniciar ejecución» se compila y ejecuta."""
        start = self.start_stack()
        if start is None:
            return empty_program()
        return BlockProgram(blocks=start.blocks)

    def loose_block_count(self) -> int:
        """Total de bloques (incluidos hijos) en pilas sueltas fuera de «Iniciar ejecución»."""
        total = 0
        for stack in self.stacks:
            if not stack.is_start:
                total += _count_blocks_tree(stack.blocks)
        return total

    def to_dict(self) -> dict:
        return {
            "version": 2,
            "variables": list(self.variables),
            "stacks": [
                {
                    "stack_id": stack.stack_id,
                    "x": float(stack.x),
                    "y": float(stack.y),
                    "is_start": bool(stack.is_start),
                    "blocks": [_block_to_dict(b) for b in stack.blocks],
                }
                for stack in self.stacks
            ],
        }

    @classmethod
    def from_dict(cls, data: dict) -> "BlockWorkspace":
        if not isinstance(data, dict) or "stacks" not in data:
            raise BlockError("el archivo de bloques no tiene el formato esperado")
        variables = tuple(str(name).strip() for name in data.get("variables", ()) if str(name).strip())
        stacks: list[CanvasStack] = []
        for idx, item in enumerate(data["stacks"]):
            if not isinstance(item, dict):
                raise BlockError(f"pila de bloques inválida en posición {idx}")
            blocks = tuple(_block_from_dict(b) for b in item.get("blocks", ()))
            stacks.append(
                CanvasStack(
                    stack_id=str(item.get("stack_id") or f"stack_{idx + 1}"),
                    x=float(item.get("x", 40.0)),
                    y=float(item.get("y", 40.0 + idx * 80.0)),
                    is_start=bool(item.get("is_start", False)),
                    blocks=blocks,
                )
            )
        return cls(stacks=tuple(stacks), variables=variables)


def _count_blocks_tree(blocks: tuple[Block, ...]) -> int:
    total = 0
    for block in blocks:
        total += 1
        if block.children:
            total += _count_blocks_tree(block.children)
        if block.else_children:
            total += _count_blocks_tree(block.else_children)
    return total


def _block_to_dict(block: Block) -> dict:
    data = {
        "kind": block.kind.value,
        "params": [expr_to_dict(p) for p in block.params],
        "children": [_block_to_dict(child) for child in block.children],
    }
    if block.else_children:
        data["else_children"] = [_block_to_dict(child) for child in block.else_children]
    return data


def _block_from_dict(data: dict) -> Block:
    if not isinstance(data, dict) or "kind" not in data:
        raise BlockError(f"bloque inválido en archivo: {data!r}")
    try:
        kind = BlockKind(str(data["kind"]))
    except ValueError as exc:
        raise BlockError(f"tipo de bloque desconocido en archivo: {data.get('kind')!r}") from exc
    params = tuple(expr_from_dict(p) for p in data.get("params", ()))
    children = tuple(_block_from_dict(child) for child in data.get("children", ()))
    else_children = tuple(_block_from_dict(child) for child in data.get("else_children", ()))
    return Block(kind=kind, params=params, children=children, else_children=else_children)


def default_workspace() -> BlockWorkspace:
    """Lienzo inicial con el bloque sombrero «Iniciar ejecución» colocado arriba a la izquierda."""
    return BlockWorkspace(stacks=(CanvasStack(stack_id="start", x=48.0, y=36.0, is_start=True),))


def default_blocks_workspace_path() -> Path:
    """Ruta local dentro del proyecto (o junto al ejecutable) para auto-restaurar bloques."""
    return runtime_root() / "assets" / "blocks_workspace.json"


def save_workspace(path: str | Path, workspace: BlockWorkspace) -> Path:
    """Guarda el lienzo completo (con posiciones y bloques sueltos) en JSON local."""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(workspace.to_dict(), indent=2, ensure_ascii=False), encoding="utf-8")
    return target


def load_workspace(path: str | Path) -> BlockWorkspace:
    """Carga un lienzo de bloques desde JSON local."""
    source = Path(path)
    try:
        payload = json.loads(source.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise BlockError(f"no se pudo leer el archivo de bloques: {exc}") from exc
    return BlockWorkspace.from_dict(payload)

