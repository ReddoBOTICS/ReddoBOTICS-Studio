"""Lienzo visual arrastrable estilo Scratch/Blockly para el panel `Bloques` (`S21`).

Soporta 7 categorías (`Eventos`, `Movim.`, `Control`, `E/S`, `LED`, `Variables`, `Operad.`),
bloques en `C` y en `E` (`Si / Sino`), fichas ovaladas/hexagonales arrastrables para variables y
expresiones matemáticas/lógicas anidadas, encaje magnético, edición *in situ*, deshacer/rehacer y
persistencia JSON, 100 % nativo en PySide6 sin navegador ni JS externo.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
import json
from typing import Callable

from PySide6.QtCore import QEvent, QMimeData, QPoint, QPointF, QRectF, QSize, Qt, QTimer, Signal
from PySide6.QtGui import (
    QBrush,
    QColor,
    QDoubleValidator,
    QDrag,
    QFont,
    QIntValidator,
    QPainter,
    QPainterPath,
    QPen,
    QPixmap,
)
from PySide6.QtWidgets import (
    QAbstractItemView,
    QApplication,
    QButtonGroup,
    QColorDialog,
    QComboBox,
    QFrame,
    QGraphicsItem,
    QGraphicsPathItem,
    QGraphicsProxyWidget,
    QGraphicsScene,
    QGraphicsView,
    QHBoxLayout,
    QInputDialog,
    QLabel,
    QLayout,
    QLineEdit,
    QMenu,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSpinBox,
    QStyle,
    QStyleOptionComboBox,
    QStylePainter,
    QToolButton,
    QVBoxLayout,
    QWidget,
)
from shiboken6 import isValid

from .blocks import (
    CARTESIAN_AXES,
    COMPARE_OPS,
    CONTAINER_BLOCK_KINDS,
    INPUT_CHANNELS,
    JOINT_COUNT,
    LED_RINGS,
    MATH_OPS,
    MAX_LOOP_DEPTH,
    MAX_REPEAT,
    MAX_STEPPER_SPEED,
    MAX_WAIT_MS,
    OUTPUT_CHANNELS,
    ROBOT_POS_AXES,
    Block,
    BlockKind,
    BlockWorkspace,
    CanvasStack,
    Expr,
    ExprKind,
    default_workspace,
    expr_compare,
    expr_from_dict,
    expr_input_high,
    expr_label,
    expr_logic,
    expr_math,
    expr_random,
    expr_robot_pos,
    expr_to_dict,
    expr_var,
)
from .tokens import BLOCK_COLORS, DEFAULT_THEME

__all__ = [
    "BLOCK_CATEGORIES",
    "BlockCanvasView",
    "BlockPalettePanel",
    "BlockSpec",
    "BlockVisualEditor",
    "ExprSpec",
    "delete_subchain",
    "detach_subchain",
    "insert_subchain",
    "tree_loop_depth",
    "update_block_at",
]

MIME_BLOCK_SPEC = "application/x-reddobotics-block-spec"
MIME_EXPR_SPEC = "application/x-reddobotics-expr-spec"

#: Dimensiones geométricas compartidas de las piezas encajables.
NOTCH_X = 16.0
NOTCH_W = 18.0
NOTCH_H = 5.0
CORNER_R = 6.0
ROW_H = 38.0
HAT_TOP_H = 12.0
HAT_HEADER_H = 44.0
C_SPINE_W = 18.0
C_ARM_H = 22.0
E_MID_H = 26.0
C_EMPTY_MOUTH_H = 28.0
MIN_BLOCK_W = 200.0
SNAP_RADIUS = 30.0
GRID_STEP = 16


@dataclass(frozen=True)
class BlockSpec:
    """Plantilla de bloque apilable dentro de una categoría de la paleta."""

    category: str
    kind_id: str  # "event_start" o BlockKind.value
    title: str
    default_params: tuple = ()
    is_hat: bool = False
    is_c_loop: bool = False
    is_e_branch: bool = False


@dataclass(frozen=True)
class ExprSpec:
    """Plantilla de ficha ovalada (numérica) o hexagonal (booleana) encajable en huecos."""

    category: str
    title: str
    expr: Expr


#: Categorías y catálogo real para el curso.
BLOCK_CATEGORIES: tuple[tuple[str, str, str, str, tuple[BlockSpec, ...]], ...] = (
    (
        "eventos",
        "Eventos",
        "cat-events",
        "cat-events-border",
        (
            BlockSpec(
                category="eventos",
                kind_id="event_start",
                title="Iniciar ejecución",
                is_hat=True,
            ),
        ),
    ),
    (
        "movimiento",
        "Movim.",
        "cat-motion",
        "cat-motion-border",
        (
            BlockSpec(
                category="movimiento",
                kind_id=BlockKind.MOVE_TO_POINT.value,
                title="Mover a punto",
                default_params=("Punto1",),
            ),
            BlockSpec(
                category="movimiento",
                kind_id=BlockKind.MOVE_JOINT.value,
                title="Mover eje J1..J6",
                default_params=(0, 15.0),
            ),
            BlockSpec(
                category="movimiento",
                kind_id=BlockKind.MOVE_CARTESIAN.value,
                title="Desplazar X/Y/Z",
                default_params=("X", 10.0, "user"),
            ),
            BlockSpec(
                category="movimiento",
                kind_id=BlockKind.STEPPER.value,
                title="Mover stepper",
                default_params=(200, 400),
            ),
            BlockSpec(
                category="movimiento",
                kind_id=BlockKind.SET_SPEED.value,
                title="Fijar velocidad %",
                default_params=(30,),
            ),
        ),
    ),
    (
        "control",
        "Control",
        "cat-control",
        "cat-control-border",
        (
            BlockSpec(
                category="control",
                kind_id=BlockKind.WAIT.value,
                title="Esperar (ms)",
                default_params=(500,),
            ),
            BlockSpec(
                category="control",
                kind_id=BlockKind.REPEAT.value,
                title="Repetir veces",
                default_params=(3,),
                is_c_loop=True,
            ),
            BlockSpec(
                category="control",
                kind_id=BlockKind.IF.value,
                title="Si ... entonces",
                default_params=(None,),
                is_c_loop=True,
            ),
            BlockSpec(
                category="control",
                kind_id=BlockKind.IF_ELSE.value,
                title="Si ... sino",
                default_params=(None,),
                is_e_branch=True,
            ),
            BlockSpec(
                category="control",
                kind_id=BlockKind.WHILE.value,
                title="Mientras ... hacer",
                default_params=(None,),
                is_c_loop=True,
            ),
            BlockSpec(
                category="control",
                kind_id=BlockKind.FOREVER.value,
                title="Por siempre",
                default_params=(),
                is_c_loop=True,
            ),
        ),
    ),
    (
        "io",
        "E/S",
        "cat-io",
        "cat-io-border",
        (
            BlockSpec(
                category="io",
                kind_id=BlockKind.GRIPPER.value,
                title="Gripper ON/OFF",
                default_params=(1,),
            ),
            BlockSpec(
                category="io",
                kind_id=BlockKind.OUTPUT.value,
                title="Salida OUT1/OUT2",
                default_params=(1, 1),
            ),
            BlockSpec(
                category="io",
                kind_id=BlockKind.WAIT_INPUT.value,
                title="Esperar entrada",
                default_params=(1, 1, 5000),
            ),
        ),
    ),
    (
        "led",
        "LED",
        "cat-led",
        "cat-led-border",
        (
            BlockSpec(
                category="led",
                kind_id=BlockKind.LED.value,
                title="Color aro RGB",
                default_params=(2, 255, 192, 0),
            ),
        ),
    ),
    (
        "variables",
        "Variab.",
        "cat-variables",
        "cat-variables-border",
        (
            BlockSpec(
                category="variables",
                kind_id=BlockKind.SET_VAR.value,
                title="Fijar variable a",
                default_params=("contador", 0),
            ),
            BlockSpec(
                category="variables",
                kind_id=BlockKind.CHANGE_VAR.value,
                title="sumar a variable",
                default_params=("contador", 1),
            ),
        ),
    ),
    (
        "operadores",
        "Operad.",
        "cat-operators",
        "cat-operators-border",
        (),
    ),
)

_IO_EXPR_SPECS: tuple[ExprSpec, ...] = (
    ExprSpec(category="io", title="<entrada IN1 en ALTO>", expr=expr_input_high(1)),
)

_OPERATOR_EXPR_SPECS: tuple[ExprSpec, ...] = (
    ExprSpec(category="operadores", title="( a  +  b )", expr=expr_math("+", 0, 1)),
    ExprSpec(category="operadores", title="( aleatorio 1 .. 10 )", expr=expr_random(1, 10)),
    ExprSpec(category="operadores", title="( posición J1 )", expr=expr_robot_pos("J1")),
    ExprSpec(category="operadores", title="< a  =  b >", expr=expr_compare("=", 0, 0)),
    ExprSpec(
        category="operadores",
        title="< c1  Y  c2 >",
        expr=expr_logic("and", None, None),
    ),
    ExprSpec(
        category="operadores",
        title="< NO  c >",
        expr=expr_logic("not", None),
    ),
)

_KIND_TO_CATEGORY: dict[str, tuple[str, str]] = {
    spec.kind_id: (fill_key, border_key)
    for _cid, _title, fill_key, border_key, specs in BLOCK_CATEGORIES
    for spec in specs
}

_CAT_COLOR_KEYS: dict[str, tuple[str, str]] = {
    cid: (fill_key, border_key)
    for cid, _title, fill_key, border_key, _specs in BLOCK_CATEGORIES
}


def _block_colors(kind_id: str, theme: str) -> tuple[QColor, QColor]:
    palette = BLOCK_COLORS[theme]
    fill_key, border_key = _KIND_TO_CATEGORY.get(kind_id, ("cat-motion", "cat-motion-border"))
    return QColor(palette[fill_key]), QColor(palette[border_key])


def _expr_colors(expr: Expr, theme: str) -> tuple[QColor, QColor]:
    palette = BLOCK_COLORS[theme]
    if expr.kind is ExprKind.VAR:
        cid = "variables"
    elif expr.kind is ExprKind.INPUT_HIGH:
        cid = "io"
    else:
        cid = "operadores"
    fk, bk = _CAT_COLOR_KEYS[cid]
    return QColor(palette[fk]), QColor(palette[bk])


# --------------------------------------------------------------------------- árbol inmutable del lienzo
def tree_loop_depth(blocks: tuple[Block, ...]) -> int:
    """Profundidad máxima de bucles `REPEAT` dentro de una sub-pila."""
    max_depth = 0
    for block in blocks:
        if block.kind is BlockKind.REPEAT:
            max_depth = max(max_depth, 1 + tree_loop_depth(block.children))
        elif block.kind in CONTAINER_BLOCK_KINDS:
            max_depth = max(
                max_depth,
                tree_loop_depth(block.children),
                tree_loop_depth(block.else_children),
            )
    return max_depth


def _mutate_level(
    blocks: tuple[Block, ...],
    parent_path: tuple,
    fn: Callable[[list[Block]], list[Block]],
) -> tuple[Block, ...]:
    if not parent_path:
        return tuple(fn(list(blocks)))
    idx = int(parent_path[0])
    target = blocks[idx]
    updated = list(blocks)
    if len(parent_path) >= 2 and parent_path[1] == "else":
        new_else = _mutate_level(target.else_children, parent_path[2:], fn)
        updated[idx] = replace(target, else_children=new_else)
    else:
        new_children = _mutate_level(target.children, parent_path[1:], fn)
        updated[idx] = replace(target, children=new_children)
    return tuple(updated)


def detach_subchain(
    workspace: BlockWorkspace,
    stack_id: str,
    block_path: tuple,
) -> tuple[BlockWorkspace, tuple[Block, ...], bool]:
    """Desengancha ``block_path`` y todo lo que cuelga debajo."""
    stacks = list(workspace.stacks)
    for s_idx, stack in enumerate(stacks):
        if stack.stack_id != stack_id:
            continue
        if not block_path:
            stacks.pop(s_idx)
            return replace(workspace, stacks=tuple(stacks)), stack.blocks, stack.is_start

        parent_path = block_path[:-1]
        cut_index = int(block_path[-1])
        extracted: list[Block] = []

        def _cut(items: list[Block]) -> list[Block]:
            extracted.extend(items[cut_index:])
            return items[:cut_index]

        new_blocks = _mutate_level(stack.blocks, parent_path, _cut)
        if not new_blocks and not stack.is_start:
            stacks.pop(s_idx)
        else:
            stacks[s_idx] = replace(stack, blocks=new_blocks)
        return replace(workspace, stacks=tuple(stacks)), tuple(extracted), False
    return workspace, (), False


def insert_subchain(
    workspace: BlockWorkspace,
    target_stack_id: str,
    target_parent_path: tuple,
    insert_index: int,
    blocks_to_insert: tuple[Block, ...],
) -> BlockWorkspace:
    """Inserta ``blocks_to_insert`` dentro de ``target_stack_id``."""
    if not blocks_to_insert:
        return workspace
    if len(target_parent_path) > 16:
        return workspace

    stacks = list(workspace.stacks)
    for s_idx, stack in enumerate(stacks):
        if stack.stack_id != target_stack_id:
            continue

        def _splice(items: list[Block]) -> list[Block]:
            pos = max(0, min(insert_index, len(items)))
            return items[:pos] + list(blocks_to_insert) + items[pos:]

        new_blocks = _mutate_level(stack.blocks, target_parent_path, _splice)
        stacks[s_idx] = replace(stack, blocks=new_blocks)
        return replace(workspace, stacks=tuple(stacks))
    return workspace


def update_block_at(
    workspace: BlockWorkspace,
    stack_id: str,
    block_path: tuple,
    updated_block: Block,
) -> BlockWorkspace:
    """Reemplaza un bloque concreto tras editar un campo inline o soltar una expresión."""
    if not block_path:
        return workspace
    parent_path = block_path[:-1]
    target_idx = int(block_path[-1])
    stacks = list(workspace.stacks)
    for s_idx, stack in enumerate(stacks):
        if stack.stack_id != stack_id:
            continue

        def _replace(items: list[Block]) -> list[Block]:
            if 0 <= target_idx < len(items):
                items[target_idx] = updated_block
            return items

        stacks[s_idx] = replace(stack, blocks=_mutate_level(stack.blocks, parent_path, _replace))
        return replace(workspace, stacks=tuple(stacks))
    return workspace


def delete_subchain(
    workspace: BlockWorkspace,
    stack_id: str,
    block_path: tuple,
) -> BlockWorkspace:
    """Elimina un bloque y su sub-pila inferior (protege el sombrero «Iniciar ejecución»)."""
    new_ws, _removed, _is_start = detach_subchain(workspace, stack_id, block_path)
    if new_ws.start_stack() is None:
        start = workspace.start_stack() or default_workspace().start_stack()
        assert start is not None
        new_ws = replace(new_ws, stacks=(replace(start, blocks=()),) + new_ws.stacks)
    return new_ws


# --------------------------------------------------------------------------- geometría de piezas QPainterPath
def _add_bottom_notch(path: QPainterPath, right_x: float, bottom_y: float) -> None:
    del right_x
    path.lineTo(NOTCH_X + NOTCH_W + 2.0, bottom_y)
    path.lineTo(NOTCH_X + NOTCH_W - 1.0, bottom_y + NOTCH_H)
    path.lineTo(NOTCH_X + 1.0, bottom_y + NOTCH_H)
    path.lineTo(NOTCH_X - 2.0, bottom_y)
    path.lineTo(CORNER_R, bottom_y)


def _add_top_notch(path: QPainterPath, width: float) -> None:
    path.moveTo(CORNER_R, 0.0)
    path.lineTo(NOTCH_X - 2.0, 0.0)
    path.lineTo(NOTCH_X + 1.0, NOTCH_H)
    path.lineTo(NOTCH_X + NOTCH_W - 1.0, NOTCH_H)
    path.lineTo(NOTCH_X + NOTCH_W + 2.0, 0.0)
    path.lineTo(width - CORNER_R, 0.0)


def build_hat_path(width: float, height: float = HAT_HEADER_H) -> QPainterPath:
    """Silueta tipo sombrero Scratch («Iniciar ejecución»)."""
    path = QPainterPath()
    path.moveTo(0.0, HAT_TOP_H)
    path.cubicTo(20.0, -HAT_TOP_H * 0.6, 85.0, -HAT_TOP_H * 0.6, 112.0, HAT_TOP_H)
    path.lineTo(width - CORNER_R, HAT_TOP_H)
    path.quadTo(width, HAT_TOP_H, width, HAT_TOP_H + CORNER_R)
    path.lineTo(width, height - CORNER_R)
    path.quadTo(width, height, width - CORNER_R, height)
    _add_bottom_notch(path, width, height)
    path.quadTo(0.0, height, 0.0, height - CORNER_R)
    path.closeSubpath()
    return path


def build_command_path(width: float, height: float = ROW_H) -> QPainterPath:
    """Silueta estándar de bloque apilable con muesca superior y pestaña inferior."""
    path = QPainterPath()
    _add_top_notch(path, width)
    path.quadTo(width, 0.0, width, CORNER_R)
    path.lineTo(width, height - CORNER_R)
    path.quadTo(width, height, width - CORNER_R, height)
    _add_bottom_notch(path, width, height)
    path.quadTo(0.0, height, 0.0, height - CORNER_R)
    path.lineTo(0.0, CORNER_R)
    path.quadTo(0.0, 0.0, CORNER_R, 0.0)
    path.closeSubpath()
    return path


def _trace_mouth_opening(
    path: QPainterPath,
    *,
    width: float,
    inner_top: float,
    inner_bottom: float,
) -> None:
    inner_notch_x = C_SPINE_W + NOTCH_X
    path.lineTo(width, inner_top - CORNER_R)
    path.quadTo(width, inner_top, width - CORNER_R, inner_top)
    path.lineTo(inner_notch_x + NOTCH_W + 2.0, inner_top)
    path.lineTo(inner_notch_x + NOTCH_W - 1.0, inner_top + NOTCH_H)
    path.lineTo(inner_notch_x + 1.0, inner_top + NOTCH_H)
    path.lineTo(inner_notch_x - 2.0, inner_top)
    path.lineTo(C_SPINE_W + CORNER_R, inner_top)
    path.quadTo(C_SPINE_W, inner_top, C_SPINE_W, inner_top + CORNER_R)
    path.lineTo(C_SPINE_W, inner_bottom - CORNER_R)
    path.quadTo(C_SPINE_W, inner_bottom, C_SPINE_W + CORNER_R, inner_bottom)


def build_c_loop_path(width: float, mouth_height: float) -> QPainterPath:
    """Silueta en «C» para bloques ``Repetir``, ``Si``, ``Mientras`` y ``Por siempre``."""
    inner_top = ROW_H
    inner_bottom = ROW_H + max(C_EMPTY_MOUTH_H, mouth_height)
    total_h = inner_bottom + C_ARM_H

    path = QPainterPath()
    _add_top_notch(path, width)
    path.quadTo(width, 0.0, width, CORNER_R)
    _trace_mouth_opening(path, width=width, inner_top=inner_top, inner_bottom=inner_bottom)

    arm_w = max(width * 0.68, 136.0)
    path.lineTo(arm_w - CORNER_R, inner_bottom)
    path.quadTo(arm_w, inner_bottom, arm_w, inner_bottom + CORNER_R)
    path.lineTo(arm_w, total_h - CORNER_R)
    path.quadTo(arm_w, total_h, arm_w - CORNER_R, total_h)
    _add_bottom_notch(path, arm_w, total_h)
    path.quadTo(0.0, total_h, 0.0, total_h - CORNER_R)
    path.lineTo(0.0, CORNER_R)
    path.quadTo(0.0, 0.0, CORNER_R, 0.0)
    path.closeSubpath()
    return path


def build_e_if_else_path(width: float, then_height: float, else_height: float) -> QPainterPath:
    """Silueta en «E» para ``Si <cond> entonces ... sino ...`` con dos bocas autoajustables."""
    then_h = max(C_EMPTY_MOUTH_H, then_height)
    else_h = max(C_EMPTY_MOUTH_H, else_height)
    m1_top = ROW_H
    m1_bot = m1_top + then_h
    m2_top = m1_bot + E_MID_H
    m2_bot = m2_top + else_h
    total_h = m2_bot + C_ARM_H
    mid_w = max(width * 0.68, 146.0)

    path = QPainterPath()
    _add_top_notch(path, width)
    path.quadTo(width, 0.0, width, CORNER_R)
    _trace_mouth_opening(path, width=width, inner_top=m1_top, inner_bottom=m1_bot)

    path.lineTo(mid_w - CORNER_R, m1_bot)
    path.quadTo(mid_w, m1_bot, mid_w, m1_bot + CORNER_R)
    _trace_mouth_opening(path, width=mid_w, inner_top=m2_top, inner_bottom=m2_bot)

    arm_w = max(width * 0.68, 136.0)
    path.lineTo(arm_w - CORNER_R, m2_bot)
    path.quadTo(arm_w, m2_bot, arm_w, m2_bot + CORNER_R)
    path.lineTo(arm_w, total_h - CORNER_R)
    path.quadTo(arm_w, total_h, arm_w - CORNER_R, total_h)
    _add_bottom_notch(path, arm_w, total_h)
    path.quadTo(0.0, total_h, 0.0, total_h - CORNER_R)
    path.lineTo(0.0, CORNER_R)
    path.quadTo(0.0, 0.0, CORNER_R, 0.0)
    path.closeSubpath()
    return path


def _measure_block_height(block: Block) -> float:
    if block.kind is BlockKind.IF_ELSE:
        then_h = sum(_measure_block_height(child) for child in block.children)
        else_h = sum(_measure_block_height(child) for child in block.else_children)
        return ROW_H + max(C_EMPTY_MOUTH_H, then_h) + E_MID_H + max(C_EMPTY_MOUTH_H, else_h) + C_ARM_H
    if block.kind in CONTAINER_BLOCK_KINDS:
        body_h = sum(_measure_block_height(child) for child in block.children)
        return ROW_H + max(C_EMPTY_MOUTH_H, body_h) + C_ARM_H
    return ROW_H


# --------------------------------------------------------------------------- controles inline y ranuras de expresión
@dataclass(frozen=True)
class _SnapTarget:
    scene_x: float
    scene_y: float
    stack_id: str
    parent_path: tuple
    insert_index: int
    depth: int
    width: float


def _style_inline_pill(widget: QWidget, theme: str, *, compact: bool = False) -> None:
    colors = BLOCK_COLORS[theme]
    if isinstance(widget, QComboBox):
        f = QFont(widget.font())
        f.setPixelSize(12)
        f.setBold(True)
        widget.setFont(f)
        min_w = 24 if compact else 44
        pad_r = 16 if compact else 20
        pad_l = 6 if compact else 8
        drop_w = 14 if compact else 18
        popup_min = 68 if compact else 148
        widget.setStyleSheet(
            f"QComboBox {{ background-color: {colors['pill-bg']}; color: {colors['pill-text']}; "
            f"border: none; border-radius: 10px; padding: 1px {pad_r}px 1px {pad_l}px; "
            f"font-size: 12px; font-weight: 600; min-height: 22px; min-width: {min_w}px; }} "
            "QComboBox::drop-down { subcontrol-origin: padding; subcontrol-position: center right; "
            f"width: {drop_w}px; border: none; }} "
            f"QComboBox QAbstractItemView {{ background-color: {colors['pill-bg']}; "
            f"color: {colors['pill-text']}; border: 1px solid {colors['grid-major']}; "
            f"padding: 2px; min-width: {popup_min}px; max-height: 220px; outline: 0; }} "
            "QComboBox QAbstractItemView::item { padding: 4px 8px; min-height: 22px; } "
            f"QComboBox QScrollBar:vertical {{ width: 10px; margin: 2px; border: none; background: transparent; }} "
            f"QComboBox QScrollBar::handle:vertical {{ background: {colors['grid-major']}; "
            "border-radius: 4px; min-height: 20px; } "
            "QComboBox QScrollBar::add-line:vertical, QComboBox QScrollBar::sub-line:vertical "
            "{ height: 0px; width: 0px; border: none; }"
        )
        widget.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToContents)
        widget.view().setMaximumHeight(220)
        widget.view().setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        widget.setMaxVisibleItems(8)
    else:
        f = QFont(widget.font())
        f.setPixelSize(12)
        f.setBold(True)
        widget.setFont(f)
        widget.setStyleSheet(
            f"QLineEdit#BlockIntPill {{ background-color: {colors['pill-bg']}; "
            f"color: {colors['pill-text']}; border: none; border-radius: 10px; "
            "padding: 0px 6px; margin: 0px; min-height: 24px; "
            "font-size: 12px; font-weight: 600; }"
        )


class _IntPillEdit(QLineEdit):
    """Campo numérico tipo pastilla (soporta enteros o decimales sin colapso en Qt)."""

    value_changed = Signal(object)

    def __init__(
        self,
        minimum: float,
        maximum: float,
        value: float,
        theme: str,
        *,
        allow_float: bool = False,
        disallow_zero: bool = False,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._minimum = minimum
        self._maximum = maximum
        self._allow_float = allow_float
        self._disallow_zero = disallow_zero
        self._last_valid = float(value) if allow_float else int(round(value))
        self.setObjectName("BlockIntPill")
        if allow_float:
            val = QDoubleValidator(float(minimum), float(maximum), 3, self)
            val.setNotation(QDoubleValidator.Notation.StandardNotation)
            self.setValidator(val)
        else:
            self.setValidator(QIntValidator(int(minimum), int(maximum), self))
        self.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.setFixedHeight(24)
        self.setText(self._format_num(self._last_valid))
        _style_inline_pill(self, theme)
        self._sync_width()
        self.textChanged.connect(self._on_text_changed)
        self.editingFinished.connect(self._on_editing_finished)

    def _format_num(self, val: float | int) -> str:
        if not self._allow_float or float(val).is_integer():
            return str(int(round(float(val))))
        return f"{float(val):g}"

    def value(self) -> float | int:
        return self._last_valid

    def setValue(self, value: float | int) -> None:  # noqa: N802
        clamped = max(float(self._minimum), min(float(self._maximum), float(value)))
        if self._disallow_zero and abs(clamped) < 1e-12:
            clamped = 1.0
        self._last_valid = clamped if self._allow_float else int(round(clamped))
        self.blockSignals(True)
        self.setText(self._format_num(self._last_valid))
        self.blockSignals(False)
        self._sync_width()

    def _sync_width(self) -> None:
        chars = max(2, len(self.text()))
        self.setFixedWidth(max(44, min(92, chars * 9 + 20)))

    def _on_text_changed(self, text: str) -> None:
        self._sync_width()
        stripped = text.strip().replace(",", ".")
        if stripped in ("", "-", "+", ".", "-.", "+."):
            return
        try:
            parsed = float(stripped) if self._allow_float else int(stripped)
        except ValueError:
            return
        if not float(self._minimum) <= float(parsed) <= float(self._maximum):
            return
        if self._disallow_zero and abs(float(parsed)) < 1e-12:
            return
        if parsed != self._last_valid:
            self._last_valid = parsed
            self.value_changed.emit(parsed)

    def _on_editing_finished(self) -> None:
        stripped = self.text().strip().replace(",", ".")
        try:
            parsed = float(stripped) if self._allow_float else int(stripped)
        except ValueError:
            parsed = self._last_valid
        clamped = max(float(self._minimum), min(float(self._maximum), float(parsed)))
        if self._disallow_zero and abs(clamped) < 1e-12:
            clamped = 1.0
        final_val: float | int = clamped if self._allow_float else int(round(clamped))
        if final_val != self._last_valid:
            self._last_valid = final_val
            self.value_changed.emit(final_val)
        self.setValue(final_val)


class _InlineCombo(QComboBox):
    """Combo *inline* que eleva su bloque en el orden Z, centra operadores y permite arrastrar."""

    def __init__(
        self,
        on_popup_state,
        *,
        centered: bool = False,
        popup_min_width: int = 148,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._on_popup_state = on_popup_state
        self._centered = centered
        self._popup_min_width = popup_min_width
        self._drag_callback: Callable[[], None] | None = None
        self._drag_press_pos: QPoint | None = None
        if centered:
            self.currentTextChanged.connect(lambda _t: self.updateGeometry())

    def set_drag_callback(self, callback: Callable[[], None] | None) -> None:
        self._drag_callback = callback

    def center_items(self) -> None:
        for i in range(self.count()):
            self.setItemData(i, int(Qt.AlignmentFlag.AlignCenter), Qt.ItemDataRole.TextAlignmentRole)

    def sizeHint(self) -> QSize:  # noqa: N802
        if self._centered:
            fm = self.fontMetrics()
            text_w = fm.horizontalAdvance(self.currentText() or "+")
            return QSize(max(38, text_w + 28), 24)
        base = super().sizeHint()
        fm = self.fontMetrics()
        cur_w = fm.horizontalAdvance(self.currentText()) + 30
        return QSize(max(52, min(base.width(), max(cur_w, base.width()))), max(24, base.height()))

    def minimumSizeHint(self) -> QSize:  # noqa: N802
        return self.sizeHint()

    def paintEvent(self, event) -> None:  # noqa: N802
        if not self._centered:
            super().paintEvent(event)
            return
        painter = QStylePainter(self)
        opt = QStyleOptionComboBox()
        self.initStyleOption(opt)
        text = opt.currentText
        opt.currentText = ""
        painter.drawComplexControl(QStyle.ComplexControl.CC_ComboBox, opt)
        text_rect = opt.rect.adjusted(4, 0, -14, 0)
        painter.drawItemText(
            text_rect,
            int(Qt.AlignmentFlag.AlignCenter),
            self.palette(),
            self.isEnabled(),
            text,
        )

    def mousePressEvent(self, event) -> None:  # noqa: N802
        if self._drag_callback is not None and event.button() == Qt.MouseButton.LeftButton:
            self._drag_press_pos = event.position().toPoint()
            event.accept()
            return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event) -> None:  # noqa: N802
        if self._drag_callback is not None and self._drag_press_pos is not None:
            if (event.position().toPoint() - self._drag_press_pos).manhattanLength() >= 8:
                cb = self._drag_callback
                self._drag_press_pos = None
                cb()
                return
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event) -> None:  # noqa: N802
        if (
            self._drag_callback is not None
            and self._drag_press_pos is not None
            and event.button() == Qt.MouseButton.LeftButton
        ):
            self._drag_press_pos = None
            self.showPopup()
            event.accept()
            return
        super().mouseReleaseEvent(event)

    def showPopup(self) -> None:  # noqa: N802
        self._on_popup_state(True)
        self.view().setMinimumWidth(self._popup_min_width)
        super().showPopup()

    def hidePopup(self) -> None:  # noqa: N802
        super().hidePopup()
        self._on_popup_state(False)


MIME_EXPR_FROM_SLOT = "application/x-reddobotics-expr-slot"


def _encode_expr_mime(spec: ExprSpec, *, from_slot: bool = False) -> QMimeData:
    mime = QMimeData()
    payload = {"category": spec.category, "title": spec.title, "expr": expr_to_dict(spec.expr)}
    mime.setData(MIME_EXPR_SPEC, json.dumps(payload).encode("utf-8"))
    if from_slot:
        mime.setData(MIME_EXPR_FROM_SLOT, b"1")
    return mime


def _decode_expr_mime(mime: QMimeData) -> Expr | None:
    if not mime.hasFormat(MIME_EXPR_SPEC):
        return None
    try:
        data = json.loads(bytes(mime.data(MIME_EXPR_SPEC)).decode("utf-8"))
        expr = expr_from_dict(data.get("expr"))
        return expr if isinstance(expr, Expr) else None
    except Exception:  # noqa: BLE001
        return None


class _ExprSlotWidget(QFrame):
    """Hueco interactivo ovalado (número/expresión) o hexagonal (condición booleana).

    Permite editar valores literales directamente o **soltar dentro** variables, sensores y
    operadores arrastrados desde la paleta (o insertarlos con clic derecho).
    """

    def __init__(
        self,
        *,
        value,
        expect_boolean: bool,
        theme: str,
        variables: tuple[str, ...],
        on_popup_state,
        on_inplace_change,
        on_structure_change,
        minimum: float = -500_000.0,
        maximum: float = 500_000.0,
        allow_float: bool = True,
        disallow_zero: bool = False,
        default_literal: float | int = 0,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._value = value
        self._expect_boolean = expect_boolean
        self._theme = theme
        self._variables = variables
        self._on_popup_state = on_popup_state
        self._on_inplace_change = on_inplace_change
        self._on_structure_change = on_structure_change
        self._minimum = minimum
        self._maximum = maximum
        self._allow_float = allow_float
        self._disallow_zero = disallow_zero
        self._default_literal = default_literal
        self._drop_hover = False
        self._drag_press_pos: QPoint | None = None
        self._dropped_on_self = False
        self.setAcceptDrops(True)
        self.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed)
        self._build_ui()
        self.adjustSize()

    def _build_ui(self) -> None:
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)
        layout.setSizeConstraint(QLayout.SizeConstraint.SetFixedSize)

        val = self._value
        if self._expect_boolean and not isinstance(val, Expr):
            # Hueco booleano vacío (estilo hexagonal/oscuro) listo para soltar una condición.
            self.setStyleSheet(
                "_ExprSlotWidget { background-color: rgba(0, 0, 0, 0.22); "
                "border: 1.5px dashed rgba(255, 255, 255, 0.50); border-radius: 8px; "
                "padding: 2px 10px; }"
            )
            lbl = QLabel("condición")
            f = QFont(lbl.font())
            f.setPixelSize(11)
            f.setBold(True)
            lbl.setFont(f)
            lbl.setStyleSheet("background: transparent; color: rgba(255, 255, 255, 0.78);")
            lbl.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents, True)
            layout.addWidget(lbl)
            self.setFixedHeight(24)
            self.setMinimumWidth(82)
            self.setToolTip("Arrastra aquí una condición (E/S o Comparación) o haz clic derecho")
            return

        if not isinstance(val, Expr):
            # Hueco numérico con campo directo editable.
            pill = _IntPillEdit(
                self._minimum,
                self._maximum,
                float(val),
                self._theme,
                allow_float=self._allow_float,
                disallow_zero=self._disallow_zero,
            )
            pill.value_changed.connect(self._on_inplace_change)
            layout.addWidget(pill)
            self.setStyleSheet("QFrame { background: transparent; border: none; }")
            return

        # Ficha anidada arrastrable (variable, operador, sensor o condición).
        self.setCursor(Qt.CursorShape.OpenHandCursor)
        self.setToolTip("Arrastra fuera para quitarla o muévela a otro hueco")
        fill, border = _expr_colors(val, self._theme)
        text_color = BLOCK_COLORS[self._theme]["block-text"]
        radius = 8 if val.is_boolean() else 12
        self.setStyleSheet(
            f"_ExprSlotWidget {{ background-color: {fill.name()}; "
            f"border: 1.4px solid {border.name()}; border-radius: {radius}px; "
            "padding: 1px 8px; }"
        )

        def _lbl(text: str) -> QLabel:
            lbl = QLabel(text)
            f = QFont(lbl.font())
            f.setPixelSize(11)
            f.setBold(True)
            lbl.setFont(f)
            lbl.setStyleSheet(f"background: transparent; color: {text_color};")
            lbl.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents, True)
            return lbl

        def _make_combo(*, compact: bool = False, centered: bool = False) -> _InlineCombo:
            cb = _InlineCombo(
                self._on_popup_state,
                centered=centered,
                popup_min_width=68 if compact else 148,
            )
            cb.set_drag_callback(self._start_expr_drag)
            _style_inline_pill(cb, self._theme, compact=compact)
            return cb

        def _child_num(child_val, on_inplace, on_struct) -> "_ExprSlotWidget":
            return _ExprSlotWidget(
                value=child_val,
                expect_boolean=False,
                theme=self._theme,
                variables=self._variables,
                on_popup_state=self._on_popup_state,
                on_inplace_change=on_inplace,
                on_structure_change=on_struct,
                allow_float=True,
                default_literal=0,
            )

        def _child_bool(child_val, on_inplace, on_struct) -> "_ExprSlotWidget":
            return _ExprSlotWidget(
                value=child_val,
                expect_boolean=True,
                theme=self._theme,
                variables=self._variables,
                on_popup_state=self._on_popup_state,
                on_inplace_change=on_inplace,
                on_structure_change=on_struct,
                default_literal=0,
            )

        if val.kind is ExprKind.VAR:
            layout.addWidget(_lbl(val.name))

        elif val.kind is ExprKind.ROBOT_POS:
            cb = _make_combo()
            for ax in ROBOT_POS_AXES:
                unit = "mm" if ax in ("X", "Y", "Z") else "°"
                cb.addItem(f"pos {ax} ({unit})", ax)
            cb.setCurrentIndex(max(0, cb.findData(val.axis)))
            cb.currentIndexChanged.connect(
                lambda idx, c=cb: self._update_inplace(replace(val, axis=str(c.itemData(idx))))
            )
            layout.addWidget(cb)

        elif val.kind is ExprKind.INPUT_HIGH:
            cb = _make_combo()
            for iid in (1, 2, 3):
                cb.addItem(f"{INPUT_CHANNELS[iid]} == ALTO", iid)
            cb.setCurrentIndex(max(0, cb.findData(int(val.channel))))
            cb.currentIndexChanged.connect(
                lambda idx, c=cb: self._update_inplace(replace(val, channel=int(c.itemData(idx))))
            )
            layout.addWidget(cb)

        elif val.kind is ExprKind.MATH:
            op_cb = _make_combo(compact=True, centered=True)
            for op in MATH_OPS:
                op_cb.addItem(op, op)
            op_cb.center_items()
            op_cb.setCurrentIndex(max(0, op_cb.findData(val.op)))
            op_cb.currentIndexChanged.connect(
                lambda idx, c=op_cb: self._update_inplace(replace(self._value, op=str(c.itemData(idx))))
            )
            layout.addWidget(
                _child_num(
                    val.left,
                    lambda nv: self._update_inplace(replace(self._value, left=nv)),
                    lambda nv: self._update_structure(replace(self._value, left=nv)),
                )
            )
            layout.addWidget(op_cb)
            layout.addWidget(
                _child_num(
                    val.right,
                    lambda nv: self._update_inplace(replace(self._value, right=nv)),
                    lambda nv: self._update_structure(replace(self._value, right=nv)),
                )
            )

        elif val.kind is ExprKind.RANDOM:
            layout.addWidget(_lbl("aleatorio"))
            layout.addWidget(
                _child_num(
                    val.left,
                    lambda nv: self._update_inplace(replace(self._value, left=nv)),
                    lambda nv: self._update_structure(replace(self._value, left=nv)),
                )
            )
            layout.addWidget(_lbl(".."))
            layout.addWidget(
                _child_num(
                    val.right,
                    lambda nv: self._update_inplace(replace(self._value, right=nv)),
                    lambda nv: self._update_structure(replace(self._value, right=nv)),
                )
            )

        elif val.kind is ExprKind.COMPARE:
            op_cb = _make_combo(compact=True, centered=True)
            for op in COMPARE_OPS:
                op_cb.addItem(op, op)
            op_cb.center_items()
            op_cb.setCurrentIndex(max(0, op_cb.findData(val.op)))
            op_cb.currentIndexChanged.connect(
                lambda idx, c=op_cb: self._update_inplace(replace(self._value, op=str(c.itemData(idx))))
            )
            layout.addWidget(
                _child_num(
                    val.left,
                    lambda nv: self._update_inplace(replace(self._value, left=nv)),
                    lambda nv: self._update_structure(replace(self._value, left=nv)),
                )
            )
            layout.addWidget(op_cb)
            layout.addWidget(
                _child_num(
                    val.right,
                    lambda nv: self._update_inplace(replace(self._value, right=nv)),
                    lambda nv: self._update_structure(replace(self._value, right=nv)),
                )
            )

        elif val.kind is ExprKind.LOGIC:
            if val.op == "not":
                layout.addWidget(_lbl("NO"))
                layout.addWidget(
                    _child_bool(
                        val.left,
                        lambda nv: self._update_inplace(replace(self._value, left=nv)),
                        lambda nv: self._update_structure(replace(self._value, left=nv)),
                    )
                )
            else:
                op_cb = _make_combo(compact=True, centered=True)
                op_cb.addItem("Y", "and")
                op_cb.addItem("O", "or")
                op_cb.center_items()
                op_cb.setCurrentIndex(0 if val.op == "and" else 1)
                op_cb.currentIndexChanged.connect(
                    lambda idx, c=op_cb: self._update_inplace(replace(self._value, op=str(c.itemData(idx))))
                )
                layout.addWidget(
                    _child_bool(
                        val.left,
                        lambda nv: self._update_inplace(replace(self._value, left=nv)),
                        lambda nv: self._update_structure(replace(self._value, left=nv)),
                    )
                )
                layout.addWidget(op_cb)
                layout.addWidget(
                    _child_bool(
                        val.right,
                        lambda nv: self._update_inplace(replace(self._value, right=nv)),
                        lambda nv: self._update_structure(replace(self._value, right=nv)),
                    )
                )

    def _start_expr_drag(self) -> None:
        if not isinstance(self._value, Expr):
            return
        expr_val = self._value
        reset_val = None if self._expect_boolean else self._default_literal
        self._dropped_on_self = False
        drag = QDrag(self.window() or self)
        spec = ExprSpec(category="operadores", title=expr_label(expr_val), expr=expr_val)
        drag.setMimeData(_encode_expr_mime(spec, from_slot=True))
        pixmap = QPixmap(self.size())
        pixmap.fill(Qt.GlobalColor.transparent)
        self.render(pixmap)
        drag.setPixmap(pixmap)
        drag.setHotSpot(QPoint(min(30, pixmap.width() // 2), pixmap.height() // 2))
        drag.exec(Qt.DropAction.MoveAction | Qt.DropAction.CopyAction)
        if not self._dropped_on_self:
            QTimer.singleShot(0, lambda rv=reset_val: self._on_structure_change(rv))

    def mousePressEvent(self, event) -> None:  # noqa: N802
        if isinstance(self._value, Expr) and event.button() == Qt.MouseButton.LeftButton:
            self._drag_press_pos = event.position().toPoint()
            event.accept()
            return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event) -> None:  # noqa: N802
        if isinstance(self._value, Expr) and self._drag_press_pos is not None:
            if (event.position().toPoint() - self._drag_press_pos).manhattanLength() >= 8:
                self._drag_press_pos = None
                self._start_expr_drag()
                return
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event) -> None:  # noqa: N802
        self._drag_press_pos = None
        super().mouseReleaseEvent(event)

    def _update_inplace(self, new_expr) -> None:
        self._value = new_expr
        self._on_inplace_change(new_expr)

    def _update_structure(self, new_expr) -> None:
        self._value = new_expr
        self._on_structure_change(new_expr)

    def set_drop_hover(self, hovered: bool) -> None:
        flag = bool(hovered)
        if self._drop_hover != flag:
            self._drop_hover = flag
            self.update()

    def dragEnterEvent(self, event) -> None:  # noqa: N802
        expr = _decode_expr_mime(event.mimeData())
        if expr is not None and expr.is_boolean() == self._expect_boolean:
            self._drop_hover = True
            self.update()
            event.acceptProposedAction()
            return
        event.ignore()

    def dragLeaveEvent(self, event) -> None:  # noqa: N802
        self._drop_hover = False
        self.update()
        super().dragLeaveEvent(event)

    def dropEvent(self, event) -> None:  # noqa: N802
        self._drop_hover = False
        expr = _decode_expr_mime(event.mimeData())
        if expr is None or expr.is_boolean() != self._expect_boolean:
            event.ignore()
            return
        if event.source() is self:
            self._dropped_on_self = True
            event.acceptProposedAction()
            return
        event.acceptProposedAction()
        # Diferir la reconstrucción fuera de dropEvent para liberar el ciclo DnD limpio.
        QTimer.singleShot(0, lambda e=expr: self._on_structure_change(e))

    def paintEvent(self, event) -> None:  # noqa: N802
        super().paintEvent(event)
        if self._drop_hover:
            painter = QPainter(self)
            pen = QPen(QColor(BLOCK_COLORS[self._theme]["snap-highlight"]), 2.0)
            painter.setPen(pen)
            painter.drawRoundedRect(self.rect().adjusted(1, 1, -1, -1), 8, 8)

    def contextMenuEvent(self, event) -> None:  # noqa: N802
        menu = QMenu()
        if not self._expect_boolean:
            for name in self._variables:
                act = menu.addAction(f"Variable: {name}")
                act.triggered.connect(
                    lambda _c=False, n=name: self._on_structure_change(expr_var(n))
                )
            if self._variables:
                menu.addSeparator()
            for spec in _OPERATOR_EXPR_SPECS:
                if not spec.expr.is_boolean():
                    act = menu.addAction(spec.title)
                    act.triggered.connect(
                        lambda _c=False, e=spec.expr: self._on_structure_change(e)
                    )
            if isinstance(self._value, Expr):
                menu.addSeparator()
                act_reset = menu.addAction("Restaurar número")
                act_reset.triggered.connect(
                    lambda _c=False: self._on_structure_change(self._default_literal)
                )
        else:
            for spec in _IO_EXPR_SPECS + _OPERATOR_EXPR_SPECS:
                if spec.expr.is_boolean():
                    act = menu.addAction(spec.title)
                    act.triggered.connect(
                        lambda _c=False, e=spec.expr: self._on_structure_change(e)
                    )
        if not menu.isEmpty():
            menu.exec(event.globalPos())


class _RowProxy(QGraphicsProxyWidget):
    """Proxy que reajusta el contorno del bloque padre cuando cambia el layout interno."""

    def __init__(self, on_layout: Callable[[], None], parent: QGraphicsItem | None = None) -> None:
        super().__init__(parent)
        self._on_layout = on_layout

    def event(self, event) -> bool:  # noqa: N802
        res = super().event(event)
        if event.type() in (
            QEvent.Type.LayoutRequest,
            QEvent.Type.Polish,
            QEvent.Type.PolishRequest,
            QEvent.Type.Show,
        ):
            self._on_layout()
        return res


class _BlockPieceItem(QGraphicsPathItem):
    """Una pieza visual dibujada en la escena (sombrero, comando, C-bucle o E-ramificación)."""

    def __init__(
        self,
        scene_ref: "BlockCanvasScene",
        *,
        stack_id: str,
        block_path: tuple,
        is_start: bool,
        loose: bool,
        kind_id: str,
        block: Block | None,
        theme: str,
        waypoints: tuple[str, ...],
        variables: tuple[str, ...],
    ) -> None:
        super().__init__()
        self._scene_ref = scene_ref
        self.stack_id = stack_id
        self.block_path = block_path
        self.is_start = is_start
        self.kind_id = kind_id
        self.block = block
        self._theme = theme
        self._variables = variables
        self._base_z = 2.0
        self.is_active = False

        fill, border = _block_colors(kind_id, theme)
        self.setBrush(QBrush(fill))
        self.setPen(QPen(border, 1.3))
        if loose:
            self.setOpacity(0.74)
            self.setToolTip(
                "Bloque suelto: arrástralo bajo «Iniciar ejecución» para que se compile y ejecute"
            )

        self.setAcceptedMouseButtons(Qt.MouseButton.RightButton)
        self.setCursor(Qt.CursorShape.OpenHandCursor)

        row_widget = self._build_row_widget(theme, waypoints, variables)
        self._row_widget = row_widget
        self._proxy: QGraphicsProxyWidget | None = None
        self._then_mouth_h = 0.0
        self._width = 0.0

        proxy = _RowProxy(self._refresh_shape, self)
        proxy.setWidget(row_widget)
        proxy.setAcceptDrops(True)
        self._proxy = proxy
        self._refresh_shape()
        y_off = HAT_TOP_H + (HAT_HEADER_H - HAT_TOP_H - row_widget.sizeHint().height()) / 2.0
        if not (is_start and not block_path):
            y_off = (ROW_H - row_widget.sizeHint().height()) / 2.0 + 1.5
        proxy.setPos(10.0, y_off)
        proxy.geometryChanged.connect(self._refresh_shape)

    def _refresh_shape(self) -> None:
        """Recalcula el ancho real del bloque tras aplicar estilos para que nunca se recorte."""
        if not hasattr(self, "_row_widget") or not isValid(self) or not isValid(self._row_widget):
            return
        self._row_widget.ensurePolished()
        for child in self._row_widget.findChildren(QWidget):
            child.ensurePolished()
            if child.layout() is not None:
                child.layout().activate()
        if self._row_widget.layout() is not None:
            self._row_widget.layout().activate()
        self._row_widget.adjustSize()
        hint = self._row_widget.sizeHint()
        if self._proxy is not None and isValid(self._proxy):
            w_f = float(max(hint.width(), self._row_widget.width()))
            h_f = float(max(hint.height(), self._row_widget.height()))
            self._proxy.setMaximumSize(16777215.0, 16777215.0)
            self._proxy.setMinimumSize(w_f, h_f)
            self._proxy.resize(w_f, h_f)
        proxy_w = self._proxy.size().width() if self._proxy is not None and isValid(self._proxy) else 0.0
        content_w = max(
            hint.width(),
            self._row_widget.minimumSizeHint().width(),
            self._row_widget.width(),
            proxy_w,
        )
        new_width = max(MIN_BLOCK_W, float(content_w) + 28.0)
        if abs(new_width - self._width) < 0.5 and not self.path().isEmpty():
            return
        self._width = new_width

        block = self.block
        if block is not None and block.kind is BlockKind.IF_ELSE:
            then_h = sum(_measure_block_height(c) for c in block.children)
            else_h = sum(_measure_block_height(c) for c in block.else_children)
            self._then_mouth_h = max(C_EMPTY_MOUTH_H, then_h)
            self.setPath(build_e_if_else_path(self._width, then_h, else_h))
        elif block is not None and block.kind in CONTAINER_BLOCK_KINDS:
            body_h = sum(_measure_block_height(c) for c in block.children)
            mouth_h = max(C_EMPTY_MOUTH_H, body_h)
            self._then_mouth_h = mouth_h
            self.setPath(build_c_loop_path(self._width, mouth_h))
        elif self.is_start and not self.block_path:
            self._then_mouth_h = 0.0
            self.setPath(build_hat_path(self._width, HAT_HEADER_H))
        else:
            self._then_mouth_h = 0.0
            self.setPath(build_command_path(self._width, ROW_H))

    @property
    def block_width(self) -> float:
        return self._width

    def set_base_z(self, z: float) -> None:
        self._base_z = float(z)
        self.setZValue(self._base_z)

    def _on_popup_toggled(self, opened: bool) -> None:
        if isValid(self) and self.scene() is not None:
            self.setZValue(40.0 if opened else self._base_z)

    def _make_combo(self, theme: str) -> _InlineCombo:
        combo = _InlineCombo(self._on_popup_toggled)
        _style_inline_pill(combo, theme)
        return combo

    def _make_num_slot(
        self,
        param_name: str,
        value,
        *,
        minimum: float = -500_000.0,
        maximum: float = 500_000.0,
        allow_float: bool = True,
        disallow_zero: bool = False,
        default_literal: float | int = 0,
    ) -> _ExprSlotWidget:
        return _ExprSlotWidget(
            value=value,
            expect_boolean=False,
            theme=self._theme,
            variables=self._variables,
            on_popup_state=self._on_popup_toggled,
            on_inplace_change=lambda v, k=param_name: self._commit_params(**{k: v}),
            on_structure_change=lambda v, k=param_name: self._commit_params_rebuild(**{k: v}),
            minimum=minimum,
            maximum=maximum,
            allow_float=allow_float,
            disallow_zero=disallow_zero,
            default_literal=default_literal,
        )

    def _make_bool_slot(self, param_name: str, value) -> _ExprSlotWidget:
        return _ExprSlotWidget(
            value=value,
            expect_boolean=True,
            theme=self._theme,
            variables=self._variables,
            on_popup_state=self._on_popup_toggled,
            on_inplace_change=lambda v, k=param_name: self._commit_params(**{k: v}),
            on_structure_change=lambda v, k=param_name: self._commit_params_rebuild(**{k: v}),
        )

    def _build_row_widget(
        self, theme: str, waypoints: tuple[str, ...], variables: tuple[str, ...]
    ) -> QWidget:
        row = QWidget()
        row.setAttribute(Qt.WidgetAttribute.WA_TranslucentBackground)
        row.setSizePolicy(QSizePolicy.Policy.Minimum, QSizePolicy.Policy.Fixed)
        layout = QHBoxLayout(row)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(6)

        text_color = BLOCK_COLORS[theme]["block-text"]

        def _lbl(text: str) -> QLabel:
            lbl = QLabel(text)
            f = QFont(lbl.font())
            f.setPixelSize(12)
            f.setBold(True)
            lbl.setFont(f)
            lbl.setStyleSheet(f"background: transparent; color: {text_color};")
            lbl.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents, True)
            return lbl

        if self.is_start and not self.block_path:
            layout.addWidget(_lbl("Iniciar ejecución"))
            return row

        assert self.block is not None
        block = self.block
        kind = block.kind

        if kind is BlockKind.MOVE_TO_POINT:
            layout.addWidget(_lbl("Mover a"))
            combo = self._make_combo(theme)
            combo.setMinimumHeight(24)
            options = list(waypoints)
            current = str(block.params[0])
            if current and current not in options:
                options.insert(0, current)
            combo.addItems(options or [current])
            combo.setCurrentText(current)
            _style_inline_pill(combo, theme)
            combo.currentTextChanged.connect(lambda name: self._commit_params(point=name))
            layout.addWidget(combo)

        elif kind is BlockKind.MOVE_JOINT:
            layout.addWidget(_lbl("Mover eje"))
            j_combo = self._make_combo(theme)
            for idx in range(JOINT_COUNT):
                j_combo.addItem(f"J{idx + 1}", idx)
            j_combo.setCurrentIndex(max(0, j_combo.findData(int(block.params[0]))))
            j_combo.currentIndexChanged.connect(
                lambda i, c=j_combo: self._commit_params(joint=int(c.itemData(i)))
            )
            layout.addWidget(j_combo)
            layout.addWidget(_lbl("a"))
            layout.addWidget(
                self._make_num_slot(
                    "angle_deg",
                    block.params[1],
                    minimum=-180.0,
                    maximum=180.0,
                    allow_float=True,
                    default_literal=15.0,
                )
            )
            layout.addWidget(_lbl("°"))

        elif kind is BlockKind.MOVE_CARTESIAN:
            layout.addWidget(_lbl("Desplazar"))
            ax_combo = self._make_combo(theme)
            for ax in CARTESIAN_AXES:
                ax_combo.addItem(ax, ax)
            ax_combo.setCurrentIndex(max(0, ax_combo.findData(str(block.params[0]).upper())))
            ax_combo.currentIndexChanged.connect(
                lambda i, c=ax_combo: self._commit_params_rebuild(axis=str(c.itemData(i)))
            )
            fr_combo = self._make_combo(theme)
            fr_combo.addItem("Usuario", "user")
            fr_combo.addItem("Herram.", "tool")
            fr_combo.setCurrentIndex(0 if str(block.params[2]) == "user" else 1)
            fr_combo.currentIndexChanged.connect(
                lambda i, c=fr_combo: self._commit_params(frame=str(c.itemData(i)))
            )
            unit = "°" if str(block.params[0]).upper() in ("RX", "RY", "RZ") else "mm"
            layout.addWidget(ax_combo)
            layout.addWidget(
                self._make_num_slot(
                    "delta",
                    block.params[1],
                    minimum=-300.0,
                    maximum=300.0,
                    allow_float=True,
                    default_literal=10.0,
                )
            )
            layout.addWidget(_lbl(unit))
            layout.addWidget(fr_combo)

        elif kind is BlockKind.SET_SPEED:
            layout.addWidget(_lbl("Velocidad"))
            layout.addWidget(
                self._make_num_slot(
                    "speed_pct",
                    block.params[0],
                    minimum=1,
                    maximum=100,
                    allow_float=False,
                    default_literal=30,
                )
            )
            layout.addWidget(_lbl("%"))

        elif kind is BlockKind.WAIT:
            layout.addWidget(_lbl("Esperar"))
            layout.addWidget(
                self._make_num_slot(
                    "milliseconds",
                    block.params[0],
                    minimum=1,
                    maximum=MAX_WAIT_MS,
                    allow_float=False,
                    default_literal=500,
                )
            )
            layout.addWidget(_lbl("ms"))

        elif kind is BlockKind.REPEAT:
            layout.addWidget(_lbl("Repetir"))
            layout.addWidget(
                self._make_num_slot(
                    "count",
                    block.params[0],
                    minimum=1,
                    maximum=MAX_REPEAT,
                    allow_float=False,
                    default_literal=3,
                )
            )
            layout.addWidget(_lbl("veces"))

        elif kind in (BlockKind.IF, BlockKind.IF_ELSE):
            layout.addWidget(_lbl("Si"))
            layout.addWidget(self._make_bool_slot("condition", block.params[0]))
            layout.addWidget(_lbl("entonces"))

        elif kind is BlockKind.WHILE:
            layout.addWidget(_lbl("Mientras"))
            layout.addWidget(self._make_bool_slot("condition", block.params[0]))
            layout.addWidget(_lbl("hacer"))

        elif kind is BlockKind.FOREVER:
            layout.addWidget(_lbl("Por siempre"))

        elif kind is BlockKind.GRIPPER:
            layout.addWidget(_lbl("Gripper"))
            combo = self._make_combo(theme)
            combo.addItem("encender", 1)
            combo.addItem("apagar", 0)
            combo.setCurrentIndex(0 if int(block.params[0]) == 1 else 1)
            _style_inline_pill(combo, theme)
            combo.currentIndexChanged.connect(
                lambda idx, c=combo: self._commit_params(level=int(c.itemData(idx)))
            )
            layout.addWidget(combo)

        elif kind is BlockKind.OUTPUT:
            layout.addWidget(_lbl("Salida"))
            ch_combo = self._make_combo(theme)
            for oid in (1, 2):
                ch_combo.addItem(OUTPUT_CHANNELS[oid], oid)
            ch_combo.setCurrentIndex(max(0, ch_combo.findData(int(block.params[0]))))
            _style_inline_pill(ch_combo, theme)

            lvl_combo = self._make_combo(theme)
            lvl_combo.addItem("ON", 1)
            lvl_combo.addItem("OFF", 0)
            lvl_combo.setCurrentIndex(0 if int(block.params[1]) == 1 else 1)
            _style_inline_pill(lvl_combo, theme)

            ch_combo.currentIndexChanged.connect(
                lambda idx, c=ch_combo: self._commit_params(output_id=int(c.itemData(idx)))
            )
            lvl_combo.currentIndexChanged.connect(
                lambda idx, c=lvl_combo: self._commit_params(level=int(c.itemData(idx)))
            )
            layout.addWidget(ch_combo)
            layout.addWidget(lvl_combo)

        elif kind is BlockKind.WAIT_INPUT:
            layout.addWidget(_lbl("Esperar"))
            in_combo = self._make_combo(theme)
            for iid in (1, 2, 3):
                in_combo.addItem(INPUT_CHANNELS[iid], iid)
            in_combo.setCurrentIndex(max(0, in_combo.findData(int(block.params[0]))))
            _style_inline_pill(in_combo, theme)

            lvl_combo = self._make_combo(theme)
            lvl_combo.addItem("ALTO", 1)
            lvl_combo.addItem("BAJO", 0)
            lvl_combo.setCurrentIndex(0 if int(block.params[1]) == 1 else 1)
            _style_inline_pill(lvl_combo, theme)

            in_combo.currentIndexChanged.connect(
                lambda idx, c=in_combo: self._commit_params(input_id=int(c.itemData(idx)))
            )
            lvl_combo.currentIndexChanged.connect(
                lambda idx, c=lvl_combo: self._commit_params(level=int(c.itemData(idx)))
            )
            layout.addWidget(in_combo)
            layout.addWidget(lvl_combo)
            layout.addWidget(
                self._make_num_slot(
                    "timeout_ms",
                    block.params[2],
                    minimum=1,
                    maximum=MAX_WAIT_MS,
                    allow_float=False,
                    default_literal=5000,
                )
            )
            layout.addWidget(_lbl("ms"))

        elif kind is BlockKind.STEPPER:
            layout.addWidget(_lbl("Stepper"))
            layout.addWidget(
                self._make_num_slot(
                    "steps",
                    block.params[0],
                    minimum=-500_000,
                    maximum=500_000,
                    allow_float=False,
                    disallow_zero=True,
                    default_literal=200,
                )
            )
            layout.addWidget(_lbl("pasos a"))
            layout.addWidget(
                self._make_num_slot(
                    "speed_steps_s",
                    block.params[1],
                    minimum=1,
                    maximum=MAX_STEPPER_SPEED,
                    allow_float=False,
                    default_literal=400,
                )
            )
            layout.addWidget(_lbl("pasos/seg"))

        elif kind is BlockKind.LED:
            layout.addWidget(_lbl("LED"))
            ring_combo = self._make_combo(theme)
            for rid in (0, 1, 2):
                ring_combo.addItem(LED_RINGS[rid], rid)
            ring_combo.setCurrentIndex(max(0, ring_combo.findData(int(block.params[0]))))
            _style_inline_pill(ring_combo, theme)
            ring_combo.currentIndexChanged.connect(
                lambda idx, c=ring_combo: self._commit_params(ring=int(c.itemData(idx)))
            )
            _, r, g, b = (int(v) for v in block.params)
            swatch = QPushButton(f"{r},{g},{b}")
            swatch.setFixedHeight(24)
            self._apply_swatch_style(swatch, r, g, b)
            swatch.clicked.connect(lambda _checked=False, btn=swatch: self._pick_led_color(btn))
            layout.addWidget(ring_combo)
            layout.addWidget(swatch)

        elif kind in (BlockKind.SET_VAR, BlockKind.CHANGE_VAR):
            is_set = kind is BlockKind.SET_VAR
            self.setToolTip(
                "Asigna un nuevo valor exacto a la variable (ej. Fijar contador a contador + 1)"
                if is_set
                else "Suma la cantidad indicada al valor actual de la variable (ej. sumar a contador 1)"
            )
            layout.addWidget(_lbl("Fijar" if is_set else "sumar a"))
            v_combo = self._make_combo(theme)
            var_opts = list(variables)
            cur = str(block.params[0])
            if cur and cur not in var_opts:
                var_opts.insert(0, cur)
            v_combo.addItems(var_opts or [cur])
            v_combo.setCurrentText(cur)
            _style_inline_pill(v_combo, theme)
            v_combo.currentTextChanged.connect(lambda vn: self._commit_params(name=vn))
            layout.addWidget(v_combo)
            if is_set:
                layout.addWidget(_lbl("a"))
            key = "value" if is_set else "delta"
            layout.addWidget(
                self._make_num_slot(
                    key,
                    block.params[1],
                    allow_float=True,
                    default_literal=0 if is_set else 1,
                )
            )

        return row

    @staticmethod
    def _apply_swatch_style(swatch: QPushButton, r: int, g: int, b: int) -> None:
        lum = 0.299 * r + 0.587 * g + 0.114 * b
        fg = "#14161A" if lum > 150 else "#FFFFFF"
        swatch.setText(f"{r},{g},{b}")
        swatch.setStyleSheet(
            f"background-color: rgb({r},{g},{b}); color: {fg}; "
            "border: 1px solid rgba(255,255,255,0.65); border-radius: 10px; "
            "padding: 1px 8px; font-size: 11px; font-weight: 700;"
        )

    def _pick_led_color(self, swatch: QPushButton) -> None:
        if self.block is None:
            return
        _, r, g, b = (int(v) for v in self.block.params)
        chosen = QColorDialog.getColor(QColor(r, g, b), None, "Color del LED")
        if chosen.isValid():
            self._apply_swatch_style(swatch, chosen.red(), chosen.green(), chosen.blue())
            self._commit_params(red=chosen.red(), green=chosen.green(), blue=chosen.blue())

    def _commit_params(self, **changes) -> None:
        if self.block is None:
            return
        updated = self.block.with_params(**changes)
        self.block = updated
        self._scene_ref.edit_block_inplace(self.stack_id, self.block_path, updated)
        if isValid(self):
            self._refresh_shape()

    def _commit_params_rebuild(self, **changes) -> None:
        if self.block is None:
            return
        updated = self.block.with_params(**changes)
        self.block = updated
        self._scene_ref.edit_block(self.stack_id, self.block_path, updated)

    def set_active(self, active: bool) -> None:
        """Marca o desmarca visualmente este bloque como bloque en ejecución."""
        flag = bool(active)
        if self.is_active == flag:
            return
        self.is_active = flag
        self.setZValue(40.0 if flag else self._base_z)
        self.update()

    def paint(self, painter: QPainter, option, widget=None) -> None:  # noqa: N802
        super().paint(painter, option, widget)
        if self.is_active:
            painter.save()
            glow = QPen(QColor("#FACC15"), 5.0)
            glow.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
            painter.setPen(glow)
            painter.setBrush(Qt.BrushStyle.NoBrush)
            painter.drawPath(self.path())
            core = QPen(QColor("#15803D"), 2.2)
            core.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
            painter.setPen(core)
            painter.drawPath(self.path())
            painter.setBrush(QColor("#FACC15"))
            painter.setPen(QPen(QColor("#15803D"), 1.2))
            painter.drawEllipse(QRectF(-6.0, 10.0, 14.0, 14.0))
            painter.restore()
        if self.block is None:
            return
        if self.block.kind in (BlockKind.REPEAT, BlockKind.WHILE, BlockKind.FOREVER):
            rect = self.boundingRect()
            cx = max(rect.width() * 0.52, 92.0)
            cy = rect.bottom() - C_ARM_H / 2.0 - 2.0
            pen = QPen(QColor(BLOCK_COLORS[self._theme]["block-text"]), 1.8)
            painter.setPen(pen)
            painter.setBrush(Qt.BrushStyle.NoBrush)
            painter.drawArc(QRectF(cx - 6.0, cy - 6.0, 12.0, 12.0), 30 * 16, 260 * 16)
            painter.drawLine(QPointF(cx + 5.0, cy - 3.0), QPointF(cx + 2.0, cy - 7.0))
            painter.drawLine(QPointF(cx + 5.0, cy - 3.0), QPointF(cx + 8.0, cy - 6.0))
        elif self.block.kind is BlockKind.IF_ELSE:
            mid_y = ROW_H + self._then_mouth_h
            font = QFont(painter.font())
            font.setPixelSize(12)
            font.setBold(True)
            painter.setFont(font)
            painter.setPen(QColor(BLOCK_COLORS[self._theme]["block-text"]))
            painter.drawText(
                QRectF(12.0, mid_y, 80.0, E_MID_H),
                int(Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft),
                "sino",
            )

    def contextMenuEvent(self, event) -> None:  # noqa: N802
        if self.is_start and not self.block_path:
            return
        menu = QMenu()
        delete_action = menu.addAction("Eliminar bloque y sub-pila")
        chosen = menu.exec(event.screenPos())
        if chosen is delete_action:
            self._scene_ref.delete_piece(self.stack_id, self.block_path)


# --------------------------------------------------------------------------- escena y vista del lienzo
class BlockCanvasScene(QGraphicsScene):
    """Escena gráfica que renderiza `BlockWorkspace`, guías magnéticas y pieza flotante."""

    workspace_changed = Signal()

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self._theme = DEFAULT_THEME
        self._workspace: BlockWorkspace = default_workspace()
        self._waypoints: tuple[str, ...] = ("Punto1",)
        self._undo_stack: list[BlockWorkspace] = []
        self._redo_stack: list[BlockWorkspace] = []
        self._snap_targets: list[_SnapTarget] = []
        self._snap_indicator: QGraphicsPathItem | None = None
        self._drag_payload: tuple[tuple[Block, ...], bool] | None = None
        self._drag_preview: QGraphicsPathItem | None = None
        self._drag_offset = QPointF(0.0, 0.0)
        self._drag_anchor_stack_id: str | None = None
        self._next_stack_seq = 1
        self._active_block_path: tuple | None = None
        self.setSceneRect(-400.0, -300.0, 2400.0, 2000.0)
        self._rebuild_items()

    # ------------------------------------------------------------------ estado / API
    def workspace(self) -> BlockWorkspace:
        return self._workspace

    def set_active_block_path(self, path: tuple | None) -> None:
        """Resalta el bloque conectado bajo «Iniciar ejecución» cuya ruta coincide con ``path``."""
        norm = None if path is None else tuple(path)
        self._active_block_path = norm
        start = self._workspace.start_stack()
        start_id = None if start is None else start.stack_id
        for item in self.items():
            if isinstance(item, _BlockPieceItem):
                active = (
                    norm is not None
                    and start_id is not None
                    and item.stack_id == start_id
                    and not item.is_start
                    and item.block_path == norm
                )
                item.set_active(active)

    def set_theme(self, theme: str) -> None:
        self._theme = theme
        self._rebuild_items()
        self.update()

    def set_waypoints(self, names: tuple[str, ...]) -> None:
        self._waypoints = tuple(names)
        self._rebuild_items()

    def variables(self) -> tuple[str, ...]:
        return self._workspace.variables

    def add_variable(self, name: str) -> bool:
        clean = str(name).strip()
        if not clean or clean in self._workspace.variables:
            return False
        new_ws = replace(self._workspace, variables=self._workspace.variables + (clean,))
        self.set_workspace(new_ws, record_undo=True)
        return True

    def remove_variable(self, name: str) -> bool:
        clean = str(name).strip()
        if not clean or clean not in self._workspace.variables:
            return False
        remaining = tuple(v for v in self._workspace.variables if v != clean)
        new_ws = replace(self._workspace, variables=remaining)
        self.set_workspace(new_ws, record_undo=True)
        return True

    def can_undo(self) -> bool:
        return bool(self._undo_stack)

    def can_redo(self) -> bool:
        return bool(self._redo_stack)

    def undo(self) -> bool:
        if not self._undo_stack:
            return False
        self._redo_stack.append(self._workspace)
        self._workspace = self._undo_stack.pop()
        self._rebuild_items()
        self.workspace_changed.emit()
        return True

    def redo(self) -> bool:
        if not self._redo_stack:
            return False
        self._undo_stack.append(self._workspace)
        self._workspace = self._redo_stack.pop()
        self._rebuild_items()
        self.workspace_changed.emit()
        return True

    def set_workspace(self, workspace: BlockWorkspace, *, record_undo: bool = True) -> None:
        if workspace == self._workspace:
            return
        if record_undo:
            self._undo_stack.append(self._workspace)
            self._redo_stack.clear()
        self._workspace = workspace
        self._rebuild_items()
        self.workspace_changed.emit()

    def clear_workspace(self) -> None:
        base = default_workspace()
        self.set_workspace(replace(base, variables=self._workspace.variables), record_undo=True)

    def edit_block(self, stack_id: str, block_path: tuple, updated: Block) -> None:
        self.set_workspace(update_block_at(self._workspace, stack_id, block_path, updated))

    def edit_block_inplace(self, stack_id: str, block_path: tuple, updated: Block) -> None:
        """Actualiza un bloque sin destruir los controles hijos mientras tienen el foco."""
        new_ws = update_block_at(self._workspace, stack_id, block_path, updated)
        if new_ws == self._workspace:
            return
        self._undo_stack.append(self._workspace)
        self._redo_stack.clear()
        self._workspace = new_ws
        self.workspace_changed.emit()

    def delete_piece(self, stack_id: str, block_path: tuple) -> None:
        self.set_workspace(delete_subchain(self._workspace, stack_id, block_path))

    def quick_append_spec(self, spec: BlockSpec) -> None:
        """Inserta un bloque desde un clic rápido en la paleta al final de «Iniciar ejecución»."""
        if spec.is_hat:
            if self._workspace.start_stack() is None:
                start = default_workspace().start_stack()
                assert start is not None
                self.set_workspace(replace(self._workspace, stacks=(start,) + self._workspace.stacks))
            return
        block = self._instantiate_spec(spec)
        start = self._workspace.start_stack()
        if start is None:
            start = default_workspace().start_stack()
            assert start is not None
            base = replace(self._workspace, stacks=(start,) + self._workspace.stacks)
        else:
            base = self._workspace
        new_ws = insert_subchain(base, start.stack_id, (), len(start.blocks), (block,))
        self.set_workspace(new_ws)

    def _instantiate_spec(self, spec: BlockSpec) -> Block:
        kind = BlockKind(spec.kind_id)
        if kind is BlockKind.MOVE_TO_POINT:
            default_pt = self._waypoints[0] if self._waypoints else "Punto1"
            return Block(kind=kind, params=(default_pt,))
        if kind in (BlockKind.SET_VAR, BlockKind.CHANGE_VAR):
            var_name = self._workspace.variables[0] if self._workspace.variables else "contador"
            val = 0 if kind is BlockKind.SET_VAR else 1
            if var_name not in self._workspace.variables:
                self._workspace = replace(
                    self._workspace, variables=self._workspace.variables + (var_name,)
                )
            return Block(kind=kind, params=(var_name, val))
        return Block(kind=kind, params=spec.default_params)

    # ------------------------------------------------------------------ arrastre magnético
    def begin_piece_drag(
        self,
        stack_id: str,
        block_path: tuple,
        item_pos: QPointF,
        cursor_scene_pos: QPointF,
    ) -> None:
        self._undo_stack.append(self._workspace)
        self._redo_stack.clear()

        ws_after, subchain, is_start = detach_subchain(self._workspace, stack_id, block_path)
        self._workspace = ws_after
        self._drag_payload = (subchain, is_start)
        self._drag_offset = cursor_scene_pos - item_pos
        self._drag_anchor_stack_id = stack_id if is_start else None

        self._rebuild_items()
        self._create_drag_preview(subchain, is_start, item_pos)
        for view in self.views():
            if isinstance(view, BlockCanvasView):
                view.set_scene_dragging(True)

    def begin_palette_drag(self, spec: BlockSpec, cursor_scene_pos: QPointF) -> None:
        self._undo_stack.append(self._workspace)
        self._redo_stack.clear()
        if spec.is_hat:
            if self._workspace.start_stack() is not None:
                self._undo_stack.pop()
                return
            self._drag_payload = ((), True)
        else:
            block = self._instantiate_spec(spec)
            self._drag_payload = ((block,), False)
        self._drag_offset = QPointF(40.0, 18.0)
        self._create_drag_preview(
            self._drag_payload[0],
            self._drag_payload[1],
            cursor_scene_pos - self._drag_offset,
        )

    def update_drag_position(self, cursor_scene_pos: QPointF, *, over_trash: bool = False) -> None:
        if self._drag_preview is None or self._drag_payload is None:
            return
        top_left = cursor_scene_pos - self._drag_offset
        self._drag_preview.setPos(top_left)
        if over_trash:
            self._hide_snap_indicator()
            return
        snap = self._find_snap_target(top_left, self._drag_payload[0], self._drag_payload[1])
        if snap is None:
            self._hide_snap_indicator()
        else:
            self._show_snap_indicator(snap)

    def finish_drag(self, cursor_scene_pos: QPointF, *, over_trash: bool = False) -> None:
        if self._drag_payload is None:
            return
        subchain, is_start = self._drag_payload
        top_left = (
            self._drag_preview.pos()
            if self._drag_preview is not None
            else cursor_scene_pos - self._drag_offset
        )
        self._clear_drag_visuals()
        self._drag_payload = None

        if over_trash and not is_start:
            self._rebuild_items()
            self.workspace_changed.emit()
            return

        if over_trash and is_start:
            new_stack = CanvasStack(stack_id="start", x=48.0, y=36.0, is_start=True, blocks=())
            self._workspace = replace(self._workspace, stacks=(new_stack,) + self._workspace.stacks)
            self._rebuild_items()
            self.workspace_changed.emit()
            return

        snap = self._find_snap_target(top_left, subchain, is_start)
        if snap is not None and not is_start:
            self._workspace = insert_subchain(
                self._workspace,
                snap.stack_id,
                snap.parent_path,
                snap.insert_index,
                subchain,
            )
        else:
            if is_start:
                stack_id = self._drag_anchor_stack_id or "start"
                new_stack = CanvasStack(
                    stack_id=stack_id,
                    x=max(8.0, float(top_left.x())),
                    y=max(8.0, float(top_left.y())),
                    is_start=True,
                    blocks=subchain,
                )
                self._workspace = replace(self._workspace, stacks=(new_stack,) + self._workspace.stacks)
            else:
                stack_id = f"stack_{self._next_stack_seq}"
                self._next_stack_seq += 1
                new_stack = CanvasStack(
                    stack_id=stack_id,
                    x=max(8.0, float(top_left.x())),
                    y=max(8.0, float(top_left.y())),
                    is_start=False,
                    blocks=subchain,
                )
                self._workspace = replace(self._workspace, stacks=self._workspace.stacks + (new_stack,))

        self._rebuild_items()
        self.workspace_changed.emit()

    def cancel_drag(self) -> None:
        if self._drag_payload is None:
            return
        self._clear_drag_visuals()
        self._drag_payload = None
        if self._undo_stack:
            self._workspace = self._undo_stack.pop()
        self._rebuild_items()

    def _find_snap_target(
        self, top_left: QPointF, subchain: tuple[Block, ...], is_start: bool
    ) -> _SnapTarget | None:
        if is_start or not subchain:
            return None
        best: _SnapTarget | None = None
        best_dist = SNAP_RADIUS
        for target in self._snap_targets:
            if target.depth > 15:
                continue
            dx = abs(top_left.x() - target.scene_x)
            dy = abs(top_left.y() - target.scene_y)
            if dx <= SNAP_RADIUS * 1.4 and dy <= SNAP_RADIUS:
                dist = (dx * dx + dy * dy) ** 0.5
                if dist < best_dist:
                    best_dist = dist
                    best = target
        return best

    def _create_drag_preview(
        self, subchain: tuple[Block, ...], is_start: bool, pos: QPointF
    ) -> None:
        path = QPainterPath()
        y_cursor = 0.0
        kind_id = "event_start"
        if is_start:
            path.addPath(build_hat_path(MIN_BLOCK_W, HAT_HEADER_H))
            y_cursor += HAT_HEADER_H
        if subchain:
            kind_id = subchain[0].kind.value if not is_start else "event_start"
            for blk in subchain:
                h = _measure_block_height(blk)
                if blk.kind is BlockKind.IF_ELSE:
                    th = sum(_measure_block_height(c) for c in blk.children)
                    eh = sum(_measure_block_height(c) for c in blk.else_children)
                    piece_path = build_e_if_else_path(MIN_BLOCK_W, th, eh)
                elif blk.kind in CONTAINER_BLOCK_KINDS:
                    piece_path = build_c_loop_path(MIN_BLOCK_W, h - ROW_H - C_ARM_H)
                else:
                    piece_path = build_command_path(MIN_BLOCK_W, ROW_H)
                piece_path.translate(0.0, y_cursor)
                path.addPath(piece_path)
                y_cursor += h

        fill, border = _block_colors(kind_id, self._theme)
        item = QGraphicsPathItem(path)
        item.setBrush(QBrush(fill))
        item.setPen(QPen(border, 1.8))
        item.setOpacity(0.85)
        item.setZValue(50.0)
        item.setPos(pos)
        self.addItem(item)
        self._drag_preview = item

    def _show_snap_indicator(self, target: _SnapTarget) -> None:
        if self._snap_indicator is None:
            ind = QGraphicsPathItem()
            color = QColor(BLOCK_COLORS[self._theme]["snap-highlight"])
            ind.setPen(QPen(color, 3.5, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
            ind.setZValue(45.0)
            self.addItem(ind)
            self._snap_indicator = ind
        line = QPainterPath()
        line.moveTo(target.scene_x, target.scene_y)
        line.lineTo(target.scene_x + target.width, target.scene_y)
        self._snap_indicator.setPath(line)
        self._snap_indicator.setVisible(True)

    def _hide_snap_indicator(self) -> None:
        if self._snap_indicator is not None:
            self._snap_indicator.setVisible(False)

    def _clear_drag_visuals(self) -> None:
        if self._drag_preview is not None:
            self.removeItem(self._drag_preview)
            self._drag_preview = None
        self._hide_snap_indicator()

    # ------------------------------------------------------------------ reconstrucción visual
    def _rebuild_items(self) -> None:
        self._snap_indicator = None
        self._drag_preview = None
        self.clear()
        self._snap_targets = []

        for stack in self._workspace.stacks:
            self._layout_stack(stack)

    def _layout_stack(self, stack: CanvasStack) -> None:
        x = float(stack.x)
        y = float(stack.y)
        loose = not stack.is_start

        if stack.is_start:
            hat = _BlockPieceItem(
                self,
                stack_id=stack.stack_id,
                block_path=(),
                is_start=True,
                loose=False,
                kind_id="event_start",
                block=None,
                theme=self._theme,
                waypoints=self._waypoints,
                variables=self._workspace.variables,
            )
            hat.setPos(x, y)
            hat.set_base_z(2.0)
            self.addItem(hat)
            y += HAT_HEADER_H
            self._snap_targets.append(
                _SnapTarget(
                    scene_x=x,
                    scene_y=y,
                    stack_id=stack.stack_id,
                    parent_path=(),
                    insert_index=0,
                    depth=0,
                    width=hat.block_width,
                )
            )
        elif stack.blocks:
            self._snap_targets.append(
                _SnapTarget(
                    scene_x=x,
                    scene_y=y,
                    stack_id=stack.stack_id,
                    parent_path=(),
                    insert_index=0,
                    depth=0,
                    width=MIN_BLOCK_W,
                )
            )

        self._layout_blocks(
            stack.blocks,
            stack_id=stack.stack_id,
            parent_path=(),
            x=x,
            y=y,
            loose=loose,
        )

    def _layout_blocks(
        self,
        blocks: tuple[Block, ...],
        *,
        stack_id: str,
        parent_path: tuple,
        x: float,
        y: float,
        loose: bool,
    ) -> float:
        depth = len(parent_path)
        for idx, block in enumerate(blocks):
            path = parent_path + (idx,)
            piece = _BlockPieceItem(
                self,
                stack_id=stack_id,
                block_path=path,
                is_start=False,
                loose=loose,
                kind_id=block.kind.value,
                block=block,
                theme=self._theme,
                waypoints=self._waypoints,
                variables=self._workspace.variables,
            )
            piece.setPos(x, y)
            piece.set_base_z(3.0 + depth)
            if not loose and self._active_block_path == path:
                piece.set_active(True)
            self.addItem(piece)

            if block.kind is BlockKind.IF_ELSE:
                inner_x = x + C_SPINE_W
                then_y = y + ROW_H
                then_h = max(
                    C_EMPTY_MOUTH_H, sum(_measure_block_height(c) for c in block.children)
                )
                self._snap_targets.append(
                    _SnapTarget(
                        scene_x=inner_x,
                        scene_y=then_y,
                        stack_id=stack_id,
                        parent_path=path,
                        insert_index=0,
                        depth=depth + 1,
                        width=max(piece.block_width - C_SPINE_W, 130.0),
                    )
                )
                self._layout_blocks(
                    block.children,
                    stack_id=stack_id,
                    parent_path=path,
                    x=inner_x,
                    y=then_y,
                    loose=loose,
                )
                else_y = then_y + then_h + E_MID_H
                else_path = path + ("else",)
                self._snap_targets.append(
                    _SnapTarget(
                        scene_x=inner_x,
                        scene_y=else_y,
                        stack_id=stack_id,
                        parent_path=else_path,
                        insert_index=0,
                        depth=depth + 1,
                        width=max(piece.block_width - C_SPINE_W, 130.0),
                    )
                )
                self._layout_blocks(
                    block.else_children,
                    stack_id=stack_id,
                    parent_path=else_path,
                    x=inner_x,
                    y=else_y,
                    loose=loose,
                )
                y += _measure_block_height(block)
            elif block.kind in CONTAINER_BLOCK_KINDS:
                inner_x = x + C_SPINE_W
                inner_y = y + ROW_H
                self._snap_targets.append(
                    _SnapTarget(
                        scene_x=inner_x,
                        scene_y=inner_y,
                        stack_id=stack_id,
                        parent_path=path,
                        insert_index=0,
                        depth=depth + 1,
                        width=max(piece.block_width - C_SPINE_W, 130.0),
                    )
                )
                self._layout_blocks(
                    block.children,
                    stack_id=stack_id,
                    parent_path=path,
                    x=inner_x,
                    y=inner_y,
                    loose=loose,
                )
                y += _measure_block_height(block)
            else:
                y += ROW_H

            self._snap_targets.append(
                _SnapTarget(
                    scene_x=x,
                    scene_y=y,
                    stack_id=stack_id,
                    parent_path=parent_path,
                    insert_index=idx + 1,
                    depth=depth,
                    width=piece.block_width,
                )
            )
        return y

    # ------------------------------------------------------------------ fondo cuadriculado
    def drawBackground(self, painter: QPainter, rect: QRectF) -> None:  # noqa: N802
        colors = BLOCK_COLORS[self._theme]
        painter.fillRect(rect, QColor(colors["canvas-bg"]))

        left = int(rect.left()) - (int(rect.left()) % GRID_STEP)
        top = int(rect.top()) - (int(rect.top()) % GRID_STEP)

        minor_pen = QPen(QColor(colors["grid-minor"]), 1.0)
        major_pen = QPen(QColor(colors["grid-major"]), 1.0)
        major_step = GRID_STEP * 5

        painter.setPen(minor_pen)
        x = left
        while x <= int(rect.right()):
            if x % major_step != 0:
                painter.drawLine(x, int(rect.top()), x, int(rect.bottom()))
            x += GRID_STEP
        y = top
        while y <= int(rect.bottom()):
            if y % major_step != 0:
                painter.drawLine(int(rect.left()), y, int(rect.right()), y)
            y += GRID_STEP

        painter.setPen(major_pen)
        x = left - (left % major_step)
        while x <= int(rect.right()):
            painter.drawLine(x, int(rect.top()), x, int(rect.bottom()))
            x += major_step
        y = top - (top % major_step)
        while y <= int(rect.bottom()):
            painter.drawLine(int(rect.left()), y, int(rect.right()), y)
            y += major_step


class BlockCanvasView(QGraphicsView):
    """Vista del lienzo con paneo, zoom, arrastre magnético y controles flotantes."""

    def __init__(self, scene: BlockCanvasScene, parent: QWidget | None = None) -> None:
        super().__init__(scene, parent)
        self._scene = scene
        self._zoom = 1.0
        self._panning = False
        self._pan_start = QPoint()
        self._dragging_piece = False
        self._pending_piece: tuple[str, tuple, QPointF, QPointF, QPoint] | None = None
        self._hovered_expr_slot: _ExprSlotWidget | None = None

        self.setRenderHints(
            QPainter.RenderHint.Antialiasing | QPainter.RenderHint.TextAntialiasing
        )
        self.setAcceptDrops(True)
        self.setFrameShape(QFrame.Shape.NoFrame)
        self.setAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignTop)
        self.setTransformationAnchor(QGraphicsView.ViewportAnchor.AnchorUnderMouse)
        self.setMinimumHeight(140)
        self._centered_once = False

        self.undo_btn = self._float_btn("↶", "Deshacer último cambio")
        self.redo_btn = self._float_btn("↷", "Rehacer")
        self.zoom_in_btn = self._float_btn("+", "Acercar lienzo")
        self.zoom_out_btn = self._float_btn("−", "Alejar lienzo")
        self.center_btn = self._float_btn("⌖", "Centrar en «Iniciar ejecución»")
        self.clear_btn = self._float_btn("✕", "Limpiar lienzo (deja solo «Iniciar ejecución»)")
        self.trash_btn = self._float_btn("🗑", "Suelta aquí un bloque para eliminarlo")
        self.trash_btn.setFixedSize(36, 36)

        self.undo_btn.clicked.connect(self._scene.undo)
        self.redo_btn.clicked.connect(self._scene.redo)
        self.zoom_in_btn.clicked.connect(lambda: self.set_zoom(self._zoom * 1.15))
        self.zoom_out_btn.clicked.connect(lambda: self.set_zoom(self._zoom / 1.15))
        self.center_btn.clicked.connect(self.center_on_start)
        self.clear_btn.clicked.connect(self._scene.clear_workspace)

        self._scene.workspace_changed.connect(self._sync_history_buttons)
        self._sync_history_buttons()
        self.center_on_start()

    def _float_btn(self, text: str, tooltip: str) -> QToolButton:
        btn = QToolButton(self)
        btn.setObjectName("CanvasFloatBtn")
        btn.setText(text)
        btn.setToolTip(tooltip)
        btn.setFixedSize(32, 32)
        btn.raise_()
        return btn

    def set_scene_dragging(self, active: bool) -> None:
        self._dragging_piece = active
        if not active:
            self._set_trash_highlight(False)

    def sizeHint(self) -> QSize:  # noqa: N802
        return QSize(320, 220)

    def _is_over_trash(self, viewport_pos: QPoint) -> bool:
        pos_in_view = self.viewport().mapToParent(viewport_pos)
        return self.trash_btn.geometry().adjusted(-8, -8, 8, 8).contains(pos_in_view)

    def _set_trash_highlight(self, highlighted: bool) -> None:
        if highlighted:
            danger = BLOCK_COLORS[self._scene._theme]["trash-active"]
            self.trash_btn.setStyleSheet(
                f"background-color: {danger}; color: #FFFFFF; border-radius: 18px;"
            )
        else:
            self.trash_btn.setStyleSheet("")

    def _sync_history_buttons(self) -> None:
        self.undo_btn.setEnabled(self._scene.can_undo())
        self.redo_btn.setEnabled(self._scene.can_redo())

    def set_zoom(self, factor: float) -> None:
        clamped = min(1.65, max(0.55, float(factor)))
        self._zoom = clamped
        self.resetTransform()
        self.scale(clamped, clamped)

    def center_on_start(self) -> None:
        start = self._scene.workspace().start_stack()
        sx = float(start.x) if start else 40.0
        sy = float(start.y) if start else 40.0
        vp_w = max(220.0, float(self.viewport().width()) / max(self._zoom, 0.1))
        vp_h = max(180.0, float(self.viewport().height()) / max(self._zoom, 0.1))
        # Mantener «Iniciar ejecución» pegado con margen superior izquierdo legible (nunca recortado).
        self.centerOn(QPointF(sx - 20.0 + vp_w * 0.5, sy - 20.0 + vp_h * 0.5))

    def showEvent(self, event) -> None:  # noqa: N802
        super().showEvent(event)
        if not self._centered_once:
            self._centered_once = True
            self.center_on_start()

    def resizeEvent(self, event) -> None:  # noqa: N802
        super().resizeEvent(event)
        vp = self.viewport().geometry()
        right = vp.right()
        top = vp.top()
        bottom = vp.bottom()
        margin = 8
        avail_h = max(120, vp.height() - 2 * margin)

        # Tamaño y paso adaptativos para que los 7 botones flotantes siempre quepan en el lienzo.
        compact = avail_h < 250
        btn_sz = 28 if compact else 32
        trash_sz = 32 if compact else 36
        step = min(38, max(26, (avail_h - btn_sz - trash_sz - 10) // 4)) if compact else 38
        for btn in (
            self.undo_btn,
            self.redo_btn,
            self.zoom_in_btn,
            self.zoom_out_btn,
            self.center_btn,
            self.clear_btn,
        ):
            btn.setFixedSize(btn_sz, btn_sz)
        self.trash_btn.setFixedSize(trash_sz, trash_sz)

        self.redo_btn.move(right - margin - btn_sz, top + margin)
        self.undo_btn.move(right - margin - 2 * btn_sz - 6, top + margin)

        # Si el alto útil es menor que las 2 filas + 5 botones verticales, desplazamos la columna inferior
        # lo justo o compactamos sin invadir ni quedar fuera del borde inferior.
        y_trash = max(top + margin + btn_sz + 4 + 4 * step, bottom - margin - trash_sz)
        y_trash = min(y_trash, bottom - margin - trash_sz)
        self.trash_btn.move(right - margin - trash_sz, y_trash)
        x_col = right - margin - btn_sz - max(0, (trash_sz - btn_sz) // 2)
        self.clear_btn.move(x_col, y_trash - step)
        self.center_btn.move(x_col, y_trash - 2 * step)
        self.zoom_out_btn.move(x_col, y_trash - 3 * step)
        self.zoom_in_btn.move(x_col, y_trash - 4 * step)
        for btn in (
            self.undo_btn,
            self.redo_btn,
            self.zoom_in_btn,
            self.zoom_out_btn,
            self.center_btn,
            self.clear_btn,
            self.trash_btn,
        ):
            btn.raise_()

    # ------------------------------------------------------------------ eventos ratón / drop paleta
    def _open_popup_view(self) -> QAbstractItemView | None:
        popup = QApplication.activePopupWidget()
        if popup is not None:
            view = popup.findChild(QAbstractItemView)
            if view is not None:
                return view
        for item in self._scene.items():
            if not isinstance(item, QGraphicsProxyWidget) or (
                item.windowFlags() & Qt.WindowType.Popup
            ):
                continue
            widget = item.widget()
            if widget is None:
                continue
            for combo in widget.findChildren(QComboBox):
                if combo.view().isVisible():
                    return combo.view()
        return None

    def _has_open_popup(self) -> bool:
        if QApplication.activePopupWidget() is not None:
            return True
        return any(
            isinstance(item, QGraphicsProxyWidget)
            and item.isVisible()
            and bool(item.windowFlags() & Qt.WindowType.Popup)
            for item in self._scene.items()
        )

    def wheelEvent(self, event) -> None:  # noqa: N802
        popup_view = self._open_popup_view()
        if popup_view is not None:
            sb = popup_view.verticalScrollBar()
            delta_y = event.angleDelta().y()
            if delta_y != 0 and sb is not None:
                notches = delta_y / 120.0
                step = max(1, sb.singleStep())
                sb.setValue(int(round(sb.value() - notches * step)))
            event.accept()
            return
        if self._has_open_popup():
            event.accept()
            return
        step = 1.12 if event.angleDelta().y() > 0 else 1.0 / 1.12
        self.set_zoom(self._zoom * step)
        event.accept()

    def _hit_interactive_proxy(self, vp_pos: QPoint) -> bool:
        item = self.itemAt(vp_pos)
        if not isinstance(item, QGraphicsProxyWidget) or item.widget() is None:
            return False
        local = item.mapFromScene(self.mapToScene(vp_pos)).toPoint()
        child = item.widget().childAt(local)
        while child is not None:
            if isinstance(child, (QComboBox, QLineEdit, QSpinBox, QPushButton)):
                return True
            if isinstance(child, _ExprSlotWidget) and isinstance(child._value, Expr):
                return True
            child = child.parentWidget()
        return False

    def _find_piece_at(self, vp_pos: QPoint) -> _BlockPieceItem | None:
        for item in self.items(vp_pos):
            cur: QGraphicsItem | None = item
            while cur is not None:
                if isinstance(cur, _BlockPieceItem):
                    return cur
                cur = cur.parentItem()
        return None

    def mousePressEvent(self, event) -> None:  # noqa: N802
        vp_pos = event.position().toPoint()
        if event.button() == Qt.MouseButton.MiddleButton:
            self._panning = True
            self._pan_start = vp_pos
            self.viewport().setCursor(Qt.CursorShape.ClosedHandCursor)
            event.accept()
            return
        if event.button() == Qt.MouseButton.LeftButton:
            if self._has_open_popup() or self._hit_interactive_proxy(vp_pos):
                super().mousePressEvent(event)
                return
            piece = self._find_piece_at(vp_pos)
            if piece is not None:
                self._pending_piece = (
                    piece.stack_id,
                    piece.block_path,
                    piece.scenePos(),
                    self.mapToScene(vp_pos),
                    vp_pos,
                )
                self.viewport().setCursor(Qt.CursorShape.ClosedHandCursor)
                event.accept()
                return
            self._panning = True
            self._pan_start = vp_pos
            self.viewport().setCursor(Qt.CursorShape.ClosedHandCursor)
            event.accept()
            return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event) -> None:  # noqa: N802
        vp_pos = event.position().toPoint()
        if self._pending_piece is not None:
            stack_id, block_path, item_pos, press_scene, press_vp = self._pending_piece
            if (vp_pos - press_vp).manhattanLength() >= 6:
                self._pending_piece = None
                self._scene.begin_piece_drag(stack_id, block_path, item_pos, press_scene)
                over_trash = self._is_over_trash(vp_pos)
                self._set_trash_highlight(over_trash)
                self._scene.update_drag_position(self.mapToScene(vp_pos), over_trash=over_trash)
            event.accept()
            return
        if self._dragging_piece:
            over_trash = self._is_over_trash(vp_pos)
            self._set_trash_highlight(over_trash)
            self._scene.update_drag_position(self.mapToScene(vp_pos), over_trash=over_trash)
            event.accept()
            return
        if self._panning:
            delta = vp_pos - self._pan_start
            self._pan_start = vp_pos
            self.horizontalScrollBar().setValue(self.horizontalScrollBar().value() - delta.x())
            self.verticalScrollBar().setValue(self.verticalScrollBar().value() - delta.y())
            event.accept()
            return
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event) -> None:  # noqa: N802
        vp_pos = event.position().toPoint()
        if self._pending_piece is not None:
            self._pending_piece = None
            self.viewport().unsetCursor()
            event.accept()
            return
        if self._dragging_piece:
            over_trash = self._is_over_trash(vp_pos)
            self.set_scene_dragging(False)
            self.viewport().unsetCursor()
            self._scene.finish_drag(self.mapToScene(vp_pos), over_trash=over_trash)
            event.accept()
            return
        if self._panning:
            self._panning = False
            self.viewport().unsetCursor()
            event.accept()
            return
        super().mouseReleaseEvent(event)

    def set_drop_hover(self, hovered: bool) -> None:
        flag = bool(hovered)
        if self._drop_hover != flag:
            self._drop_hover = flag
            self.update()

    def _hit_expr_slot(self, vp_pos: QPoint, expr: Expr) -> _ExprSlotWidget | None:
        """Busca la ranura `_ExprSlotWidget` más interna y compatible bajo ``vp_pos``."""
        offsets = (
            QPoint(0, 0),
            QPoint(-6, 0),
            QPoint(6, 0),
            QPoint(0, -6),
            QPoint(0, 6),
        )
        for off in offsets:
            pt = vp_pos + off
            for item in self.items(pt):
                if not isinstance(item, QGraphicsProxyWidget) or item.widget() is None:
                    continue
                local = item.mapFromScene(self.mapToScene(pt)).toPoint()
                child = item.widget().childAt(local)
                while child is not None:
                    if isinstance(child, _ExprSlotWidget):
                        if child._expect_boolean == expr.is_boolean():
                            return child
                        break
                    child = child.parentWidget()
        return None

    def _set_hovered_expr_slot(self, slot: _ExprSlotWidget | None) -> None:
        prev = self._hovered_expr_slot
        if prev is slot:
            return
        if prev is not None and isValid(prev):
            prev.set_drop_hover(False)
        self._hovered_expr_slot = slot
        if slot is not None and isValid(slot):
            slot.set_drop_hover(True)

    def dragEnterEvent(self, event) -> None:  # noqa: N802
        expr = _decode_expr_mime(event.mimeData())
        if expr is not None:
            # Aceptar al entrar al lienzo para recibir dragMoveEvent sobre cada ranura (`Qt` Win DnD).
            slot = self._hit_expr_slot(event.position().toPoint(), expr)
            self._set_hovered_expr_slot(slot)
            event.acceptProposedAction()
            return
        spec = _decode_mime_spec(event.mimeData())
        if spec is None:
            event.ignore()
            return
        self._scene.begin_palette_drag(spec, self.mapToScene(event.position().toPoint()))
        event.acceptProposedAction()

    def dragMoveEvent(self, event) -> None:  # noqa: N802
        expr = _decode_expr_mime(event.mimeData())
        if expr is not None:
            vp_pos = event.position().toPoint()
            slot = self._hit_expr_slot(vp_pos, expr)
            self._set_hovered_expr_slot(slot)
            if slot is not None:
                self._set_trash_highlight(False)
                event.acceptProposedAction()
                return
            if event.mimeData().hasFormat(MIME_EXPR_FROM_SLOT):
                self._set_trash_highlight(self._is_over_trash(vp_pos))
                event.acceptProposedAction()
                return
            self._set_trash_highlight(False)
            event.ignore()
            return
        if _decode_mime_spec(event.mimeData()) is None:
            event.ignore()
            return
        vp_pos = event.position().toPoint()
        over_trash = self._is_over_trash(vp_pos)
        self._set_trash_highlight(over_trash)
        self._scene.update_drag_position(self.mapToScene(vp_pos), over_trash=over_trash)
        event.acceptProposedAction()

    def dragLeaveEvent(self, event) -> None:  # noqa: N802
        self._set_hovered_expr_slot(None)
        self._set_trash_highlight(False)
        self._scene.cancel_drag()
        super().dragLeaveEvent(event)

    def dropEvent(self, event) -> None:  # noqa: N802
        expr = _decode_expr_mime(event.mimeData())
        if expr is not None:
            vp_pos = event.position().toPoint()
            slot = self._hit_expr_slot(vp_pos, expr)
            self._set_hovered_expr_slot(None)
            self._set_trash_highlight(False)
            if slot is not None:
                if event.source() is slot:
                    slot._dropped_on_self = True
                else:
                    QTimer.singleShot(0, lambda s=slot, e=expr: s._on_structure_change(e))
                event.acceptProposedAction()
                return
            if event.mimeData().hasFormat(MIME_EXPR_FROM_SLOT):
                event.acceptProposedAction()
                return
            event.ignore()
            return
        if _decode_mime_spec(event.mimeData()) is None:
            event.ignore()
            return
        vp_pos = event.position().toPoint()
        over_trash = self._is_over_trash(vp_pos)
        self._set_trash_highlight(False)
        self._scene.finish_drag(self.mapToScene(vp_pos), over_trash=over_trash)
        event.acceptProposedAction()


def _decode_mime_spec(mime: QMimeData) -> BlockSpec | None:
    if not mime.hasFormat(MIME_BLOCK_SPEC):
        return None
    try:
        data = json.loads(bytes(mime.data(MIME_BLOCK_SPEC)).decode("utf-8"))
        return BlockSpec(
            category=str(data["category"]),
            kind_id=str(data["kind_id"]),
            title=str(data["title"]),
            default_params=tuple(expr_from_dict(p) for p in data.get("default_params", ())),
            is_hat=bool(data.get("is_hat", False)),
            is_c_loop=bool(data.get("is_c_loop", False)),
            is_e_branch=bool(data.get("is_e_branch", False)),
        )
    except Exception:  # noqa: BLE001
        return None


# --------------------------------------------------------------------------- paleta izquierda
class _PaletteBlockTile(QWidget):
    """Muestra un bloque apilable en el cajón izquierdo: arrastrable y clicable."""

    clicked = Signal(object)

    def __init__(self, spec: BlockSpec, theme: str, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.spec = spec
        self._theme = theme
        self._press_pos: QPoint | None = None
        if spec.is_e_branch:
            h = int(ROW_H + C_EMPTY_MOUTH_H + E_MID_H + C_EMPTY_MOUTH_H + C_ARM_H + NOTCH_H + 4)
        elif spec.is_c_loop:
            h = 97
        elif spec.is_hat:
            h = 48
        else:
            h = 42
        self.setFixedHeight(h)
        self.setMinimumWidth(144)
        self.setCursor(Qt.CursorShape.OpenHandCursor)
        self.setToolTip(f"Arrastra «{spec.title}» al lienzo o haz clic para añadirlo")

    def set_theme(self, theme: str) -> None:
        self._theme = theme
        self.update()

    def _build_shape(self, w: float) -> QPainterPath:
        if self.spec.is_hat:
            return build_hat_path(w, 40.0)
        if self.spec.is_e_branch:
            return build_e_if_else_path(w, C_EMPTY_MOUTH_H, C_EMPTY_MOUTH_H)
        if self.spec.is_c_loop:
            return build_c_loop_path(w, 16.0)
        return build_command_path(w, 34.0)

    def paintEvent(self, event) -> None:  # noqa: N802
        del event
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        w = float(max(120, self.width() - 8))
        path = self._build_shape(w)
        path.translate(4.0, 2.0)

        fill, border = _block_colors(self.spec.kind_id, self._theme)
        painter.setBrush(QBrush(fill))
        painter.setPen(QPen(border, 1.2))
        painter.drawPath(path)

        font = QFont(self.font())
        font.setPixelSize(11)
        font.setBold(True)
        painter.setFont(font)
        painter.setPen(QColor(BLOCK_COLORS[self._theme]["block-text"]))
        top_offset = 14.0 if self.spec.is_hat else 4.0
        painter.drawText(
            QRectF(14.0, top_offset, w - 20.0, 26.0),
            int(Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft),
            self.spec.title,
        )
        if self.spec.is_e_branch:
            mid_y = 2.0 + ROW_H + C_EMPTY_MOUTH_H
            painter.drawText(
                QRectF(14.0, mid_y, w - 20.0, E_MID_H),
                int(Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft),
                "sino",
            )

    def mousePressEvent(self, event) -> None:  # noqa: N802
        if event.button() == Qt.MouseButton.LeftButton:
            self._press_pos = event.position().toPoint()
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event) -> None:  # noqa: N802
        if self._press_pos is None:
            return
        if (event.position().toPoint() - self._press_pos).manhattanLength() < 8:
            return
        self._press_pos = None
        drag = QDrag(self)
        mime = QMimeData()
        payload = {
            "category": self.spec.category,
            "kind_id": self.spec.kind_id,
            "title": self.spec.title,
            "default_params": [expr_to_dict(p) for p in self.spec.default_params],
            "is_hat": self.spec.is_hat,
            "is_c_loop": self.spec.is_c_loop,
            "is_e_branch": self.spec.is_e_branch,
        }
        mime.setData(MIME_BLOCK_SPEC, json.dumps(payload).encode("utf-8"))
        drag.setMimeData(mime)

        pixmap = QPixmap(self.size())
        pixmap.fill(Qt.GlobalColor.transparent)
        self.render(pixmap)
        drag.setPixmap(pixmap)
        drag.setHotSpot(QPoint(36, 18))
        drag.exec(Qt.DropAction.CopyAction)

    def mouseReleaseEvent(self, event) -> None:  # noqa: N802
        if event.button() == Qt.MouseButton.LeftButton and self._press_pos is not None:
            self._press_pos = None
            self.clicked.emit(self.spec)
        super().mouseReleaseEvent(event)


class _PaletteExprTile(QWidget):
    """Ficha ovalada (número/variable) o hexagonal (booleano) arrastrable hacia huecos."""

    delete_requested = Signal(str)

    def __init__(self, spec: ExprSpec, theme: str, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.spec = spec
        self._theme = theme
        self._press_pos: QPoint | None = None
        self.setFixedHeight(32)
        self.setMinimumWidth(144)
        self.setCursor(Qt.CursorShape.OpenHandCursor)
        if spec.expr.kind is ExprKind.VAR:
            self.setToolTip(
                f"Arrastra «{spec.title}» dentro de un hueco del lienzo · Clic derecho para eliminar variable"
            )
        else:
            self.setToolTip(
                f"Arrastra «{spec.title}» dentro de un hueco del lienzo (o haz clic derecho en el hueco)"
            )

    def _build_context_menu(self) -> QMenu | None:
        if self.spec.expr.kind is not ExprKind.VAR:
            return None
        var_name = str(self.spec.expr.name)
        menu = QMenu(self)
        act_delete = menu.addAction("Eliminar variable")
        act_delete.triggered.connect(lambda _checked=False, n=var_name: self.delete_requested.emit(n))
        return menu

    def contextMenuEvent(self, event) -> None:  # noqa: N802
        menu = self._build_context_menu()
        if menu is None:
            super().contextMenuEvent(event)
            return
        menu.exec(event.globalPos())
        event.accept()

    def set_theme(self, theme: str) -> None:
        self._theme = theme
        self.update()

    def paintEvent(self, event) -> None:  # noqa: N802
        del event
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        w = float(max(120, self.width() - 8))
        h = 26.0
        rect = QRectF(4.0, 3.0, w, h)
        fill, border = _expr_colors(self.spec.expr, self._theme)
        painter.setBrush(QBrush(fill))
        painter.setPen(QPen(border, 1.3))

        if self.spec.expr.is_boolean():
            # Hexágono alargado estilo Scratch para booleanos.
            tip = 10.0
            poly = QPainterPath()
            poly.moveTo(rect.left() + tip, rect.top())
            poly.lineTo(rect.right() - tip, rect.top())
            poly.lineTo(rect.right(), rect.center().y())
            poly.lineTo(rect.right() - tip, rect.bottom())
            poly.lineTo(rect.left() + tip, rect.bottom())
            poly.lineTo(rect.left(), rect.center().y())
            poly.closeSubpath()
            painter.drawPath(poly)
        else:
            painter.drawRoundedRect(rect, h / 2.0, h / 2.0)

        font = QFont(self.font())
        font.setPixelSize(11)
        font.setBold(True)
        painter.setFont(font)
        painter.setPen(QColor(BLOCK_COLORS[self._theme]["block-text"]))
        painter.drawText(rect.adjusted(10.0, 0.0, -10.0, 0.0), int(Qt.AlignmentFlag.AlignCenter), self.spec.title)

    def mousePressEvent(self, event) -> None:  # noqa: N802
        if event.button() == Qt.MouseButton.LeftButton:
            self._press_pos = event.position().toPoint()
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event) -> None:  # noqa: N802
        if self._press_pos is None:
            return
        if (event.position().toPoint() - self._press_pos).manhattanLength() < 8:
            return
        self._press_pos = None
        drag = QDrag(self)
        drag.setMimeData(_encode_expr_mime(self.spec))
        pixmap = QPixmap(self.size())
        pixmap.fill(Qt.GlobalColor.transparent)
        self.render(pixmap)
        drag.setPixmap(pixmap)
        drag.setHotSpot(QPoint(36, 14))
        drag.exec(Qt.DropAction.CopyAction)


class BlockPalettePanel(QWidget):
    """Barra vertical de categorías + cajón de bloques/fichas arrastrables."""

    quick_add_requested = Signal(object)
    variable_create_requested = Signal(str)
    variable_delete_requested = Signal(str)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._theme = DEFAULT_THEME
        self._active_category = BLOCK_CATEGORIES[0][0]
        self._category_buttons: dict[str, QPushButton] = {}
        self._tiles: list[_PaletteBlockTile] = []
        self._expr_tiles: list[_PaletteExprTile] = []
        self._variables: tuple[str, ...] = ()

        root = QHBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        rail = QFrame()
        rail.setObjectName("Dock")
        rail.setFixedWidth(64)
        rail.setMinimumHeight(0)
        rail_layout = QVBoxLayout(rail)
        rail_layout.setContentsMargins(2, 4, 2, 4)
        rail_layout.setSpacing(2)

        self._cat_group = QButtonGroup(self)
        self._cat_group.setExclusive(True)
        for cid, title, fill_key, _border_key, _specs in BLOCK_CATEGORIES:
            btn = QPushButton(title)
            btn.setObjectName("CategoryTab")
            btn.setCheckable(True)
            btn.setChecked(cid == self._active_category)
            btn.setIcon(self._dot_icon(fill_key))
            btn.setIconSize(QSize(10, 10))
            btn.clicked.connect(lambda _checked=False, cat=cid: self.select_category(cat))
            self._cat_group.addButton(btn)
            self._category_buttons[cid] = btn
            rail_layout.addWidget(btn)
        rail_layout.addStretch(1)
        root.addWidget(rail)

        self._drawer_scroll = QScrollArea()
        self._drawer_scroll.setWidgetResizable(True)
        self._drawer_scroll.setFrameShape(QFrame.Shape.NoFrame)
        self._drawer_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self._drawer_scroll.setMinimumWidth(148)
        self._drawer_scroll.setMaximumWidth(166)
        self._drawer_scroll.setMinimumHeight(0)

        self._drawer_content = QWidget()
        self._drawer_layout = QVBoxLayout(self._drawer_content)
        self._drawer_layout.setContentsMargins(6, 8, 6, 8)
        self._drawer_layout.setSpacing(8)
        self._drawer_scroll.setWidget(self._drawer_content)
        root.addWidget(self._drawer_scroll, 1)

        self.select_category(self._active_category)

    def set_variables(self, variables: tuple[str, ...]) -> None:
        self._variables = tuple(variables)
        if self._active_category == "variables":
            self.select_category("variables")

    def _dot_icon(self, fill_key: str):
        from PySide6.QtGui import QIcon

        pix = QPixmap(12, 12)
        pix.fill(Qt.GlobalColor.transparent)
        painter = QPainter(pix)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor(BLOCK_COLORS[self._theme][fill_key]))
        painter.drawEllipse(1, 1, 10, 10)
        painter.end()
        return QIcon(pix)

    def _on_create_variable(self) -> None:
        name, ok = QInputDialog.getText(self, "Nueva variable", "Nombre de la variable:")
        if not ok:
            return
        clean = name.strip()
        if not clean:
            return
        if clean in self._variables:
            QMessageBox.information(self, "Variables", f"La variable «{clean}» ya existe.")
            return
        self.variable_create_requested.emit(clean)

    def select_category(self, category_id: str) -> None:
        self._active_category = category_id
        if category_id in self._category_buttons:
            self._category_buttons[category_id].setChecked(True)
        while self._drawer_layout.count():
            item = self._drawer_layout.takeAt(0)
            if item.widget() is not None:
                item.widget().deleteLater()
        self._tiles.clear()
        self._expr_tiles.clear()

        for cid, title, _fill, _border, specs in BLOCK_CATEGORIES:
            if cid != category_id:
                continue
            header = QLabel(title)
            header.setObjectName("PanelTitle")
            self._drawer_layout.addWidget(header)

            if cid == "variables":
                create_btn = QPushButton("Crear variable…")
                create_btn.setObjectName("BlockActionBtn")
                create_btn.clicked.connect(self._on_create_variable)
                self._drawer_layout.addWidget(create_btn)
                for var_name in self._variables:
                    tile = _PaletteExprTile(
                        ExprSpec(category="variables", title=var_name, expr=expr_var(var_name)),
                        self._theme,
                    )
                    tile.delete_requested.connect(self.variable_delete_requested.emit)
                    self._expr_tiles.append(tile)
                    self._drawer_layout.addWidget(tile)

            for spec in specs:
                tile = _PaletteBlockTile(spec, self._theme)
                tile.clicked.connect(self.quick_add_requested.emit)
                self._tiles.append(tile)
                self._drawer_layout.addWidget(tile)

            if cid == "io":
                for espec in _IO_EXPR_SPECS:
                    etile = _PaletteExprTile(espec, self._theme)
                    self._expr_tiles.append(etile)
                    self._drawer_layout.addWidget(etile)
            elif cid == "operadores":
                for espec in _OPERATOR_EXPR_SPECS:
                    etile = _PaletteExprTile(espec, self._theme)
                    self._expr_tiles.append(etile)
                    self._drawer_layout.addWidget(etile)

        self._drawer_layout.addStretch(1)

    def set_theme(self, theme: str) -> None:
        self._theme = theme
        for cid, _title, fill_key, _border_key, _specs in BLOCK_CATEGORIES:
            self._category_buttons[cid].setIcon(self._dot_icon(fill_key))
        for tile in self._tiles:
            tile.set_theme(theme)
        for etile in self._expr_tiles:
            etile.set_theme(theme)


class BlockVisualEditor(QWidget):
    """Widget compuesto estilo Blockly: paleta izquierda + lienzo cuadriculado a la derecha."""

    workspace_changed = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)

        self.palette = BlockPalettePanel()
        self.scene = BlockCanvasScene()
        self.canvas = BlockCanvasView(self.scene, self)
        self.scene.setParent(self.canvas)
        self.canvas.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)

        self.palette.quick_add_requested.connect(self.scene.quick_append_spec)
        self.palette.variable_create_requested.connect(self.scene.add_variable)
        self.palette.variable_delete_requested.connect(self.scene.remove_variable)
        self.scene.workspace_changed.connect(self._on_scene_changed)

        layout.addWidget(self.palette)
        layout.addWidget(self.canvas, 1)

    def _on_scene_changed(self) -> None:
        self.palette.set_variables(self.scene.variables())
        self.workspace_changed.emit()

    def set_theme(self, theme: str) -> None:
        self.palette.set_theme(theme)
        self.scene.set_theme(theme)
