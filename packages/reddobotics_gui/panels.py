"""Paneles del dock derecho (`S7`–`S15` de `docs/ui/screen_inventory.md`).

Reglas que siguen todos los paneles:

* **No hacen E/S.** Piden acciones con señales y muestran lo que les llega; la sesión y el motor de
  movimiento viven en la aplicación. Así el panel se puede probar sin robot.
* **Muestran el motivo del bloqueo** cuando algo está deshabilitado (`UiPolicy.blocked_reason()`):
  un botón gris sin explicación es justo lo que prohíbe `02-robot-safety.md` §7.
* **El color no es el único indicador**: los estados van con texto e icono.
"""

from __future__ import annotations

from PySide6.QtCore import QPoint, QPointF, QRectF, QSize, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QFont, QFontMetricsF, QPainter, QPen
from PySide6.QtWidgets import (
    QAbstractButton,
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QStyledItemDelegate,
    QFormLayout,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QListWidget,
    QListWidgetItem,
    QMenu,
    QPlainTextEdit,
    QPushButton,
    QSizePolicy,
    QSlider,
    QSpinBox,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)

from .block_canvas import BlockVisualEditor
from .blocks import (
    LED_RINGS,
    MAX_REPEAT,
    MAX_WAIT_MS,
    Block,
    BlockKind,
    BlockProgram,
    BlockWorkspace,
    CanvasStack,
    default_workspace,
    load_workspace,
    save_workspace,
)
try:
    from reddobotics_sandbox import ALLOWED_MODULES as _PYTHON_ALLOWED_MODULES
except Exception:  # noqa: BLE001
    _PYTHON_ALLOWED_MODULES = (
        "math",
        "time",
        "random",
        "numpy",
        "string",
        "statistics",
        "fractions",
        "reddobotics",
    )
from .icons import IconSet
from .telemetry import TelemetrySnapshot
from .tokens import DEFAULT_THEME, token
from .ui_policy import RobotUiState, UiPolicy

__all__ = [
    "BlocksPanel",
    "CalibrationPanel",
    "CoordinatesPanel",
    "DelayDelegate",
    "DiagnosticsPanel",
    "IoPanel",
    "JogPanel",
    "PanelBase",
    "ProgramsPanel",
    "PythonPanel",
    "RgbPanel",
    "RgbRingsIndicator",
    "Sparkline",
    "StepperPanel",
    "TelemetryPanel",
    "ToolsPanel",
    "WaypointsPanel",
]


class PanelBase(QWidget):
    """Base de todos los paneles: título, icono y un aviso de bloqueo reutilizable."""

    title = "Panel"
    icon_name = "ic_robot_arm"

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._layout = QVBoxLayout(self)
        self._layout.setContentsMargins(12, 12, 12, 12)
        self._layout.setSpacing(8)

        heading = QLabel(self.title)
        heading.setObjectName("PanelTitle")
        self._layout.addWidget(heading)

        self._notice = QLabel("")
        self._notice.setWordWrap(True)
        self._notice.setObjectName("ChipAttention")
        self._notice.setVisible(False)
        self._layout.addWidget(self._notice)

        self._policy = UiPolicy()

    # ------------------------------------------------------------------ API
    def set_policy(self, policy: UiPolicy) -> None:
        """Aplica las reglas de habilitación y explica el bloqueo si lo hay."""
        self._policy = policy
        reason = policy.blocked_reason()
        self._notice.setText(reason)
        self._notice.setVisible(bool(reason))
        self.apply_policy(policy)

    def apply_policy(self, policy: UiPolicy) -> None:  # pragma: no cover - lo sobrescriben los paneles
        """Cada panel habilita o deshabilita sus controles según la política."""

    def update_from(self, snapshot: TelemetrySnapshot | None) -> None:
        """Refresca los datos mostrados. ``None`` significa "sin telemetría" (no se inventa nada)."""

    def _add(self, widget: QWidget) -> None:
        self._layout.addWidget(widget)

    def _add_stretch(self) -> None:
        self._layout.addStretch(1)


class TelemetryPanel(PanelBase):
    """`S14`: datos en vivo, distinguiendo dato real, simulado, anticuado y no disponible.

    Incluye **Reconectar** y **Refrescar puertos** por un caso real de uso: el enlace se perdió
    estando conectado y la única forma de volver a hablar con el robot era cerrar la aplicación y
    empezar por la pantalla de inicio. El panel **no** hace E/S: pide con señales, igual que el
    resto (`03-code-quality-and-testing.md` §2).
    """

    title = "Telemetría"
    icon_name = "ic_telemetry"

    reconnect_requested = Signal()
    ports_refresh_requested = Signal()
    servo_scan_requested = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._icons = IconSet()
        self._port = ""
        self._form = QFormLayout()
        self._source = QLabel("SIN SESIÓN")
        self._source.setObjectName("Mono")
        self._source.setWordWrap(True)
        self._form.addRow("Origen", self._source)
        self._state = QLabel("—")
        self._state.setObjectName("Mono")
        self._form.addRow("Estado firmware", self._state)
        self._uptime = QLabel("—")
        self._uptime.setObjectName("Mono")
        self._form.addRow("Tiempo encendido", self._uptime)
        self._latency = QLabel("—")
        self._latency.setObjectName("Mono")
        self._form.addRow("Latencia heartbeat", self._latency)
        self._calibration = QLabel("—")
        self._calibration.setObjectName("Mono")
        self._form.addRow("Calibración", self._calibration)
        self._faults = QLabel("—")
        self._faults.setObjectName("Mono")
        self._faults.setWordWrap(True)
        self._form.addRow("Fallos", self._faults)
        self._layout.addLayout(self._form)

        # --- enlace: puerto, reconectar y refrescar -----------------------------
        # Dos acciones explícitas y sin automatismos: refrescar solo enumera y lo dice;
        # reconectar solo abre el último puerto conocido. Nada se reconecta solo.
        self._layout.addWidget(QLabel("Enlace"))
        self._port_label = QLabel("sin puerto seleccionado")
        self._port_label.setObjectName("Mono")
        self._port_label.setWordWrap(True)
        self._layout.addWidget(self._port_label)

        link_row = QHBoxLayout()
        self.reconnect_button = QPushButton("Reconectar")
        self.reconnect_button.setObjectName("Primary")
        self.reconnect_button.setIcon(self._icons.qicon("ic_plug", 16, color="#1B1F27"))
        self.reconnect_button.setToolTip(
            "Volver a abrir el último puerto del robot y rehacer el handshake. "
            "No mueve ninguna articulación."
        )
        self.reconnect_button.setEnabled(False)
        self.reconnect_button.clicked.connect(self.reconnect_requested.emit)
        link_row.addWidget(self.reconnect_button)

        self.refresh_ports_button = QPushButton("Refrescar puertos")
        self.refresh_ports_button.setIcon(self._icons.qicon("ic_refresh", 16))
        self.refresh_ports_button.setToolTip(
            "Volver a enumerar los puertos serie disponibles (no reconecta por sí solo)"
        )
        self.refresh_ports_button.clicked.connect(self.ports_refresh_requested.emit)
        link_row.addWidget(self.refresh_ports_button)
        self._layout.addLayout(link_row)

        # Diagnóstico del bus de servos: pregunta al robot **qué servos transmiten** y muestra su
        # estado actual en una ventana. Solo lectura: no mueve ninguna articulación.
        self.servo_scan_button = QPushButton("Servo SCAN")
        self.servo_scan_button.setIcon(self._icons.qicon("ic_diagnostics", 16))
        self.servo_scan_button.setToolTip(
            "Barrido del bus de servos: muestra qué IDs responden, su modelo y su posición actual "
            "(no mueve nada)"
        )
        self.servo_scan_button.clicked.connect(self.servo_scan_requested.emit)
        self._layout.addWidget(self.servo_scan_button)

        self._ports_text = QLabel("")
        self._ports_text.setObjectName("SectionLabel")
        self._ports_text.setWordWrap(True)
        self._layout.addWidget(self._ports_text)

        self._layout.addWidget(QLabel("Posición por eje (counts)"))
        self._joints = QLabel("—")
        self._joints.setObjectName("Mono")
        self._joints.setWordWrap(True)
        self._layout.addWidget(self._joints)
        self._units = QLabel(
            "Los grados solo se muestran con calibración válida y escala ratificada (`A-08`)."
        )
        self._units.setObjectName("SectionLabel")
        self._units.setWordWrap(True)
        self._layout.addWidget(self._units)

        self._layout.addWidget(QLabel("Latencia (últimas muestras)"))
        self.sparkline = Sparkline()
        self._layout.addWidget(self.sparkline)
        self._spark_text = QLabel("sin datos")
        self._spark_text.setObjectName("SectionLabel")
        self._layout.addWidget(self._spark_text)
        self._add_stretch()

    # ------------------------------------------------------------------ enlace
    def apply_theme(self, theme: str) -> None:
        self.reconnect_button.setIcon(self._icons.qicon("ic_plug", 16, color="#1B1F27"))
        self.refresh_ports_button.setIcon(self._icons.qicon("ic_refresh", 16, theme=theme))
        self.servo_scan_button.setIcon(self._icons.qicon("ic_diagnostics", 16, theme=theme))

    def set_port(self, port: str) -> None:
        """Puerto del robot que se está usando (o el último que se intentó)."""
        self._port = port or ""
        self._port_label.setText(f"PUERTO {self._port}" if self._port else "sin puerto seleccionado")
        # Reconectar solo tiene sentido si sabemos a qué puerto volver; el botón nunca
        # adivina un puerto (`ports.py`: nunca se asume COM3).
        self.reconnect_button.setEnabled(bool(self._port))

    def port(self) -> str:
        return self._port

    def ports_text(self) -> str:
        """Texto del último resultado de enumeración (para pruebas y diagnóstico)."""
        return self._ports_text.text()

    def set_ports_result(self, count: int, port_present: bool | None = None) -> None:
        """Resultado de la última enumeración, en palabras y sin inventar nada."""
        if count == 0:
            self._ports_text.setText(
                "No se detecta ningún puerto serie. Conecta el robot por USB y vuelve a refrescar."
            )
            return
        text = f"{count} puerto(s) detectado(s)."
        if port_present is False:
            text += f" El puerto {self._port} ya no está en la lista."
        elif port_present is True:
            text += f" El puerto {self._port} sigue disponible."
        self._ports_text.setText(text)

    def apply_policy(self, policy: UiPolicy) -> None:
        # El botón de reconectar no depende de la política de movimiento: reconectar es
        # justo lo que hace falta cuando no hay sesión. Solo exige conocer el puerto.
        self.reconnect_button.setEnabled(bool(self._port))
        # El barrido necesita sesión viva (habla con el robot) pero **no** calibración: es
        # precisamente el diagnóstico que dice qué servos hay antes de calibrar.
        has_session = policy.state.mode == "CONNECTED" and policy.state.has_session
        self.servo_scan_button.setEnabled(has_session)
        self.servo_scan_button.setToolTip(
            "Barrido del bus de servos: muestra qué IDs responden, su modelo y su posición actual "
            "(no mueve nada)"
            if has_session
            else "Conecta el robot para preguntarle qué servos responden."
        )

    def update_from(self, snapshot: TelemetrySnapshot | None) -> None:
        if snapshot is None:
            self._source.setText("SIN SESIÓN")
            self._state.setText("—")
            self._uptime.setText("—")
            self._latency.setText("—")
            self._calibration.setText("—")
            self._faults.setText("—")
            self._joints.setText("—")
            return
        self._source.setText(snapshot.source_label())
        self._state.setText(snapshot.firmware_state)
        self._uptime.setText(f"{snapshot.uptime_s:.1f} s")
        if snapshot.latency_ms is not None:
            self._latency.setText(f"{snapshot.latency_ms:.0f} ms")
            self.sparkline.add_value(snapshot.latency_ms)
            self._spark_text.setText(self.sparkline.range_text())
        else:
            self._latency.setText("sin medir")
        self._calibration.setText("VÁLIDA" if snapshot.status.calibrated else "AUSENTE")
        faults = snapshot.faults
        self._faults.setText(" · ".join(faults) if faults else "ninguno")
        counts = snapshot.joint_counts()
        self._joints.setText(
            "  ".join(
                f"J{index + 1}={'—' if value is None else value}"
                for index, value in enumerate(counts)
            )
        )


class Sparkline(QWidget):
    """Gráfico temporal mínimo (latencia de heartbeat): una polilínea y su rango en texto."""

    def __init__(self, capacity: int = 60, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._capacity = capacity
        self._values: list[float] = []
        self.setMinimumHeight(48)

    def add_value(self, value: float) -> None:
        self._values.append(float(value))
        if len(self._values) > self._capacity:
            self._values = self._values[-self._capacity :]
        self.update()

    def values(self) -> tuple[float, ...]:
        return tuple(self._values)

    def range_text(self) -> str:
        """Texto del rango medido: sin datos no se muestra una cifra inventada."""
        if not self._values:
            return "sin datos"
        return f"mín {min(self._values):.0f} ms · máx {max(self._values):.0f} ms · {len(self._values)} muestras"

    def paintEvent(self, event) -> None:  # noqa: N802 - Qt naming convention
        super().paintEvent(event)
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        rect = self.rect().adjusted(2, 2, -2, -2)
        painter.fillRect(rect, QColor(token("color-bg-surface")))
        if len(self._values) < 2:
            painter.end()
            return
        top = max(self._values)
        bottom = min(self._values)
        span = max(1e-6, top - bottom)
        pen = QPen(QColor(token("color-brand-secondary")))
        pen.setWidthF(1.5)
        painter.setPen(pen)
        step = rect.width() / float(len(self._values) - 1)
        points = []
        for index, value in enumerate(self._values):
            x = rect.left() + index * step
            y = rect.bottom() - ((value - bottom) / span) * rect.height()
            points.append((x, y))
        for index in range(1, len(points)):
            painter.drawLine(int(points[index - 1][0]), int(points[index - 1][1]),
                             int(points[index][0]), int(points[index][1]))
        painter.end()


class DiagnosticsPanel(PanelBase):
    """`S15`: registro, estado de EEPROM, versión de firmware y datos crudos colapsados."""

    title = "Diagnósticos"
    icon_name = "ic_diagnostics"

    selftest_requested = Signal()
    servo_scan_requested = Signal()

    def __init__(self, log_view: QWidget, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._info = QLabel("—")
        self._info.setObjectName("Mono")
        self._info.setWordWrap(True)
        self._layout.addWidget(self._info)

        self._eeprom = QLabel("—")
        self._eeprom.setObjectName("Mono")
        self._eeprom.setWordWrap(True)
        self._layout.addWidget(self._eeprom)

        buttons = QHBoxLayout()
        self.selftest_button = QPushButton("Autotest de protocolo")
        self.selftest_button.clicked.connect(self.selftest_requested.emit)
        buttons.addWidget(self.selftest_button)
        self.scan_button = QPushButton("Barrido de servos")
        self.scan_button.clicked.connect(self.servo_scan_requested.emit)
        buttons.addWidget(self.scan_button)
        self._layout.addLayout(buttons)

        # Datos ultraespecíficos: colapsados por defecto (regla de densidad controlada).
        raw = QGroupBox("Datos crudos de protocolo")
        raw.setCheckable(True)
        raw.setChecked(False)
        raw_layout = QVBoxLayout(raw)
        self._raw = QPlainTextEdit()
        self._raw.setReadOnly(True)
        self._raw.setObjectName("Mono")
        raw_layout.addWidget(self._raw)
        self._layout.addWidget(raw)

        self._layout.addWidget(log_view, 1)

    def set_raw(self, text: str) -> None:
        """Última trama cruda o resumen de estado; lo decide la aplicación, no el panel."""
        self._raw.setPlainText(text)

    def raw_text(self) -> str:
        return self._raw.toPlainText()

    def apply_policy(self, policy: UiPolicy) -> None:
        # El autotest y el barrido son diagnóstico: no mueven nada, así que solo exigen sesión.
        enabled = policy.state.mode == "CONNECTED" and policy.state.has_session
        self.selftest_button.setEnabled(enabled)
        self.scan_button.setEnabled(enabled)

    def update_from(self, snapshot: TelemetrySnapshot | None) -> None:
        if snapshot is None:
            self._info.setText("SIN SESIÓN · sin identificación")
            self._eeprom.setText("EEPROM: sin datos")
            return
        info = snapshot.info
        if info is None:
            self._info.setText("SIN IDENTIFICACIÓN")
        else:
            self._info.setText(
                f"{info.model} · serie {info.serial} · fabricado {info.mfg_date} en {info.mfg_place}\n"
                f"fw {info.fw_major}.{info.fw_minor}.{info.fw_patch} · protocolo v{info.proto_version}"
            )
        self._eeprom.setText(
            "EEPROM AT24C256 · 32.768 B totales · 1.024 B de datos fijos · "
            "ranura de programa 11.744 B (489 instrucciones)"
        )
        self.set_raw(
            "\n".join(
                [
                    f"uptime_ms={snapshot.status.uptime_ms}",
                    f"state={snapshot.status.state} ({snapshot.firmware_state})",
                    f"emergency_level={snapshot.status.emergency_level} "
                    f"latched={snapshot.status.emergency_latched}",
                    f"calibrated={snapshot.status.calibrated} "
                    f"session_active={snapshot.status.session_active}",
                    f"stepper_enabled={snapshot.status.stepper_enabled}",
                    f"io_inputs=0b{snapshot.status.io_inputs:03b} "
                    f"io_outputs=0b{snapshot.status.io_outputs:03b}",
                    f"fault_flags=0x{snapshot.status.fault_flags:04X}",
                ]
            )
        )


class HoldButton(QPushButton):
    """Botón que distingue **un clic** de **mantener pulsado** (`D-88`).

    Un jogging a tirones obligaba a pulsar «+»/«−» una y otra vez. Mantener pulsado debe mover de
    forma continua, pero sin perder el comportamiento de pulsación suelta (un clic = un paso). Por eso
    el botón avisa aparte: :attr:`hold_started` se emite cuando la pulsación supera
    :data:`HOLD_DELAY_MS` y :attr:`hold_stopped` al soltar. El `clicked` de siempre sigue funcionando.
    """

    hold_started = Signal()
    hold_stopped = Signal()

    #: Tiempo (ms) que hay que mantener para que empiece el movimiento continuo. Corto: el retardo se
    #: nota; largo: parece que el botón no responde.
    HOLD_DELAY_MS = 250

    def __init__(self, text: str, parent: QWidget | None = None) -> None:
        super().__init__(text, parent)
        self._timer = QTimer(self)
        self._timer.setSingleShot(True)
        self._timer.setInterval(self.HOLD_DELAY_MS)
        self._timer.timeout.connect(self._on_hold_timeout)
        self._holding = False
        self.pressed.connect(self._on_pressed)
        self.released.connect(self._on_released)

    def _on_pressed(self) -> None:
        self._holding = False
        self._timer.start()

    def _on_hold_timeout(self) -> None:
        self._holding = True
        self.hold_started.emit()

    def _on_released(self) -> None:
        self._timer.stop()
        if self._holding:
            self._holding = False
            self.hold_stopped.emit()


class JogPanel(PanelBase):
    """`S7`: movimiento manual por pestañas — **articulaciones** o **sistema de coordenadas** (`D-88`, `D-95`).

    * Pestaña *Desplazamiento de articulaciones*: filas `J1−`…`J6+` con ángulo vivo y paso fijo
      en grados enteros (`1°`, `5°`, `10°`, `30°`).
    * Pestaña *Desplazamiento de sistema de coordenadas*: selector **Usuario** (global) /
      **Herramienta** (efector final), paso fijo en enteros (`1`, `5`, `10` mm / °) y filas
      `X`, `Y`, `Z`, `RX`, `RY`, `RZ` con su lectura actual.

    En hardware exige calibración válida y sesión; en simulación mueve **el gemelo** (sin enviar
    nada). El panel no decide: pregunta a la política y muestra el motivo en texto.
    """

    title = "Jogging"
    icon_name = "ic_jog"

    jog_requested = Signal(int, float)          # (índice de eje, delta en grados)
    #: Pulsar y **mantener** «+»/«−»: `(índice de eje, sentido ±1)`. Con esto el movimiento es
    #: continuo en vez de a tirones (`D-88`); al soltar se emite :attr:`jog_hold_stopped`.
    jog_hold_started = Signal(int, int)
    #: Jogging en coordenadas: `(eje "X"/"Y"/"Z"/"RX"/"RY"/"RZ", delta en mm o °)` y mantener.
    cartesian_jog_requested = Signal(str, float)
    cartesian_jog_hold_started = Signal(str, int)
    #: Se soltó el botón (de cualquiera de los dos modos): la aplicación deja de repetir.
    jog_hold_stopped = Signal()
    stop_requested = Signal()
    waypoint_save_requested = Signal(str)       # nombre del punto a guardar
    go_home_requested = Signal()

    #: Modos del panel, en el orden de las pestañas.
    MODE_JOINT = "joint"
    MODE_CARTESIAN = "cartesian"
    MODES = (MODE_JOINT, MODE_CARTESIAN)

    #: Marcos de referencia del sistema de coordenadas.
    FRAME_USER = "user"
    FRAME_TOOL = "tool"
    FRAMES = (FRAME_USER, FRAME_TOOL)

    #: Pasos fijos enteros (grados para articulaciones; milímetros/grados para coordenadas).
    JOINT_STEPS_DEG = (1, 5, 10, 30)
    CARTESIAN_STEPS_MM = (1, 5, 10)
    CARTESIAN_AXES_ORDER = ("X", "Y", "Z", "RX", "RY", "RZ")

    def __init__(self, joint_names: tuple[str, ...], parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._joint_names = tuple(joint_names)
        self._selected_joint_index = 0
        self._joint_step_value = self.JOINT_STEPS_DEG[0]
        self._cart_step_value = 5
        self._reference_frame = self.FRAME_USER
        self._last_cartesian_text = "Extremo: sin posición (hace falta el modelo y una lectura real)"

        # --- Pestañas superiores (Articulaciones | Sistema de coordenadas) ---
        tabs_row = QHBoxLayout()
        tabs_row.setSpacing(4)
        self._mode_group = QButtonGroup(self)
        self._mode_group.setExclusive(True)
        self._joint_tab = QPushButton("Desplazamiento de\narticulaciones")
        self._cartesian_tab = QPushButton("Desplazamiento de\nsistema de\ncoordenadas")
        self._mode_tabs = (self._joint_tab, self._cartesian_tab)
        tab_metrics = QFontMetricsF(self._joint_tab.font())
        max_tab_text_h = max(
            tab_metrics.lineSpacing() * (tab.text().count("\n") + 1)
            for tab in self._mode_tabs
        )
        tab_min_height = max(58, int(max_tab_text_h) + 18)
        for index, tab in enumerate(self._mode_tabs):
            tab.setObjectName("JogTab")
            tab.setCheckable(True)
            tab.setMinimumHeight(tab_min_height)
            tab.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
            tab.clicked.connect(lambda _checked=False, idx=index: self._on_mode_changed(idx))
            self._mode_group.addButton(tab, index)
            tabs_row.addWidget(tab, 1)
        self._joint_tab.setChecked(True)
        self._layout.addLayout(tabs_row)

        self._pages = QStackedWidget()
        self._pages.addWidget(self._build_joint_page(self._joint_names))
        self._pages.addWidget(self._build_cartesian_page())
        self._layout.addWidget(self._pages)

        self._stop = QPushButton("Detener")
        self._stop.clicked.connect(self.stop_requested.emit)
        self._layout.addWidget(self._stop)

        self._layout.addWidget(QLabel("Puntos guardados"))
        save_row = QHBoxLayout()
        self.name_edit = QLineEdit()
        self.name_edit.setPlaceholderText("Nombre del punto (p. ej. Punto1)")
        save_row.addWidget(self.name_edit, 1)
        self.save_button = QPushButton("Guardar punto")
        self.save_button.setToolTip("Guarda la posición actual del gemelo/robot con este nombre")
        self.save_button.clicked.connect(self._on_save_clicked)
        save_row.addWidget(self.save_button)
        self._layout.addLayout(save_row)

        self.home_button = QPushButton("Ir a cero (todas las articulaciones)")
        self.home_button.setToolTip("Lleva las seis articulaciones a cero")
        self.home_button.clicked.connect(self.go_home_requested.emit)
        self._layout.addWidget(self.home_button)
        self._add_stretch()

    # ------------------------------------------------------------------ páginas
    def _build_step_bar(
        self,
        title: str,
        values: tuple[int, ...],
        default: int,
        suffix: str,
        tooltip: str,
        on_selected,
    ) -> tuple[QHBoxLayout, dict[int, QPushButton]]:
        """Barra de selección de paso fijo (sin entrada libre), compartida entre modos."""
        row = QHBoxLayout()
        row.setSpacing(4)
        label = QLabel(title)
        label.setToolTip(tooltip)
        row.addWidget(label)
        group = QButtonGroup(self)
        group.setExclusive(True)
        buttons: dict[int, QPushButton] = {}
        for value in values:
            btn = QPushButton(f"{value}{suffix}")
            btn.setObjectName("SegmentButton")
            btn.setCheckable(True)
            btn.setChecked(value == default)
            btn.setToolTip(tooltip)
            btn.clicked.connect(lambda _checked=False, v=value: on_selected(v))
            group.addButton(btn, value)
            row.addWidget(btn, 1)
            buttons[value] = btn
        return row, buttons

    def _build_joint_page(self, joint_names: tuple[str, ...]) -> QWidget:
        """Página articular: barra de pasos fijos en grados enteros y filas J1..J6."""
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 4, 0, 0)
        layout.setSpacing(6)

        step_row, self._joint_step_buttons = self._build_step_bar(
            "Paso:",
            self.JOINT_STEPS_DEG,
            self._joint_step_value,
            "°",
            "Paso fijo por pulsación en grados enteros",
            self.set_step_deg,
        )
        layout.addLayout(step_row)

        grid = QGridLayout()
        grid.setHorizontalSpacing(6)
        grid.setVerticalSpacing(6)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(2, 1)
        self._joint_buttons: dict[tuple[int, int], HoldButton] = {}
        self._joint_value_labels: list[QLabel] = []
        for index, name in enumerate(joint_names):
            minus = HoldButton(f"{name}−")
            minus.setObjectName("JogAxisButton")
            minus.setToolTip(f"Mover {name} en sentido negativo ({self._joint_step_value}° por clic)")
            minus.clicked.connect(lambda _checked=False, idx=index: self._emit_joint(idx, -1.0))
            minus.hold_started.connect(lambda idx=index: self._emit_joint_hold(idx, -1))
            minus.hold_stopped.connect(self.jog_hold_stopped.emit)

            val_label = QLabel("—")
            val_label.setObjectName("Mono")
            val_label.setAlignment(Qt.AlignmentFlag.AlignCenter)

            plus = HoldButton(f"{name}+")
            plus.setObjectName("JogAxisButton")
            plus.setToolTip(f"Mover {name} en sentido positivo ({self._joint_step_value}° por clic)")
            plus.clicked.connect(lambda _checked=False, idx=index: self._emit_joint(idx, 1.0))
            plus.hold_started.connect(lambda idx=index: self._emit_joint_hold(idx, 1))
            plus.hold_stopped.connect(self.jog_hold_stopped.emit)

            grid.addWidget(minus, index, 0)
            grid.addWidget(val_label, index, 1)
            grid.addWidget(plus, index, 2)
            self._joint_buttons[(index, -1)] = minus
            self._joint_buttons[(index, 1)] = plus
            self._joint_value_labels.append(val_label)

        # Alias para compatibilidad de pruebas sobre el primer eje.
        self._minus = self._joint_buttons[(0, -1)]
        self._plus = self._joint_buttons[(0, 1)]
        layout.addLayout(grid)
        layout.addStretch(1)
        return page

    def _build_cartesian_page(self) -> QWidget:
        """Página de coordenadas: Usuario/Herramienta, paso fijo (1/5/10) y filas X..RZ."""
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 4, 0, 0)
        layout.setSpacing(6)

        frame_row = QHBoxLayout()
        frame_row.setSpacing(4)
        self._frame_group = QButtonGroup(self)
        self._frame_group.setExclusive(True)
        self._user_frame_btn = QPushButton("Global")
        self._user_frame_btn.setObjectName("SegmentButton")
        self._user_frame_btn.setCheckable(True)
        self._user_frame_btn.setChecked(True)
        self._user_frame_btn.setToolTip(
            "Mover respecto al sistema de coordenadas global (base del robot)"
        )
        self._tool_frame_btn = QPushButton("Herramienta")
        self._tool_frame_btn.setObjectName("SegmentButton")
        self._tool_frame_btn.setCheckable(True)
        self._tool_frame_btn.setToolTip(
            "Mover respecto al sistema de coordenadas local del efector final"
        )
        self._frame_buttons = {
            self.FRAME_USER: self._user_frame_btn,
            self.FRAME_TOOL: self._tool_frame_btn,
        }
        for frame_id, btn in self._frame_buttons.items():
            btn.clicked.connect(lambda _checked=False, f=frame_id: self.set_reference_frame(f))
            self._frame_group.addButton(btn)
            frame_row.addWidget(btn, 1)
        layout.addLayout(frame_row)

        step_row, self._cart_step_buttons = self._build_step_bar(
            "Paso:",
            self.CARTESIAN_STEPS_MM,
            self._cart_step_value,
            "",
            "Paso fijo por pulsación: 1, 5 o 10 mm para X/Y/Z (y 1°, 5° o 10° para RX/RY/RZ)",
            self.set_cartesian_step_mm,
        )
        unit_hint = QLabel("mm/°")
        unit_hint.setObjectName("SectionLabel")
        step_row.addWidget(unit_hint)
        layout.addLayout(step_row)

        grid = QGridLayout()
        grid.setHorizontalSpacing(6)
        grid.setVerticalSpacing(6)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(2, 1)
        self._axis_buttons: dict[tuple[str, int], HoldButton] = {}
        self._cart_value_labels: dict[str, QLabel] = {}
        for row, axis in enumerate(self.CARTESIAN_AXES_ORDER):
            minus = HoldButton(f"{axis}−")
            minus.setObjectName("JogAxisButton")
            minus.setToolTip(
                f"Mover en {axis} negativo. Mantener pulsado mueve de forma continua; al soltar, se detiene."
            )
            minus.clicked.connect(lambda _checked=False, a=axis: self._emit_cartesian(a, -1))
            minus.hold_started.connect(
                lambda a=axis: self.cartesian_jog_hold_started.emit(a, -1)
            )
            minus.hold_stopped.connect(self.jog_hold_stopped.emit)

            val_label = QLabel("—")
            val_label.setObjectName("Mono")
            val_label.setAlignment(Qt.AlignmentFlag.AlignCenter)

            plus = HoldButton(f"{axis}+")
            plus.setObjectName("JogAxisButton")
            plus.setToolTip(
                f"Mover en {axis} positivo. Mantener pulsado mueve de forma continua; al soltar, se detiene."
            )
            plus.clicked.connect(lambda _checked=False, a=axis: self._emit_cartesian(a, 1))
            plus.hold_started.connect(
                lambda a=axis: self.cartesian_jog_hold_started.emit(a, 1)
            )
            plus.hold_stopped.connect(self.jog_hold_stopped.emit)

            grid.addWidget(minus, row, 0)
            grid.addWidget(val_label, row, 1)
            grid.addWidget(plus, row, 2)
            self._axis_buttons[(axis, -1)] = minus
            self._axis_buttons[(axis, 1)] = plus
            self._cart_value_labels[axis] = val_label
        layout.addLayout(grid)

        self._cartesian_notice = QLabel("")
        self._cartesian_notice.setObjectName("SectionLabel")
        self._cartesian_notice.setWordWrap(True)
        self._cartesian_notice.setVisible(False)
        layout.addWidget(self._cartesian_notice)
        layout.addStretch(1)
        return page

    # ------------------------------------------------------------------ API
    def joint_index(self) -> int:
        return self._selected_joint_index

    def step_deg(self) -> float:
        return float(self._joint_step_value)

    def set_step_deg(self, value: int) -> None:
        step = int(value)
        if step not in self.JOINT_STEPS_DEG:
            raise ValueError(f"joint step must be one of {self.JOINT_STEPS_DEG}, got {value!r}")
        self._joint_step_value = step
        self._joint_step_buttons[step].setChecked(True)

    def cartesian_step_mm(self) -> float:
        return float(self._cart_step_value)

    def set_cartesian_step_mm(self, value: int) -> None:
        step = int(value)
        if step not in self.CARTESIAN_STEPS_MM:
            raise ValueError(
                f"cartesian step must be one of {self.CARTESIAN_STEPS_MM}, got {value!r}"
            )
        self._cart_step_value = step
        self._cart_step_buttons[step].setChecked(True)

    def reference_frame(self) -> str:
        """Sistema de referencia activo: ``"user"`` (global) o ``"tool"`` (herramienta)."""
        return self._reference_frame

    def set_reference_frame(self, frame: str) -> None:
        key = str(frame).strip().lower()
        if key not in self.FRAMES:
            raise ValueError(f"unknown reference frame {frame!r}; expected one of {self.FRAMES}")
        changed = key != self._reference_frame
        self._reference_frame = key
        self._frame_buttons[key].setChecked(True)
        if changed:
            self.jog_hold_stopped.emit()

    def mode(self) -> str:
        """Modo activo: ``"joint"`` o ``"cartesian"``."""
        return self.MODES[max(0, self._pages.currentIndex())]

    def set_mode(self, mode: str) -> None:
        if mode not in self.MODES:
            raise ValueError(f"unknown jog mode {mode!r}; expected one of {self.MODES}")
        self._on_mode_changed(self.MODES.index(mode))

    def set_joint_angles(self, angles_deg) -> None:
        """Actualiza los ángulos actuales de J1..J6 en la pestaña de articulaciones."""
        if angles_deg is None:
            for label in self._joint_value_labels:
                label.setText("—")
            return
        for label, value in zip(self._joint_value_labels, angles_deg):
            label.setText(f"{float(value):+.1f}°")

    def set_cartesian_pose(self, xyz_mm, rpy_deg=None) -> None:
        """Enseña la pose actual del extremo en las filas X/Y/Z (mm) y RX/RY/RZ (°)."""
        if xyz_mm is None:
            for label in self._cart_value_labels.values():
                label.setText("—")
            self._last_cartesian_text = (
                "Extremo: sin posición (hace falta el modelo y una lectura real)"
            )
            return
        x, y, z = (float(value) for value in xyz_mm)
        self._cart_value_labels["X"].setText(f"{x:+.1f} mm")
        self._cart_value_labels["Y"].setText(f"{y:+.1f} mm")
        self._cart_value_labels["Z"].setText(f"{z:+.1f} mm")
        if rpy_deg is None:
            for key in ("RX", "RY", "RZ"):
                self._cart_value_labels[key].setText("—")
            self._last_cartesian_text = f"Extremo: X {x:+.1f}  Y {y:+.1f}  Z {z:+.1f} mm"
            return
        rx, ry, rz = (float(value) for value in rpy_deg)
        self._cart_value_labels["RX"].setText(f"{rx:+.1f}°")
        self._cart_value_labels["RY"].setText(f"{ry:+.1f}°")
        self._cart_value_labels["RZ"].setText(f"{rz:+.1f}°")
        self._last_cartesian_text = (
            f"Extremo: X {x:+.1f}  Y {y:+.1f}  Z {z:+.1f} mm · "
            f"RX {rx:+.1f}  RY {ry:+.1f}  RZ {rz:+.1f}°"
        )

    def set_cartesian_position(self, xyz_mm) -> None:
        """Compatibilidad: actualiza X/Y/Z dejando RX/RY/RZ sin lectura explícita."""
        self.set_cartesian_pose(xyz_mm, None)

    def cartesian_position_text(self) -> str:
        return self._last_cartesian_text

    def cartesian_notice_text(self) -> str:
        return self._cartesian_notice.text()

    def apply_policy(self, policy: UiPolicy) -> None:
        allowed = policy.can_jog()
        for button in self._joint_buttons.values():
            button.setEnabled(allowed)
        for button in self._joint_step_buttons.values():
            button.setEnabled(allowed)
        self.home_button.setEnabled(allowed)
        self.save_button.setEnabled(policy.state.model_loaded or policy.state.has_session)
        self._stop.setEnabled(policy.state.mode == "CONNECTED" and policy.state.has_session)
        for tab in self._mode_tabs:
            tab.setEnabled(allowed)
        # El cartesiano resuelve la cinemática inversa: sin modelo cargado no hay a dónde mover.
        cartesian_allowed = allowed and policy.state.model_loaded
        for button in self._axis_buttons.values():
            button.setEnabled(cartesian_allowed)
        for button in self._cart_step_buttons.values():
            button.setEnabled(cartesian_allowed)
        for button in self._frame_buttons.values():
            button.setEnabled(cartesian_allowed)
        if not allowed or policy.state.model_loaded:
            self._cartesian_notice.setText("")
        else:
            self._cartesian_notice.setText(
                "El jogging en coordenadas necesita el modelo del robot cargado: la pose se "
                "resuelve con cinemática inversa."
            )
        self._cartesian_notice.setVisible(bool(self._cartesian_notice.text()))
        # El aviso explica qué va a pasar (simulación) o por qué está bloqueado; nunca queda mudo.
        reason = policy.jog_reason()
        self._notice.setText(reason)
        self._notice.setVisible(bool(reason))
        self._notice.setObjectName("ChipOffline" if policy.simulation else "ChipAttention")

    def _on_save_clicked(self) -> None:
        name = self.name_edit.text().strip()
        if not name:
            self._notice.setText("Escribe un nombre para el punto antes de guardarlo.")
            self._notice.setObjectName("ChipAttention")
            self._notice.setVisible(True)
            return
        self.waypoint_save_requested.emit(name)

    def clear_name(self) -> None:
        self.name_edit.clear()

    def _on_mode_changed(self, index: int) -> None:
        """Cambiar de pestaña **detiene** lo que hubiera en marcha: nadie mueve sin botón pulsado."""
        idx = max(0, min(len(self._mode_tabs) - 1, int(index)))
        self._mode_tabs[idx].setChecked(True)
        self._pages.setCurrentIndex(idx)
        self.jog_hold_stopped.emit()

    def _emit_joint(self, index: int, sign: float) -> None:
        self._selected_joint_index = int(index)
        self.jog_requested.emit(int(index), sign * self.step_deg())

    def _emit_joint_hold(self, index: int, sign: int) -> None:
        """Mantener pulsado: la aplicación repite el paso mientras siga pulsado (`D-88`)."""
        self._selected_joint_index = int(index)
        self.jog_hold_started.emit(int(index), 1 if sign > 0 else -1)

    def _emit_cartesian(self, axis: str, sign: int) -> None:
        """Un clic: un paso en coordenadas de ``sign × paso`` en ``axis``."""
        self.cartesian_jog_requested.emit(axis, float(sign) * self.cartesian_step_mm())


class WaypointsPanel(PanelBase):
    """`S7b`: lista de **puntos guardados** (posiciones con nombre) de la barra lateral izquierda.

    Muestra lo que hay guardado y permite ir a un punto o borrarlo. Guardar se hace desde Jogging,
    que es donde se coloca el brazo.
    """

    title = "Puntos"
    icon_name = "ic_waypoint"

    jump_requested = Signal(str)
    delete_requested = Signal(str)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._list = QListWidget()
        self._list.setToolTip("Doble clic para llevar el gemelo/robot a ese punto")
        self._list.itemDoubleClicked.connect(lambda _item: self._emit_jump())
        self._layout.addWidget(self._list, 1)

        row = QHBoxLayout()
        self.jump_button = QPushButton("Ir a")
        self.jump_button.clicked.connect(self._emit_jump)
        row.addWidget(self.jump_button)
        self.delete_button = QPushButton("Eliminar")
        self.delete_button.clicked.connect(self._emit_delete)
        row.addWidget(self.delete_button)
        self._layout.addLayout(row)

        self._empty = QLabel(
            "Sin puntos guardados. Coloca el brazo en Jogging y pulsa «Guardar punto»."
        )
        self._empty.setObjectName("SectionLabel")
        self._empty.setWordWrap(True)
        self._layout.addWidget(self._empty)

    # ------------------------------------------------------------------ datos
    def set_waypoints(self, waypoints, message: str = "") -> None:
        """Reemplaza la lista. ``message`` explica algo (p. ej. un archivo ilegible)."""
        self._list.clear()
        for waypoint in waypoints:
            item = QListWidgetItem(waypoint.summary())
            item.setData(Qt.ItemDataRole.UserRole, waypoint.name)
            self._list.addItem(item)
        self._empty.setVisible(not waypoints)
        if message:
            self._empty.setText(message)
            self._empty.setVisible(True)

    def selected_name(self) -> str:
        item = self._list.currentItem()
        return "" if item is None else str(item.data(Qt.ItemDataRole.UserRole))

    def apply_policy(self, policy: UiPolicy) -> None:
        # Ir a un punto mueve el gemelo (simulación) o el robot (hardware): misma regla que jogging.
        self.jump_button.setEnabled(policy.can_jog() and self._list.count() > 0)
        self.delete_button.setEnabled(self._list.count() > 0)
        reason = policy.jog_reason()
        self._notice.setText(reason)
        self._notice.setVisible(bool(reason))
        self._notice.setObjectName("ChipOffline" if policy.simulation else "ChipAttention")

    def _emit_jump(self) -> None:
        name = self.selected_name()
        if name:
            self.jump_requested.emit(name)

    def _emit_delete(self) -> None:
        name = self.selected_name()
        if name:
            self.delete_requested.emit(name)


class CoordinatesPanel(PanelBase):
    """Panel «Coordenadas»: calcula IK desde X/Y/Z (mm) + RX/RY/RZ (°), verifica alcance, prueba y guarda puntos."""

    title = "Coordenadas"
    icon_name = "ic_tcp"

    read_current_requested = Signal()
    verify_requested = Signal(object)  # (x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg, position_only)
    move_requested = Signal(object)    # tuple[float, ...] (J1..J6 en grados)
    save_requested = Signal(str, object)  # (nombre, tuple[float, ...])

    def __init__(self, joint_names: tuple[str, ...] = ("J1", "J2", "J3", "J4", "J5", "J6"), parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._joint_names = tuple(joint_names)
        self._solved_deg: tuple[float, ...] | None = None
        self._policy = UiPolicy(state=RobotUiState())

        self.read_pose_button = QPushButton("Leer pose actual")
        self.read_pose_button.setToolTip(
            "Rellena X, Y, Z, RX, RY y RZ con la posición actual del gemelo o robot"
        )
        self.read_pose_button.clicked.connect(self.read_current_requested.emit)
        self._layout.addWidget(self.read_pose_button)

        form_grid = QGridLayout()
        form_grid.setSpacing(6)
        self._spins: dict[str, QDoubleSpinBox] = {}
        axes = (
            ("X", " mm", -2000.0, 2000.0, 0, 0),
            ("Y", " mm", -2000.0, 2000.0, 1, 0),
            ("Z", " mm", -2000.0, 2000.0, 2, 0),
            ("RX", "°", -180.0, 180.0, 0, 2),
            ("RY", "°", -180.0, 180.0, 1, 2),
            ("RZ", "°", -180.0, 180.0, 2, 2),
        )
        for key, suffix, lo, hi, row, col in axes:
            lbl = QLabel(key)
            spin = QDoubleSpinBox()
            spin.setRange(lo, hi)
            spin.setDecimals(2)
            spin.setSingleStep(5.0)
            spin.setSuffix(suffix)
            spin.valueChanged.connect(self._invalidate_solution)
            form_grid.addWidget(lbl, row, col)
            form_grid.addWidget(spin, row, col + 1)
            self._spins[key] = spin
        self._layout.addLayout(form_grid)

        self.position_only_check = QCheckBox("Solo posición (ignorar orientación)")
        self.position_only_check.setToolTip(
            "Si se marca, la cinemática inversa resuelve solo X, Y, Z dejando libre la orientación del extremo"
        )
        self.position_only_check.toggled.connect(self._on_position_only_toggled)
        self._layout.addWidget(self.position_only_check)

        self.verify_button = QPushButton("Verificar alcance (IK)")
        self.verify_button.setObjectName("Primary")
        self.verify_button.setToolTip(
            "Calcula los ángulos J1..J6 por cinemática inversa y comprueba límites del robot"
        )
        self.verify_button.clicked.connect(self._on_verify_clicked)
        self._layout.addWidget(self.verify_button)

        self._ik_status = QLabel("Pendiente de verificar")
        self._ik_status.setObjectName("SectionLabel")
        self._ik_status.setWordWrap(True)
        self._layout.addWidget(self._ik_status)

        angles_box = QGroupBox("Ángulos calculados (J1..J6)")
        angles_grid = QGridLayout(angles_box)
        angles_grid.setSpacing(4)
        self._angle_labels: list[QLabel] = []
        for idx, jname in enumerate(self._joint_names[:6]):
            lbl_name = QLabel(f"{jname}:")
            lbl_val = QLabel("—")
            lbl_val.setObjectName("Mono")
            lbl_val.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            angles_grid.addWidget(lbl_name, idx // 2, (idx % 2) * 2)
            angles_grid.addWidget(lbl_val, idx // 2, (idx % 2) * 2 + 1)
            self._angle_labels.append(lbl_val)
        self._layout.addWidget(angles_box)

        self.move_button = QPushButton("Ir a punto")
        self.move_button.setToolTip("Mueve el gemelo (simulación) o el robot conectado a la pose verificada")
        self.move_button.clicked.connect(self._on_move_clicked)
        self._layout.addWidget(self.move_button)

        save_row = QHBoxLayout()
        self.name_edit = QLineEdit()
        self.name_edit.setPlaceholderText("Nombre del punto (p. ej. PuntoIK)")
        self.name_edit.textChanged.connect(lambda _t: self._refresh_buttons())
        save_row.addWidget(self.name_edit, 1)
        self.save_button = QPushButton("Guardar punto")
        self.save_button.setToolTip("Guarda los ángulos verificados en el panel de Puntos")
        self.save_button.clicked.connect(self._on_save_clicked)
        save_row.addWidget(self.save_button)
        self._layout.addLayout(save_row)

        note = QLabel(
            "Tras editar coordenadas o cambiar orientación debes volver a pulsar «Verificar alcance (IK)» "
            "antes de mover o guardar el punto."
        )
        note.setObjectName("SectionLabel")
        note.setWordWrap(True)
        self._layout.addWidget(note)
        self._add_stretch()
        self._refresh_buttons()

    # ------------------------------------------------------------------ API
    def set_pose(
        self,
        x_mm: float,
        y_mm: float,
        z_mm: float,
        rx_deg: float,
        ry_deg: float,
        rz_deg: float,
    ) -> None:
        """Carga valores de pose en los campos sin disparar múltiples invalidaciones."""
        values = {
            "X": float(x_mm),
            "Y": float(y_mm),
            "Z": float(z_mm),
            "RX": float(rx_deg),
            "RY": float(ry_deg),
            "RZ": float(rz_deg),
        }
        for key, val in values.items():
            spin = self._spins[key]
            spin.blockSignals(True)
            spin.setValue(val)
            spin.blockSignals(False)
        self._invalidate_solution()

    def pose_values(self) -> tuple[float, float, float, float, float, float, bool]:
        return (
            float(self._spins["X"].value()),
            float(self._spins["Y"].value()),
            float(self._spins["Z"].value()),
            float(self._spins["RX"].value()),
            float(self._spins["RY"].value()),
            float(self._spins["RZ"].value()),
            bool(self.position_only_check.isChecked()),
        )

    def solved_angles(self) -> tuple[float, ...] | None:
        return self._solved_deg

    def set_verification_result(
        self,
        angles_deg: tuple[float, ...] | None,
        valid: bool,
        message: str,
    ) -> None:
        """Publica el resultado de verificación IK y habilita/bloquea Ir a y Guardar."""
        if valid and angles_deg is not None and len(angles_deg) == 6:
            self._solved_deg = tuple(float(v) for v in angles_deg)
            for lbl, deg_val in zip(self._angle_labels, self._solved_deg):
                lbl.setText(f"{deg_val:+.2f}°")
            self._ik_status.setText(message)
            self._ik_status.setObjectName("ChipOk")
        else:
            self._solved_deg = None
            for lbl in self._angle_labels:
                lbl.setText("—")
            self._ik_status.setText(message)
            self._ik_status.setObjectName("ChipError")
        style = self._ik_status.style()
        if style is not None:
            style.unpolish(self._ik_status)
            style.polish(self._ik_status)
        self._refresh_buttons()

    def clear_name(self) -> None:
        self.name_edit.clear()

    def apply_policy(self, policy: UiPolicy) -> None:
        self._policy = policy
        has_model = bool(policy.state.model_loaded)
        self.verify_button.setEnabled(has_model)
        self.read_pose_button.setEnabled(has_model)
        if not has_model:
            self.verify_button.setToolTip("Carga un modelo del robot para calcular la cinemática inversa")
        else:
            self.verify_button.setToolTip(
                "Calcula los ángulos J1..J6 por cinemática inversa y comprueba límites del robot"
            )
        self._refresh_buttons()

    # ------------------------------------------------------------------ interno
    def _on_position_only_toggled(self, checked: bool) -> None:
        for key in ("RX", "RY", "RZ"):
            self._spins[key].setEnabled(not checked)
        self._invalidate_solution()

    def _invalidate_solution(self) -> None:
        self._solved_deg = None
        for lbl in self._angle_labels:
            lbl.setText("—")
        self._ik_status.setText("Valores sin verificar: pulsa «Verificar alcance (IK)».")
        self._ik_status.setObjectName("SectionLabel")
        style = self._ik_status.style()
        if style is not None:
            style.unpolish(self._ik_status)
            style.polish(self._ik_status)
        self._refresh_buttons()

    def _refresh_buttons(self) -> None:
        verified = self._solved_deg is not None
        can_jog = self._policy.can_jog()
        self.move_button.setEnabled(verified and can_jog)
        if not verified:
            self.move_button.setToolTip("Verifica primero unas coordenadas válidas")
        elif not can_jog:
            self.move_button.setToolTip(self._policy.jog_reason() or "Movimiento no disponible")
        else:
            self.move_button.setToolTip(
                "Mueve el gemelo (simulación) o el robot conectado a la pose verificada"
            )
        has_name = bool(self.name_edit.text().strip())
        self.save_button.setEnabled(verified and has_name)

    def _on_verify_clicked(self) -> None:
        self.verify_requested.emit(self.pose_values())

    def _on_move_clicked(self) -> None:
        if self._solved_deg is not None:
            self.move_requested.emit(self._solved_deg)

    def _on_save_clicked(self) -> None:
        if self._solved_deg is not None:
            self.save_requested.emit(self.name_edit.text(), self._solved_deg)


class IoLedIndicator(QWidget):
    """Luminaria circular para entradas digitales: verde en ALTO, gris en BAJO o sin lectura."""

    def __init__(self, name: str, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._name = name
        self._state: bool | None = None
        self._theme = DEFAULT_THEME
        self.setFixedSize(28, 28)
        self.setAccessibleName(f"{name}: sin lectura")

    def state(self) -> bool | None:
        return self._state

    def is_high(self) -> bool:
        return self._state is True

    def set_state(self, value: bool | None) -> None:
        if self._state == value:
            return
        self._state = value
        estado = "sin lectura" if value is None else ("ALTO" if value else "BAJO")
        self.setAccessibleName(f"{self._name}: {estado}")
        self.update()

    def set_theme(self, theme: str) -> None:
        self._theme = theme
        self.update()

    def sizeHint(self) -> QSize:  # noqa: N802 - Qt naming convention
        return QSize(28, 28)

    def paintEvent(self, event) -> None:  # noqa: N802 - Qt naming convention
        super().paintEvent(event)
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        diameter = 20.0
        left = (self.width() - diameter) / 2.0
        top = (self.height() - diameter) / 2.0
        rect = QRectF(left, top, diameter, diameter)

        if self._state is True:
            fill = QColor(token("color-state-ok", self._theme))
            border = fill.darker(115)
        else:
            fill = QColor(token("color-border-subtle", self._theme))
            border = QColor(token("color-text-muted", self._theme))
            border.setAlpha(95)

        painter.setPen(QPen(border, 1.0))
        painter.setBrush(fill)
        painter.drawEllipse(rect)


class IoToggleSwitch(QAbstractButton):
    """Interruptor tipo cápsula OFF/ON para salidas digitales."""

    def __init__(self, name: str, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._channel_name = name
        self._theme = DEFAULT_THEME
        self.setCheckable(True)
        self.setFixedSize(68, 32)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self._sync_text(False)
        self.toggled.connect(self._sync_text)

    def _sync_text(self, checked: bool) -> None:
        label = "ON" if checked else "OFF"
        self.setText(label)
        self.setAccessibleName(f"{self._channel_name}: {label}")

    def setChecked(self, checked: bool) -> None:  # noqa: N802 - Qt naming convention
        super().setChecked(checked)
        self._sync_text(self.isChecked())

    def set_theme(self, theme: str) -> None:
        self._theme = theme
        self.update()

    def sizeHint(self) -> QSize:  # noqa: N802 - Qt naming convention
        return QSize(68, 32)

    def paintEvent(self, event) -> None:  # noqa: N802 - Qt naming convention
        del event
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        if not self.isEnabled():
            painter.setOpacity(0.55)

        pill = QRectF(2.0, 3.0, float(self.width() - 4), float(self.height() - 6))
        radius = pill.height() / 2.0
        checked = self.isChecked()

        track_color = QColor(
            token("color-state-ok" if checked else "color-text-muted", self._theme)
        )
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(track_color)
        painter.drawRoundedRect(pill, radius, radius)

        margin = 3.0
        knob_d = pill.height() - 2.0 * margin
        knob_x = (pill.right() - margin - knob_d) if checked else (pill.left() + margin)
        knob_rect = QRectF(knob_x, pill.top() + margin, knob_d, knob_d)
        knob_color = QColor(token("color-bg-surface", "light"))
        painter.setBrush(knob_color)
        painter.drawEllipse(knob_rect)

        font = QFont(self.font())
        font.setPixelSize(11)
        font.setBold(True)
        painter.setFont(font)
        text_color = (
            knob_color
            if self._theme == "light"
            else QColor(token("color-bg-base", "dark"))
        )
        painter.setPen(text_color)
        if checked:
            text_rect = QRectF(pill.left() + 6.0, pill.top(), knob_x - pill.left() - 7.0, pill.height())
        else:
            text_x = knob_x + knob_d + 1.0
            text_rect = QRectF(text_x, pill.top(), pill.right() - 6.0 - text_x, pill.height())
        painter.drawText(text_rect, int(Qt.AlignmentFlag.AlignCenter), "ON" if checked else "OFF")


class IoPanel(PanelBase):
    """`S9`: leer entradas con luminarias y forzar salidas con interruptores OFF/ON."""

    title = "E/S"
    icon_name = "ic_io"

    output_requested = Signal(int, bool)   # (id de salida 1..3, valor)

    OUTPUT_CHANNELS = (
        (1, "OUT1", "Salida digital 1 (DO_1)"),
        (2, "OUT2", "Salida digital 2 (DO_2)"),
        (3, "GRIPPER_OUT", "Salida de gripper (DO_3)"),
    )
    INPUT_CHANNELS = (
        (1, "IN1", "Entrada digital 1 (DI_1 · GPIO34)"),
        (2, "IN2", "Entrada digital 2 (DI_2 · GPIO35)"),
        (3, "GRIPPER_IN", "Entrada de gripper (DI_3 · GPIO36)"),
    )

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._theme = DEFAULT_THEME
        self._outputs: dict[int, IoToggleSwitch] = {}
        self._inputs: dict[int, IoLedIndicator] = {}
        self._input_texts: dict[int, str] = {iid: f"{name}: —" for iid, name, _ in self.INPUT_CHANNELS}
        self._input_rows: dict[int, QWidget] = {}

        self._outputs_heading = QLabel("Salidas (forzables)")
        self._layout.addWidget(self._outputs_heading)
        self._outputs_card = self._build_io_table(
            "DO",
            self.OUTPUT_CHANNELS,
            self._create_output_control,
        )
        self._layout.addWidget(self._outputs_card)

        self._inputs_heading = QLabel("Entradas (solo lectura)")
        self._layout.addWidget(self._inputs_heading)
        self._inputs_card = self._build_io_table(
            "DI",
            self.INPUT_CHANNELS,
            self._create_input_control,
        )
        self._layout.addWidget(self._inputs_card)
        self._add_stretch()

    def _create_output_control(self, output_id: int, name: str, _row: QWidget) -> IoToggleSwitch:
        switch = IoToggleSwitch(name)
        switch.toggled.connect(
            lambda checked, oid=output_id: self.output_requested.emit(oid, checked)
        )
        self._outputs[output_id] = switch
        return switch

    def _create_input_control(self, input_id: int, name: str, row: QWidget) -> IoLedIndicator:
        led = IoLedIndicator(name)
        led.setToolTip(f"{name}: —")
        row.setToolTip(f"{name}: —")
        self._inputs[input_id] = led
        self._input_rows[input_id] = row
        return led

    def _build_io_table(
        self,
        header_left: str,
        channels: tuple[tuple[int, str, str], ...],
        control_factory,
    ) -> QFrame:
        """Tabla compacta de dos columnas (`DO/DI` | `Estado`) sin columna de Alias."""
        card = QFrame()
        card.setObjectName("IoCard")
        card_layout = QVBoxLayout(card)
        card_layout.setContentsMargins(0, 0, 0, 0)
        card_layout.setSpacing(0)

        header = QWidget()
        header.setObjectName("IoHeader")
        header_layout = QHBoxLayout(header)
        header_layout.setContentsMargins(12, 8, 12, 8)
        header_layout.setSpacing(8)
        left_title = QLabel(header_left)
        left_title.setObjectName("IoHeaderLabel")
        right_title = QLabel("Estado")
        right_title.setObjectName("IoHeaderLabel")
        right_title.setFixedWidth(72)
        right_title.setAlignment(Qt.AlignmentFlag.AlignCenter)
        header_layout.addWidget(left_title, 1)
        header_layout.addWidget(right_title)
        card_layout.addWidget(header)

        last_idx = len(channels) - 1
        for idx, (channel_id, name, tooltip) in enumerate(channels):
            row = QWidget()
            row.setObjectName("IoRowLast" if idx == last_idx else "IoRow")
            row_layout = QHBoxLayout(row)
            row_layout.setContentsMargins(12, 7, 12, 7)
            row_layout.setSpacing(8)

            name_label = QLabel(name)
            name_label.setObjectName("Mono")
            name_label.setToolTip(tooltip)
            name_label.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Preferred)
            row_layout.addWidget(name_label, 1)

            control = control_factory(channel_id, name, row)
            holder = QWidget()
            holder.setFixedWidth(72)
            holder_layout = QHBoxLayout(holder)
            holder_layout.setContentsMargins(0, 0, 0, 0)
            holder_layout.setAlignment(Qt.AlignmentFlag.AlignCenter)
            holder_layout.addWidget(control)
            row_layout.addWidget(holder)

            card_layout.addWidget(row)
        return card

    def apply_theme(self, theme: str) -> None:
        self._theme = theme
        for switch in self._outputs.values():
            switch.set_theme(theme)
        for led in self._inputs.values():
            led.set_theme(theme)

    def apply_policy(self, policy: UiPolicy) -> None:
        allowed = policy.can_set_output()
        reason = policy.blocked_reason() if not allowed else ""
        for oid, name, tooltip in self.OUTPUT_CHANNELS:
            switch = self._outputs[oid]
            switch.setEnabled(allowed)
            switch.setToolTip(tooltip if allowed else reason)

    def input_text(self, input_id: int) -> str:
        return self._input_texts[input_id]

    def input_state(self, input_id: int) -> bool | None:
        return self._inputs[input_id].state()

    def update_from(self, snapshot: TelemetrySnapshot | None) -> None:
        if snapshot is None:
            for input_id, name, _ in self.INPUT_CHANNELS:
                text = f"{name}: —"
                self._input_texts[input_id] = text
                self._inputs[input_id].set_state(None)
                self._inputs[input_id].setToolTip(text)
                self._input_rows[input_id].setToolTip(text)
            return
        names = {iid: name for iid, name, _ in self.INPUT_CHANNELS}
        input_ids_by_name = {name: iid for iid, name in names.items()}
        output_ids_by_name = {name: oid for oid, name, _ in self.OUTPUT_CHANNELS}
        for name, value in snapshot.io_lines():
            if name in input_ids_by_name:
                input_id = input_ids_by_name[name]
                text = f"{name}: {'ALTO' if value else 'BAJO'}"
                self._input_texts[input_id] = text
                self._inputs[input_id].set_state(bool(value))
                self._inputs[input_id].setToolTip(text)
                self._input_rows[input_id].setToolTip(text)
            else:
                output_id = output_ids_by_name[name]
                switch = self._outputs[output_id]
                switch.blockSignals(True)
                switch.setChecked(bool(value))
                switch.blockSignals(False)


class DelayDelegate(QStyledItemDelegate):
    """Edita la duración de un delay **con doble clic**, dentro de la propia lista.

    Los pasos de punto no se editan aquí: lo que se cambia de un punto es su posición, y eso se hace
    moviendo el brazo y volviendo a guardarlo. El delay, en cambio, es un número y se edita en su
    sitio (`GUI-17`).
    """

    def createEditor(self, parent, option, index):  # noqa: N802 - Qt naming convention
        payload = index.data(Qt.ItemDataRole.UserRole)
        if not isinstance(payload, tuple) or not payload or payload[0] != "delay":
            return None
        editor = QSpinBox(parent)
        editor.setRange(1, 600_000)
        editor.setSingleStep(100)
        editor.setSuffix(" ms")
        editor.setToolTip("Duración de la espera (1 ms a 600 000 ms)")
        return editor

    def setEditorData(self, editor, index) -> None:  # noqa: N802 - Qt naming convention
        payload = index.data(Qt.ItemDataRole.UserRole)
        editor.setValue(int(payload[1]) if isinstance(payload, tuple) and payload else 500)

    def setModelData(self, editor, model, index) -> None:  # noqa: N802 - Qt naming convention
        value = int(editor.value())
        model.setData(index, ("delay", value), Qt.ItemDataRole.UserRole)
        model.setData(index, f"esperar {value} ms", Qt.ItemDataRole.DisplayRole)


class ProgramsPanel(PanelBase):
    """`S8`: construir la secuencia (puntos y delays), compilar, subir, ejecutar y simular.

    La secuencia se construye **con los puntos guardados** y con delays de duración editable. El
    panel guarda los pasos y avisa con :attr:`sequence_changed`; quien compila (la aplicación) los
    lee con :meth:`steps`. Los pasos referencian el punto **por nombre**: si el punto se vuelve a
    guardar, la secuencia usa el valor nuevo.
    """

    title = "Programas"
    icon_name = "ic_workflow"

    compile_requested = Signal()
    upload_requested = Signal()
    #: «Probar en el robot»: ejecuta la secuencia **sin** guardarla en la EEPROM (`D-88`).
    probe_requested = Signal()
    run_requested = Signal()
    pause_requested = Signal()
    resume_requested = Signal()
    stop_requested = Signal()
    simulate_requested = Signal()
    stop_simulation_requested = Signal()
    sequence_changed = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._steps: list[tuple] = []
        self._waypoints: dict[str, tuple[float, ...]] = {}

        self._layout.addWidget(QLabel("Secuencia (puntos y delays)"))
        add_row = QHBoxLayout()
        self.waypoint_combo = QComboBox()
        self.waypoint_combo.setToolTip("Puntos guardados en la barra lateral «Puntos»")
        add_row.addWidget(self.waypoint_combo, 1)
        self.add_waypoint_button = QPushButton("Añadir punto")
        self.add_waypoint_button.clicked.connect(self._on_add_waypoint)
        add_row.addWidget(self.add_waypoint_button)
        self._layout.addLayout(add_row)

        delay_row = QHBoxLayout()
        self.delay_spin = QSpinBox()
        self.delay_spin.setRange(1, 600_000)
        self.delay_spin.setSingleStep(100)
        self.delay_spin.setValue(500)
        self.delay_spin.setSuffix(" ms")
        self.delay_spin.setToolTip("Duración de la espera que se añadirá a la secuencia")
        delay_row.addWidget(self.delay_spin, 1)
        self.add_delay_button = QPushButton("Añadir delay")
        self.add_delay_button.clicked.connect(self._on_add_delay)
        delay_row.addWidget(self.add_delay_button)
        self._layout.addLayout(delay_row)

        # Gripper OUT (la salida neumática ON/OFF, `HW-09`): encender o apagar dentro de la secuencia.
        # Va como una instrucción `OUTPUT_SET` del programa (`workflow_format.md` §3, salida 3), así
        # que el robot la ejecuta en orden con los movimientos y las esperas.
        gripper_row = QHBoxLayout()
        self.gripper_combo = QComboBox()
        self.gripper_combo.addItems(["Encender gripper", "Apagar gripper"])
        self.gripper_combo.setToolTip("Estado que se pedirá a la salida GRIPPER OUT (GPIO27)")
        gripper_row.addWidget(self.gripper_combo, 1)
        self.add_gripper_button = QPushButton("Añadir gripper")
        self.add_gripper_button.clicked.connect(self._on_add_gripper)
        gripper_row.addWidget(self.add_gripper_button)
        self._layout.addLayout(gripper_row)

        # La secuencia es lo que el usuario edita: se lleva el espacio que sobra (factor 1) y tiene
        # una altura mínima útil para ver varios pasos. Doble clic edita el delay; arrastrar reordena.
        self._steps_list = QListWidget()
        self._steps_list.setMinimumHeight(200)
        self._steps_list.setItemDelegate(DelayDelegate(self._steps_list))
        self._steps_list.setDragDropMode(QListWidget.DragDropMode.InternalMove)
        self._steps_list.setDefaultDropAction(Qt.DropAction.MoveAction)
        self._steps_list.setSelectionMode(QListWidget.SelectionMode.SingleSelection)
        self._steps_list.setToolTip(
            "Doble clic en un delay para cambiar su duración · arrastra un paso para cambiar el orden"
        )
        self._steps_list.itemChanged.connect(self._on_item_changed)
        self._steps_list.model().rowsMoved.connect(lambda *_: self._on_steps_reordered())
        self._layout.addWidget(self._steps_list, 1)

        step_row = QHBoxLayout()
        self.remove_step_button = QPushButton("Quitar paso")
        self.remove_step_button.clicked.connect(self._on_remove_step)
        step_row.addWidget(self.remove_step_button)
        self.clear_steps_button = QPushButton("Limpiar")
        self.clear_steps_button.clicked.connect(self._on_clear_steps)
        step_row.addWidget(self.clear_steps_button)
        self._layout.addLayout(step_row)

        self._layout.addWidget(QLabel("Programa compilado"))
        self._summary = QLabel("sin compilar")
        self._summary.setObjectName("Mono")
        self._summary.setWordWrap(True)
        self._layout.addWidget(self._summary)

        self._list = QListWidget()
        self._list.setMaximumHeight(90)
        self._layout.addWidget(self._list)

        sim_row = QHBoxLayout()
        self.simulate_button = QPushButton("Simular en el gemelo")
        self.simulate_button.setToolTip("Reproduce la secuencia en pantalla: no envía nada al robot")
        self.simulate_button.clicked.connect(self.simulate_requested.emit)
        sim_row.addWidget(self.simulate_button)
        self.stop_simulation_button = QPushButton("Detener simulación")
        self.stop_simulation_button.clicked.connect(self.stop_simulation_requested.emit)
        sim_row.addWidget(self.stop_simulation_button)
        self._layout.addLayout(sim_row)

        grid = QGridLayout()
        self.compile_button = QPushButton("Compilar")
        self.compile_button.clicked.connect(self.compile_requested.emit)
        grid.addWidget(self.compile_button, 0, 0)
        self.upload_button = QPushButton("Subir a EEPROM")
        self.upload_button.clicked.connect(self.upload_requested.emit)
        grid.addWidget(self.upload_button, 0, 1)
        self.run_button = QPushButton("Ejecutar")
        self.run_button.clicked.connect(self.run_requested.emit)
        grid.addWidget(self.run_button, 1, 0)
        self.probe_button = QPushButton("Probar en el robot")
        self.probe_button.setToolTip(
            "Ejecuta la secuencia compilada en el robot **sin guardarla** en la EEPROM: sirve para "
            "probarla antes de decidir. El programa guardado no se toca."
        )
        self.probe_button.clicked.connect(self.probe_requested.emit)
        grid.addWidget(self.probe_button, 1, 1)
        self.pause_button = QPushButton("Pausar")
        self.pause_button.clicked.connect(self.pause_requested.emit)
        grid.addWidget(self.pause_button, 2, 0)
        self.resume_button = QPushButton("Reanudar")
        self.resume_button.clicked.connect(self.resume_requested.emit)
        grid.addWidget(self.resume_button, 2, 1)
        self.stop_button = QPushButton("Detener")
        self.stop_button.clicked.connect(self.stop_requested.emit)
        grid.addWidget(self.stop_button, 3, 0)
        self._layout.addLayout(grid)

        note = QLabel(
            "STOP reinicia: la próxima ejecución empieza por la primera instrucción. "
            "PAUSE termina la instrucción en curso y guarda el checkpoint. «Probar en el robot» mueve "
            "sin escribir la EEPROM; «Subir a EEPROM» guarda y «Ejecutar» corre lo guardado."
        )
        note.setObjectName("SectionLabel")
        note.setWordWrap(True)
        self._layout.addWidget(note)
        self._add_stretch()
        self._refresh_sequence()

    # ------------------------------------------------------------------ secuencia
    def set_waypoints(self, waypoints) -> None:
        """Rellena el selector con los puntos guardados (los pasos ya añadidos no se tocan)."""
        current = self.waypoint_combo.currentText()
        self._waypoints = {waypoint.name: waypoint.joint_deg for waypoint in waypoints}
        self.waypoint_combo.clear()
        self.waypoint_combo.addItems(list(self._waypoints))
        if current in self._waypoints:
            self.waypoint_combo.setCurrentText(current)
        self.add_waypoint_button.setEnabled(bool(self._waypoints))
        self._refresh_sequence()

    def steps(self) -> tuple[tuple, ...]:
        """Pasos de la secuencia: ``("waypoint", nombre)``, ``("delay", ms)`` o ``("gripper", 0|1)``."""
        return tuple(self._steps)

    def set_steps(self, steps) -> None:
        self._steps = [tuple(step) for step in steps]
        self._refresh_sequence()
        self.sequence_changed.emit()

    def waypoint_degrees(self, name: str):
        """Grados del punto guardado, o ``None`` si ya no existe."""
        return self._waypoints.get(name)

    def _on_add_waypoint(self) -> None:
        name = self.waypoint_combo.currentText().strip()
        if not name:
            return
        self._steps.append(("waypoint", name))
        self._refresh_sequence()
        self.sequence_changed.emit()

    def _on_add_delay(self) -> None:
        self._steps.append(("delay", int(self.delay_spin.value())))
        self._refresh_sequence()
        self.sequence_changed.emit()

    def _on_add_gripper(self) -> None:
        """Añade el encendido o el apagado del gripper, según el selector."""
        level = 1 if self.gripper_combo.currentIndex() == 0 else 0
        self._steps.append(("gripper", level))
        self._refresh_sequence()
        self.sequence_changed.emit()

    def _on_remove_step(self) -> None:
        row = self._steps_list.currentRow()
        if 0 <= row < len(self._steps):
            del self._steps[row]
            self._refresh_sequence()
            self.sequence_changed.emit()

    def _on_clear_steps(self) -> None:
        if self._steps:
            self._steps.clear()
            self._refresh_sequence()
            self.sequence_changed.emit()

    def _on_item_changed(self, _item) -> None:
        """El usuario editó un paso (la duración de un delay): se relee la lista."""
        self._sync_steps_from_list()

    def _on_steps_reordered(self) -> None:
        """El usuario arrastró un paso: el orden de la lista **es** el orden de la secuencia."""
        self._sync_steps_from_list()

    def _sync_steps_from_list(self) -> None:
        """Toma los pasos del orden real de la lista (tras editar o arrastrar).

        La lista es la fuente de verdad mientras se edita: así arrastrar para reordenar no exige
        reconstruir nada a mano y editar un delay tampoco.
        """
        steps: list[tuple] = []
        for row in range(self._steps_list.count()):
            payload = self._steps_list.item(row).data(Qt.ItemDataRole.UserRole)
            if isinstance(payload, tuple) and payload:
                steps.append(tuple(payload))
        if steps != self._steps:
            self._steps = steps
            self.sequence_changed.emit()

    def _refresh_sequence(self) -> None:
        self._steps_list.blockSignals(True)  # reconstruir la lista no es «editar un paso»
        self._steps_list.clear()
        for step in self._steps:
            if step[0] == "waypoint":
                degrees = self._waypoints.get(step[1])
                hint = "" if degrees is None else " · " + ", ".join(f"{v:+.1f}°" for v in degrees)
                item = QListWidgetItem(f"→ {step[1]}{hint}")
            elif step[0] == "gripper":
                item = QListWidgetItem(
                    "gripper OUT → encender" if int(step[1]) else "gripper OUT → apagar"
                )
            else:
                item = QListWidgetItem(f"esperar {int(step[1])} ms")
                item.setFlags(item.flags() | Qt.ItemFlag.ItemIsEditable)  # doble clic edita los ms
            item.setData(Qt.ItemDataRole.UserRole, tuple(step))
            self._steps_list.addItem(item)
        self._steps_list.blockSignals(False)
        self.remove_step_button.setEnabled(bool(self._steps))
        self.clear_steps_button.setEnabled(bool(self._steps))

    # ------------------------------------------------------------------ programa
    def set_program(self, summary: str, instructions: tuple[str, ...]) -> None:
        self._summary.setText(summary)
        self._list.clear()
        self._list.addItems(list(instructions))

    def set_simulating(self, simulating: bool) -> None:
        self.stop_simulation_button.setEnabled(simulating)

    def set_compiled_summary(self, text: str) -> None:
        """Muestra el resumen del programa compilado de la secuencia (`D-88`)."""
        self._summary.setText(text or "sin compilar")

    def apply_policy(self, policy: UiPolicy) -> None:
        self.compile_button.setEnabled(True)  # compilar es local: no toca el robot
        self.upload_button.setEnabled(policy.can_upload())
        self.run_button.setEnabled(policy.can_run())
        self.probe_button.setEnabled(policy.can_probe())
        self.pause_button.setEnabled(policy.can_pause())
        self.resume_button.setEnabled(policy.can_resume())
        self.stop_button.setEnabled(policy.can_stop())
        self.simulate_button.setEnabled(policy.can_simulate())
        self.add_waypoint_button.setEnabled(bool(self._waypoints))
        self.add_delay_button.setEnabled(True)
        # Editar la secuencia es local (no manda nada al robot hasta compilar/probar): el botón del
        # gripper se rige por los mismos interlocks que se aplican al mover.
        self.add_gripper_button.setEnabled(policy.can_jog())


_BLOCKS_REFERENCE: tuple[tuple[str, tuple[tuple[str, str], ...]], ...] = (
    (
        "Eventos",
        (
            ("Iniciar ejecución", "Punto de arranque bajo el cual se apilan los bloques ejecutables."),
        ),
    ),
    (
        "Movim.",
        (
            ("Mover a [punto]", "MoveJ sincronizado de las 6 articulaciones hacia un punto guardado."),
            ("Mover eje [J1..J6] a [ángulo]", "Mueve una sola articulación al ángulo en grados indicado."),
            ("Desplazar [eje] [delta] [marco]", "Desplaza el TCP en X/Y/Z (mm) o RX/RY/RZ (°) respecto a Usuario o Herramienta."),
            ("Velocidad [%]", "Fija el multiplicador global de velocidad (1–100 %, solo reduce los topes)."),
        ),
    ),
    (
        "Control",
        (
            ("Esperar [ms]", "Pausa la ejecución durante los milisegundos indicados."),
            ("Repetir [N] veces", "Ejecuta el bloque o pila interior exactamente N veces."),
            ("Si [condición] entonces", "Ejecuta el cuerpo interior solo cuando la condición es verdadera."),
            ("Si [condición] entonces / Sino", "Ejecuta la rama superior si se cumple la condición o la inferior si no."),
            ("Mientras [condición] hacer", "Repite el cuerpo interior mientras la condición siga verdadera."),
            ("Por siempre", "Repite continuamente hasta pulsar Detener o emergencia."),
        ),
    ),
    (
        "E/S",
        (
            ("Gripper [cerrar/abrir]", "Activa o desactiva la salida de pinza (GRIPPER_OUT)."),
            ("Salida [OUT1/OUT2/GRIPPER_OUT]", "Pone una salida digital en ON u OFF."),
            ("Esperar entrada [IN1/IN2/GRIPPER_IN]", "Espera hasta que la entrada alcance ALTO/BAJO o venza el tiempo límite."),
        ),
    ),
    (
        "LED y Stepper",
        (
            ("LED [aro] [R,G,B]", "Fija el color RGB de los aros inferior, superior o ambos."),
            ("Stepper [pasos] a [vel]", "Mueve el motor paso a paso de forma relativa (pasos y pasos/seg)."),
        ),
    ),
    (
        "Variab.",
        (
            ("Fijar [var] a [valor]", "Guarda un número o resultado de expresión dentro de la variable."),
            ("sumar a [var] [delta]", "Suma (o resta si es negativo) el valor indicado a la variable."),
        ),
    ),
    (
        "Operad.",
        (
            ("Aritmética (+, -, ×, ÷, %)", "Calcula operaciones matemáticas con números, variables o sensores."),
            ("Aleatorio [mín .. máx]", "Genera un número entero aleatorio dentro del rango indicado."),
            ("Posición actual [J1..J6 / X..Z]", "Lee en vivo el ángulo articular (°) o coordenada TCP (mm)."),
            ("Comparación (=, ≠, <, ≤, >, ≥)", "Compara dos expresiones numéricas y devuelve verdadero o falso."),
            ("Lógica (Y, O, NO) / Entrada ALTO", "Combina condiciones booleanas y lee entradas digitales."),
        ),
    ),
)

_PYTHON_REFERENCE: tuple[tuple[str, tuple[tuple[str, str], ...]], ...] = (
    (
        "Conexión y ciclo (reddobotics)",
        (
            ("HRV2.connect()", "Obtiene la instancia del robot en el sandbox (gemelo en Simular o hardware en Ejecutar)."),
            ("robot.run() / robot.probe()", "Confirma el cierre/ejecución del script (compatible con ejecución línea a línea)."),
            ("with robot.repeat(n):", "Repite N veces el bloque interior (equivalente a un bucle for)."),
        ),
    ),
    (
        "Movimiento (HRV2)",
        (
            ("robot.move_to(punto, speed_pct=None)", "MoveJ hacia un punto guardado por nombre o Waypoint."),
            ("robot.move_joints([j1..j6], speed_pct=None)", "MoveJ sincronizado a 6 ángulos en grados."),
            ("robot.move_joint(eje, grados, speed_pct=None)", "Mueve una articulación ('J1'..'J6' o 1..6) al ángulo absoluto indicado."),
            ("robot.jog(eje, delta_deg, speed_pct=None)", "Desplaza una articulación de forma relativa desde su ángulo actual."),
            ("robot.move_cartesian(eje, delta, frame='user', speed_pct=None)", "Desplaza el TCP en X/Y/Z (mm) o RX/RY/RZ (°) respecto a 'user' o 'tool'."),
            ("robot.home()", "Lleva todas las articulaciones a los ceros de calibración (0°)."),
            ("robot.speed(percent)", "Fija el multiplicador global de velocidad (1–100 %, solo reduce topes)."),
        ),
    ),
    (
        "Lectura y esperas (HRV2)",
        (
            ("robot.position(unit='deg')", "Devuelve la tupla con las 6 posiciones actuales ('deg' o 'rad')."),
            ("robot.tcp_position()", "Devuelve un diccionario con X, Y, Z (mm) y J1..J6 (°)."),
            ("robot.input(canal)", "Lee True/False de 'IN1' (1), 'IN2' (2) o 'GRIPPER_IN' (3)."),
            ("robot.wait(seconds)", "Pausa la ejecución durante los segundos indicados (0–600 s)."),
            ("robot.wait_input(canal, expected=True, timeout_s=5.0)", "Espera a que la entrada coincida o agote timeout_s."),
        ),
    ),
    (
        "Salidas, LED y stepper (HRV2)",
        (
            ("robot.gripper(closed=True)", "Cierra (True) o abre (False) la pinza neumática (GRIPPER_OUT)."),
            ("robot.output(canal, on=True)", "Activa o desactiva 'OUT1' (1), 'OUT2' (2) o 'GRIPPER_OUT' (3)."),
            ("robot.led(color, ring='both')", "Fija color '#RRGGBB' o (r, g, b) en 'lower', 'upper' o 'both'."),
            ("robot.stepper(steps, speed_steps_s=400)", "Mueve el motor paso a paso relativo en pasos y pasos/seg."),
        ),
    ),
    (
        "Librerías",
        tuple((name, "") for name in _PYTHON_ALLOWED_MODULES),
    ),
)


def _make_icon_button(
    icons: IconSet, icon_name: str, accessible_name: str, tooltip: str
) -> QPushButton:
    """Crea un botón compacto solo con ícono, accesible y con *tooltip*."""
    btn = QPushButton("")
    btn.setObjectName("BlockIconBtn")
    btn.setIcon(icons.qicon(icon_name, 16))
    btn.setIconSize(QSize(16, 16))
    btn.setFixedSize(30, 26)
    btn.setAccessibleName(accessible_name)
    btn.setToolTip(tooltip)
    return btn


def _build_reference_menu(
    parent: QWidget, sections: tuple[tuple[str, tuple[tuple[str, str], ...]], ...]
) -> QMenu:
    """Construye el menú desplegable con submenús categorizados de ayuda."""
    menu = QMenu(parent)
    menu.setToolTipsVisible(True)
    for category, entries in sections:
        sub = menu.addMenu(category)
        sub.setToolTipsVisible(True)
        for signature, summary in entries:
            label = f"{signature}  —  {summary}" if summary else signature
            act = sub.addAction(label)
            if summary:
                act.setToolTip(summary)
    return menu


def _clamp_rgb_tuple(rgb: tuple[int, int, int]) -> tuple[int, int, int]:
    return (
        max(0, min(255, int(rgb[0]))),
        max(0, min(255, int(rgb[1]))),
        max(0, min(255, int(rgb[2]))),
    )


def _format_rgb_short(rgb: tuple[int, int, int]) -> str:
    r, g, b = rgb
    if r == 0 and g == 0 and b == 0:
        return "apagado"
    return f"#{r:02X}{g:02X}{b:02X}"


class _SplitRgbCircle(QWidget):
    """Círculo partido verticalmente: mitad izquierda = aro inferior, mitad derecha = aro superior."""

    def __init__(self, parent: QWidget | None = None, diameter: int = 24) -> None:
        super().__init__(parent)
        self._diameter = int(diameter)
        self._lower: tuple[int, int, int] = (0, 0, 0)
        self._upper: tuple[int, int, int] = (0, 0, 0)
        self._theme = DEFAULT_THEME
        size = self._diameter + 4
        self.setFixedSize(size, size)

    def lower_color(self) -> tuple[int, int, int]:
        return self._lower

    def upper_color(self) -> tuple[int, int, int]:
        return self._upper

    def set_colors(
        self, lower: tuple[int, int, int], upper: tuple[int, int, int]
    ) -> None:
        new_lower = _clamp_rgb_tuple(lower)
        new_upper = _clamp_rgb_tuple(upper)
        if self._lower == new_lower and self._upper == new_upper:
            return
        self._lower = new_lower
        self._upper = new_upper
        self.update()

    def set_theme(self, theme: str) -> None:
        self._theme = theme
        self.update()

    def sizeHint(self) -> QSize:  # noqa: N802 - Qt naming convention
        size = self._diameter + 4
        return QSize(size, size)

    def _fill_color(self, rgb: tuple[int, int, int]) -> QColor:
        if rgb == (0, 0, 0):
            # LED apagado: gris carbón sutil para distinguirse del fondo en tema claro y oscuro.
            return QColor("#252B36")
        return QColor(rgb[0], rgb[1], rgb[2])

    def paintEvent(self, event) -> None:  # noqa: N802 - Qt naming convention
        super().paintEvent(event)
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        d = float(self._diameter)
        left = (self.width() - d) / 2.0
        top = (self.height() - d) / 2.0
        rect = QRectF(left, top, d, d)

        # Mitad izquierda (90° -> 270°, sentido antihorario): aro inferior.
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(self._fill_color(self._lower))
        painter.drawPie(rect, 90 * 16, 180 * 16)

        # Mitad derecha (270° -> 90°, sentido antihorario): aro superior.
        painter.setBrush(self._fill_color(self._upper))
        painter.drawPie(rect, -90 * 16, 180 * 16)

        # Línea divisoria vertical y borde exterior nítidos (visibles incluso con blanco o apagado).
        border = QColor(token("color-text-muted", self._theme))
        border.setAlpha(185)
        painter.setPen(QPen(border, 1.25))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        cx = rect.center().x()
        painter.drawLine(QPointF(cx, rect.top() + 0.5), QPointF(cx, rect.bottom() - 0.5))
        painter.drawEllipse(rect)


class RgbRingsIndicator(QWidget):
    """Indicador visual de los aros RGB: círculo partido verticalmente (izq. inferior / der. superior)."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("BlockLiveInline")
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(5)

        title = QLabel("Aros RGB:")
        title.setObjectName("SectionLabel")
        layout.addWidget(title)

        left_lbl = QLabel("Inf")
        left_lbl.setObjectName("Meta")
        left_lbl.setToolTip("Mitad izquierda: aro inferior (LEDs 1–40)")
        layout.addWidget(left_lbl)

        self.circle = _SplitRgbCircle(self, diameter=22)
        layout.addWidget(self.circle)

        right_lbl = QLabel("Sup")
        right_lbl.setObjectName("Meta")
        right_lbl.setToolTip("Mitad derecha: aro superior (LEDs 41–65)")
        layout.addWidget(right_lbl)

        self._lower: tuple[int, int, int] = (0, 0, 0)
        self._upper: tuple[int, int, int] = (0, 0, 0)
        self._refresh_text()

    def lower_color(self) -> tuple[int, int, int]:
        return self._lower

    def upper_color(self) -> tuple[int, int, int]:
        return self._upper

    def set_colors(
        self, lower: tuple[int, int, int], upper: tuple[int, int, int]
    ) -> None:
        self._lower = _clamp_rgb_tuple(lower)
        self._upper = _clamp_rgb_tuple(upper)
        self.circle.set_colors(self._lower, self._upper)
        self._refresh_text()

    def set_ring_color(self, ring: int, red: int, green: int, blue: int) -> None:
        """Actualiza aro 0 (inferior/izq.), 1 (superior/der.) o 2 (ambos)."""
        color = _clamp_rgb_tuple((red, green, blue))
        r_idx = int(ring)
        if r_idx == 0:
            self.set_colors(color, self._upper)
        elif r_idx == 1:
            self.set_colors(self._lower, color)
        else:
            self.set_colors(color, color)

    def reset(self) -> None:
        self.set_colors((0, 0, 0), (0, 0, 0))

    def apply_theme(self, theme: str) -> None:
        self.circle.set_theme(theme)

    def _refresh_text(self) -> None:
        low_txt = _format_rgb_short(self._lower)
        up_txt = _format_rgb_short(self._upper)
        tip = (
            "Aros RGB del robot\n"
            f"Izquierda (aro inferior): {low_txt} ({self._lower[0]}, {self._lower[1]}, {self._lower[2]})\n"
            f"Derecha (aro superior): {up_txt} ({self._upper[0]}, {self._upper[1]}, {self._upper[2]})"
        )
        self.setToolTip(tip)
        self.circle.setToolTip(tip)
        self.setAccessibleName(
            f"Aros RGB: inferior {low_txt}, superior {up_txt}"
        )


class _SimulatedInputsStrip(QWidget):
    """Controles compactos para simular entradas digitales (`IN1`/`IN2`/`GRIPPER_IN`) offline."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("BlockLiveInline")
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(6)
        lbl = QLabel("Entradas simuladas:")
        lbl.setObjectName("SectionLabel")
        layout.addWidget(lbl)
        self._buttons: dict[int, QPushButton] = {}
        for input_id, label in ((1, "IN1"), (2, "IN2"), (3, "GRIPPER_IN")):
            btn = QPushButton(f"{label}: BAJO")
            btn.setObjectName("BlockSimInputBtn")
            btn.setCheckable(True)
            btn.setCursor(Qt.CursorShape.PointingHandCursor)
            btn.setToolTip(f"Simula la entrada digital {label} en ALTO/BAJO durante la simulación")
            btn.toggled.connect(
                lambda checked, b=btn, text=label: b.setText(
                    f"{text}: {'ALTO' if checked else 'BAJO'}"
                )
            )
            layout.addWidget(btn)
            self._buttons[input_id] = btn

    def values(self) -> dict[int, bool]:
        return {idx: btn.isChecked() for idx, btn in self._buttons.items()}

    def set_value(self, input_id: int, high: bool) -> None:
        btn = self._buttons.get(int(input_id))
        if btn is not None:
            btn.setChecked(bool(high))


def _build_live_io_rgb_strip(
    parent: QWidget,
) -> tuple[QFrame, _SimulatedInputsStrip, RgbRingsIndicator]:
    """Barra única compartida: entradas simuladas a la izquierda (offline) y aros RGB a la derecha."""
    bar = QFrame(parent)
    bar.setObjectName("BlockLiveStrip")
    layout = QHBoxLayout(bar)
    layout.setContentsMargins(6, 2, 8, 2)
    layout.setSpacing(8)
    sim_io = _SimulatedInputsStrip(bar)
    layout.addWidget(sim_io)
    layout.addStretch(1)
    rgb = RgbRingsIndicator(bar)
    layout.addWidget(rgb)
    return bar, sim_io, rgb


class BlocksPanel(PanelBase):
    """`S21`: editor visual de bloques arrastrables estilo Scratch/Blockly (`E8`).

    Los bloques son **datos** (`BlockWorkspace` / `BlockProgram`): el usuario arrastra piezas
    desde las categorías al lienzo cuadriculado y solo la pila conectada bajo «Iniciar ejecución»
    se traduce y compila por el mismo camino que Programas (`EDU-01`, `RBWF`), sin tocar la EEPROM
    (`EDU-02`).
    """

    title = "Bloques"
    icon_name = "ic_blocks"

    compile_requested = Signal()
    probe_requested = Signal()
    simulate_requested = Signal()
    stop_simulation_requested = Signal()
    save_requested = Signal()
    load_requested = Signal()
    blocks_changed = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._layout.setContentsMargins(6, 6, 6, 6)
        self._layout.setSpacing(4)
        self._waypoints: dict[str, tuple[float, ...]] = {}
        self._live_variables: dict[str, float] = {}
        self._simulating = False
        self._running_live = False
        self._last_policy: UiPolicy | None = None

        # --- Barra superior compacta de acciones y estado ---
        action_row = QHBoxLayout()
        action_row.setSpacing(6)
        self.compile_button = QPushButton("Compilar / Validar")
        self.compile_button.setObjectName("BlockActionBtn")
        self.compile_button.setToolTip(
            "Valida los bloques bajo «Iniciar ejecución»; compila a RBWF si es estático o "
            "prepara ejecución en vivo desde PC si usa variables o condicionales"
        )
        self.compile_button.clicked.connect(self.compile_requested.emit)
        action_row.addWidget(self.compile_button)

        self.simulate_button = QPushButton("Simular")
        self.simulate_button.setObjectName("BlockActionBtn")
        self.simulate_button.setToolTip(
            "Reproduce los bloques en el gemelo 3D: no envía nada al robot"
        )
        self.simulate_button.clicked.connect(self.simulate_requested.emit)
        action_row.addWidget(self.simulate_button)

        self.stop_simulation_button = QPushButton("Detener")
        self.stop_simulation_button.setObjectName("BlockActionBtn")
        self.stop_simulation_button.clicked.connect(self.stop_simulation_requested.emit)
        self.stop_simulation_button.setEnabled(False)
        action_row.addWidget(self.stop_simulation_button)

        self.probe_button = QPushButton("Probar en robot")
        self.probe_button.setObjectName("BlockActionPrimary")
        self.probe_button.setToolTip(
            "Ejecuta los bloques en el robot **sin guardarlos** en la EEPROM (staging)"
        )
        self.probe_button.clicked.connect(self.probe_requested.emit)
        action_row.addWidget(self.probe_button)
        action_row.addStretch(1)
        self._layout.addLayout(action_row)

        info_row = QHBoxLayout()
        info_row.setSpacing(6)
        self._icons = IconSet()
        self.save_button = _make_icon_button(
            self._icons, "ic_save", "Guardar", "Guardar programa de bloques (.json)"
        )
        self.save_button.clicked.connect(self.save_requested.emit)
        info_row.addWidget(self.save_button)

        self.load_button = _make_icon_button(
            self._icons, "ic_folder_open", "Abrir", "Abrir programa de bloques (.json)"
        )
        self.load_button.clicked.connect(self.load_requested.emit)
        info_row.addWidget(self.load_button)

        self.info_menu = _build_reference_menu(self, _BLOCKS_REFERENCE)
        self.info_button = _make_icon_button(
            self._icons,
            "ic_info",
            "Información",
            "Resumen de lo que hace cada instrucción de Bloques",
        )
        self.info_button.clicked.connect(
            lambda: self.info_menu.popup(
                self.info_button.mapToGlobal(QPoint(0, self.info_button.height()))
            )
        )
        info_row.addWidget(self.info_button)

        self._scope = QLabel("")
        self._scope.setObjectName("SectionLabel")
        self._scope.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self._summary = QLabel("sin compilar")
        self._summary.setObjectName("Mono")
        self._summary.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        info_row.addWidget(self._scope, 1)
        info_row.addWidget(self._summary)
        self._layout.addLayout(info_row)

        # --- Tira única: entradas simuladas (izquierda, solo offline) + aros RGB (derecha, siempre) ---
        self._io_rgb_bar, self._sim_io_bar, self.rgb_indicator = _build_live_io_rgb_strip(self)
        self._sim_input_buttons = self._sim_io_bar._buttons
        self._layout.addWidget(self._io_rgb_bar)

        self._var_bar = QFrame()
        self._var_bar.setObjectName("BlockLiveStrip")
        var_layout = QHBoxLayout(self._var_bar)
        var_layout.setContentsMargins(6, 3, 6, 3)
        var_layout.setSpacing(6)
        var_title = QLabel("Variables:")
        var_title.setObjectName("SectionLabel")
        var_layout.addWidget(var_title)
        self._var_label = QLabel("—")
        self._var_label.setObjectName("Mono")
        self._var_label.setWordWrap(True)
        var_layout.addWidget(self._var_label, 1)
        self._var_bar.setVisible(False)
        self._layout.addWidget(self._var_bar)

        # --- Lienzo visual Blockly (ocupa el 100 % del alto restante) ---
        self.editor = BlockVisualEditor()
        self.editor.workspace_changed.connect(self._on_workspace_changed)
        self._layout.addWidget(self.editor, 1)
        self._refresh_status()

    # ------------------------------------------------------------------ API
    def set_waypoints(self, waypoints) -> None:
        """Actualiza la lista de puntos guardados disponible en los combos de «Mover a»."""
        self._waypoints = {waypoint.name: waypoint.joint_deg for waypoint in waypoints}
        self.editor.scene.set_waypoints(tuple(self._waypoints))
        self._refresh_status()

    def workspace(self) -> BlockWorkspace:
        """Estado completo del lienzo (pila de inicio + pilas sueltas + posiciones + variables)."""
        return self.editor.scene.workspace()

    def set_workspace(self, workspace: BlockWorkspace, *, record_undo: bool = False) -> None:
        """Carga un lienzo completo en la escena."""
        self.editor.scene.set_workspace(workspace, record_undo=record_undo)
        self._refresh_status()

    def program(self) -> BlockProgram:
        """Solo la cadena conectada bajo «Iniciar ejecución» se compila y ejecuta."""
        return self.workspace().executable_program()

    def waypoint_degrees(self):
        """Mapa ``nombre → grados`` de los puntos conocidos, para traducir y simular."""
        return dict(self._waypoints)

    def set_compiled_summary(self, text: str) -> None:
        """Muestra el resumen del programa compilado de los bloques."""
        self._summary.setText(text or "sin compilar")

    def set_simulating(self, simulating: bool) -> None:
        """Habilita «Detener» mientras hay una simulación o ejecución en marcha."""
        self._simulating = bool(simulating)
        self.stop_simulation_button.setEnabled(self._simulating or self._running_live)

    def set_running_live(self, running: bool) -> None:
        """Habilita «Detener» mientras hay una ejecución en vivo en el robot."""
        self._running_live = bool(running)
        self.stop_simulation_button.setEnabled(self._simulating or self._running_live)

    def set_active_block_path(self, path: tuple | None) -> None:
        """Resalta visualmente en el lienzo el bloque que se está ejecutando."""
        self.editor.scene.set_active_block_path(path)

    def set_live_variables(self, values: dict[str, float]) -> None:
        """Actualiza el monitor en vivo de variables numéricas."""
        self._live_variables = {str(k): float(v) for k, v in values.items()}
        self._refresh_variable_monitor()

    def simulated_inputs(self) -> dict[int, bool]:
        """Estado actual de las entradas digitales simuladas (solo offline)."""
        return self._sim_io_bar.values()

    def set_simulated_input(self, input_id: int, high: bool) -> None:
        """Cambia programáticamente el estado de una entrada digital simulada."""
        self._sim_io_bar.set_value(input_id, high)

    def set_program(self, program: BlockProgram) -> None:
        """Sustituye la cadena ejecutable conectada bajo «Iniciar ejecución»."""
        current = self.workspace()
        start = current.start_stack() or default_workspace().start_stack()
        assert start is not None
        loose = tuple(s for s in current.stacks if not s.is_start)
        new_ws = BlockWorkspace(
            stacks=(CanvasStack(start.stack_id, start.x, start.y, True, program.blocks),) + loose,
            variables=current.variables,
        )
        self.editor.scene.set_workspace(new_ws, record_undo=True)
        self._refresh_status()

    def save_to_file(self, path) -> object:
        return save_workspace(path, self.workspace())

    def load_from_file(self, path) -> BlockWorkspace:
        loaded = load_workspace(path)
        self.editor.scene.set_workspace(loaded, record_undo=True)
        self._refresh_status()
        return loaded

    def set_rgb_rings(
        self, lower: tuple[int, int, int], upper: tuple[int, int, int]
    ) -> None:
        """Actualiza el indicador visual de los aros RGB (inferior/izquierda, superior/derecha)."""
        self.rgb_indicator.set_colors(lower, upper)

    def rgb_ring_colors(self) -> tuple[tuple[int, int, int], tuple[int, int, int]]:
        return (self.rgb_indicator.lower_color(), self.rgb_indicator.upper_color())

    def apply_theme(self, theme: str) -> None:
        self.editor.set_theme(theme)
        self.rgb_indicator.apply_theme(theme)
        self.save_button.setIcon(self._icons.qicon("ic_save", 16, theme=theme))
        self.load_button.setIcon(self._icons.qicon("ic_folder_open", 16, theme=theme))
        self.info_button.setIcon(self._icons.qicon("ic_info", 16, theme=theme))

    def _on_workspace_changed(self) -> None:
        self._refresh_status()
        self.set_compiled_summary("sin compilar")
        if self._last_policy is not None:
            self.apply_policy(self._last_policy)
        self.blocks_changed.emit()

    def _refresh_status(self) -> None:
        ws = self.workspace()
        prog = ws.executable_program()
        count = prog.instruction_count()
        loose = ws.loose_block_count()
        text = f"{count} instrucción(es) bajo «Iniciar ejecución»"
        if loose:
            text += f" · {loose} bloque(s) suelto(s) ignorado(s)"
        self._scope.setText(text)
        self._refresh_variable_monitor()

    def _refresh_variable_monitor(self) -> None:
        ws_vars = self.workspace().variables
        ws_set = set(ws_vars)
        if self._live_variables:
            self._live_variables = {k: v for k, v in self._live_variables.items() if k in ws_set}
        merged: dict[str, float] = {name: 0.0 for name in ws_vars}
        merged.update(self._live_variables)
        if not merged:
            self._var_bar.setVisible(False)
            self._var_label.setText("—")
            return
        parts: list[str] = []
        for name, val in merged.items():
            num_txt = (
                str(int(round(val)))
                if abs(val - round(val)) < 1e-9
                else f"{val:.3f}".rstrip("0").rstrip(".")
            )
            parts.append(f"{name} = {num_txt}")
        self._var_label.setText("   ·   ".join(parts))
        self._var_bar.setVisible(True)

    def apply_policy(self, policy: UiPolicy) -> None:
        self._last_policy = policy
        self.compile_button.setEnabled(True)  # compilar/validar es local: no toca el robot
        is_static = self.program().is_static_rbwf_compatible()
        if is_static:
            can_probe = policy.can_probe()
            probe_tip = (
                "Ejecuta los bloques en el robot **sin guardarlos** en la EEPROM (staging)"
                if can_probe
                else (policy.blocked_reason() or "Compila los bloques primero para probar en el robot")
            )
        else:
            can_probe = not policy.blocked_reason()
            probe_tip = (
                "Ejecuta el programa en vivo desde la PC usando staging temporal (sin EEPROM)"
                if can_probe
                else (policy.blocked_reason() or "Conecta y habilita el robot para ejecutar desde la PC")
            )
        self.probe_button.setEnabled(can_probe)
        self.probe_button.setToolTip(probe_tip)
        can_sim = policy.can_simulate()
        self.simulate_button.setEnabled(can_sim)
        self.simulate_button.setToolTip(
            "Reproduce los bloques en el gemelo 3D: no envía nada al robot"
            if can_sim
            else (policy.blocked_reason() or "La simulación requiere modelo cargado en el gemelo")
        )
        # Las entradas simuladas solo aplican en modo simulación offline (no con hardware).
        self._sim_io_bar.setVisible(policy.simulation)


#: Plantilla del panel de Python: ejemplo en vivo desde la PC (compatible también con `Comprobar`).
PYTHON_TEMPLATE = '''# Programa de ejemplo en Python (ejecución paso a paso desde la PC).
import time
from reddobotics import HRV2

robot = HRV2.connect()          # en Simular mueve el gemelo; en Ejecutar mueve el robot en vivo
robot.speed(30)                 # multiplicador global (solo puede reducir, nunca elevar)

robot.move_joints([0, 0, 0, 0, 0, 0])
robot.gripper(True)
time.sleep(0.5)
robot.move_joint("J1", 30)      # una articulación; las demás se quedan como están
# robot.move_to("Punto1")       # descomenta si tienes guardado un punto con ese nombre

for _ in range(2):
    robot.move_joints([10, 0, 0, 0, 0, 0])
    robot.wait(0.25)

robot.led("#FFC000")            # color de los aros
robot.run()                     # opcional: confirma el cierre del script
'''


class PythonPanel(PanelBase):
    """`S22`: sandbox de Python. El script corre en un **proceso aparte**, nunca en la interfaz.

    El panel solo edita texto y enseña resultados: lanzar el sandbox y decidir si el programa se
    simula o se ejecuta en el robot es de la aplicación (`EDU-01`..`EDU-03`). Igual que el editor por
    bloques, desde aquí **no** se toca ni el robot ni la EEPROM.
    """

    title = "Python"
    icon_name = "ic_python"

    check_requested = Signal()
    simulate_requested = Signal()
    execute_requested = Signal()
    stop_requested = Signal()
    save_requested = Signal()
    load_requested = Signal()
    script_changed = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._icons = IconSet()
        self._waypoints: dict[str, tuple[float, ...]] = {}
        self._running = False

        head = QHBoxLayout()
        head.setSpacing(6)
        self.save_button = _make_icon_button(
            self._icons, "ic_save", "Guardar", "Guardar script de Python (.py)"
        )
        self.save_button.clicked.connect(self.save_requested.emit)
        head.addWidget(self.save_button)

        self.load_button = _make_icon_button(
            self._icons, "ic_folder_open", "Abrir", "Abrir script de Python (.py)"
        )
        self.load_button.clicked.connect(self.load_requested.emit)
        head.addWidget(self.load_button)

        self.info_menu = _build_reference_menu(self, _PYTHON_REFERENCE)
        self.info_button = _make_icon_button(
            self._icons,
            "ic_info",
            "Información",
            "Resumen de la librería reddobotics (HRV2)",
        )
        self.info_button.clicked.connect(
            lambda: self.info_menu.popup(
                self.info_button.mapToGlobal(QPoint(0, self.info_button.height()))
            )
        )
        head.addWidget(self.info_button)

        self.template_button = QPushButton("Plantilla")
        self.template_button.setToolTip(
            "Escribe el programa de ejemplo que funciona tal cual (sustituye lo que haya)"
        )
        self.template_button.clicked.connect(self._on_template)
        head.addWidget(self.template_button)
        self.clear_button = QPushButton("Limpiar")
        self.clear_button.clicked.connect(self._on_clear)
        head.addWidget(self.clear_button)
        head.addStretch(1)
        self._layout.addLayout(head)

        self._io_rgb_bar, self._sim_io_bar, self.rgb_indicator = _build_live_io_rgb_strip(self)
        self._layout.addWidget(self._io_rgb_bar)

        self.editor = QPlainTextEdit()
        self.editor.setPlaceholderText("Escribe aquí tu programa de Python…")
        self.editor.setMinimumHeight(220)
        self.editor.setToolTip(
            "El script se ejecuta en un proceso aparte: no puede abrir el puerto serie ni escribir "
            "la EEPROM"
        )
        metrics = QFontMetricsF(self.editor.font())
        self.editor.setTabStopDistance(metrics.horizontalAdvance(" ") * 4)
        self.editor.textChanged.connect(self._on_text_changed)
        self._layout.addWidget(self.editor, 1)

        action_row = QHBoxLayout()
        self.check_button = QPushButton("Comprobar")
        self.check_button.setToolTip("Ejecuta el script en el sandbox y enseña el programa que pide")
        self.check_button.clicked.connect(self.check_requested.emit)
        action_row.addWidget(self.check_button)
        self.simulate_button = QPushButton("Simular en el gemelo")
        self.simulate_button.setToolTip("Reproduce el programa en pantalla: no envía nada al robot")
        self.simulate_button.clicked.connect(self.simulate_requested.emit)
        action_row.addWidget(self.simulate_button)
        self._layout.addLayout(action_row)

        self.execute_button = QPushButton("Ejecutar en el robot")
        self.execute_button.setToolTip(
            "Ejecuta el programa en el robot **sin guardarlo** en la EEPROM: es la forma de probar "
            "un programa de clase. Guardarlo es una acción aparte, en el panel de Programas."
        )
        self.execute_button.clicked.connect(self.execute_requested.emit)
        self._layout.addWidget(self.execute_button)

        self.stop_button = QPushButton("Detener")
        self.stop_button.setToolTip("Detiene el script o la simulación en marcha")
        self.stop_button.clicked.connect(self.stop_requested.emit)
        self.stop_button.setEnabled(False)
        self._layout.addWidget(self.stop_button)

        self._layout.addWidget(QLabel("Resultado"))
        self._summary = QLabel("sin ejecutar")
        self._summary.setObjectName("Mono")
        self._summary.setWordWrap(True)
        self._layout.addWidget(self._summary)

        self.console = QPlainTextEdit()
        self.console.setReadOnly(True)
        self.console.setMaximumHeight(160)
        self.console.setPlaceholderText("Aquí salen el resultado del script y sus errores")
        self._layout.addWidget(self.console)
        self._refresh()

    # ------------------------------------------------------------------ API
    def script(self) -> str:
        """El programa que hay escrito: es lo que se manda al sandbox."""
        return self.editor.toPlainText()

    def set_script(self, text: str) -> None:
        self.editor.setPlainText(str(text))

    def template(self) -> str:
        """La plantilla de ejemplo (la usan el botón «Plantilla» y las pruebas)."""
        return PYTHON_TEMPLATE

    def set_waypoints(self, waypoints) -> None:
        """Puntos guardados, para que el sandbox pueda resolver ``move_to`` por nombre."""
        self._waypoints = {waypoint.name: waypoint.joint_deg for waypoint in waypoints}

    def waypoint_degrees(self) -> dict:
        """Mapa ``nombre → grados`` de los puntos conocidos."""
        return dict(self._waypoints)

    def set_console(self, lines) -> None:
        """Escribe la consola de golpe: lo que imprimió el script, sus llamadas y el error si lo hubo."""
        self.console.setPlainText("\n".join(str(line) for line in lines))

    def append_console_line(self, line: str) -> None:
        """Añade en vivo una línea impresa por el script (con tope visual de 500 líneas)."""
        existing = self.console.toPlainText().splitlines() if self.console.toPlainText() else []
        existing.append(f"> {line}")
        if len(existing) > 500:
            existing = existing[-500:]
        self.console.setPlainText("\n".join(existing))
        sb = self.console.verticalScrollBar()
        if sb is not None:
            sb.setValue(sb.maximum())

    def simulated_inputs(self) -> dict[int, bool]:
        """Estado actual de las entradas digitales simuladas (solo offline)."""
        return self._sim_io_bar.values()

    def set_simulated_input(self, input_id: int, high: bool) -> None:
        """Cambia programáticamente el estado de una entrada digital simulada."""
        self._sim_io_bar.set_value(input_id, high)

    def console_text(self) -> str:
        return self.console.toPlainText()

    def set_summary(self, text: str) -> None:
        """Resumen del programa (instrucciones, bytes, CRC) o el motivo del fallo."""
        self._summary.setText(str(text) or "sin ejecutar")

    def summary_text(self) -> str:
        return self._summary.text()

    def set_running(self, running: bool) -> None:
        """Mientras el sandbox trabaja, las acciones se bloquean y «Detener» se habilita."""
        self._running = bool(running)
        self._refresh()

    def is_running(self) -> bool:
        """¿Hay un script en marcha en el sandbox? La aplicación lo usa para no lanzar otro."""
        return self._running

    def set_rgb_rings(
        self, lower: tuple[int, int, int], upper: tuple[int, int, int]
    ) -> None:
        """Actualiza el indicador visual de los aros RGB (inferior/izquierda, superior/derecha)."""
        self.rgb_indicator.set_colors(lower, upper)

    def rgb_ring_colors(self) -> tuple[tuple[int, int, int], tuple[int, int, int]]:
        return (self.rgb_indicator.lower_color(), self.rgb_indicator.upper_color())

    def apply_theme(self, theme: str) -> None:
        self.rgb_indicator.apply_theme(theme)
        self.save_button.setIcon(self._icons.qicon("ic_save", 16, theme=theme))
        self.load_button.setIcon(self._icons.qicon("ic_folder_open", 16, theme=theme))
        self.info_button.setIcon(self._icons.qicon("ic_info", 16, theme=theme))

    def apply_policy(self, policy: UiPolicy) -> None:
        self._policy = policy
        self._refresh()

    # ------------------------------------------------------------------ pintado
    def _refresh(self) -> None:
        idle = not self._running
        can_execute = (
            idle
            and not self._policy.simulation
            and not self._policy.state.program_running
            and not self._policy.blocked_reason()
        )
        self.check_button.setEnabled(idle)
        self.simulate_button.setEnabled(idle and self._policy.can_simulate())
        self.execute_button.setEnabled(can_execute)
        self.stop_button.setEnabled(self._running)
        self.load_button.setEnabled(idle)
        self.template_button.setEnabled(idle)
        self.clear_button.setEnabled(idle and bool(self.script().strip()))
        self._sim_io_bar.setVisible(self._policy.simulation)

    # ------------------------------------------------------------------ edición
    def _on_text_changed(self) -> None:
        """El texto cambió: se avisa y se reajustan los botones (el de limpiar depende del texto)."""
        self._refresh()
        self.script_changed.emit()

    def _on_template(self) -> None:
        """Escribe la plantilla de ejemplo (sustituye lo que haya: lo dice el propio botón)."""
        self.set_script(PYTHON_TEMPLATE)

    def _on_clear(self) -> None:
        self.set_script("")


class StepperPanel(PanelBase):
    """`S10`: habilitar el driver y mover pasos relativos."""

    title = "Stepper"
    icon_name = "ic_stepper"

    enable_requested = Signal(bool)
    move_requested = Signal(int, int)   # (pasos, velocidad en pasos/s)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._enable = QCheckBox("Habilitar driver (ENABLE)")
        self._enable.toggled.connect(self.enable_requested.emit)
        self._layout.addWidget(self._enable)

        form = QFormLayout()
        self._steps = QSpinBox()
        self._steps.setRange(-100000, 100000)
        self._steps.setValue(200)
        self._steps.setSuffix(" pasos")
        form.addRow("Pasos (relativo)", self._steps)
        self._speed = QSpinBox()
        self._speed.setRange(1, 20000)
        self._speed.setValue(400)
        self._speed.setSuffix(" pasos/s")
        form.addRow("Velocidad", self._speed)
        self._layout.addLayout(form)

        self._move = QPushButton("Mover")
        self._move.clicked.connect(
            lambda: self.move_requested.emit(int(self._steps.value()), int(self._speed.value()))
        )
        self._layout.addWidget(self._move)
        self._add_stretch()

    def apply_policy(self, policy: UiPolicy) -> None:
        self._enable.setEnabled(policy.can_jog())
        allowed = policy.can_move_stepper()
        self._move.setEnabled(allowed)
        self._steps.setEnabled(allowed)
        self._speed.setEnabled(allowed)
        if not policy.state.stepper_polarity_known:
            self._notice.setText(
                "Polaridad del ENABLE sin medir: el firmware rechaza mover el stepper."
            )
            self._notice.setVisible(True)

    def set_enabled_state(self, enabled: bool) -> None:
        self._enable.blockSignals(True)
        self._enable.setChecked(enabled)
        self._enable.blockSignals(False)


class RgbPanel(PanelBase):
    """`S11`: color de los dos aros de LED. El brillo es fijo al 50 % en el firmware."""

    title = "RGB"
    icon_name = "ic_led_ring"

    led_requested = Signal(int, int, int, int)   # (aro, r, g, b)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._ring = QComboBox()
        self._ring.addItems(["Aro inferior (1–40)", "Aro superior (41–65)", "Ambos"])
        self._layout.addWidget(self._ring)

        self._sliders: dict[str, QSlider] = {}
        for channel in ("rojo", "verde", "azul"):
            row = QHBoxLayout()
            label = QLabel(channel.capitalize())
            label.setMinimumWidth(48)
            row.addWidget(label)
            slider = QSlider(Qt.Orientation.Horizontal)
            slider.setRange(0, 255)
            slider.valueChanged.connect(self._on_slider)
            self._sliders[channel] = slider
            row.addWidget(slider, 1)
            self._layout.addLayout(row)

        buttons = QHBoxLayout()
        self.apply_button = QPushButton("Aplicar")
        self.apply_button.clicked.connect(lambda: self._emit(self._color()))
        buttons.addWidget(self.apply_button)
        self.off_button = QPushButton("Apagar")
        self.off_button.clicked.connect(lambda: self._emit((0, 0, 0)))
        buttons.addWidget(self.off_button)
        self._layout.addLayout(buttons)
        self._add_stretch()

    def _color(self) -> tuple[int, int, int]:
        return (
            self._sliders["rojo"].value(),
            self._sliders["verde"].value(),
            self._sliders["azul"].value(),
        )

    def set_color(self, red: int, green: int, blue: int) -> None:
        for channel, value in zip(("rojo", "verde", "azul"), (red, green, blue)):
            slider = self._sliders[channel]
            slider.blockSignals(True)
            slider.setValue(value)
            slider.blockSignals(False)

    def _on_slider(self, _value: int) -> None:
        self._emit(self._color())

    def _emit(self, color: tuple[int, int, int]) -> None:
        self.led_requested.emit(self._ring.currentIndex(), *color)

    def apply_policy(self, policy: UiPolicy) -> None:
        allowed = policy.can_jog()
        self.apply_button.setEnabled(allowed)
        self.off_button.setEnabled(allowed)
        self._ring.setEnabled(allowed)


class CalibrationPanel(PanelBase):
    """`S12`: los seis ejes a la vez, con lectura del robot y escritura verificada."""

    title = "Calibración"
    icon_name = "ic_calibration_ruler"

    read_requested = Signal()
    write_requested = Signal(list)   # lista de (min, max, cero, signo) por eje
    wizard_requested = Signal()      # abrir «Calibrar robot» (`CAL-01`)

    def __init__(self, joint_names: tuple[str, ...], parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._names = joint_names
        self._icons = IconSet()
        # Asistente guiado: es la forma recomendada de calibrar (mide los rangos moviendo el brazo
        # a mano). La tabla de abajo queda para revisar y ajustar números concretos.
        self.calibrate_button = QPushButton("Calibrar robot")
        self.calibrate_button.setObjectName("Primary")
        self.calibrate_button.setIcon(self._icons.qicon("ic_calibration_ruler", 16, color="#1B1F27"))
        self.calibrate_button.setToolTip(
            "Asistente: lee la posición real de los servos mientras mueves el brazo a mano, "
            "registra el mínimo y el máximo de J1–J5 y guarda la calibración en el robot."
        )
        self.calibrate_button.clicked.connect(self.wizard_requested.emit)
        self._layout.addWidget(self.calibrate_button)
        grid = QGridLayout()
        for column, title in enumerate(("Eje", "Mín", "Cero", "Máx", "Signo")):
            grid.addWidget(QLabel(title), 0, column)
        self._rows: list[tuple[QSpinBox, QSpinBox, QSpinBox, QComboBox]] = []
        for index, name in enumerate(joint_names):
            label = QLabel(name)
            label.setObjectName("Mono")
            grid.addWidget(label, index + 1, 0)
            minimum = QSpinBox()
            minimum.setRange(0, 4095)
            zero = QSpinBox()
            zero.setRange(0, 4095)
            if index < 5:
                zero.setReadOnly(True)
                zero.setButtonSymbols(QSpinBox.ButtonSymbols.NoButtons)
                zero.setFocusPolicy(Qt.FocusPolicy.NoFocus)
                zero.setToolTip(
                    "Calculado automáticamente según el rango medido durante la calibración."
                )
            maximum = QSpinBox()
            maximum.setRange(0, 4095)
            sign = QComboBox()
            sign.addItems(["+1", "−1"])
            for column, widget in enumerate((minimum, zero, maximum, sign), start=1):
                grid.addWidget(widget, index + 1, column)
            self._rows.append((minimum, zero, maximum, sign))
        self._layout.addLayout(grid)

        buttons = QHBoxLayout()
        self.read_button = QPushButton("Leer del robot")
        self.read_button.clicked.connect(self.read_requested.emit)
        buttons.addWidget(self.read_button)
        self.write_button = QPushButton("Escribir y verificar")
        self.write_button.clicked.connect(lambda: self.write_requested.emit(self.values()))
        buttons.addWidget(self.write_button)
        self._layout.addLayout(buttons)

        note = QLabel(
            "La calibración no es portable entre robots. Se escribe y se relee para verificar el CRC; "
            "el firmware invalida el bloque completo si un eje no cumple mín < cero < máx."
        )
        note.setObjectName("SectionLabel")
        note.setWordWrap(True)
        self._layout.addWidget(note)
        self._add_stretch()

    def values(self) -> list[tuple[int, int, int, int]]:
        return [
            (minimum.value(), maximum.value(), zero.value(), 1 if sign.currentIndex() == 0 else -1)
            for minimum, zero, maximum, sign in self._rows
        ]

    def set_values(self, joints: list[tuple[int, int, int, int]]) -> None:
        for (minimum, zero, maximum, sign), values in zip(self._rows, joints):
            low, high, offset, sign_value = values
            minimum.setValue(int(low))
            zero.setValue(int(offset))
            maximum.setValue(int(high))
            sign.setCurrentIndex(0 if int(sign_value) >= 0 else 1)

    def apply_policy(self, policy: UiPolicy) -> None:
        can_write = policy.can_jog()
        has_session = policy.state.mode == "CONNECTED" and policy.state.has_session
        self.read_button.setEnabled(has_session)
        self.write_button.setEnabled(can_write)
        # El asistente necesita **leer** posiciones, así que basta con la sesión: calibrar es lo
        # que habilita el movimiento, no al contrario.
        self.calibrate_button.setEnabled(has_session)
        self.calibrate_button.setToolTip(
            "Asistente: lee la posición real de los servos mientras mueves el brazo a mano, "
            "registra el mínimo y el máximo de J1–J5 y guarda la calibración en el robot."
            if has_session
            else "Conecta el robot para calibrar: el asistente lee las posiciones reales."
        )
        for minimum, zero, maximum, sign in self._rows:
            for widget in (minimum, zero, maximum, sign):
                widget.setEnabled(can_write)


class ToolsPanel(PanelBase):
    """`S13`: perfil de herramienta. **No** promete identificación física automática."""

    title = "Herramientas"
    icon_name = "ic_tools"

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        form = QFormLayout()
        self._profile = QComboBox()
        self._profile.addItems(
            ["Ninguna", "Pinza neumática ON/OFF", "Pinza PWM", "Herramienta pasiva"]
        )
        form.addRow("Tipo", self._profile)
        self._tcp_x = QDoubleSpinBox()
        self._tcp_y = QDoubleSpinBox()
        self._tcp_z = QDoubleSpinBox()
        for box in (self._tcp_x, self._tcp_y, self._tcp_z):
            box.setRange(-500.0, 500.0)
            box.setSuffix(" mm")
        form.addRow("TCP X", self._tcp_x)
        form.addRow("TCP Y", self._tcp_y)
        form.addRow("TCP Z", self._tcp_z)
        self._notes = QLineEdit()
        self._notes.setPlaceholderText("Notas del montaje")
        form.addRow("Notas", self._notes)
        self._layout.addLayout(form)

        note = QLabel(
            "La herramienta se selecciona manualmente: no hay identificación automática. "
            "Sin TCP definido, MoveL se rechaza (D-42)."
        )
        note.setObjectName("SectionLabel")
        note.setWordWrap(True)
        self._layout.addWidget(note)
        self._add_stretch()

    def profile_name(self) -> str:
        return self._profile.currentText()

    def tcp_mm(self) -> tuple[float, float, float]:
        return (self._tcp_x.value(), self._tcp_y.value(), self._tcp_z.value())