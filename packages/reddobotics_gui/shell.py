"""Ventana principal: topbar, riel, gemelo, dock colapsable, registro y barra de estado.

Implementa el *shell* de `docs/ui/ux_specification.md` §2.1 y las reglas que E7 exige:

* el **gemelo manda**: nunca baja del 55 % del ancho útil (`LAYOUT["twin_min_share"]`);
* los paneles avanzados viven en un **dock colapsable** y, por debajo de 1024 px, en un cajón
  superpuesto en lugar de comprimir la vista 3D;
* el **estado se dice con palabras** además de con color (icono + texto + color);
* la **emergencia es un bloqueo no descartable** dentro de la ventana (`GUI-12`, `D-65`) y el rearme
  exige pulsación mantenida medida con tiempo real;
* el shell **no hace E/S**: pide acciones con señales y muestra lo que le llega.
"""

from __future__ import annotations

from PySide6.QtCore import QElapsedTimer, Qt, QTimer, Signal
from PySide6.QtWidgets import (
    QDialog,
    QFrame,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QProgressBar,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSplitter,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from .icons import IconSet
from .log_view import LogBar, LogView
from .panels import (
    BlocksPanel,
    CalibrationPanel,
    CoordinatesPanel,
    DiagnosticsPanel,
    IoPanel,
    JogPanel,
    ProgramsPanel,
    PythonPanel,
    RgbPanel,
    StepperPanel,
    TelemetryPanel,
    ToolsPanel,
    WaypointsPanel,
)
from .telemetry import TelemetrySnapshot
from .tokens import DEFAULT_THEME, LAYOUT, build_qss, token
from .twin import DataState
from .ui_policy import UiMode, UiPolicy

__all__ = [
    "EmergencyClearButton",
    "EmergencyOverlay",
    "ExecuteConfirmDialog",
    "MainWindow",
    "StateChip",
]

REARM_HOLD_MS = 2000  # pulsación mantenida ~2 s para rearmar (SAFE-12)


class StateChip(QLabel):
    """Etiqueta de estado con **texto** y color: nunca solo color (`GUI-11`)."""

    def __init__(
        self, text: str = "—", object_name: str = "ChipOffline", parent: QWidget | None = None
    ) -> None:
        super().__init__(text, parent)
        self.setObjectName(object_name)
        self.setAlignment(Qt.AlignmentFlag.AlignCenter)

    def set_state(self, text: str, object_name: str) -> None:
        """Cambia texto y rol de color; el texto es obligatorio."""
        if not text.strip():
            raise ValueError("un estado sin texto no es válido: el color no puede ser el único indicador")
        self.setText(text)
        self.setObjectName(object_name)
        style = self.style()
        if style is not None:
            style.unpolish(self)
            style.polish(self)


class EmergencyClearButton(QPushButton):
    """Rearme deliberado: solo emite tras ~2 s de pulsación mantenida (`SAFE-12`).

    El tiempo se mide con ``QElapsedTimer``, **no** contando ticks: el temporizador de Qt no es
    exacto (en Windows un intervalo de 50 ms se cuantiza a ~62 ms), así que contar ticks hacía que
    una pulsación de 2 s reales no llegara a completar los 2 s nominales. Medido antes del arreglo:
    1950/2000 tras 2,5 s de pulsación.
    """

    rearmed = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__("Mantener pulsado 2 s para rearmar", parent)
        self.setEnabled(False)
        self._elapsed = QElapsedTimer()
        self._progress = QProgressBar(self)
        self._progress.setRange(0, REARM_HOLD_MS)
        self._progress.setTextVisible(False)
        self._progress.setFixedHeight(6)
        self._timer = QTimer(self)
        self._timer.setInterval(50)
        self._timer.timeout.connect(self._tick)
        self.pressed.connect(self._start)
        self.released.connect(self._cancel)

    def progress(self) -> QProgressBar:
        return self._progress

    def held_ms(self) -> int:
        """Milisegundos reales que lleva pulsado (0 si no está pulsado)."""
        return int(self._elapsed.elapsed()) if self._timer.isActive() else 0

    def stop(self) -> None:
        """Detiene el temporizador (se llama al cerrar la ventana o el bloqueo)."""
        self._cancel()

    def _start(self) -> None:
        self._elapsed.start()
        self._progress.setRange(0, REARM_HOLD_MS)
        self._progress.setValue(0)
        self._timer.start()

    def _cancel(self) -> None:
        self._timer.stop()
        self._progress.setValue(0)

    def _tick(self) -> None:
        held = self.held_ms()
        self._progress.setValue(min(held, REARM_HOLD_MS))
        if held >= REARM_HOLD_MS:
            self._cancel()
            self.rearmed.emit()


class EmergencyOverlay(QFrame):
    """`S18`/`S19`: bloqueo de emergencia **dentro de la ventana**, con rearme deliberado.

    Es una superposición, no una ventana modal aparte, y eso es deliberado:

    * no hay una segunda ventana nativa que mostrar ni cerrar mientras VTK está dibujando (la
      ventana modal anterior desaparecía con el proceso en la sesión del propietario, sin traza de
      Python: un fallo nativo que no se puede depurar desde el código);
    * el gemelo sigue a la vista, que es justo lo que se quiere mirar durante una emergencia;
    * sigue siendo **no descartable**: cubre la interfaz, se queda con los clics y el teclado, y
      `Esc` no lo cierra.
    """

    clear_requested = Signal()
    diagnostics_requested = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("EmergencyModal")
        self.setFrameShape(QFrame.Shape.StyledPanel)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(24, 24, 24, 24)
        layout.setSpacing(10)
        layout.addStretch(1)

        self._headline = QLabel("EMERGENCIA ACTIVA")
        self._headline.setObjectName("StateError")
        self._headline.setAlignment(Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(self._headline)

        self._detail = QLabel(
            "El pulsador está presionado. Los servos no tienen energía y el stepper está "
            "desenergizado. Deja el brazo en condición segura a mano."
        )
        self._detail.setWordWrap(True)
        self._detail.setAlignment(Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(self._detail)

        self._status = QLabel("Esperando a que el robot informe que la entrada está liberada…")
        self._status.setObjectName("Mono")
        self._status.setWordWrap(True)
        self._status.setAlignment(Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(self._status)

        self.rearm = EmergencyClearButton(self)
        self.rearm.rearmed.connect(self.clear_requested.emit)
        layout.addWidget(self.rearm)
        layout.addWidget(self.rearm.progress())

        buttons = QHBoxLayout()
        buttons.addStretch(1)
        self.diagnostics = QPushButton("Ver diagnósticos")
        self.diagnostics.clicked.connect(self.diagnostics_requested.emit)
        buttons.addWidget(self.diagnostics)
        buttons.addStretch(1)
        layout.addLayout(buttons)

        note = QLabel(
            "Liberar el pulsador no rearma el movimiento: el rearme se confirma aquí y el robot "
            "NO se mueve solo. La parada real la corta el pulsador por hardware."
        )
        note.setObjectName("SectionLabel")
        note.setWordWrap(True)
        note.setAlignment(Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(note)
        layout.addStretch(1)

    def set_level_low(self, low: bool) -> None:
        """Habilita el rearme solo cuando el Wemos informa nivel `LOW`."""
        if low:
            self._status.setText(
                "El robot informa entrada LIBERADA. Confirma el rearme con la pulsación mantenida."
            )
            self.rearm.setEnabled(True)
        else:
            self._status.setText(
                "El robot informa entrada ACTIVA (GPIO39 = HIGH). Suelta el pulsador para poder rearmar."
            )
            self.rearm.setEnabled(False)

    def stop_timers(self) -> None:
        """Detiene el temporizador del rearme (al ocultar el bloqueo o cerrar la ventana)."""
        self.rearm.stop()

    # --- reglas de no descarte -------------------------------------------------
    def keyPressEvent(self, event) -> None:  # noqa: N802 - Qt naming convention
        if event.key() == Qt.Key.Key_Escape:
            event.ignore()  # `Esc` no quita el bloqueo de emergencia
            return
        super().keyPressEvent(event)


class ExecuteConfirmDialog(QDialog):
    """`S16`: confirmación Sí/No del botón físico EXECUTE. Sin respuesta, queda pendiente."""

    answered = Signal(bool)

    def __init__(self, source: str = "botón físico", parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setWindowTitle("Solicitud de ejecución")
        self.setWindowModality(Qt.WindowModality.ApplicationModal)
        self._answered = False

        layout = QVBoxLayout(self)
        title = QLabel("SOLICITUD DE EJECUCIÓN")
        title.setObjectName("PanelTitle")
        layout.addWidget(title)

        detail = QLabel(
            f"El {source} ha pedido ejecutar el programa almacenado.\n"
            "Sin respuesta, la solicitud queda pendiente: no se ejecuta nada solo."
        )
        detail.setWordWrap(True)
        layout.addWidget(detail)

        buttons = QHBoxLayout()
        yes = QPushButton("Sí, ejecutar")
        yes.setObjectName("Primary")
        yes.clicked.connect(lambda: self._answer(True))
        buttons.addWidget(yes)
        no = QPushButton("No")
        no.clicked.connect(lambda: self._answer(False))
        buttons.addWidget(no)
        layout.addLayout(buttons)

    def was_answered(self) -> bool:
        return self._answered

    def _answer(self, confirmed: bool) -> None:
        self._answered = True
        self.answered.emit(confirmed)
        self.accept()

    def cancel_for_session_loss(self) -> None:
        """Si la sesión se pierde antes de responder, la solicitud **se cancela**."""
        if not self._answered:
            self._answered = True
            self.answered.emit(False)
            self.reject()


class MainWindow(QMainWindow):
    """Shell único: el gemelo manda y los paneles se colapsan."""

    connect_requested = Signal()
    disconnect_requested = Signal()
    mode_switch_requested = Signal()
    theme_changed = Signal(str)
    emergency_requested = Signal()
    emergency_clear_requested = Signal()
    execute_answered = Signal(bool)
    panel_changed = Signal(str)
    model_requested = Signal()
    grid_toggled = Signal(bool)
    view_reset_requested = Signal()
    twin_sync_requested = Signal()
    #: «Habilitar robot»: `True` = servos con par (rígidos), `False` = libres (`D-86`).
    servo_enable_toggled = Signal(bool)
    waypoint_jump_requested = Signal(str)

    def __init__(
        self,
        log: EventLog,
        joint_names: tuple[str, ...] = ("J1", "J2", "J3", "J4", "J5", "J6"),
        twin_factory=None,
        theme: str = DEFAULT_THEME,
        confirm_exit: bool = True,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle("ReddoBOTICS Studio")
        self._log = log
        self._theme = theme
        # Pedir confirmación al cerrar es lo correcto para el producto; las pruebas y las sondas
        # cierran la ventana a propósito y lo desactivan explícitamente.
        self._confirm_exit = confirm_exit
        self._exit_confirmed = False
        self._icons = IconSet()
        self._drawer_mode = False
        self._twin_share = 1.0
        self._joint_names = joint_names
        self._wide_panels = ("blocks", "python")
        self._wide_mode = False
        self._wide_dock_ratio = LAYOUT["wide_dock_share"]

        # --- gemelo (inyectable para poder probar sin OpenGL) -------------------
        if twin_factory is None:
            from .twin import DigitalTwinWidget

            twin_factory = DigitalTwinWidget
        self.twin = twin_factory()

        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        root.addWidget(self._build_topbar())

        middle = QWidget()
        middle_layout = QHBoxLayout(middle)
        middle_layout.setContentsMargins(0, 0, 0, 0)
        middle_layout.setSpacing(0)
        middle_layout.addWidget(self._build_rail())
        self._splitter = QSplitter(Qt.Orientation.Horizontal)
        self._splitter.setChildrenCollapsible(False)
        self._twin_container = QWidget()
        twin_layout = QVBoxLayout(self._twin_container)
        twin_layout.setContentsMargins(0, 0, 0, 0)
        twin_layout.addWidget(self.twin)
        # El gemelo puede encogerse: si no, la ventana no bajaría del alto que pide el render y el
        # registro acabaría cortado en pantallas con escalado alto (el defecto medido).
        self.twin.setMinimumHeight(LAYOUT["twin_min_height"])
        self._splitter.addWidget(self._twin_container)
        self._dock_host = self._build_dock()
        self._splitter.addWidget(self._dock_host)
        self._splitter.setStretchFactor(0, 1)
        self._splitter.setStretchFactor(1, 0)
        self._splitter.splitterMoved.connect(self._on_splitter_moved)
        middle_layout.addWidget(self._splitter, 1)
        root.addWidget(middle, 1)

        self.log_bar = LogBar(log)
        self.log_bar.open_diagnostics.connect(lambda: self.select_panel("diagnostics"))
        root.addWidget(self.log_bar)
        root.addWidget(self._build_statusbar())

        self.apply_theme(theme)
        self._apply_responsive()

    # ------------------------------------------------------------- construcción
    def _build_topbar(self) -> QWidget:
        bar = QWidget()
        bar.setObjectName("TopBar")
        bar.setFixedHeight(LAYOUT["topbar"])
        layout = QHBoxLayout(bar)
        layout.setContentsMargins(12, 4, 12, 4)
        layout.setSpacing(8)

        self._topbar_logo = QLabel()
        self._topbar_logo.setPixmap(self._icons.qicon("ic_robot_arm", 20, theme=self._theme).pixmap(20, 20))
        self._topbar_logo.setToolTip("ReddoBOTICS Studio")
        layout.addWidget(self._topbar_logo)

        title = QLabel("ReddoBOTICS Studio")
        title.setObjectName("PanelTitle")
        layout.addWidget(title)

        self.mode_chip = StateChip("SIMULACIÓN OFFLINE", "ChipOffline")
        layout.addWidget(self.mode_chip)

        self._mode_switch_icon_name = "ic_plug"
        self.mode_switch_button = QPushButton("Robot físico")
        self.mode_switch_button.setObjectName("BlockActionBtn")
        self.mode_switch_button.setIcon(self._icons.qicon("ic_plug", 16, theme=self._theme))
        self.mode_switch_button.setAccessibleName("Cambiar modo")
        self.mode_switch_button.setToolTip(
            "Cambiar de simulación offline a conexión con el robot físico"
        )
        self.mode_switch_button.clicked.connect(self.mode_switch_requested.emit)
        layout.addWidget(self.mode_switch_button)

        self.identity = QLabel("sin robot")
        self.identity.setObjectName("Meta")
        self.identity.setToolTip("Modelo y número de serie del robot conectado")
        layout.addWidget(self.identity)

        self.model_label = QLabel("sin modelo")
        self.model_label.setObjectName("Meta")
        self.model_label.setToolTip("Modelo (URDF) que dibuja el gemelo digital")
        layout.addWidget(self.model_label)
        layout.addStretch(1)

        # Las etiquetas informativas no pueden imponer un ancho mínimo a la ventana: si lo
        # hicieran, la ventana no podría encogerse y las reglas responsive (riel compacto, cajón
        # del dock) dejarían de cumplirse en pantallas pequeñas. `Ignored` deja que el texto se
        # recorte en lugar de empujar el layout.
        for label in (title, self.mode_chip, self.identity, self.model_label):
            label.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.setMinimumWidth(0)

        self.model_button = QToolButton()
        self.model_button.setObjectName("RailButton")
        self.model_button.setIcon(self._icons.qicon("ic_robot_arm", 20))
        self.model_button.setToolTip("Elegir o importar el modelo del gemelo (URDF)")
        self.model_button.setAccessibleName("Modelo")
        self.model_button.clicked.connect(self.model_requested.emit)
        layout.addWidget(self.model_button)

        # Dos acciones discretas de visualización: cuadrícula y volver al encuadre inicial. No
        # tocan posiciones ni envían nada: son solo presentación (el estado por defecto es sin
        # cuadrícula).
        self.grid_button = QToolButton()
        self.grid_button.setObjectName("RailButton")
        self.grid_button.setCheckable(True)
        self.grid_button.setChecked(False)
        self.grid_button.setIcon(self._icons.qicon("ic_grid", 20))
        self.grid_button.setToolTip("Mostrar u ocultar la cuadrícula del suelo")
        self.grid_button.setAccessibleName("Cuadrícula")
        self.grid_button.toggled.connect(self.grid_toggled.emit)
        layout.addWidget(self.grid_button)

        self.view_reset_button = QToolButton()
        self.view_reset_button.setObjectName("RailButton")
        self.view_reset_button.setIcon(self._icons.qicon("ic_view_reset", 20))
        self.view_reset_button.setToolTip("Volver al encuadre inicial de la vista (no mueve el robot)")
        self.view_reset_button.setAccessibleName("Reiniciar vista")
        self.view_reset_button.clicked.connect(self.view_reset_requested.emit)
        layout.addWidget(self.view_reset_button)

        self.twin_sync_button = QToolButton()
        self.twin_sync_button.setObjectName("RailButton")
        self.twin_sync_button.setIcon(self._icons.qicon("ic_refresh", 20))
        self.twin_sync_button.setToolTip(
            "Refresca la lectura de posiciones y sincroniza el gemelo digital con el robot"
        )
        self.twin_sync_button.setAccessibleName("Refrescar posición")
        self.twin_sync_button.clicked.connect(self.twin_sync_requested.emit)
        layout.addWidget(self.twin_sync_button)

        self.dock_button = QToolButton()
        self.dock_button.setObjectName("RailButton")
        self.dock_button.setCheckable(True)
        self.dock_button.setChecked(True)
        self.dock_button.setIcon(self._icons.qicon("ic_workflow", 20))
        self.dock_button.setToolTip("Mostrar u ocultar el panel de trabajo")
        self.dock_button.toggled.connect(self.set_dock_visible)
        layout.addWidget(self.dock_button)

        # «Habilitar robot» (`D-86`): pone el par de los servos para que se queden rígidos en su
        # posición. Solo aparece activo con un robot **calibrado** y con sesión; con él apagado, los
        # servos quedan libres y el gemelo sigue la posición que se lee de cada servo (se puede mover
        # el brazo a mano).
        self.servo_enable_button = QPushButton("HABILITAR ROBOT")
        self.servo_enable_button.setObjectName("EnableRobot")
        self.servo_enable_button.setCheckable(True)
        self.servo_enable_button.setToolTip(
            "Mantiene los servos en su posición actual (rígidos) para poder usar el jogging y los "
            "programas. Apagado, los servos quedan libres para moverlos a mano y el gemelo sigue la "
            "posición real. Necesita el robot calibrado."
        )
        self.servo_enable_button.toggled.connect(self.servo_enable_toggled.emit)
        self.servo_enable_button.setEnabled(False)
        layout.addWidget(self.servo_enable_button)

        self.theme_button = QToolButton()
        self.theme_button.setObjectName("RailButton")
        self.theme_button.setIcon(self._icons.qicon("ic_theme", 20))
        self.theme_button.setToolTip("Cambiar entre tema oscuro y claro")
        self.theme_button.clicked.connect(
            lambda: self.theme_changed.emit("light" if self._theme == "dark" else "dark")
        )
        layout.addWidget(self.theme_button)

        self.emergency_button = QPushButton("EMERGENCIA")
        self.emergency_button.setObjectName("Emergency")
        self.emergency_button.setIcon(
            self._icons.qicon("ic_emergency_stop_filled", 16, color="#FFFFFF")
        )
        self.emergency_button.setToolTip(
            "Parada de emergencia: informa al robot y bloquea todo el movimiento"
        )
        self.emergency_button.clicked.connect(self.emergency_requested.emit)
        layout.addWidget(self.emergency_button)
        return bar

    def _build_rail(self) -> QWidget:
        """Riel izquierdo con desplazamiento vertical para no imponer un alto mínimo al shell.

        Con doce paneles, apilar los botones sin área de desplazamiento fijaba un alto mínimo de
        ~646 px solo para el riel, empujando el registro de eventos y la barra de estado fuera de la
        pantalla en portátiles de 720–768 px de alto.
        """
        rail = QWidget()
        rail.setObjectName("Rail")
        rail.setFixedWidth(LAYOUT["rail"])
        rail.setMinimumHeight(0)
        outer = QVBoxLayout(rail)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)

        self._rail_scroll = QScrollArea()
        self._rail_scroll.setObjectName("RailScroll")
        self._rail_scroll.setWidgetResizable(True)
        self._rail_scroll.setFrameShape(QFrame.Shape.NoFrame)
        self._rail_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self._rail_scroll.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        self._rail_scroll.setMinimumHeight(0)

        content = QWidget()
        content.setObjectName("RailContent")
        self._rail_layout = QVBoxLayout(content)
        self._rail_layout.setContentsMargins(6, 8, 6, 8)
        self._rail_layout.setSpacing(6)

        self.panels: dict[str, QWidget] = {
            "jog": JogPanel(self._joint_names),
            "waypoints": WaypointsPanel(),
            "coordinates": CoordinatesPanel(self._joint_names),
            "programs": ProgramsPanel(),
            "blocks": BlocksPanel(),
            "python": PythonPanel(),
            "io": IoPanel(),
            "stepper": StepperPanel(),
            "rgb": RgbPanel(),
            "calibration": CalibrationPanel(self._joint_names),
            "tools": ToolsPanel(),
            "telemetry": TelemetryPanel(),
            "diagnostics": DiagnosticsPanel(LogView(self._log)),
        }
        self._rail_buttons: dict[str, QToolButton] = {}
        for key, panel in self.panels.items():
            button = QToolButton()
            button.setObjectName("RailButton")
            button.setCheckable(True)
            button.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonIconOnly)
            button.setIcon(self._icons.qicon(getattr(panel, "icon_name", "ic_robot_arm"), 20))
            button.setToolTip(panel.title)
            button.setAccessibleName(panel.title)
            button.clicked.connect(lambda _checked=False, name=key: self.select_panel(name))
            self._rail_buttons[key] = button
            self._rail_layout.addWidget(button)
        self._rail_layout.addStretch(1)
        self._rail_scroll.setWidget(content)
        outer.addWidget(self._rail_scroll)
        return rail

    def rail_scroll(self) -> QScrollArea:
        """Área de desplazamiento del riel izquierdo."""
        return self._rail_scroll

    def _build_dock(self) -> QWidget:
        """Dock derecho **con desplazamiento vertical** para que ningún panel invada el registro.

        Motivo medido (defecto reportado): los paneles piden más alto del disponible en ventanas
        normales —sobre todo «Programas»— y, sin área de desplazamiento, el contenido se salía de su
        sitio y tapaba el registro de eventos (medido: con 854 px de alto lógico el panel llegaba a
        825 mientras el registro empezaba en 711). Con la barra de desplazamiento, el panel se
        desplaza y el registro conserva su espacio y su número de líneas.
        """
        dock = QWidget()
        dock.setObjectName("Dock")
        dock.setMinimumWidth(LAYOUT["dock"])
        dock.setMaximumWidth(LAYOUT["dock_max"])
        outer = QVBoxLayout(dock)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)

        self._dock_scroll = QScrollArea()
        self._dock_scroll.setObjectName("DockScroll")
        self._dock_scroll.setWidgetResizable(True)
        self._dock_scroll.setFrameShape(QFrame.Shape.NoFrame)
        self._dock_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self._dock_scroll.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)

        content = QWidget()
        content.setObjectName("DockContent")
        self._dock_layout = QVBoxLayout(content)
        self._dock_layout.setContentsMargins(0, 0, 0, 0)
        self._dock_layout.setSpacing(0)
        for panel in self.panels.values():
            panel.setVisible(False)
            self._dock_layout.addWidget(panel)
        self._dock_scroll.setWidget(content)
        outer.addWidget(self._dock_scroll)

        self._active_panel = "telemetry"
        self.panels[self._active_panel].setVisible(True)
        self._rail_buttons[self._active_panel].setChecked(True)
        return dock

    def dock_scroll(self) -> QScrollArea:
        """Área de desplazamiento del dock (la usa la comprobación de que el registro no se tapa)."""
        return self._dock_scroll

    def _build_statusbar(self) -> QWidget:
        bar = QWidget()
        bar.setObjectName("StatusBar")
        bar.setFixedHeight(LAYOUT["statusbar"])
        layout = QHBoxLayout(bar)
        layout.setContentsMargins(12, 0, 12, 0)
        layout.setSpacing(12)

        self.status_latency = QLabel("latencia —")
        self.status_latency.setObjectName("Mono")
        self.status_latency.setToolTip("Latencia medida de la última petición al robot")
        layout.addWidget(self.status_latency)

        self.status_fps = QLabel("FPS —")
        self.status_fps.setObjectName("Mono")
        self.status_fps.setToolTip("El FPS de pantalla se mide con GPU (pendiente de E4/E9)")
        layout.addWidget(self.status_fps)

        self.status_eeprom = QLabel("EEPROM —")
        self.status_eeprom.setObjectName("Mono")
        layout.addWidget(self.status_eeprom)

        self.status_faults = QLabel("fallos 0")
        self.status_faults.setObjectName("Mono")
        layout.addWidget(self.status_faults)
        layout.addStretch(1)

        self.status_calibration = StateChip("CALIBRACIÓN —", "ChipAttention")
        layout.addWidget(self.status_calibration)
        return bar

    # ------------------------------------------------------------------ paneles
    def select_panel(self, name: str) -> None:
        """Muestra un panel del dock y marca su botón del riel."""
        if name not in self.panels:
            raise KeyError(f"panel desconocido: {name!r}")
        self._active_panel = name
        for key, panel in self.panels.items():
            panel.setVisible(key == name)
            button = self._rail_buttons[key]
            button.setChecked(key == name)
        if self._drawer_mode:
            self.set_dock_visible(True)
        else:
            self.dock_button.setChecked(True)
        self._sync_dock_width(force_reset=(name in self._wide_panels) != self._wide_mode)
        self.panel_changed.emit(name)

    def active_panel(self) -> str:
        return self._active_panel

    def panel(self, name: str) -> QWidget:
        return self.panels[name]

    def set_dock_visible(self, visible: bool) -> None:
        """Colapsa o muestra el dock (en modo cajón, lo superpone al gemelo)."""
        self._dock_host.setVisible(visible)
        if self.dock_button.isChecked() != visible:
            self.dock_button.setChecked(visible)
        if visible and self._drawer_mode:
            self._position_drawer()

    def dock_is_drawer(self) -> bool:
        return self._drawer_mode

    # ------------------------------------------------------------------ estado
    def set_mode(self, mode: str, identity: str = "") -> None:
        """Modo de trabajo en texto (nunca solo color)."""
        if mode == UiMode.CONNECTED:
            self.mode_chip.set_state("CONECTADO AL ROBOT", "ChipOk")
            self.mode_switch_button.setText("Simulación")
            self._mode_switch_icon_name = "ic_simulation"
            self.mode_switch_button.setIcon(
                self._icons.qicon("ic_simulation", 16, theme=self._theme)
            )
            self.mode_switch_button.setToolTip(
                "Cambiar de robot físico a simulación offline (con confirmación)"
            )
        elif mode == UiMode.DISCONNECTED:
            # El robot sigue ahí: no se dice «offline» para no confundirlo con una simulación.
            self.mode_chip.set_state("SIN CONEXIÓN AL ROBOT", "ChipAttention")
            self.mode_switch_button.setText("Simulación")
            self._mode_switch_icon_name = "ic_simulation"
            self.mode_switch_button.setIcon(
                self._icons.qicon("ic_simulation", 16, theme=self._theme)
            )
            self.mode_switch_button.setToolTip(
                "Cambiar a simulación offline (con confirmación)"
            )
        else:
            self.mode_chip.set_state("SIMULACIÓN OFFLINE", "ChipOffline")
            self.mode_switch_button.setText("Robot físico")
            self._mode_switch_icon_name = "ic_plug"
            self.mode_switch_button.setIcon(
                self._icons.qicon("ic_plug", 16, theme=self._theme)
            )
            self.mode_switch_button.setToolTip(
                "Cambiar de simulación offline a robot físico (con confirmación)"
            )
        self.identity.setText(identity or "sin robot")

    def set_model_name(self, name: str) -> None:
        """Nombre del modelo que dibuja el gemelo (o "sin modelo" si no hay ninguno)."""
        self.model_label.setText(name or "sin modelo")
        self.model_label.setToolTip(
            f"Modelo del gemelo: {name}" if name else "Elige un modelo con el botón Modelo…"
        )

    def set_policy(self, policy: UiPolicy) -> None:
        """Aplica la política de la interfaz a paneles, chips y gemelo."""
        self._policy = policy
        for panel in self.panels.values():
            panel.set_policy(policy)
        self.emergency_button.setEnabled(True)  # la emergencia siempre está disponible
        if policy.state.emergency_latched:
            self.status_calibration.set_state("EMERGENCIA ACTIVA", "ChipError")
        elif policy.requires_calibration_warning():
            self.status_calibration.set_state("CALIBRACIÓN REQUERIDA", "ChipAttention")
        elif policy.state.calibrated:
            self.status_calibration.set_state("CALIBRACIÓN VÁLIDA", "ChipOk")
        else:
            self.status_calibration.set_state("CALIBRACIÓN —", "ChipAttention")
        state = policy.data_state()
        if hasattr(self.twin, "set_data_state"):
            self.twin.set_data_state(state, policy.twin_age_s())
        self._last_data_state = state
        # «Habilitar robot»: solo se puede tocar con un robot calibrado y con sesión; si deja de
        # poder, se apaga el botón **sin** enviar nada (la orden la manda la aplicación).
        can_enable = policy.can_servo_enable()
        self.servo_enable_button.setEnabled(can_enable)
        if not can_enable and self.servo_enable_button.isChecked():
            self.servo_enable_button.blockSignals(True)
            self.servo_enable_button.setChecked(False)
            self.servo_enable_button.blockSignals(False)

    def set_servo_enable_state(self, enabled: bool) -> None:
        """Refleja en el botón lo que el robot confirmó (sin volver a emitir la orden).

        Se llama en cada aplicación de política (sondeo ~2 Hz), así que primero comprueba si hay algo
        que cambiar: repintar el botón sin necesidad solo genera parpadeo.
        """
        enabled = bool(enabled)
        if self.servo_enable_button.isChecked() == enabled and self.servo_enable_button.text() == (
            "ROBOT HABILITADO" if enabled else "HABILITAR ROBOT"
        ):
            return
        self.servo_enable_button.blockSignals(True)
        self.servo_enable_button.setChecked(enabled)
        self.servo_enable_button.blockSignals(False)
        self.servo_enable_button.setText(
            "ROBOT HABILITADO" if enabled else "HABILITAR ROBOT"
        )

    def data_state(self) -> DataState:
        return getattr(self, "_last_data_state", DataState.UNAVAILABLE)

    def set_telemetry(self, snapshot: TelemetrySnapshot | None) -> None:
        for panel in self.panels.values():
            panel.update_from(snapshot)
        if snapshot is None:
            self.status_latency.setText("latencia —")
            self.status_faults.setText("fallos —")
            return
        if snapshot.latency_ms is not None:
            self.status_latency.setText(f"latencia {snapshot.latency_ms:.0f} ms")
        faults = snapshot.faults
        self.status_faults.setText(f"fallos {len(faults)}" + (f": {' · '.join(faults)}" if faults else ""))

    def set_program_usage(self, used_bytes: int | None, limit_bytes: int = 11744) -> None:
        """Bytes de programa usados frente al límite de la ranura (`MEM-02`)."""
        if used_bytes is None:
            self.status_eeprom.setText("EEPROM —")
            return
        percent = 100.0 * used_bytes / float(limit_bytes)
        self.status_eeprom.setText(f"EEPROM {used_bytes} B / {limit_bytes} B ({percent:.0f} %)")

    def apply_theme(self, theme: str) -> None:
        self._theme = theme
        self.setStyleSheet(build_qss(theme))
        self._refresh_icons()
        for panel in self.panels.values():
            if hasattr(panel, "apply_theme"):
                panel.apply_theme(theme)

    def _refresh_icons(self) -> None:
        """Regenera los iconos SVG con fondo transparente y color acorde al tema activo."""
        theme = self._theme
        self._topbar_logo.setPixmap(self._icons.qicon("ic_robot_arm", 20, theme=theme).pixmap(20, 20))
        self.mode_switch_button.setIcon(
            self._icons.qicon(self._mode_switch_icon_name, 16, theme=theme)
        )
        self.model_button.setIcon(self._icons.qicon("ic_robot_arm", 20, theme=theme))
        self.grid_button.setIcon(self._icons.qicon("ic_grid", 20, theme=theme))
        self.view_reset_button.setIcon(self._icons.qicon("ic_view_reset", 20, theme=theme))
        self.twin_sync_button.setIcon(self._icons.qicon("ic_refresh", 20, theme=theme))
        self.dock_button.setIcon(self._icons.qicon("ic_workflow", 20, theme=theme))
        self.theme_button.setIcon(self._icons.qicon("ic_theme", 20, theme=theme))
        self.emergency_button.setIcon(
            self._icons.qicon("ic_emergency_stop_filled", 16, color="#FFFFFF")
        )
        for key, button in self._rail_buttons.items():
            icon_name = getattr(self.panels[key], "icon_name", "ic_robot_arm")
            button.setIcon(self._icons.qicon(icon_name, 20, theme=theme))

    def current_theme(self) -> str:
        return self._theme

    # ------------------------------------------------------------------ seguridad
    def show_emergency_overlay(self, level_low: bool = False) -> EmergencyOverlay:
        """Muestra (o reutiliza) el bloqueo de emergencia sobre la ventana."""
        if getattr(self, "_emergency_overlay", None) is None:
            overlay = EmergencyOverlay(self.centralWidget())
            overlay.clear_requested.connect(self.emergency_clear_requested.emit)
            overlay.diagnostics_requested.connect(lambda: self.select_panel("diagnostics"))
            self._emergency_overlay = overlay
        self._emergency_overlay.set_level_low(level_low)
        self._position_overlay()
        self._emergency_overlay.show()
        self._emergency_overlay.raise_()
        self._emergency_overlay.setFocus()
        return self._emergency_overlay

    def emergency_overlay(self) -> EmergencyOverlay | None:
        return getattr(self, "_emergency_overlay", None)

    def close_emergency_overlay(self) -> None:
        overlay = getattr(self, "_emergency_overlay", None)
        if overlay is not None:
            overlay.stop_timers()
            overlay.hide()
            self._emergency_overlay = None

    def _position_overlay(self) -> None:
        """La superposición cubre la ventana entera (incluidas las barras)."""
        overlay = getattr(self, "_emergency_overlay", None)
        if overlay is not None:
            overlay.setGeometry(self.centralWidget().rect())

    def show_execute_dialog(self, source: str = "botón físico") -> ExecuteConfirmDialog:
        """`S16`: pide confirmación Sí/No para la ejecución solicitada por el botón físico."""
        self.cancel_execute_dialog()  # solo puede haber una solicitud pendiente
        dialog = ExecuteConfirmDialog(source, self)
        dialog.answered.connect(self.execute_answered.emit)
        self._execute_dialog = dialog
        dialog.show()
        dialog.raise_()
        return dialog

    def execute_dialog(self) -> ExecuteConfirmDialog | None:
        return getattr(self, "_execute_dialog", None)

    def cancel_execute_dialog(self) -> None:
        dialog = getattr(self, "_execute_dialog", None)
        if dialog is not None:
            dialog.cancel_for_session_loss()
            self._execute_dialog = None

    # ------------------------------------------------------------------ responsive
    def resizeEvent(self, event) -> None:  # noqa: N802 - Qt naming convention
        super().resizeEvent(event)
        self._apply_responsive()

    def twin_share(self) -> float:
        """Fracción del ancho útil que ocupa el gemelo, medida **ahora** (regla: ≥ 55 %)."""
        usable = max(self.width() - LAYOUT["rail"], 1)
        if self._drawer_mode or not self._dock_host.isVisible():
            return 1.0
        return max(0.0, 1.0 - (self._dock_host.width() / float(usable)))

    def _apply_responsive(self) -> None:
        """Ajusta riel, dock y registro al ancho disponible (`ux_specification.md` §8)."""
        width = max(self.width(), 1)
        drawer = width < LAYOUT["drawer_width"]
        compact = width < LAYOUT["compact_width"]

        for button in self._rail_buttons.values():
            button.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonIconOnly)
        # En ventanas estrechas se ocultan las etiquetas informativas: el estado sigue dicho por
        # el chip de modo y por la barra de estado, así que no se pierde información de seguridad.
        self.identity.setVisible(not compact)
        self.model_label.setVisible(not compact)

        self.log_bar.setVisible(not compact)
        self.log_bar.set_lines(5 if width >= 1600 else 3)

        if drawer and not self._drawer_mode:
            # El gemelo no se comprime: el dock pasa a cajón superpuesto.
            self._drawer_mode = True
            self._dock_host.setParent(self._twin_container)
            self._dock_host.setVisible(False)
            self.dock_button.setChecked(False)
        elif not drawer and self._drawer_mode:
            self._drawer_mode = False
            self._dock_host.setParent(None)
            self._splitter.addWidget(self._dock_host)
            self._dock_host.setVisible(True)
            self.dock_button.setChecked(True)

        self._sync_dock_width(force_reset=False)
        if self._drawer_mode:
            self._position_drawer()
        self._position_overlay()

    def _on_splitter_moved(self, _pos: int, _index: int) -> None:
        if self._drawer_mode or not self._wide_mode:
            return
        usable = max(self._splitter.width(), 1)
        sizes = self._splitter.sizes()
        if len(sizes) == 2 and usable > 0:
            self._wide_dock_ratio = min(0.68, max(0.25, sizes[1] / float(usable)))

    def _sync_dock_width(self, *, force_reset: bool = False) -> None:
        """Ajusta el dock a ~48 % en Bloques/Python y a 340–380 px en el resto de paneles."""
        wide = getattr(self, "_active_panel", "") in self._wide_panels
        was_wide = self._wide_mode
        self._wide_mode = wide

        if self._drawer_mode:
            width = max(self.width(), 1)
            target = (
                min(int(width * 0.85), max(LAYOUT["dock"], int(width * 0.65)))
                if wide
                else min(LAYOUT["dock"], int(width * 0.8))
            )
            self._dock_host.setFixedWidth(target)
            self._position_drawer()
            return

        usable = self._splitter.width()
        if usable <= 100:
            usable = max(self.width() - LAYOUT["rail"], 900)
        if wide:
            if force_reset or not was_wide:
                self._wide_dock_ratio = LAYOUT["wide_dock_share"]
            self._dock_host.setMinimumWidth(LAYOUT["dock"])
            self._dock_host.setMaximumWidth(max(LAYOUT["dock_max"], int(usable * 0.70)))
            target_dock = max(LAYOUT["dock"], int(round(usable * self._wide_dock_ratio)))
            target_dock = min(target_dock, max(LAYOUT["dock"], int(usable * 0.70)))
            self._splitter.setSizes([max(200, usable - target_dock), target_dock])
        else:
            self._dock_host.setMinimumWidth(LAYOUT["dock"])
            self._dock_host.setMaximumWidth(LAYOUT["dock_max"])
            self._splitter.setSizes([max(200, usable - LAYOUT["dock"]), LAYOUT["dock"]])

    def _position_drawer(self) -> None:
        if not self._drawer_mode:
            return
        container = self._twin_container
        drawer_w = max(self._dock_host.minimumWidth(), self._dock_host.width())
        x = max(0, container.width() - drawer_w)
        self._dock_host.move(x, 0)
        self._dock_host.resize(drawer_w, container.height())
        if self._dock_host.isVisible():
            self._dock_host.raise_()

    def _update_twin_share(self) -> None:
        """Mide la fracción del ancho útil que ocupa el gemelo y la deja consultable."""
        usable = max(self.width() - LAYOUT["rail"], 1)
        if self._drawer_mode or not self._dock_host.isVisible():
            self._twin_share = 1.0
            return
        self._twin_share = max(0.0, 1.0 - (self._dock_host.width() / float(usable)))

    def confirm_exit(self) -> bool:
        """¿Se puede cerrar? Aplica las reglas y, si toca, pregunta.

        Reglas: si la confirmación está desactivada (pruebas y sondas) o ya se confirmó una vez, se
        cierra; con la emergencia activa **no** se pregunta (cerrar no es la acción esperada y la
        pregunta estorbaría). La pregunta en sí vive en :meth:`ask_exit`, que es lo único que
        bloquea, para que las reglas se puedan probar sin abrir ventanas.
        """
        if not self._confirm_exit or self._exit_confirmed:
            return True
        if self.emergency_overlay() is not None:
            return True
        if self.ask_exit():
            self._exit_confirmed = True
            self._log.add("RB-UI-009", detail_fields={})
            return True
        self._log.add("RB-UI-010", detail_fields={})
        return False

    def ask_exit(self) -> bool:
        """Pregunta «¿cerrar la aplicación?». Devuelve True si el usuario dice que sí."""
        from PySide6.QtWidgets import QMessageBox

        return self.exit_box().exec() == QMessageBox.StandardButton.Yes

    def mode_switch_box(self, target_mode: str):
        """Construye el diálogo de confirmación para cambiar entre simulación y robot físico."""
        from PySide6.QtWidgets import QMessageBox

        box = QMessageBox(self)
        box.setIcon(QMessageBox.Icon.Question)
        box.setStandardButtons(QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No)
        box.setDefaultButton(QMessageBox.StandardButton.No)
        if target_mode == UiMode.OFFLINE:
            box.setWindowTitle("Cambiar a simulación offline")
            box.setText("¿Seguro que quieres cambiar a simulación offline?")
            box.setInformativeText(
                "Se cerrará la conexión actual con el robot físico y se detendrá cualquier "
                "movimiento o ejecución en curso."
            )
            box.button(QMessageBox.StandardButton.Yes).setText("Sí, ir a simulación")
            box.button(QMessageBox.StandardButton.No).setText("Cancelar")
        else:
            box.setWindowTitle("Cambiar a robot físico")
            box.setText("¿Seguro que quieres cambiar a modo robot físico?")
            box.setInformativeText(
                "Se detendrá cualquier simulación activa y se abrirá el selector de puerto "
                "para conectar el robot."
            )
            box.button(QMessageBox.StandardButton.Yes).setText("Sí, conectar robot")
            box.button(QMessageBox.StandardButton.No).setText("Cancelar")
        return box

    def confirm_mode_switch(self, target_mode: str) -> bool:
        """Muestra la confirmación de cambio de modo y devuelve True solo si el usuario acepta."""
        from PySide6.QtWidgets import QMessageBox

        return self.mode_switch_box(target_mode).exec() == QMessageBox.StandardButton.Yes

    def exit_box(self) -> QMessageBox:
        """Construye el mensaje de confirmación de salida **sin mostrarlo** (así se puede revisar)."""
        from PySide6.QtWidgets import QMessageBox

        box = QMessageBox(self)
        box.setWindowTitle("Salir de ReddoBOTICS Studio")
        box.setIcon(QMessageBox.Icon.Question)
        box.setText("¿Cerrar ReddoBOTICS Studio?")
        box.setInformativeText(
            "Se cerrará la aplicación. Si hay una ejecución en marcha en el robot, usa antes "
            "STOP o la parada de emergencia."
        )
        box.setStandardButtons(QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No)
        box.setDefaultButton(QMessageBox.StandardButton.No)
        box.button(QMessageBox.StandardButton.Yes).setText("Sí, salir")
        box.button(QMessageBox.StandardButton.No).setText("No, seguir")
        return box

    def closeEvent(self, event) -> None:  # noqa: N802 - Qt naming convention
        """Cierra con orden: sin temporizadores vivos y sin dejar el render de VTK colgando.

        Dejar un `QtInteractor` vivo cuando el proceso termina es una causa conocida de cierre
        anómalo (sin traza de Python), así que aquí se apaga explícitamente.
        """
        if not self.confirm_exit():
            event.ignore()
            return
        self.close_emergency_overlay()
        self.cancel_execute_dialog()
        if hasattr(self.twin, "shutdown"):
            try:
                self.twin.shutdown()
            except Exception:  # noqa: BLE001 - cerrar nunca debe impedir cerrar
                pass
        super().closeEvent(event)