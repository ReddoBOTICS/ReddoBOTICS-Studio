"""Pantallas de arranque: splash (`S1`), landing (`S2`) y conexión (`S3`).

Las tres son ventanas sin E/S: piden y muestran. La enumeración de puertos se delega en
`reddobotics_transport.list_serial_ports()` (único punto que toca `pyserial`) y se puede inyectar en
las pruebas, así que ningún test necesita hardware.
"""

from __future__ import annotations

from pathlib import Path

from PySide6.QtCore import QRectF, Qt, Signal
from PySide6.QtGui import QIcon, QPainter, QPainterPath, QPixmap
from PySide6.QtWidgets import (
    QComboBox,
    QDialog,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from reddobotics_core import bundle_root, runtime_root

from .icons import IconSet
from .tokens import DEFAULT_THEME, build_qss

__all__ = [
    "ConnectionScreen",
    "LandingScreen",
    "SplashScreen",
    "brand_logo_icon",
    "brand_logo_path",
    "brand_logo_pixmap",
]


def brand_logo_path() -> Path | None:
    """Ruta al logo oficial de ReddoBOTICS (`Logo/ReddoBOTICS_Logo_UP.PNG`), si existe."""
    candidates = (
        bundle_root() / "Logo" / "ReddoBOTICS_Logo_UP.PNG",
        runtime_root() / "Logo" / "ReddoBOTICS_Logo_UP.PNG",
        bundle_root() / "assets" / "brand" / "ReddoBOTICS_Logo_UP.PNG",
    )
    for path in candidates:
        if path.is_file():
            return path
    return None


def brand_logo_pixmap(size: int = 96, *, radius: float = 16.0) -> QPixmap:
    """Devuelve el logo de ReddoBOTICS escalado con esquinas redondeadas suaves."""
    logo_file = brand_logo_path()
    if logo_file is not None:
        raw = QPixmap(str(logo_file))
        if not raw.isNull():
            scaled = raw.scaled(
                size,
                size,
                Qt.AspectRatioMode.KeepAspectRatio,
                Qt.TransformationMode.SmoothTransformation,
            )
            if radius <= 0.0:
                return scaled
            rounded = QPixmap(scaled.size())
            rounded.fill(Qt.GlobalColor.transparent)
            painter = QPainter(rounded)
            painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
            painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, True)
            clip = QPainterPath()
            clip.addRoundedRect(QRectF(0.0, 0.0, float(scaled.width()), float(scaled.height())), radius, radius)
            painter.setClipPath(clip)
            painter.drawPixmap(0, 0, scaled)
            painter.end()
            return rounded
    return IconSet().qicon("ic_robot_arm", size).pixmap(size, size)


def brand_logo_icon(size: int = 64) -> QIcon:
    """Icono de ventana basado en el logo oficial de ReddoBOTICS."""
    return QIcon(brand_logo_pixmap(size, radius=size * 0.16))


class SplashScreen(QWidget):
    """`S1`: identidad mientras se inicializa."""

    skipped = Signal()

    def __init__(self, theme: str = DEFAULT_THEME, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setStyleSheet(build_qss(theme))
        layout = QVBoxLayout(self)
        layout.setContentsMargins(48, 48, 48, 48)
        layout.setSpacing(10)
        layout.addStretch(1)

        self.logo = QLabel()
        self.logo.setPixmap(brand_logo_pixmap(96, radius=18.0))
        self.logo.setAlignment(Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(self.logo)

        title = QLabel("ReddoBOTICS Studio")
        title.setObjectName("Title")
        title.setAlignment(Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(title)

        self.status = QLabel("Preparando la interfaz…")
        self.status.setObjectName("Meta")
        self.status.setAlignment(Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(self.status)

        self.notice = QLabel("")
        self.notice.setObjectName("ChipAttention")
        self.notice.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.notice.setWordWrap(True)
        self.notice.setVisible(False)
        layout.addWidget(self.notice)
        layout.addStretch(1)

    def set_status(self, text: str) -> None:
        self.status.setText(text)

    def set_notice(self, text: str) -> None:
        """Aviso neutro (por ejemplo, si falta el modelo). No es un error ni bloquea."""
        self.notice.setText(text)
        self.notice.setVisible(bool(text))

    def mousePressEvent(self, event) -> None:  # noqa: N802 - Qt naming convention
        self.skipped.emit()
        super().mousePressEvent(event)


class LandingScreen(QWidget):
    """`S2`: elegir modo de trabajo. El tema por defecto es el claro (`DEFAULT_THEME`)."""

    connect_requested = Signal()
    offline_requested = Signal()
    theme_changed = Signal(str)

    def __init__(self, theme: str = DEFAULT_THEME, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._theme = theme
        self.setStyleSheet(build_qss(theme))
        layout = QVBoxLayout(self)
        layout.setContentsMargins(64, 64, 64, 64)
        layout.setSpacing(16)
        layout.addStretch(1)

        title = QLabel("ReddoBOTICS Studio")
        title.setObjectName("Title")
        layout.addWidget(title)

        subtitle = QLabel(
            "Opera, simula y programa el robot HRV2. Elige cómo quieres empezar:\n"
            "conectado al robot real o en simulación, sin hardware."
        )
        subtitle.setObjectName("Subtitle")
        subtitle.setWordWrap(True)
        layout.addWidget(subtitle)

        buttons = QHBoxLayout()
        self._icons = IconSet()
        self.connect_button = QPushButton("Conectar robot")
        self.connect_button.setObjectName("Primary")
        self.connect_button.setIcon(self._icons.qicon("ic_plug", 20, color="#1B1F27"))
        self.connect_button.clicked.connect(self.connect_requested.emit)
        buttons.addWidget(self.connect_button)

        self.offline_button = QPushButton("Simulación offline")
        self.offline_button.setIcon(self._icons.qicon("ic_simulation", 20, theme=theme))
        self.offline_button.clicked.connect(self.offline_requested.emit)
        buttons.addWidget(self.offline_button)

        self.theme_button = QPushButton("Tema claro" if theme == "dark" else "Tema oscuro")
        self.theme_button.clicked.connect(self._toggle_theme)
        buttons.addWidget(self.theme_button)
        layout.addLayout(buttons)

        note = QLabel(
            "En simulación offline ningún comando llega al robot. Para mover el robot hace falta "
            "calibración válida y sesión activa."
        )
        note.setObjectName("SectionLabel")
        note.setWordWrap(True)
        layout.addWidget(note)
        layout.addStretch(1)

    def _toggle_theme(self) -> None:
        self._theme = "light" if self._theme == "dark" else "dark"
        self.setStyleSheet(build_qss(self._theme))
        self.offline_button.setIcon(self._icons.qicon("ic_simulation", 20, theme=self._theme))
        self.theme_button.setText("Tema claro" if self._theme == "dark" else "Tema oscuro")
        self.theme_changed.emit(self._theme)

class ConnectionScreen(QDialog):
    """`S3`: selector de puerto con «Refrescar puertos» y handshake visible."""

    connect_requested = Signal(str)
    cancel_requested = Signal()
    ports_refreshed = Signal(int)

    def __init__(self, port_lister=None, theme: str = DEFAULT_THEME, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setWindowTitle("Conectar robot")
        self.setStyleSheet(build_qss(theme))
        self._lister = port_lister

        layout = QVBoxLayout(self)
        layout.setSpacing(8)

        title = QLabel("Selecciona el puerto del robot")
        title.setObjectName("PanelTitle")
        layout.addWidget(title)

        row = QHBoxLayout()
        self.ports = QComboBox()
        self.ports.setMinimumWidth(280)
        row.addWidget(self.ports, 1)
        self.refresh_button = QPushButton("Refrescar puertos")
        self.refresh_button.setIcon(IconSet().qicon("ic_refresh", 16, theme=theme))
        self.refresh_button.clicked.connect(self.refresh_ports)
        row.addWidget(self.refresh_button)
        layout.addLayout(row)

        self.hint = QLabel("Pulsa «Refrescar puertos» para enumerar los puertos disponibles.")
        self.hint.setObjectName("SectionLabel")
        self.hint.setWordWrap(True)
        layout.addWidget(self.hint)

        self.status = QLabel("SIN CONECTAR")
        self.status.setObjectName("ChipOffline")
        layout.addWidget(self.status)

        self.identification = QLabel("—")
        self.identification.setObjectName("Mono")
        self.identification.setWordWrap(True)
        layout.addWidget(self.identification)

        buttons = QHBoxLayout()
        self.connect_button = QPushButton("Conectar")
        self.connect_button.setObjectName("Primary")
        self.connect_button.setIcon(IconSet().qicon("ic_link", 16, color="#1B1F27"))
        self.connect_button.clicked.connect(self._on_connect)
        buttons.addWidget(self.connect_button)
        self.cancel_button = QPushButton("Cancelar")
        self.cancel_button.clicked.connect(self.cancel_requested.emit)
        buttons.addWidget(self.cancel_button)
        layout.addLayout(buttons)

        note = QLabel(
            "Nunca se asume un puerto concreto: se enumeran los que existan. Si el puerto está "
            "ocupado (Arduino IDE, monitor serie), ciérralo antes de conectar."
        )
        note.setObjectName("SectionLabel")
        note.setWordWrap(True)
        layout.addWidget(note)
        self.refresh_ports()

    # ------------------------------------------------------------------ API
    def selected_port(self) -> str:
        data = self.ports.currentData()
        return str(data) if data else ""

    def refresh_ports(self) -> None:
        """Vuelve a enumerar los puertos y lo deja dicho en el registro."""
        lister = self._lister
        if lister is None:
            from reddobotics_transport import list_serial_ports

            lister = list_serial_ports
        ports = tuple(lister())
        self.ports.clear()
        for port in ports:
            label = port.label() if hasattr(port, "label") else str(port)
            device = port.device if hasattr(port, "device") else str(port)
            self.ports.addItem(label, device)
        self.ports_refreshed.emit(len(ports))
        if not ports:
            self.hint.setText(
                "No se detecta ningún puerto serie. Conecta el robot por USB y vuelve a refrescar."
            )
            self.connect_button.setEnabled(False)
        else:
            suspects = [port for port in ports if getattr(port, "is_likely_robot", lambda: False)()]
            self.hint.setText(
                f"{len(ports)} puerto(s) disponibles."
                + (" Parece haber un FTDI/CP210x conectado." if suspects else "")
            )
            self.connect_button.setEnabled(True)

    def set_status(self, text: str, object_name: str = "ChipOffline") -> None:
        self.status.setText(text)
        self.status.setObjectName(object_name)
        style = self.status.style()
        if style is not None:
            style.unpolish(self.status)
            style.polish(self.status)

    def set_identification(self, text: str) -> None:
        self.identification.setText(text)

    def set_busy(self, busy: bool) -> None:
        self.connect_button.setEnabled(not busy and self.ports.count() > 0)
        self.refresh_button.setEnabled(not busy)
        self.ports.setEnabled(not busy)

    def _on_connect(self) -> None:
        port = self.selected_port()
        if not port:
            self.set_status("SIN PUERTO SELECCIONADO", "ChipError")
            return
        self.set_busy(True)
        self.set_status(f"CONECTANDO A {port}…", "ChipAttention")
        self.connect_requested.emit(port)