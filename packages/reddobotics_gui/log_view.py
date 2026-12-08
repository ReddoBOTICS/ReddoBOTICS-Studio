"""Vistas del *system log* (`GUI-10`, `GUI-11`).

Dos piezas, el mismo modelo (`EventLog`):

* :class:`LogBar` — la barra compacta del pie: últimas líneas y filtro rápido por severidad.
* :class:`LogView` — el panel completo de diagnósticos: filtros, contadores, exportar y el
  catálogo de códigos de evento.

En las dos, cada línea lleva **la severidad escrita** y la acción sugerida: el color es una pista
secundaria, nunca el único indicador.
"""

from __future__ import annotations

from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QFileDialog,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from .event_codes import COMPONENTS, SEVERITIES, catalogue
from .event_log import EventLog

__all__ = ["LogBar", "LogView"]


class LogBar(QWidget):
    """Barra inferior colapsable con las últimas líneas del registro."""

    open_diagnostics = Signal()

    def __init__(self, log: EventLog, lines: int = 5, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("LogBar")
        self._log = log
        self._lines = lines

        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 6, 8, 6)
        layout.setSpacing(4)

        header = QHBoxLayout()
        title = QLabel("REGISTRO DE EVENTOS")
        title.setObjectName("SectionLabel")
        header.addWidget(title)
        self._counts = QLabel("")
        self._counts.setObjectName("Mono")
        header.addWidget(self._counts)
        header.addStretch(1)

        self._severity = QComboBox()
        self._severity.addItems(["Todas", *SEVERITIES])
        self._severity.setToolTip("Filtrar por severidad mínima del registro compacto")
        self._severity.currentTextChanged.connect(lambda _text: self.refresh())
        header.addWidget(self._severity)

        diagnostics = QPushButton("Diagnósticos")
        diagnostics.setToolTip("Abrir el panel completo del registro")
        diagnostics.clicked.connect(self.open_diagnostics.emit)
        header.addWidget(diagnostics)
        layout.addLayout(header)

        self._text = QPlainTextEdit()
        self._text.setObjectName("LogView")
        self._text.setReadOnly(True)
        self._text.setMaximumBlockCount(200)
        layout.addWidget(self._text)
        self._apply_height()
        self.refresh()

    def _apply_height(self) -> None:
        """Alto **exacto** para las líneas que la barra promete.

        Así el registro nunca se queda con una línea y media cortada cuando la ventana es baja
        (defecto reportado): si falta espacio, lo cede el gemelo/dock, que ahora se desplaza.
        """
        height = self._text.fontMetrics().lineSpacing() * self._lines + 14
        self._text.setMinimumHeight(height)
        self._text.setMaximumHeight(height)

    # ------------------------------------------------------------------ API
    def set_lines(self, lines: int) -> None:
        """Cuántas líneas muestra la barra (el layout responsive la reduce en pantallas pequeñas)."""
        self._lines = max(1, lines)
        self._apply_height()
        self.refresh()

    def visible_lines(self) -> int:
        return self._lines

    def refresh(self) -> None:
        selected = self._severity.currentText()
        severities = None if selected == "Todas" else _at_least(selected)
        events = self._log.filtered(severities=severities)[-self._lines :]
        self._text.setPlainText("\n".join(event.short() for event in events))
        counts = self._log.counts()
        self._counts.setText(
            f"INFO {counts['INFO']} · AVISO {counts['WARN']} · ERROR {counts['ERROR']}"
        )
        self._text.verticalScrollBar().setValue(self._text.verticalScrollBar().maximum())


class LogView(QWidget):
    """Panel de diagnósticos: registro completo, filtros y catálogo de códigos."""

    def __init__(self, log: EventLog, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._log = log

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(6)

        filters = QHBoxLayout()
        self._checks: dict[str, QCheckBox] = {}
        for severity in SEVERITIES:
            box = QCheckBox(severity)
            box.setChecked(True)
            box.toggled.connect(lambda _checked: self.refresh())
            self._checks[severity] = box
            filters.addWidget(box)
        self._component = QComboBox()
        self._component.addItems(["Todos los componentes", *COMPONENTS])
        self._component.currentTextChanged.connect(lambda _text: self.refresh())
        filters.addWidget(self._component, 1)
        layout.addLayout(filters)

        self._search = QLineEdit()
        self._search.setPlaceholderText("Buscar en el registro…")
        self._search.textChanged.connect(lambda _text: self.refresh())
        layout.addWidget(self._search)

        self._text = QPlainTextEdit()
        self._text.setObjectName("LogView")
        self._text.setReadOnly(True)
        self._text.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
        layout.addWidget(self._text, 1)

        actions = QHBoxLayout()
        self._summary = QLabel("")
        self._summary.setObjectName("Mono")
        actions.addWidget(self._summary, 1)
        export = QPushButton("Exportar registro…")
        export.clicked.connect(self._export)
        actions.addWidget(export)
        layout.addLayout(actions)

        self.refresh()

    # ------------------------------------------------------------------ API
    def refresh(self) -> None:
        severities = {name for name, box in self._checks.items() if box.isChecked()}
        component = self._component.currentText()
        events = self._log.filtered(
            severities=severities,
            component=None if component.startswith("Todos") else component,
            text=self._search.text(),
        )
        self._text.setPlainText("\n".join(event.line(with_date=True) for event in events))
        counts = self._log.counts()
        summary = (
            f"{len(events)} de {len(self._log)} eventos · "
            f"ERROR {counts['ERROR']} · AVISO {counts['WARN']} · INFO {counts['INFO']}"
        )
        if self._log.dropped:
            summary += f" · {self._log.dropped} descartados por capacidad"
        self._summary.setText(summary)

    def shown_text(self) -> str:
        return self._text.toPlainText()

    def catalogue_text(self) -> str:
        """Catálogo de códigos de evento en texto (documentación viva dentro de la aplicación)."""
        lines = [
            "# Catálogo de códigos de evento",
            "# Código | Componente | Severidad | Detalle | Acción",
        ]
        for spec in catalogue():
            lines.append(
                f"{spec.code} | {spec.component} | {spec.severity} | {spec.detail} | {spec.action}"
            )
        return "\n".join(lines)

    def _export(self) -> None:
        path, _selected = QFileDialog.getSaveFileName(
            self, "Exportar registro de eventos", "reddobotics-eventos.txt", "Texto (*.txt)"
        )
        if not path:
            return
        with open(path, "w", encoding="utf-8") as handle:
            handle.write(self._log.to_text())
            handle.write("\n\n")
            handle.write(self.catalogue_text())


def _at_least(severity: str) -> set[str]:
    """Severidades de ``severity`` hacia arriba (INFO incluye todo; ERROR solo errores)."""
    order = list(SEVERITIES)
    return set(order[order.index(severity) :])