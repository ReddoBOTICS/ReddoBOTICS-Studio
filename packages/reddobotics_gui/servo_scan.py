"""Ventana de diagnóstico «Servo SCAN»: **qué servos están transmitiendo**.

Petición del propietario: un botón en Telemetría que pregunte al robot qué servos responden y
muestre su estado actual en una ventana emergente.

Reglas:

* **Solo lectura.** `SERVO_SCAN` no mueve nada: hace `ping` a los IDs del bus y lee modelo y
  posición. El diálogo no tiene ningún control que envíe comandos.
* El estado se dice **en palabras** y con el dato real: ID, modelo y posición. Una posición con el
  centinela de «sin lectura» se muestra como tal, nunca como un cero que parecería una posición.
* Si no responde ninguno, se explica qué revisar (alimentación y cadena del bus `FE-URT-1`) en vez
  de dejar una tabla vacía.
* Los IDs encontrados son los que después se escriben en la calibración (`D-77`), así que la ventana
  lo dice: sin IDs provisionados el robot no puede informar de la posición de ningún eje (`R-17`).
"""

from __future__ import annotations

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QDialog,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QPushButton,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from reddobotics_core import is_no_reading
from reddobotics_protocol.messages import ServoScanResp

from .icons import IconSet
from .tokens import DEFAULT_THEME, build_qss

__all__ = ["ServoScanDialog", "scan_summary"]


def scan_summary(response: ServoScanResp | None) -> str:
    """Resumen en una línea, para el registro y la cabecera de la ventana."""
    if response is None:
        return "sin respuesta del barrido"
    count = int(response.count)
    if count == 0:
        return "ningún servo responde: revisa la alimentación y la cadena del bus FE-URT-1"
    ids = ", ".join(str(value) for value in response.ids())
    return f"{count} servo(s) responden (IDs: {ids})"


class ServoScanDialog(QDialog):
    """Muestra el resultado del barrido. No hace E/S: recibe lo que ya se midió."""

    def __init__(
        self,
        response: ServoScanResp | None,
        *,
        theme: str = DEFAULT_THEME,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle("Servo SCAN · servos que transmiten")
        self.setStyleSheet(build_qss(theme))
        self.setMinimumWidth(460)
        self.response = response

        layout = QVBoxLayout(self)
        layout.setContentsMargins(16, 16, 16, 16)
        layout.setSpacing(10)

        heading = QLabel("Servos encontrados en el bus")
        heading.setObjectName("PanelTitle")
        layout.addWidget(heading)

        self.summary = QLabel(scan_summary(response))
        self.summary.setObjectName("ChipAttention" if not response or response.count < 6 else "ChipOk")
        self.summary.setWordWrap(True)
        layout.addWidget(self.summary)

        self.table = QTableWidget(0, 3)
        self.table.setHorizontalHeaderLabels(["ID de servo", "Modelo", "Posición (counts)"])
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        layout.addWidget(self.table)
        self._fill(response)

        note = QLabel(
            "El barrido solo lee: no mueve ninguna articulación. Estos IDs son los que se escriben "
            "en la calibración del robot; sin ellos el firmware no informa de la posición de ningún "
            "eje."
        )
        note.setObjectName("SectionLabel")
        note.setWordWrap(True)
        layout.addWidget(note)

        buttons = QHBoxLayout()
        buttons.addStretch(1)
        self.close_button = QPushButton("Cerrar")
        self.close_button.setObjectName("Primary")
        self.close_button.setIcon(IconSet().qicon("ic_link", 16, color="#1B1F27"))
        self.close_button.clicked.connect(self.accept)
        buttons.addWidget(self.close_button)
        layout.addLayout(buttons)

    def _fill(self, response: ServoScanResp | None) -> None:
        entries = () if response is None else response.entries
        self.table.setRowCount(len(entries))
        for row, entry in enumerate(entries):
            values = (
                str(entry.servo_id),
                f"0x{int(entry.model):04X}" if entry.model else "—",
                "sin lectura" if is_no_reading(entry.position) else str(int(entry.position)),
            )
            for column, text in enumerate(values):
                item = QTableWidgetItem(text)
                item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                self.table.setItem(row, column, item)

    def ids(self) -> tuple[int, ...]:
        """IDs encontrados, en el orden en que respondió el bus (ascendente)."""
        return () if self.response is None else self.response.ids()
