"""Asistente «Calibrar robot» (`CAL-01`): lectura en vivo y captura de rangos por eje.

**Qué hace.** Lee la posición real de cada servo mientras el usuario mueve el brazo **a mano**,
registra el mínimo y el máximo vistos, y deja marcar el cero de cada eje. Al final guarda la
calibración en el robot (EEPROM del AT24C256) y una copia local en `Calibraciones/`.

**Reglas que respeta (y que no se pueden relajar desde aquí).**

* **Los motores no se mueven**: este asistente solo lee. El movimiento a mano lo hace el usuario con
  el brazo backdrivable (`CAL-01`).
* Los ejes J1..J5 se capturan **a la vez**: una sola lectura de telemetría alimenta los cinco.
  J6 es un rango finito de 360° y **no se calibra**: se muestra, con su texto, para que quede claro
  por qué no aparece su barra de captura.
* Las barras son **indicadores de solo lectura**: se mueven con la lectura, no con el ratón ni el
  teclado (`WA_TransparentForMouseEvents` + `NoFocus`). Calibrar arrastrando un deslizador sería
  exactamente lo contrario de medir.
* Sin lecturas no se guarda nada, y se dice por qué eje (`RangeCapture.missing()`).
* La lógica de captura vive en `reddobotics_core.RangeCapture` (una sola implementación, probada sin
  interfaz). Este módulo solo la muestra.

Requisitos: `CAL-01`, `CAL-02`, `CAL-03`, `GUI-10`, `GUI-11`.
"""

from __future__ import annotations

from typing import Sequence

from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import QColor, QPainter, QPen
from PySide6.QtWidgets import (
    QComboBox,
    QDialog,
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from reddobotics_core import (
    DEFAULT_ZERO_COUNTS,
    HRV2_CONFIG,
    CalibrationError,
    CalibrationSet,
    JointCalibration,
    RangeCapture,
    RobotConfig,
    counts_per_rad_from_rev,
)

from .icons import IconSet
from .tokens import DEFAULT_THEME, build_qss, token

__all__ = [
    "CALIBRATION_MAX_COUNTS",
    "CALIBRATED_JOINTS",
    "CalibrationWizard",
    "JointRow",
    "RangeBar",
    "assign_detected_ids",
    "default_capture",
    "product_range_prefill",
]

#: Rango bruto que acepta el firmware. Una barra lo representa de extremo a extremo.
CALIBRATION_MAX_COUNTS = 4095

#: Ejes que se calibran. J6 (índice 5) queda fuera: es un rango finito de 360°, no continuo, y no
#: requiere calibración (instrucción del propietario, coherente con `SAFE-01`).
CALIBRATED_JOINTS = (0, 1, 2, 3, 4)
J6_INDEX = 5


def product_range_prefill() -> CalibrationSet:
    """Valores de partida para los ejes que **no** se capturan, tomados del **rango de producto**.

    Por qué existe (`D-82`): un robot recién montado no tiene calibración en la EEPROM ni respaldo
    local, así que J6 se quedaba sin valores y el asistente **no podía guardar nunca** («no hay valores
    previos que conservar»). Como J6 no se calibra y su rango de producto es conocido (`SAFE-01`) con la
    escala declarada 1:1 (`D-79`), se parte de ese rango y del **cero declarado por el propietario**
    (`DEFAULT_ZERO_COUNTS`).

    Es un dato **de producto**, no una medición: por eso el asistente lo muestra como tal y cualquier
    calibración previa (del robot o del respaldo local) lo reemplaza —el orden lo decide
    `_calibration_prefill()`, que prefiere la EEPROM—.
    """
    counts_per_rad = counts_per_rad_from_rev()
    joints = []
    for spec in HRV2_CONFIG.joints:
        low = DEFAULT_ZERO_COUNTS + spec.lower_rad * counts_per_rad
        high = DEFAULT_ZERO_COUNTS + spec.upper_rad * counts_per_rad
        joints.append(
            JointCalibration(
                name=spec.name,
                min_counts=max(0, int(round(min(low, high)))),
                max_counts=min(CALIBRATION_MAX_COUNTS, int(round(max(low, high)))),
                zero_offset=DEFAULT_ZERO_COUNTS,
                sign=1,
                counts_per_rad=counts_per_rad,
                scale_ratified=True,  # `D-79`: la escala es el dato declarado del propietario
                servo_id=0,  # lo rellena «Detectar servos» o el usuario
            )
        )
    return CalibrationSet(joints=tuple(joints), calibrated=True, robot=HRV2_CONFIG.name)


def default_capture(prefill=None) -> RangeCapture:
    """Captura canónica del producto: J1–J5 se registran, J6 se conserva (`CAL-01`).

    Existe para que el asistente y la aplicación **no** tengan cada uno su idea de qué ejes se
    capturan: si J6 se registrara por descuido, su cero heredado quedaría fuera del rango recién
    medido y el firmware rechazaría el bloque entero por un eje que no se calibra.

    Sin valores previos se usa `product_range_prefill()`: si no, un robot recién montado no se podría
    calibrar nunca (`D-82`).
    """
    return RangeCapture(
        HRV2_CONFIG,
        recorded_indices=CALIBRATED_JOINTS,
        prefill=prefill if prefill is not None else product_range_prefill(),
    )


class RangeBar(QWidget):
    """Barra **de solo lectura**: rango medido, cero marcado y posición actual.

    Se mueve sola con la lectura del servo. No acepta ratón (los eventos se dejan pasar) ni foco:
    es un indicador, no un control de entrada.
    """

    def __init__(self, theme: str = DEFAULT_THEME, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._theme = theme
        self.setMinimumHeight(14)
        self.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents, True)
        self._current: int | None = None
        self._minimum: int | None = None
        self._maximum: int | None = None
        self._zero: int | None = None

    # ------------------------------------------------------------------ datos
    def set_values(
        self,
        *,
        current: int | None = None,
        minimum: int | None = None,
        maximum: int | None = None,
        zero: int | None = None,
    ) -> None:
        self._current = current
        self._minimum = minimum
        self._maximum = maximum
        self._zero = zero
        self.update()

    def values(self) -> tuple[int | None, int | None, int | None, int | None]:
        """``(actual, mínimo, máximo, cero)`` tal y como se están dibujando (para pruebas)."""
        return (self._current, self._minimum, self._maximum, self._zero)

    # ------------------------------------------------------------------ pintura
    def _x(self, counts: int) -> float:
        width = max(1.0, float(self.width() - 1))
        return float(counts) / float(CALIBRATION_MAX_COUNTS) * width

    def paintEvent(self, event) -> None:  # noqa: N802 - convención de Qt
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        height = float(self.height())
        track_top = height / 2.0 - 3.0
        track_height = 6.0

        track = QColor(token("color-bg-surface", self._theme))
        painter.setBrush(track)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.drawRoundedRect(0, int(track_top), int(self.width()), int(track_height), 3, 3)

        if self._minimum is not None and self._maximum is not None:
            left = self._x(int(self._minimum))
            right = self._x(int(self._maximum))
            measured = QColor(token("color-brand-secondary", self._theme))
            painter.setBrush(measured)
            painter.drawRoundedRect(
                int(left), int(track_top), max(2, int(right - left)), int(track_height), 3, 3
            )

        if self._zero is not None:
            zero_pen = QPen(QColor(token("color-text-primary", self._theme)))
            zero_pen.setWidth(2)
            painter.setPen(zero_pen)
            painter.drawLine(
                int(self._x(int(self._zero))), int(track_top - 3), int(self._x(int(self._zero))),
                int(track_top + track_height + 3),
            )

        if self._current is not None:
            marker_pen = QPen(QColor(token("color-brand-primary", self._theme)))
            marker_pen.setWidth(3)
            painter.setPen(marker_pen)
            x = int(self._x(int(self._current)))
            painter.drawLine(x, int(track_top - 5), x, int(track_top + track_height + 5))

        painter.end()


class JointRow(QWidget):
    """Un eje: nombre, lectura en vivo, barra, mín/máx, signo y estado en palabras."""

    def __init__(
        self,
        index: int,
        label: str,
        joint_name: str,
        *,
        recorded: bool,
        theme: str = DEFAULT_THEME,
        signed: bool = True,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self.index = index
        self.label = label
        self.joint_name = joint_name
        self.recorded = recorded
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 6, 0, 6)
        layout.setSpacing(4)

        header = QHBoxLayout()
        name = QLabel(f"{label} · {joint_name}")
        name.setObjectName("PanelTitle")
        header.addWidget(name)
        header.addStretch(1)
        # ID del servo en el bus: sin él el firmware no informa de la posición de este eje (`R-17`).
        # Se muestra en todos los ejes (también en J6, que no se calibra pero sí se lee).
        header.addWidget(QLabel("ID"))
        self.servo_id = QSpinBox()
        self.servo_id.setRange(0, 253)
        self.servo_id.setSpecialValueText("—")
        self.servo_id.setToolTip(
            "ID del servo de este eje en el bus FE-URT-1 (0 = sin asignar). Sin ID el robot no puede "
            "leer su posición."
        )
        header.addWidget(self.servo_id)
        if signed and recorded:
            self.sign = QComboBox()
            self.sign.addItems(["+1", "−1"])
            self.sign.setToolTip(
                "Signo declarado del eje (sentido de giro respecto a los counts). No lo mide este "
                "asistente: se ratifica en banco."
            )
            header.addWidget(self.sign)
        else:
            self.sign = None
        self.value = QLabel("—")
        self.value.setObjectName("Mono")
        header.addWidget(self.value)
        layout.addLayout(header)

        self.bar = RangeBar(theme)
        self.bar.setVisible(recorded)
        layout.addWidget(self.bar)

        extremes = QHBoxLayout()
        self.minimum = QLabel("mín —")
        self.minimum.setObjectName("Mono")
        extremes.addWidget(self.minimum)
        extremes.addStretch(1)
        self.zero = QLabel("cero —")
        self.zero.setObjectName("Mono")
        extremes.addWidget(self.zero)
        extremes.addStretch(1)
        self.maximum = QLabel("máx —")
        self.maximum.setObjectName("Mono")
        extremes.addWidget(self.maximum)
        layout.addLayout(extremes)

        self.status = QLabel("")
        self.status.setObjectName("SectionLabel")
        self.status.setWordWrap(True)
        layout.addWidget(self.status)

    def sign_value(self) -> int:
        if self.sign is None:
            return 1
        return 1 if self.sign.currentIndex() == 0 else -1

    def refresh(self, capture: RangeCapture) -> None:
        """Vuelca una lectura de la captura en los controles (solo presentación)."""
        reading = capture.reading(self.index)
        self.value.setText("—" if reading.last is None else str(reading.last))
        self.minimum.setText("mín —" if reading.minimum is None else f"mín {reading.minimum}")
        self.maximum.setText("máx —" if reading.maximum is None else f"máx {reading.maximum}")
        self.zero.setText("cero —" if reading.zero_counts is None else f"cero {reading.zero_counts}")
        self.status.setText(capture.status_text(self.index))
        self.bar.set_values(
            current=reading.last,
            minimum=reading.minimum,
            maximum=reading.maximum,
            zero=reading.zero_counts,
        )
        self.bar.setVisible(reading.recorded)
        if self.sign is not None:
            # El combo **no** se reescribe en cada muestra: es la entrada del usuario. Solo se
            # habilita o deshabilita según el eje se calibre o no.
            self.sign.setEnabled(reading.recorded)

    def apply_servo_id(self, servo_id: int) -> None:
        """Fija el ID del servo desde la captura (al abrir o tras un barrido)."""
        self.servo_id.setValue(int(servo_id))

    def apply_sign(self, sign: int) -> None:
        """Fija el combo desde la captura (una vez, al abrir el asistente)."""
        if self.sign is not None:
            self.sign.setCurrentIndex(0 if int(sign) >= 0 else 1)


def assign_detected_ids(capture: RangeCapture, ids: Sequence[int]) -> tuple[int, ...]:
    """Reparte los IDs encontrados por el barrido, en orden ascendente, por eje.

    **Es un mapeo declarado, no medido**: el barrido dice qué servos responden, no a qué eje
    pertenece cada uno. Se escribe así (ascendente) porque es el orden en que el bus los direcciona y
    el usuario lo verifica en un segundo moviendo cada eje y viendo qué barra se mueve. Si el número
    de servos no coincide con el de ejes, no se asigna nada: adivinar sería peor que no hacerlo.
    """
    found = tuple(int(value) for value in ids)
    if len(found) != capture.config.dof:
        return ()
    for index, servo_id in enumerate(found):
        capture.set_servo_id(index, servo_id)
    return found


class CalibrationWizard(QDialog):
    """Ventana «Calibrar robot»: lecturas en vivo, captura de rangos y guardado.

    No habla con el robot: recibe las lecturas ya medidas (`set_readings`) y pide el guardado con
    una señal. Quien tiene la sesión es la aplicación (`03-code-quality-and-testing.md` §2).
    """

    #: El usuario pide guardar esta calibración (ya construida y validada por el núcleo).
    save_requested = Signal(object)
    #: El asistente se cerró (para que la aplicación pare el sondeo rápido).
    closed = Signal()
    #: Aviso para el registro (código de evento + campos).
    notice = Signal(str, dict)
    #: El usuario pide un barrido del bus para descubrir los IDs de servo.
    scan_requested = Signal()

    def __init__(
        self,
        *,
        capture: RangeCapture | None = None,
        config: RobotConfig = HRV2_CONFIG,
        joint_labels: tuple[str, ...] = ("J1", "J2", "J3", "J4", "J5", "J6"),
        theme: str = DEFAULT_THEME,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle("Calibrar robot")
        self.setStyleSheet(build_qss(theme))
        self._theme = theme
        self._icons = IconSet()
        self.config = config
        self.capture = capture or default_capture()
        self._labels = tuple(joint_labels)
        self._last_save_message = ""

        layout = QVBoxLayout(self)
        layout.setContentsMargins(16, 16, 16, 16)
        layout.setSpacing(10)

        # --- cabecera: estado en texto (el color nunca es el único indicador) -----
        header = QHBoxLayout()
        header.addWidget(QLabel("Estado:"))
        self.status_chip = QLabel("DETENIDO")
        self.status_chip.setObjectName("ChipOffline")
        header.addWidget(self.status_chip)
        header.addStretch(1)
        layout.addLayout(header)

        intro = QLabel(
            "Lee la posición real de cada servo mientras mueves el brazo a mano. Los motores no se "
            "mueven. J1–J5 se registran a la vez; J6 (360°) no requiere calibración."
        )
        intro.setObjectName("SectionLabel")
        intro.setWordWrap(True)
        layout.addWidget(intro)

        live = QLabel("Posición en vivo")
        live.setObjectName("PanelTitle")
        layout.addWidget(live)

        # --- filas por eje, en un área con desplazamiento -------------------------
        body = QWidget()
        body_layout = QVBoxLayout(body)
        body_layout.setContentsMargins(0, 0, 0, 0)
        body_layout.setSpacing(2)
        self.rows: list[JointRow] = []
        self._scroll: QScrollArea | None = None  # zona de lectura en vivo (se fija al construirla)
        for index in range(self.config.dof):
            row = JointRow(
                index,
                self._labels[index],
                self.config.joints[index].name,
                recorded=index in CALIBRATED_JOINTS,
                theme=theme,
            )
            # Los valores iniciales se ponen **antes** de conectar las señales: si se conectaran
            # ahora, escribir el ID dispararía un refresco con los controles aún sin construir.
            row.apply_servo_id(self.capture.reading(index).servo_id)
            if row.sign is not None:
                row.apply_sign(self.capture.reading(index).sign)
            self.rows.append(row)
            body_layout.addWidget(row)
            if index != self.config.dof - 1:
                separator = QFrame()
                separator.setFrameShape(QFrame.Shape.HLine)
                separator.setObjectName("Separator")
                body_layout.addWidget(separator)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(body)
        # Los seis ejes se ven **de una vez** al mover el brazo a mano: la zona de lectura en vivo se
        # lleva el alto que necesitan sus filas (antes quedaba en una franja de ~1,5 filas, `D-82`).
        # El alto se recalcula al mostrar y al redimensionar porque cada fila depende del ancho (el
        # estado va con salto de línea) y del estilo, que no están fijados al construir.
        self._scroll = scroll
        layout.addWidget(scroll, 1)

        self._build_controls(layout)
        self._connect_row_signals()
        self._apply_live_view_size()
        self.refresh()

    def _live_view_height(self) -> int:
        """Alto mínimo de la zona de lectura en vivo a partir de las filas **reales**.

        Se acota al 60 % de la pantalla: en un portátil las seis filas no caben con los controles y
        el aviso, y ahí es preferible que la zona se lleve la mayor parte y el resto se desplace, a
        que la ventana no quepa.
        """
        if not self.rows:
            return 200
        needed = sum(row.sizeHint().height() for row in self.rows)
        separators = max(0, len(self.rows) - 1) * 20  # `HLine` + márgenes del contenedor
        wanted = int(needed + separators + 24)
        screen = self.screen()
        if screen is not None:
            cap = int(screen.availableGeometry().height() * 0.60)
            return min(wanted, max(200, cap))
        return wanted

    def _apply_live_view_size(self) -> None:
        """Aplica el alto calculado (al construir no hay estilo ni ancho definitivos)."""
        if self._scroll is not None:
            self._scroll.setMinimumHeight(self._live_view_height())

    def showEvent(self, event) -> None:  # noqa: N802 - convención de Qt
        super().showEvent(event)
        self._apply_live_view_size()

    def resizeEvent(self, event) -> None:  # noqa: N802 - convención de Qt
        super().resizeEvent(event)
        self._apply_live_view_size()

    def _connect_row_signals(self) -> None:
        """Conecta las entradas del usuario de cada fila (después de tener todos los controles)."""
        for row in self.rows:
            row.servo_id.valueChanged.connect(
                lambda value, item=row: self._on_servo_id_changed(item.index, int(value))
            )
            if row.sign is not None:
                row.sign.currentIndexChanged.connect(
                    lambda _position, item=row: self._on_sign_changed(item.index, item.sign_value())
                )

    # ------------------------------------------------------------------ controles
    def _on_servo_id_changed(self, index: int, value: int) -> None:
        self.capture.set_servo_id(index, value)
        self.refresh()

    def _on_sign_changed(self, index: int, sign: int) -> None:
        self.capture.set_sign(index, sign)
        self.refresh()

    def _build_controls(self, layout: QVBoxLayout) -> None:
        # Barrido del bus: descubre qué servos responden y rellena sus IDs. Es la forma de que el
        # robot pueda informar de posiciones (`R-17`); el mapeo se declara y se verifica moviendo
        # cada eje y viendo qué barra se mueve.
        scan_row = QHBoxLayout()
        self.scan_button = QPushButton("Detectar servos")
        self.scan_button.setIcon(self._icons.qicon("ic_diagnostics", 16, theme=self._theme))
        self.scan_button.setToolTip(
            "Barrido del bus (SERVO_SCAN): rellena los IDs de los servos que respondan, en orden "
            "ascendente. Comprueba después moviendo cada eje."
        )
        self.scan_button.clicked.connect(self.scan_requested.emit)
        scan_row.addWidget(self.scan_button)
        self.scan_hint = QLabel(
            "Sin IDs de servo el robot no puede leer ninguna posición: no habrá nada que capturar."
        )
        self.scan_hint.setObjectName("SectionLabel")
        self.scan_hint.setWordWrap(True)
        scan_row.addWidget(self.scan_hint, 1)
        layout.addLayout(scan_row)

        actions = QHBoxLayout()
        self.record_button = QPushButton("Grabar rangos")
        self.record_button.setObjectName("Primary")
        self.record_button.setIcon(self._icons.qicon("ic_play", 16, color="#1B1F27"))
        self.record_button.clicked.connect(self.toggle_recording)
        actions.addWidget(self.record_button)
        self.reset_button = QPushButton("Reiniciar captura")
        self.reset_button.clicked.connect(self.reset_capture)
        actions.addWidget(self.reset_button)
        actions.addStretch(1)
        self.save_button = QPushButton("Guardar calibración")
        self.save_button.setIcon(self._icons.qicon("ic_save", 16, theme=self._theme))
        self.save_button.setToolTip(
            "Escribe la calibración en la memoria del robot (AT24C256), la relee para verificarla "
            "y guarda una copia local en Calibraciones/."
        )
        self.save_button.clicked.connect(self.request_save)
        actions.addWidget(self.save_button)
        layout.addLayout(actions)

        self.feedback = QLabel("")
        self.feedback.setObjectName("SectionLabel")
        self.feedback.setWordWrap(True)
        layout.addWidget(self.feedback)

        note = QLabel(
            "Importante: mueve cada eje por todo su recorrido dentro de 0..4095 sin cruzar el "
            "salto 0/4095. El cero de J1–J5 se calcula automáticamente según el rango medido "
            "(punto medio; 60 % desde −180° en J3) y J6 conserva su valor. La calibración se "
            "guarda en el robot y «Calibraciones» es solo una copia de respaldo."
        )
        note.setObjectName("SectionLabel")
        note.setWordWrap(True)
        layout.addWidget(note)

    # ------------------------------------------------------------------ lectura
    def set_readings(self, counts) -> None:
        """Una muestra de telemetría: alimenta la captura y refresca la pantalla."""
        self.capture.update(counts)
        self.refresh()

    def servo_ids(self) -> tuple[int, ...]:
        """IDs de servo declarados por eje (``0`` = sin asignar).

        Los usa la aplicación para pedir al robot la posición de esos IDs por el bus cuando todavía
        no hay calibración guardada (`D-82`).
        """
        return tuple(self.capture.reading(index).servo_id for index in range(self.config.dof))

    def refresh(self) -> None:
        for row in self.rows:
            row.refresh(self.capture)
        missing = self.capture.missing()
        self.save_button.setEnabled(not missing)
        if missing:
            self.feedback.setText("Falta para poder guardar: " + "; ".join(missing))
        elif self._last_save_message:
            self.feedback.setText(self._last_save_message)
        else:
            self.feedback.setText("Todo listo para guardar la calibración.")

    # ------------------------------------------------------------------ captura
    def toggle_recording(self) -> None:
        if self.capture.recording:
            self.capture.stop()
        else:
            self.capture.start()
        self._sync_recording_ui()

    def _sync_recording_ui(self) -> None:
        if self.capture.recording:
            self.status_chip.setText("GRABANDO RANGOS")
            self.status_chip.setObjectName("ChipOk")
            self.record_button.setText("Detener captura")
        else:
            self.status_chip.setText("DETENIDO")
            self.status_chip.setObjectName("ChipOffline")
            self.record_button.setText("Grabar rangos")
        style = self.status_chip.style()
        if style is not None:
            style.unpolish(self.status_chip)
            style.polish(self.status_chip)
        self.refresh()

    def reset_capture(self) -> None:
        self.capture.reset()
        self._last_save_message = ""
        self._sync_recording_ui()

    def is_recording(self) -> bool:
        return self.capture.recording

    def feedback_text(self) -> str:
        return self.feedback.text()

    # ------------------------------------------------------------------ barrido
    def on_scan_result(self, ids: Sequence[int]) -> None:
        """Resultado del barrido: rellena los IDs y lo dice, sin inventar el mapeo."""
        assigned = assign_detected_ids(self.capture, ids)
        if assigned:
            for row in self.rows:
                row.apply_servo_id(self.capture.reading(row.index).servo_id)
            message = (
                "IDs asignados en orden ascendente: "
                + ", ".join(
                    f"{self.rows[index].label}={value}" for index, value in enumerate(assigned)
                )
                + ". Comprueba moviendo cada eje: la barra que se mueva es la de ese eje."
            )
        else:
            message = (
                f"El barrido encontró {len(tuple(ids))} servo(s) y hay {self.config.dof} ejes: "
                "no se asigna nada para no adivinar. Revisa la alimentación del bus."
            )
        self._last_save_message = message
        self.scan_hint.setText(message)
        self.notice.emit("RB-DIA-002", {"count": len(tuple(ids))})
        self.refresh()

    # ------------------------------------------------------------------ guardado
    def request_save(self) -> None:
        """Construye la calibración y la pide. Nunca envía una a medias."""
        try:
            calibration = self.capture.build()
        except CalibrationError as exc:
            self._last_save_message = str(exc)
            self.feedback.setText(str(exc))
            self.notice.emit("RB-CAL-003", {"reason": str(exc), "detail": str(exc)})
            return
        adjustments = self.capture.last_build_adjustments()
        if adjustments:
            detail = (
                "Holgura física (≤ 2°) acotada a los topes de producto en: "
                + ", ".join(adjustments)
            )
            self.notice.emit("RB-CAL-007", {"detail": detail})
            self._last_save_message = detail
            self.feedback.setText(detail)
        self.capture.stop()
        self._sync_recording_ui()
        self.save_requested.emit(calibration)

    def on_saved(self, ok: bool, message: str) -> None:
        """Resultado del guardado, tal y como lo cuenta la aplicación.

        El botón **no** se deshabilita si el robot rechazó la escritura: la captura sigue siendo
        válida y el usuario tiene que poder reintentar (por ejemplo, después de reconectar).
        """
        self._last_save_message = message
        self.feedback.setText(message)
        self.save_button.setEnabled(not self.capture.missing())

    def closeEvent(self, event) -> None:  # noqa: N802 - convención de Qt
        self.capture.stop()
        self.closed.emit()
        super().closeEvent(event)
