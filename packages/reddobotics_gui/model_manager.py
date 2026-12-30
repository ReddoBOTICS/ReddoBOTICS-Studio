"""Model manager dialog: import, validate and select robot models.

First GUI piece of ReddoBOTICS Studio. It respects the architecture rules:

* all heavy work (import, validation) runs in a worker thread (`workers.py`);
* every message is shown with an explicit severity word (``INFO``/``WARN``/``ERROR``),
  never colour alone;
* the stylesheet comes from the approved tokens (`tokens.py`), never from literals;
* the dialog does not change any protocol or model contract to make the UI easier.
"""

from __future__ import annotations

import json
from pathlib import Path

from PySide6.QtCore import Qt, QUrl, Signal
from PySide6.QtGui import QColor, QDesktopServices
from PySide6.QtWidgets import (
    QCheckBox,
    QDialog,
    QFileDialog,
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QListWidget,
    QListWidgetItem,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QSplitter,
    QVBoxLayout,
    QWidget,
)

from reddobotics_core import MANIFEST_NAME, ValidationIssue, load_manifest, runtime_root

from .tokens import build_qss, token
from .workers import ImportWorker, ValidateWorker, start_worker

__all__ = [
    "ModelManagerDialog",
    "PREFERRED_DEFAULT_MODELS",
    "default_models_root",
    "discover_model_packages",
]

PREFERRED_DEFAULT_MODELS: tuple[str, ...] = ("hrv2_simplif_description",)


def _package_sort_key(package: Path) -> tuple[int, int, str]:
    """Order production models ahead of preliminary/test packages."""
    name = package.name.lower()
    if name in PREFERRED_DEFAULT_MODELS:
        return (0, PREFERRED_DEFAULT_MODELS.index(name), name)
    is_preliminary = 1 if ("preliminary" in name or "test" in name) else 0
    return (1 + is_preliminary, 0, name)


def discover_model_packages(models_root: str | Path) -> list[Path]:
    """Return valid model package directories under ``models_root`` in priority order."""
    root = Path(models_root)
    if not root.is_dir():
        return []
    return sorted(
        (
            package
            for package in root.iterdir()
            if package.is_dir() and (package / MANIFEST_NAME).is_file()
        ),
        key=_package_sort_key,
    )


def default_models_root() -> Path:
    """``assets/robot_models`` junto al ejecutable portátil o en la raíz del proyecto."""
    return runtime_root() / "assets" / "robot_models"


class ModelManagerDialog(QDialog):
    """Import a URDF package, validate imported models and pick the active one."""

    model_selected = Signal(str)

    def __init__(self, models_root: str | Path | None = None, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setWindowTitle("ReddoBOTICS Studio · Modelos del robot")
        self.resize(1040, 720)
        self._models_root = Path(models_root) if models_root else default_models_root()
        self._threads: list[object] = []
        self._issues: dict[str, list[ValidationIssue]] = {}
        self._selected_package: str | None = None
        self._theme = "dark"

        self._build_ui()
        self.apply_theme(self._theme)
        self.refresh_models()

    # ------------------------------------------------------------------ build
    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(16, 16, 16, 16)
        root.setSpacing(12)

        header = QHBoxLayout()
        title_box = QVBoxLayout()
        title = QLabel("Modelos del robot")
        title.setObjectName("Title")
        subtitle = QLabel(
            "Importa un URDF a assets/robot_models, valídalo y selecciona el modelo activo. "
            "URDF_Files/ es material temporal y no se usa como ruta de producción."
        )
        subtitle.setObjectName("Subtitle")
        subtitle.setWordWrap(True)
        title_box.addWidget(title)
        title_box.addWidget(subtitle)
        header.addLayout(title_box, 1)
        self.theme_toggle = QCheckBox("Tema claro")
        self.theme_toggle.toggled.connect(
            lambda checked: self.apply_theme("light" if checked else "dark")
        )
        header.addWidget(self.theme_toggle, 0, Qt.AlignTop)
        root.addLayout(header)

        splitter = QSplitter(Qt.Horizontal)
        splitter.addWidget(self._build_models_panel())
        splitter.addWidget(self._build_import_panel())
        splitter.setStretchFactor(0, 1)
        splitter.setStretchFactor(1, 1)
        root.addWidget(splitter, 3)

        results_box = QGroupBox("Resultados (INFO · WARN · ERROR)")
        results_layout = QVBoxLayout(results_box)
        self.results = QPlainTextEdit()
        self.results.setReadOnly(True)
        self.results.setPlaceholderText("Aquí aparecen los resultados de validación e importación.")
        results_layout.addWidget(self.results)
        root.addWidget(results_box, 2)

        footer = QHBoxLayout()
        self.root_label = QLabel(f"Directorio de modelos: {self._models_root}")
        self.root_label.setObjectName("Meta")
        footer.addWidget(self.root_label, 1)
        close_button = QPushButton("Cerrar")
        close_button.clicked.connect(self.reject)
        footer.addWidget(close_button)
        root.addLayout(footer)

    def _build_models_panel(self) -> QWidget:
        box = QGroupBox("Modelos importados")
        layout = QVBoxLayout(box)
        # Explicit, always-visible notice about model availability: the criterion is that
        # the app states clearly when there is no model, not only in the results log.
        self.models_notice = QLabel()
        self.models_notice.setObjectName("StateAttention")
        self.models_notice.setWordWrap(True)
        layout.addWidget(self.models_notice)
        self.models_list = QListWidget()
        self.models_list.currentItemChanged.connect(self._on_selection_changed)
        self.models_list.itemDoubleClicked.connect(lambda _item: self.select_current())
        layout.addWidget(self.models_list, 1)

        buttons = QHBoxLayout()
        self.refresh_button = QPushButton("Refrescar")
        self.refresh_button.clicked.connect(self.refresh_models)
        self.validate_button = QPushButton("Validar")
        self.validate_button.clicked.connect(self.validate_models)
        self.select_button = QPushButton("Seleccionar")
        self.select_button.setObjectName("Primary")
        self.select_button.setEnabled(False)
        self.select_button.clicked.connect(self.select_current)
        self.open_folder_button = QPushButton("Abrir carpeta")
        self.open_folder_button.clicked.connect(self._open_models_folder)
        for button in (
            self.refresh_button,
            self.validate_button,
            self.select_button,
            self.open_folder_button,
        ):
            buttons.addWidget(button)
        layout.addLayout(buttons)
        return box

    def _build_import_panel(self) -> QWidget:
        box = QGroupBox("Importar modelo")
        layout = QVBoxLayout(box)
        form = QFormLayout()

        source_row = QHBoxLayout()
        self.source_edit = QLineEdit()
        self.source_edit.setPlaceholderText("ruta\\al\\modelo.urdf")
        self.source_edit.textChanged.connect(self._on_source_changed)
        browse_source = QPushButton("Examinar…")
        browse_source.clicked.connect(self._browse_source)
        source_row.addWidget(self.source_edit, 1)
        source_row.addWidget(browse_source)
        form.addRow("URDF de origen", source_row)

        self.name_edit = QLineEdit()
        self.name_edit.setPlaceholderText("hrv2_prod_v1")
        form.addRow("Nombre del modelo", self.name_edit)

        destination_row = QHBoxLayout()
        self.destination_edit = QLineEdit(str(self._models_root))
        browse_destination = QPushButton("Cambiar…")
        browse_destination.clicked.connect(self._browse_destination)
        destination_row.addWidget(self.destination_edit, 1)
        destination_row.addWidget(browse_destination)
        form.addRow("Destino", destination_row)
        layout.addLayout(form)

        options = QHBoxLayout()
        self.overwrite_check = QCheckBox("Reemplazar si ya existe")
        self.dry_run_check = QCheckBox("Solo analizar (no escribe)")
        options.addWidget(self.overwrite_check)
        options.addWidget(self.dry_run_check)
        layout.addLayout(options)

        actions = QHBoxLayout()
        self.import_button = QPushButton("Importar")
        self.import_button.setObjectName("Primary")
        self.import_button.clicked.connect(lambda: self.start_import(dry_run=False))
        self.analyze_button = QPushButton("Analizar")
        self.analyze_button.clicked.connect(lambda: self.start_import(dry_run=True))
        actions.addWidget(self.import_button)
        actions.addWidget(self.analyze_button)
        layout.addLayout(actions)

        self.progress = QProgressBar()
        self.progress.setRange(0, 0)  # busy indicator: importing is one long step
        self.progress.setVisible(False)
        layout.addWidget(self.progress)
        self.status_label = QLabel("Listo.")
        self.status_label.setObjectName("Meta")
        layout.addWidget(self.status_label)
        layout.addStretch(1)
        return box

    # ------------------------------------------------------------- appearance
    def apply_theme(self, theme: str) -> None:
        self._theme = theme
        self.setStyleSheet(build_qss(theme))

    def log(self, severity: str, message: str) -> None:
        """Append one line. The severity is printed as text, never only as colour."""
        self.results.appendPlainText(f"{severity.upper():5s} · {message}")

    def _set_notice(self, text: str, object_name: str) -> None:
        """Update the availability notice; colour is a secondary cue, the text says it."""
        self.models_notice.setText(text)
        self.models_notice.setObjectName(object_name)
        style = self.models_notice.style()
        style.unpolish(self.models_notice)
        style.polish(self.models_notice)

    def notice_text(self) -> str:
        """What the panel tells the user about model availability (used by the tests)."""
        return self.models_notice.text()

    def _set_busy(self, busy: bool, message: str = "") -> None:
        self.progress.setVisible(busy)
        for button in (
            self.import_button,
            self.analyze_button,
            self.validate_button,
            self.refresh_button,
        ):
            button.setEnabled(not busy)
        if message:
            self.status_label.setText(message)

    # ----------------------------------------------------------------- models
    def discover_packages(self) -> list[Path]:
        return discover_model_packages(self._models_root)

    def refresh_models(self) -> None:
        self.models_list.clear()
        self._issues.clear()
        packages = self.discover_packages()
        if not packages:
            self._set_notice(
                "NO HAY MODELOS IMPORTADOS · importa un URDF para poder operar el robot. "
                "URDF_Files/ es material temporal y no se usa como ruta de producción.",
                "StateAttention",
            )
            self.log("INFO", f"No hay modelos importados en {self._models_root}")
            self.select_button.setEnabled(False)
            return
        self._set_notice(
            f"{len(packages)} modelo(s) importado(s) en {self._models_root}", "Meta"
        )
        for package in packages:
            item = QListWidgetItem(f"{package.name}  ·  sin validar")
            item.setData(Qt.UserRole, str(package))
            self.models_list.addItem(item)
        if self.models_list.count():
            # Preselect the first model so the primary action is immediately usable.
            self.models_list.setCurrentRow(0)
        self.log("INFO", f"{len(packages)} modelo(s) encontrado(s); validando…")
        self.validate_models()

    def validate_models(self) -> None:
        packages = [
            self.models_list.item(index).data(Qt.UserRole)
            for index in range(self.models_list.count())
        ]
        if not packages:
            self.log("WARN", "No hay modelos que validar")
            return
        self._set_busy(True, "Validando modelos…")
        worker = ValidateWorker(packages)
        worker.progress.connect(self.status_label.setText)
        worker.finished.connect(self._on_validation_finished)
        self._threads.append(self._start_worker(worker))

    def _on_validation_finished(self, results) -> None:
        self._set_busy(False, "Validación terminada.")
        by_package = dict(results)
        for index in range(self.models_list.count()):
            item = self.models_list.item(index)
            package = item.data(Qt.UserRole)
            issues = by_package.get(package, [])
            errors = [issue for issue in issues if issue.severity == "error"]
            warnings = [issue for issue in issues if issue.severity == "warning"]
            status = "ERROR" if errors else ("AVISOS" if warnings else "OK")
            display_name = Path(package).name
            dof = "?"
            try:
                manifest = load_manifest(package)
                display_name = str(manifest.get("display_name", display_name))
                dof = str(manifest.get("dof", "?"))
            except Exception:  # noqa: BLE001 - a broken manifest is reported as an issue already
                pass
            item.setText(f"{display_name}  ·  {status}  ·  dof {dof}")
            item.setData(Qt.UserRole + 1, issues)
            # Colour is a *secondary* cue: the status word is already in the text.
            colour_token = (
                "color-state-error"
                if errors
                else ("color-state-attention" if warnings else "color-state-ok")
            )
            item.setForeground(QColor(token(colour_token, self._theme)))
            for issue in errors:
                self.log("ERROR", f"{Path(package).name}: {issue.message}")
            for issue in warnings:
                self.log("WARN", f"{Path(package).name}: {issue.message}")
        if self.models_list.count() and self.models_list.currentItem() is None:
            self.models_list.setCurrentRow(0)
        self._on_selection_changed(self.models_list.currentItem(), None)

    def _on_selection_changed(self, current, _previous) -> None:
        issues = current.data(Qt.UserRole + 1) if current is not None else None
        has_errors = any(issue.severity == "error" for issue in (issues or []))
        self.select_button.setEnabled(current is not None and not has_errors)

    def selected_package(self) -> str | None:
        item = self.models_list.currentItem()
        return item.data(Qt.UserRole) if item is not None else None

    def select_current(self) -> None:
        package = self.selected_package()
        if not package:
            self.log("WARN", "Selecciona un modelo de la lista")
            return
        self._selected_package = package
        self.log("INFO", f"Modelo seleccionado: {package}")
        self.model_selected.emit(package)
        self.accept()

    def _open_models_folder(self) -> None:
        self._models_root.mkdir(parents=True, exist_ok=True)
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(self._models_root)))

    # ----------------------------------------------------------------- import
    def _on_source_changed(self, text: str) -> None:
        if text and not self.name_edit.text().strip():
            self.name_edit.setText(Path(text).stem)

    def _browse_source(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self, "Selecciona un URDF", str(Path.home()), "URDF (*.urdf)"
        )
        if path:
            self.source_edit.setText(path)

    def _browse_destination(self) -> None:
        directory = QFileDialog.getExistingDirectory(
            self, "Directorio de modelos", str(self._models_root)
        )
        if directory:
            self.destination_edit.setText(directory)
            self._models_root = Path(directory)
            self.root_label.setText(f"Directorio de modelos: {self._models_root}")
            self.refresh_models()

    def start_import(self, dry_run: bool) -> None:
        """Kick off an import (or a dry run) in a worker thread. Never blocks the UI."""
        source = self.source_edit.text().strip()
        if not source:
            self.log("ERROR", "Indica el URDF de origen antes de importar")
            return
        if not Path(source).exists():
            self.log("ERROR", f"El URDF de origen no existe: {source}")
            return
        destination = self.destination_edit.text().strip() or str(self._models_root)
        self._set_busy(True, "Analizando…" if dry_run else "Importando…")
        self.log("INFO", f"{'Analizando' if dry_run else 'Importando'} {source}")

        worker = ImportWorker(
            source_urdf=source,
            destination_root=destination,
            name=self.name_edit.text().strip() or None,
            overwrite=self.overwrite_check.isChecked(),
            dry_run=dry_run,
        )
        worker.progress.connect(self.status_label.setText)
        worker.finished.connect(self._on_import_finished)
        worker.failed.connect(self._on_import_failed)
        self._threads.append(self._start_worker(worker))

    def _on_import_finished(self, report) -> None:
        self._set_busy(False, "Listo.")
        for entry in report.rewritten:
            self.log("INFO", f"referencia reescrita: {entry.original} → {entry.portable}")
        for warning in report.warnings:
            self.log("WARN", warning)
        for error in report.errors:
            self.log("ERROR", error)
        if report.errors:
            self.log("ERROR", "La importación no se completó; el paquete incompleto se ha descartado")
            return
        if report.up_to_date:
            state = "sin cambios (ya estaba al día)"
        elif report.dry_run:
            state = "análisis completado (no se escribió nada)"
        else:
            state = "importado"
        self.log(
            "INFO",
            f"Modelo {report.name}: {state} · dof {report.dof} · "
            f"{len(report.files)} archivo(s) · {report.total_bytes} B",
        )
        if not report.has_tcp_frame:
            self.log(
                "WARN",
                "El modelo no declara frame de herramienta (tool0/tcp*): MoveL lo exigirá",
            )
        if not report.dry_run and not report.up_to_date:
            self.refresh_models()

    def _on_import_failed(self, message: str) -> None:
        self._set_busy(False, "Error.")
        self.log("ERROR", message)

    # ------------------------------------------------------------------ hilos
    def _start_worker(self, worker) -> object:
        """Arranca un worker con la **aplicación** como padre del hilo, no el diálogo.

        Por qué no el diálogo: si el diálogo se destruye mientras el trabajo está en vuelo, Qt
        destruye también el `QThread` y **aborta el proceso** (`QThread: Destroyed while thread is
        still running`), sin traza de Python. Parentando a la aplicación, el hilo sobrevive a la
        ventana, termina su trabajo y se borra solo (`thread.finished` → `deleteLater`).
        """
        from PySide6.QtWidgets import QApplication

        return start_worker(worker, QApplication.instance())

    # ------------------------------------------------------------------ cierre
    def shutdown(self) -> None:
        """Espera a que terminen los hilos de trabajo antes de destruir el diálogo.

        Motivo (defecto real, encontrado al ejecutar la suite completa): los hilos se crean con el
        diálogo como padre del hilo. Si el diálogo se destruye mientras un
        hilo sigue corriendo, Qt aborta el proceso (`QThread: Destroyed while thread is still
        running`) **sin traza de Python**: la aplicación se cierra y no queda ni un mensaje. Aquí se
        pide a cada hilo que termine y se espera de verdad.
        """
        for thread in list(self._threads):
            try:
                if thread.isRunning():
                    thread.quit()
                    thread.wait(2000)
            except RuntimeError:  # el objeto C++ ya se destruyó: nada que esperar
                pass
        self._threads.clear()

    def done(self, result: int) -> None:
        """Antes de cerrar, espera a los hilos: ver :meth:`shutdown`."""
        self.shutdown()
        super().done(result)

    def closeEvent(self, event) -> None:  # noqa: N802 - Qt naming convention
        """Confirm closing only when there is something to lose (an import in flight)."""
        self.shutdown()
        if self.progress.isVisible():
            from PySide6.QtWidgets import QMessageBox

            answer = QMessageBox.question(
                self,
                "Importación en curso",
                "Hay una importación en curso. Si cierras ahora el paquete podría quedar "
                "incompleto (sin manifiesto, por lo que no será seleccionable). ¿Cerrar igualmente?",
            )
            if answer != QMessageBox.Yes:
                event.ignore()
                return
        super().closeEvent(event)
