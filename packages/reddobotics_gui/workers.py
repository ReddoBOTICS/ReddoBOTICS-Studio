"""Qt workers: model import and validation run off the GUI thread.

Rule (`.clinerules/03-code-quality-and-testing.md` §2): the GUI thread never does serial
I/O, long planning or heavy filesystem work. Importing a model copies megabytes of meshes
and hashes every file, so it runs here, in a ``QThread``, and reports back with signals.
"""

from __future__ import annotations

from PySide6.QtCore import QObject, QThread, Signal, Slot

from reddobotics_core import ModelImportError, ValidationIssue, import_model, validate_model_package

__all__ = ["ImportWorker", "ValidateWorker", "start_worker"]


class ImportWorker(QObject):
    """Runs :func:`import_model` in a worker thread."""

    progress = Signal(str)
    finished = Signal(object)  # ImportReport
    failed = Signal(str)

    def __init__(
        self,
        source_urdf: str,
        destination_root: str,
        name: str | None = None,
        overwrite: bool = False,
        dry_run: bool = False,
    ) -> None:
        super().__init__()
        self._source = source_urdf
        self._destination_root = destination_root
        self._name = name
        self._overwrite = overwrite
        self._dry_run = dry_run

    @Slot()
    def run(self) -> None:
        self.progress.emit(f"Importando {self._source}")
        try:
            report = import_model(
                source_urdf=self._source,
                destination_root=self._destination_root,
                name=self._name,
                overwrite=self._overwrite,
                dry_run=self._dry_run,
            )
        except ModelImportError as exc:
            self.failed.emit(str(exc))
            return
        except Exception as exc:  # noqa: BLE001 - report any unexpected failure to the user
            self.failed.emit(f"{type(exc).__name__}: {exc}")
            return
        self.finished.emit(report)


class ValidateWorker(QObject):
    """Validates every imported package under a root directory."""

    progress = Signal(str)
    finished = Signal(object)  # list[tuple[str, list[ValidationIssue]]]

    def __init__(self, packages: list[str]) -> None:
        super().__init__()
        self._packages = packages

    @Slot()
    def run(self) -> None:
        results: list[tuple[str, list[ValidationIssue]]] = []
        for package in self._packages:
            self.progress.emit(f"Validando {package}")
            try:
                results.append((package, validate_model_package(package)))
            except Exception as exc:  # noqa: BLE001 - a broken package must not kill the worker
                results.append(
                    (package, [ValidationIssue("error", f"{type(exc).__name__}: {exc}")])
                )
        self.finished.emit(results)


def start_worker(worker: QObject, parent: QObject | None = None) -> QThread:
    """Move ``worker`` to a fresh ``QThread``, start it and keep both objects alive.

    Two lifetime details matter here and are easy to get wrong:

    * ``moveToThread`` does **not** reparent the worker, so without a Python reference it
      would be garbage-collected as soon as the caller returns and the thread would start
      with a dangling receiver (the work would silently never run);
    * the thread is parented to ``parent`` so it is not collected while running;
    * the thread **quits itself when the work ends**. Sin esto, ``QThread.run()`` deja su bucle de
      eventos vivo indefinidamente y el hilo sigue "corriendo" aunque el trabajo haya terminado;
      destruir entonces el objeto (al cerrar el diálogo o la aplicación) hace que Qt **aborte el
      proceso** con ``QThread: Destroyed while thread is still running``, sin traza de Python. Este
      aborto se reprodujo ejecutando la suite completa (código de salida ``0xC0000409``), y es la
      misma clase de cierre anómalo que se observó usando la aplicación.
    """
    thread = QThread(parent)
    worker.moveToThread(thread)
    thread.started.connect(worker.run)
    for signal_name in ("finished", "failed"):
        signal = getattr(worker, signal_name, None)
        if signal is not None:
            signal.connect(thread.quit)
    thread.finished.connect(worker.deleteLater)
    thread.finished.connect(thread.deleteLater)
    # Keep a strong reference to the worker for as long as the thread object lives.
    thread._rb_worker = worker  # type: ignore[attr-defined]
    thread.start()
    return thread
