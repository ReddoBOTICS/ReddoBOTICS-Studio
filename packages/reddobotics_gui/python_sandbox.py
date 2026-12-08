"""Sandbox de Python desde la interfaz: un `QProcess` y poco más (`E8`).

Reglas que sigue:

* **el hilo de la interfaz no ejecuta el script**: se lanza un proceso aparte
  (`python -m reddobotics_sandbox`) y se espera con señales (`03-code-quality-and-testing.md` §2);
* el proceso se puede **matar** (timeout o botón «Detener») y el panel nunca se queda colgado;
* este módulo **no** decide qué se hace con el programa: solo devuelve lo que el script pidió. Quien
  simula o ejecuta es la aplicación, con su sesión y su política.

El contrato con el proceso hijo está en `reddobotics_sandbox.client` (petición y resultado en JSON).
"""

from __future__ import annotations

import json
from pathlib import Path

from PySide6.QtCore import QObject, QProcess, QProcessEnvironment, QTimer, Signal, Slot

from reddobotics_core import runtime_root
from reddobotics_sandbox import SandboxProtocolError, result_from_json
from reddobotics_sandbox.client import command, environment

__all__ = ["DEFAULT_TIMEOUT_MS", "PROJECT_ROOT", "SandboxWorker"]

#: Directorio del proyecto (o carpeta del ejecutable): es el `cwd` del proceso hijo.
PROJECT_ROOT = runtime_root()

#: Tope de tiempo para construir el programa. Un script que lo supera es un bucle sin salida: se mata
#: y se dice. Es un valor de partida, medible y revisable (no una promesa).
DEFAULT_TIMEOUT_MS = 10_000


class SandboxWorker(QObject):
    """Ejecuta **una** petición del sandbox en su propio proceso y publica el resultado.

    Uso: ``worker = SandboxWorker(request); worker.finished.connect(...); worker.start()``. El worker
    se destruye cuando termina (o cuando la aplicación lo pide con `cancel`). En modo ``live``,
    mantiene abierto el canal de comunicación para imprimir en vivo y atender llamadas IPC.
    """

    started = Signal()
    printed_line = Signal(str)
    rpc_requested = Signal(object)  # dict {"rpc": id, "op": ..., ...}
    finished = Signal(object)  # SandboxResult
    failed = Signal(str)

    def __init__(
        self,
        request: dict,
        *,
        timeout_ms: int | None = None,
        parent=None,
    ) -> None:
        super().__init__(parent)
        self._request = dict(request)
        self._live_mode = str(self._request.get("mode", "check") or "check") == "live"
        if timeout_ms is None:
            self._timeout_ms = 0 if self._live_mode else DEFAULT_TIMEOUT_MS
        else:
            self._timeout_ms = int(timeout_ms)
        self._process: QProcess | None = None
        self._timer: QTimer | None = None
        self._cancelled = False
        self._done = False
        self._stdout_buf = ""
        self._final_result = None

    # ------------------------------------------------------------------ API
    def start(self) -> None:
        """Arranca el proceso hijo y le entrega la petición por *stdin*."""
        program, *arguments = command()
        process = QProcess(self)
        process.setProgram(program)
        process.setArguments(arguments)
        process.setWorkingDirectory(str(PROJECT_ROOT))
        env = QProcessEnvironment.systemEnvironment()
        for key, value in environment().items():
            env.insert(key, value)
        process.setProcessEnvironment(env)
        process.readyReadStandardOutput.connect(self._on_stdout_ready)
        process.finished.connect(self._on_finished)
        process.errorOccurred.connect(self._on_error)
        self._process = process

        timer = QTimer(self)
        timer.setSingleShot(True)
        timer.timeout.connect(self._on_timeout)
        self._timer = timer

        process.start()
        payload = json.dumps(self._request).encode("utf-8")
        if self._live_mode:
            process.write(payload + b"\n")
        else:
            process.write(payload)
            process.closeWriteChannel()
        if self._timeout_ms > 0:
            timer.start(self._timeout_ms)
        self.started.emit()

    def send_rpc_reply(
        self, rpc_id: int, *, ok: bool, value: object = None, error: str | None = None
    ) -> None:
        """Envía al proceso hijo el resultado de una operación IPC en modo ``live``."""
        if self._process is None or self._done or self._cancelled:
            return
        if self._process.state() == QProcess.ProcessState.NotRunning:
            return
        msg = json.dumps({"rpc": int(rpc_id), "ok": bool(ok), "value": value, "error": error})
        self._process.write((msg + "\n").encode("utf-8"))

    def cancel(self) -> None:
        """Mata el proceso (botón «Detener» o cierre de la aplicación). No emite resultado."""
        self._cancelled = True
        if self._timer is not None:
            self._timer.stop()
        if self._process is not None and self._process.state() != QProcess.ProcessState.NotRunning:
            self._process.kill()
        self._process = None

    def is_running(self) -> bool:
        return self._process is not None and not self._done

    # ------------------------------------------------------------------ eventos
    @Slot()
    def _on_stdout_ready(self) -> None:
        if self._process is None or not self._live_mode or self._cancelled or self._done:
            return
        chunk = bytes(self._process.readAllStandardOutput().data()).decode("utf-8", errors="replace")
        if not chunk:
            return
        self._stdout_buf += chunk
        self._drain_live_lines()

    def _drain_live_lines(self) -> None:
        while "\n" in self._stdout_buf:
            line, self._stdout_buf = self._stdout_buf.split("\n", 1)
            self._handle_live_line(line.strip())

    def _handle_live_line(self, line: str) -> None:
        if not line:
            return
        try:
            msg = json.loads(line)
        except json.JSONDecodeError:
            return
        if not isinstance(msg, dict):
            return
        if msg.get("event") == "print":
            self.printed_line.emit(str(msg.get("line", "")))
            return
        if "rpc" in msg:
            self.rpc_requested.emit(msg)
            return
        if "ok" in msg:
            self._final_result = result_from_json(line)

    @Slot()
    def _on_timeout(self) -> None:
        seconds = self._timeout_ms / 1000.0
        self.cancel()
        self._done = True
        self.failed.emit(
            f"el script no terminó en {seconds:.1f} s: se ha detenido (¿un bucle sin salida?)"
        )

    @Slot(QProcess.ProcessError)
    def _on_error(self, error) -> None:
        if self._done or self._cancelled:
            return
        if error == QProcess.ProcessError.FailedToStart:
            self._done = True
            self.failed.emit("no se pudo arrancar el proceso del sandbox de Python")

    @Slot(int, QProcess.ExitStatus)
    def _on_finished(self, exit_code: int, _status) -> None:
        if self._done or self._cancelled:
            return
        self._done = True
        if self._timer is not None:
            self._timer.stop()
        process = self._process
        self._process = None
        if process is None:
            return
        stdout_rest = bytes(process.readAllStandardOutput().data()).decode("utf-8", errors="replace")
        stderr = bytes(process.readAllStandardError().data()).decode("utf-8", errors="replace")
        if self._live_mode:
            self._stdout_buf += stdout_rest
            self._drain_live_lines()
            if self._stdout_buf.strip():
                self._handle_live_line(self._stdout_buf.strip())
                self._stdout_buf = ""
            if self._final_result is not None:
                self.finished.emit(self._final_result)
                return
            detail = stderr.strip().splitlines()[-1] if stderr.strip() else "sin más información"
            self.failed.emit(f"el sandbox terminó sin resultado final (código {exit_code}: {detail})")
            return
        try:
            # El runner sale con 1 cuando el script falla, y **aun así** escribe el resultado: el
            # código de salida solo importa si no hay JSON legible.
            result = result_from_json(stdout_rest.strip())
        except SandboxProtocolError as exc:
            detail = stderr.strip().splitlines()[-1] if stderr.strip() else "sin más información"
            self.failed.emit(f"{exc} (código {exit_code}: {detail})")
            return
        self.finished.emit(result)
