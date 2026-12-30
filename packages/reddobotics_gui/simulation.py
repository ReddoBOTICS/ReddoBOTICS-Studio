"""Reproducción sobre el gemelo digital, sin hardware (`OFFLINE_SIMULATION`).

En simulación **no se envía nada**: el jogging y las secuencias mueven el gemelo en la pantalla.
Este módulo es el único que anima el gemelo, para que la simulación no se implemente dos veces
(una en el jogging y otra en el programa).

Lo que **no** hace: no decide límites. Los límites los valida el motor de movimiento compartido
(`reddobotics_core.motion`), igual que en hardware; aquí solo se dibuja lo que ya se validó.
"""

from __future__ import annotations

from PySide6.QtCore import QObject, QTimer, Signal

from .data_state import DataState

__all__ = ["SimulationPlayer"]

TICK_MS = 20  # ~50 Hz: suficiente para que el movimiento se vea fluido y barato en CPU


class SimulationPlayer(QObject):
    """Anima el gemelo siguiendo puntos de trayectoria o pasos de una secuencia.

    Se apoya en `set_joint_positions` del gemelo: si no hay modelo cargado, avisa y no hace nada
    (nunca se inventa una pose).
    """

    finished = Signal()
    step_started = Signal(str)  # descripción del paso que empieza (para el registro)
    active_path_changed = Signal(object)  # ruta del bloque ejecutándose o None
    led_changed = Signal(int, int, int, int)  # (aro, r, g, b) para sincronizar indicadores RGB

    def __init__(self, twin, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self._twin = twin
        self._timer = QTimer(self)
        self._timer.setInterval(TICK_MS)
        self._timer.timeout.connect(self._tick)
        self._frames: list[tuple[float, tuple[float, ...]]] = []  # (tiempo acumulado, q_model)
        self._notes: list[tuple[float, str]] = []  # marcas informativas para pasos sin hardware
        self._path_events: list[tuple[float, object]] = []
        self._led_events: list[tuple[float, int, int, int, int]] = []
        self._note_cursor = 0
        self._path_cursor = 0
        self._led_cursor = 0
        self._cursor = 0
        self._elapsed_ms = 0
        self._playing = False
        self.last_error = ""

    # ------------------------------------------------------------------ estado
    def is_playing(self) -> bool:
        return self._playing

    def stop(self) -> None:
        """Corta la reproducción (STOP del usuario o cierre de la ventana)."""
        if self._playing:
            self._playing = False
        had_paths = bool(self._path_events)
        self._timer.stop()
        self._frames = []
        self._notes = []
        self._path_events = []
        self._led_events = []
        self._note_cursor = 0
        self._path_cursor = 0
        self._led_cursor = 0
        self._cursor = 0
        self._elapsed_ms = 0
        if had_paths:
            self.active_path_changed.emit(None)

    # ------------------------------------------------------------------ entrada
    def play_trajectory(self, points) -> bool:
        """Reproduce una trayectoria planificada (`TrajectoryPoint` con `q_model_rad` y `time_s`)."""
        frames = [
            (float(point.time_s) * 1000.0, tuple(float(value) for value in point.q_model_rad))
            for point in points
        ]
        return self._start(frames)

    def play_sequence(self, steps, joint_deg_to_model, *, step_paths=None) -> bool:
        """Reproduce una secuencia de pasos ``("move", grados, duración_s)`` / ``("wait", s)``.

        ``joint_deg_to_model`` convierte los grados del usuario a la configuración del modelo: se
        inyecta para no duplicar aquí las dos convenciones (`D-52`). Los pasos sin geometría física
        (`output`, `output_ch`, `led`, `stepper`, `wait_input`) se conservan en orden y se emiten por
        `step_started`. ``step_paths`` opcional permite resaltar el bloque en ejecución.
        """
        if self._twin.joint_positions() is None:
            self.last_error = "sin modelo cargado: no hay nada que simular"
            return False
        current = tuple(float(value) for value in self._twin.joint_positions())
        frames: list[tuple[float, tuple[float, ...]]] = [(0.0, current)]
        notes: list[tuple[float, str]] = []
        path_events: list[tuple[float, object]] = []
        led_events: list[tuple[float, int, int, int, int]] = []
        clock_ms = 0.0
        for idx, step in enumerate(steps):
            if step_paths is not None and idx < len(step_paths):
                path_events.append((clock_ms, step_paths[idx]))
            if step[0] == "wait":
                clock_ms += float(step[1]) * 1000.0
                frames.append((clock_ms, current))
                continue
            if step[0] == "output":
                notes.append((clock_ms, f"simulación: gripper {'ON' if int(step[1]) else 'OFF'}"))
                continue
            if step[0] == "output_ch":
                ch_names = {1: "OUT1", 2: "OUT2", 3: "GRIPPER_OUT"}
                name = ch_names.get(int(step[1]), f"OUT{step[1]}")
                notes.append((clock_ms, f"simulación: salida {name} → {'ON' if int(step[2]) else 'OFF'}"))
                continue
            if step[0] == "wait_input":
                in_names = {1: "IN1", 2: "IN2", 3: "GRIPPER_IN"}
                name = in_names.get(int(step[1]), f"IN{step[1]}")
                level = "ALTO" if int(step[2]) else "BAJO"
                notes.append((clock_ms, f"simulación: esperar {name} == {level} (sin hardware en gemelo)"))
                continue
            if step[0] == "stepper":
                notes.append(
                    (
                        clock_ms,
                        f"simulación: mover stepper {int(step[1]):+d} pasos a {int(step[2])} pasos/seg",
                    )
                )
                continue
            if step[0] == "led":
                ring, red, green, blue = int(step[1]), int(step[2]), int(step[3]), int(step[4])
                notes.append((clock_ms, f"simulación: LED aro {ring} ({red},{green},{blue})"))
                led_events.append((clock_ms, ring, red, green, blue))
                continue
            _kind, joint_deg, duration_s = step
            target = tuple(float(value) for value in joint_deg_to_model(joint_deg))
            duration_ms = max(1.0, float(duration_s) * 1000.0)
            # Interpolación lineal por tramos: el gemelo muestra el recorrido, no solo el destino.
            samples = max(2, int(duration_ms / TICK_MS))
            for index in range(1, samples + 1):
                fraction = index / float(samples)
                q = tuple(
                    current[axis] + (target[axis] - current[axis]) * fraction
                    for axis in range(len(target))
                )
                frames.append((clock_ms + duration_ms * fraction, q))
            clock_ms += duration_ms
            current = target
        return self._start(frames, notes=notes, path_events=path_events, led_events=led_events)

    # ------------------------------------------------------------------ interno
    def _start(
        self,
        frames: list[tuple[float, tuple[float, ...]]],
        *,
        notes: list[tuple[float, str]] = (),
        path_events: list[tuple[float, object]] = (),
        led_events: list[tuple[float, int, int, int, int]] = (),
    ) -> bool:
        self.stop()
        if not frames:
            self.last_error = "no hay nada que reproducir"
            return False
        if self._twin.joint_positions() is None:
            self.last_error = "sin modelo cargado: no hay nada que simular"
            return False
        self.last_error = ""
        self._frames = frames
        self._notes = list(notes)
        self._path_events = list(path_events)
        self._led_events = list(led_events)
        self._note_cursor = 0
        self._path_cursor = 0
        self._led_cursor = 0
        self._cursor = 0
        self._elapsed_ms = 0
        self._playing = True
        self._apply_frame(frames[0][1])
        self._flush_notes()
        self._timer.start()
        return True

    def _flush_notes(self) -> None:
        while self._note_cursor < len(self._notes) and self._notes[self._note_cursor][0] <= self._elapsed_ms:
            self.step_started.emit(self._notes[self._note_cursor][1])
            self._note_cursor += 1
        while (
            self._led_cursor < len(self._led_events)
            and self._led_events[self._led_cursor][0] <= self._elapsed_ms
        ):
            _, ring, red, green, blue = self._led_events[self._led_cursor]
            self.led_changed.emit(ring, red, green, blue)
            self._led_cursor += 1
        while (
            self._path_cursor < len(self._path_events)
            and self._path_events[self._path_cursor][0] <= self._elapsed_ms
        ):
            self.active_path_changed.emit(self._path_events[self._path_cursor][1])
            self._path_cursor += 1

    def _tick(self) -> None:
        self._elapsed_ms += TICK_MS
        while self._cursor + 1 < len(self._frames) and self._frames[self._cursor + 1][0] <= self._elapsed_ms:
            self._cursor += 1
        self._apply_frame(self._frames[self._cursor][1])
        self._flush_notes()
        if self._cursor >= len(self._frames) - 1:
            self.stop()
            self.finished.emit()

    def _apply_frame(self, q_model) -> None:
        try:
            self._twin.set_joint_positions(q_model, DataState.SIMULATED)
        except Exception:  # noqa: BLE001 - dibujar nunca debe tumbar la aplicación
            self.stop()
