"""Entrada de la aplicación de escritorio.

Uso (con PySide6 instalado en el intérprete y `packages/` en `PYTHONPATH`)::

    python -m reddobotics_gui

Arranca el flujo completo: splash → landing (conectar robot o simulación offline) → ventana
principal con el gemelo, el riel de paneles, el registro de eventos y la barra de estado. Todo el
trabajo pesado (E/S serie, importación de modelos) ocurre en hilos aparte, nunca en el hilo de la
interfaz.
"""

from __future__ import annotations

import sys


def main(argv: list[str] | None = None) -> int:
    args = list(sys.argv if argv is None else argv)
    if "--sandbox-worker" in args[1:]:
        from reddobotics_sandbox.runner import main as sandbox_main

        return int(sandbox_main())
    from .app import RobotApp, install_excepthook

    app = RobotApp(argv=args)
    install_excepthook(app)
    return app.start()


if __name__ == "__main__":
    raise SystemExit(main())
