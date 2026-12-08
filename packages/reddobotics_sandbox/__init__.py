"""Sandbox educativo de Python (`E8`): ejecuta el script del alumno en un **proceso aparte**.

Por qué un proceso aparte, y no un hilo: el script de un alumno puede quedarse en un bucle infinito,
llenar la memoria o llamar a ``exit()``. En un hilo, cualquiera de las tres cosas se lleva por delante
la interfaz; en un proceso, el padre lo mata y sigue funcionando (`EDU-03`). Además, el proceso hijo
**no tiene sesión con el robot**: no puede mover nada ni escribir la EEPROM ni aunque el script se
salga de la lista blanca, porque no hay a dónde salir (la aplicación decide qué hacer con el programa
que el script construye).

Qué ejecuta: el script con un ``__builtins__`` recortado (sin ``open``, ``eval``, ``exec``, ``import``
libre…) y solo dos módulos importables, ``math`` y ``reddobotics``. La API que se le da es el
**grabador** de la fachada: ``HRV2.connect()`` dentro del sandbox no abre ningún puerto y devuelve el
robot que graba las llamadas, así que el mismo script vale para el sandbox y para VS Code.

Límite declarado, para no prometer de más: esto es una barrera contra **accidentes** (no bloquear la
interfaz, no tocar ficheros, no escribir la EEPROM) y contra el uso normal de un alumno. No es una
cárcel para código deliberadamente hostil: el dueño de la máquina puede ejecutar Python cuando quiera.
Lo que sí es una garantía real es que el sandbox **no tiene robot ni EEPROM** en el proceso.

Requisitos: `EDU-01`, `EDU-02`, `EDU-03`, `EDU-05`.
"""

from __future__ import annotations

from .client import (
    PACKAGES_DIR,
    SandboxProtocolError,
    SandboxResult,
    build_request,
    command,
    environment,
    result_from_json,
)
from .runner import ALLOWED_MODULES, REQUEST_SCHEMA, RESULT_SCHEMA, main, run_request

__all__ = [
    "ALLOWED_MODULES",
    "PACKAGES_DIR",
    "REQUEST_SCHEMA",
    "RESULT_SCHEMA",
    "SandboxProtocolError",
    "SandboxResult",
    "build_request",
    "command",
    "environment",
    "main",
    "result_from_json",
    "run_request",
]
