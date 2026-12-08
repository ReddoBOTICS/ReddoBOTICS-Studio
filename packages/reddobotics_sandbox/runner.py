"""Ejecutor del sandbox: corre el script del alumno y devuelve lo que pidió, en JSON.

Se puede usar de dos maneras:

* como proceso (lo normal): ``python -m reddobotics_sandbox`` con la petición en *stdin*;
* como función (pruebas): ``run_request({"script": ..., "waypoints": {...}})``.

La salida es **una sola** línea JSON en *stdout*: lo que el script imprime con ``print`` viaja dentro
del resultado, así que nada del script se mezcla con el protocolo.
"""

from __future__ import annotations

import json
import os
import sys
import time
import traceback
import types
from pathlib import Path

# El runner tiene que poder importar `reddobotics` aunque nadie haya puesto `packages` en el
# PYTHONPATH (en desarrollo): se añade su propio directorio padre antes de importar nada.
if not getattr(sys, "frozen", False):
    _PACKAGES = Path(__file__).resolve().parents[1]
    if str(_PACKAGES) not in sys.path:
        sys.path.insert(0, str(_PACKAGES))

from reddobotics import HRV2, ScriptError, install_sandbox_recorder  # noqa: E402
from reddobotics.calls import CallError, normalize_calls  # noqa: E402
from reddobotics_transport import SANDBOX_ENV, serial_access_locked  # noqa: E402

__all__ = [
    "ALLOWED_MODULES",
    "MAX_PRINTED_LINES",
    "REQUEST_SCHEMA",
    "RESULT_SCHEMA",
    "main",
    "run_request",
]

#: Módulos que el script puede importar. Todo lo demás es un `ImportError` con el motivo escrito.
ALLOWED_MODULES = (
    "math",
    "time",
    "random",
    "numpy",
    "string",
    "statistics",
    "fractions",
    "reddobotics",
)

#: Tope de líneas de ``print`` que se devuelven (el resto se corta y se dice).
MAX_PRINTED_LINES = 500

#: Nombre con el que se compila el script: es lo que aparece en la traza y en el número de línea.
SCRIPT_NAME = "<script>"

REQUEST_SCHEMA = """{
  "script":    "código Python del alumno (str, obligatorio)",
  "waypoints": {"Punto1": [0, 0, 0, 0, 0, 0]},   // puntos guardados, en grados (opcional)
  "name":      "nombre para la traza (opcional)"
}"""

RESULT_SCHEMA = """{
  "ok":                  true|false,
  "calls":               [ {"kind": "move_to", "point": "Punto1"}, ... ],
  "printed":             ["línea 1", "línea 2"],
  "execution_requested": true|false,   // el script llamó a run()/probe()
  "error":               "TypeError: ..." | null,
  "line":                12 | null,
  "traceback":           "..." | null,
  "duration_s":          0.031
}"""

#: ``__builtins__`` del script: una lista **blanca** corta. Lo que no está, no existe.
_SAFE_BUILTIN_NAMES = (
    "abs", "all", "any", "bin", "bool", "chr", "dict", "divmod", "enumerate", "filter", "float",
    "format", "frozenset", "hex", "int", "isinstance", "len", "list", "map", "max", "min", "oct",
    "ord", "pow", "print", "range", "reversed", "round", "set", "slice", "sorted", "str", "sum",
    "tuple", "zip",
    # Excepciones: un script puede capturarlas y seguir.
    "ArithmeticError", "AssertionError", "Exception", "IndexError", "KeyError",
    "NotImplementedError", "RuntimeError", "StopIteration", "TypeError", "ValueError",
    "ZeroDivisionError",
)

#: Valores constantes que también necesita cualquier script.
_SAFE_CONSTANTS = {"True": True, "False": False, "None": None, "__name__": "__main__"}


class _Printer:
    """``print`` del sandbox: la salida se devuelve como texto y **nunca** se mezcla con el protocolo.

    Se respeta ``sep``/``end`` y se corta al llegar a `MAX_PRINTED_LINES` avisando de que se cortó: un
    script que imprima en bucle no puede llenar la memoria del proceso padre.
    """

    def __init__(self, limit: int = MAX_PRINTED_LINES) -> None:
        self._limit = limit
        self._lines: list[str] = []
        self._buffer = ""
        self._truncated = False

    def __call__(self, *values, sep=" ", end="\n", file=None, flush=False) -> None:
        if file is not None:
            raise ValueError("print(..., file=…) no está permitido en el sandbox")
        self._buffer += sep.join(str(value) for value in values) + str(end)
        while "\n" in self._buffer:
            line, self._buffer = self._buffer.split("\n", 1)
            self._push(line)

    def _push(self, line: str) -> None:
        if len(self._lines) < self._limit:
            self._lines.append(line)
        elif not self._truncated:
            self._lines.append(f"… (salida recortada a {self._limit} líneas)")
            self._truncated = True

    def lines(self) -> list[str]:
        """Las líneas completas más lo que quedara sin salto de línea."""
        if self._buffer:
            self._push(self._buffer)
            self._buffer = ""
        return list(self._lines)


def _emit_json(payload: dict) -> None:
    """Escribe una línea JSON ASCII y vacía el búfer para el proceso padre."""
    sys.stdout.write(json.dumps(payload) + "\n")
    sys.stdout.flush()


class _LivePrinter(_Printer):
    """En modo vivo envía cada línea impresa por stdout al instante para la consola del panel."""

    def _push(self, line: str) -> None:
        super()._push(line)
        _emit_json({"event": "print", "line": line})


class _LiveRpcBridge:
    """Puente síncrono stdin/stdout desde el sandbox hacia la aplicación PC."""

    def __init__(self) -> None:
        self._seq = 0

    def __call__(self, op: str, **fields):
        self._seq += 1
        rid = self._seq
        payload = {"rpc": rid, "op": str(op), **fields}
        _emit_json(payload)
        while True:
            raw = sys.stdin.readline()
            if not raw:
                raise SystemExit("canal cerrado por la aplicación")
            raw = raw.strip()
            if not raw:
                continue
            reply = json.loads(raw)
            if int(reply.get("rpc", -1)) != rid:
                continue
            if not reply.get("ok"):
                raise ScriptError(str(reply.get("error") or "error en ejecución"))
            return reply.get("value")


def _build_safe_time(sleep_cb, virtual_offset_cb) -> types.ModuleType:
    """Proxy seguro del módulo ``time`` para el sandbox (sleep controlado y reloj monotónico)."""
    proxy = types.ModuleType("time")
    for attr in (
        "time",
        "time_ns",
        "gmtime",
        "localtime",
        "strftime",
        "strptime",
        "mktime",
        "asctime",
        "ctime",
        "timezone",
        "altzone",
        "daylight",
        "tzname",
    ):
        if hasattr(time, attr):
            setattr(proxy, attr, getattr(time, attr))

    def _sleep(seconds: float) -> None:
        sec = float(seconds)
        if not 0.0 <= sec <= 600.0:
            raise ValueError(f"time.sleep: {sec} s fuera de 0..600")
        sleep_cb(sec)

    def _monotonic() -> float:
        return time.monotonic() + float(virtual_offset_cb())

    def _monotonic_ns() -> int:
        return time.monotonic_ns() + int(float(virtual_offset_cb()) * 1_000_000_000)

    def _perf_counter() -> float:
        return time.perf_counter() + float(virtual_offset_cb())

    def _perf_counter_ns() -> int:
        return time.perf_counter_ns() + int(float(virtual_offset_cb()) * 1_000_000_000)

    proxy.sleep = _sleep
    proxy.monotonic = _monotonic
    proxy.monotonic_ns = _monotonic_ns
    proxy.perf_counter = _perf_counter
    proxy.perf_counter_ns = _perf_counter_ns
    return proxy


def _make_restricted_import(safe_modules: dict[str, object]):
    def _restricted_import(name, globals=None, locals=None, fromlist=(), level=0):
        """``import`` del sandbox: solo `ALLOWED_MODULES`, y se dice por qué si no."""
        root = str(name).split(".")[0]
        if level or root not in ALLOWED_MODULES:
            raise ImportError(
                f"el sandbox solo permite importar {', '.join(ALLOWED_MODULES)}; «{name}» no está "
                "disponible"
            )
        if root in safe_modules:
            return safe_modules[root]
        return __import__(name, globals, locals, fromlist, level)

    return _restricted_import


def build_globals(printer: _Printer, *, safe_modules: dict[str, object] | None = None) -> dict:
    """El ``__globals__`` con el que se ejecuta el script: lista blanca, sin agujeros evidentes.

    No se expone ``open``, ``eval``, ``exec``, ``compile``, ``globals``/``locals``, ``dir``,
    ``getattr``/``setattr``, ``input`` ni ``breakpoint``. Tampoco ``type``/``object``, que son la vía
    clásica para llegar a ``__subclasses__``.
    """
    import builtins

    safe = {name: getattr(builtins, name) for name in _SAFE_BUILTIN_NAMES}
    safe.update(_SAFE_CONSTANTS)
    safe["__import__"] = _make_restricted_import(dict(safe_modules or {}))
    safe["print"] = printer
    return {"__builtins__": safe, "__name__": "__main__"}


def _script_line(exc: BaseException) -> int | None:
    """Línea del script donde saltó el error (la última de la traza que es del propio script)."""
    line = None
    for frame in traceback.extract_tb(exc.__traceback__):
        if frame.filename == SCRIPT_NAME:
            line = frame.lineno
    return line




def _waypoints(raw) -> dict:
    """Puntos de la petición: ``nombre → (6 grados)``. Un punto mal formado se descarta.

    Se validan porque vienen de **fuera** del proceso (como todo lo que cruza el límite): un punto sin
    seis ángulos no puede acabar convertido en un movimiento a medias.
    """
    points: dict[str, tuple[float, ...]] = {}
    if not isinstance(raw, dict):
        return points
    for name, values in raw.items():
        try:
            degrees = tuple(float(value) for value in values)
        except (TypeError, ValueError):
            continue
        if len(degrees) == 6:
            points[str(name)] = degrees
    return points


def _sim_inputs(raw) -> dict[int, bool]:
    out: dict[int, bool] = {}
    if isinstance(raw, dict):
        for k, v in raw.items():
            try:
                out[int(k)] = bool(v)
            except (TypeError, ValueError):
                continue
    return out


def _start_deg(raw) -> tuple[float, ...] | None:
    if not isinstance(raw, (list, tuple)) or len(raw) != 6:
        return None
    try:
        return tuple(float(v) for v in raw)
    except (TypeError, ValueError):
        return None


def run_request(request: dict) -> dict:
    """Ejecuta el script y devuelve el resultado. **Nunca** lanza: el fallo del script es un dato."""
    script = str(request.get("script", ""))
    mode = str(request.get("mode", "check") or "check")
    is_live = mode == "live"
    printer: _Printer = _LivePrinter() if is_live else _Printer()
    virtual_offset = [0.0]

    if is_live:
        bridge = _LiveRpcBridge()
        robot = HRV2.live_sandbox(bridge, waypoints=_waypoints(request.get("waypoints")))
        safe_time = _build_safe_time(
            lambda sec: bridge("wait", seconds=float(sec)),
            lambda: 0.0,
        )
    else:
        robot = HRV2.recording(
            waypoints=_waypoints(request.get("waypoints")),
            start_deg=_start_deg(request.get("start_deg")),
            sim_inputs=_sim_inputs(request.get("sim_inputs")),
        )

        def _dry_sleep(sec: float) -> None:
            virtual_offset[0] += float(sec)
            if sec > 0.0:
                robot.wait(float(sec))

        safe_time = _build_safe_time(_dry_sleep, lambda: virtual_offset[0])

    # Dentro del sandbox, `HRV2.connect()` devuelve este backend en vez de abrir un puerto.
    install_sandbox_recorder(robot)
    started = time.monotonic()
    result = {
        "ok": False,
        "calls": [],
        "printed": [],
        "execution_requested": False,
        "error": None,
        "line": None,
        "traceback": None,
        "duration_s": 0.0,
        "serial_locked": serial_access_locked(),
    }
    try:
        code = compile(script, SCRIPT_NAME, "exec")
        exec(code, build_globals(printer, safe_modules={"time": safe_time}))  # noqa: S102
    except BaseException as exc:  # noqa: BLE001 - cualquier fallo del script se informa, no se cae
        result["error"] = f"{type(exc).__name__}: {exc}"
        result["line"] = _script_line(exc)
        result["traceback"] = "".join(
            traceback.format_exception(type(exc), exc, exc.__traceback__)
        ).strip()
        result["printed"] = printer.lines()
        result["duration_s"] = round(time.monotonic() - started, 4)
        return result
    result["printed"] = printer.lines()
    result["duration_s"] = round(time.monotonic() - started, 4)
    if not is_live:
        try:
            # Las llamadas se validan **antes** de devolverlas: si el grabador produjera algo que no encaja
            # con el esquema, se dice aquí y no más adelante, con el programa a medio construir.
            result["calls"] = normalize_calls(robot.calls())
        except CallError as exc:
            result["error"] = f"CallError: {exc}"
            return result
    result["execution_requested"] = bool(robot.execution_requested)
    result["ok"] = True
    return result


def _read_initial_request() -> dict:
    """Lee el objeto JSON de petición sin consumir líneas posteriores reservadas al IPC."""
    buffer = ""
    while True:
        chunk = sys.stdin.readline()
        if not chunk:
            if not buffer.strip():
                return {}
            return json.loads(buffer)
        buffer += chunk
        try:
            parsed = json.loads(buffer)
            return parsed
        except json.JSONDecodeError:
            continue


def main(argv=None) -> int:
    """Lee la petición de *stdin*, ejecuta el script y escribe el resultado en *stdout*."""
    # Antes de nada: este proceso **no** habla con el robot. El bloqueo del puerto serie va aquí, en
    # el arranque del sandbox, y no en el script: así la garantía no depende de lo que haga el script
    # (`EDU-03`).
    os.environ[SANDBOX_ENV] = "1"
    try:
        request = _read_initial_request()
    except json.JSONDecodeError as exc:
        print(json.dumps({"ok": False, "error": f"petición ilegible: {exc}"}), flush=True)
        return 2
    if not isinstance(request, dict):
        print(json.dumps({"ok": False, "error": "la petición debe ser un objeto JSON"}), flush=True)
        return 2
    result = run_request(request)
    # JSON **solo ASCII** (``ensure_ascii`` por defecto): la consola de Windows no es UTF-8, y el
    # padre no debe tener que adivinar la codificación del hijo. Los acentos vuelven al decodificar.
    print(json.dumps(result), flush=True)
    return 0 if result["ok"] else 1
