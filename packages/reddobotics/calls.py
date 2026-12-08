"""Llamadas grabadas por el sandbox y su traducción al formato intermedio (`E8`).

El sandbox de Python **no habla con el robot**: ejecuta el script en un proceso aparte con una API que
**graba** lo que el programa pide (mover, esperar, gripper, color, repeticiones). Esa lista de llamadas
cruza el límite del proceso como JSON y aquí se traduce a:

* los **tramos** que compila el motor de movimiento —``("move", grados, duración)``, ``("wait", s)``,
  ``("output", salida, nivel)``, ``("led", …)``, ``("loop_start", n)``, ``("loop_end",)``—, los mismos
  que producen el panel de Programas y el editor por bloques (`EDU-01`);
* los **pasos de reproducción** del gemelo, con los bucles expandidos.

Módulo **puro**: sin Qt, sin robot y sin E/S. Es la única fuente de verdad de la traducción, así que el
sandbox, el panel de Python y las pruebas hablan el mismo idioma.

Esquema de una llamada (JSON, todo lo que cruza el proceso se **valida** al llegar):

| ``kind`` | Campos | Instrucción que produce |
| --- | --- | --- |
| `move_to` | `point: str` | `MOVE_JOINTS_SYNC` (al punto guardado) |
| `move_joints` | `deg: [6]` | `MOVE_JOINTS_SYNC` |
| `wait` | `seconds: float` | `WAIT_MS` |
| `gripper` | `closed: bool` | `OUTPUT_SET` (salida 3) |
| `led` | `ring: int`, `rgb: [3]` | `LED_STATIC` |
| `loop_start` | `count: int` | `LOOP_START` |
| `loop_end` | — | `LOOP_END` |
| `speed` | `percent: int` | no es una instrucción: fija el multiplicador de los movimientos siguientes |
| `run` | — | no es una instrucción: el script pidió **ejecutar** |
"""

from __future__ import annotations

from reddobotics_protocol.workflow import OUTPUT_GRIPPER

__all__ = [
    "CALL_KINDS",
    "MAX_SIMULATED_TRACKS",
    "MOVE_DURATION_S",
    "CallError",
    "calls_to_parts",
    "calls_to_playback",
    "describe_calls",
    "normalize_calls",
]

#: Duración con la que se **presenta** cada movimiento al simular en el gemelo (segundos). El tiempo
#: real lo decide el perfil del motor según los topes de `SAFE-03`/`SAFE-04`; esto solo dibuja.
MOVE_DURATION_S = 1.5

#: Tope de tramos que se expanden al reproducir en el gemelo (no tiene bucles propios). Por encima se
#: rechaza con el motivo escrito en vez de reproducir solo una parte y callarlo.
MAX_SIMULATED_TRACKS = 600

CALL_KINDS = (
    "move_to",
    "move_joints",
    "move_joint",
    "move_cartesian",
    "wait",
    "wait_input",
    "gripper",
    "output",
    "led",
    "stepper",
    "loop_start",
    "loop_end",
    "speed",
    "run",
)


class CallError(ValueError):
    """La lista de llamadas no cumple el esquema (proceso hijo defectuoso o script raro)."""


def normalize_calls(raw) -> list[dict]:
    """Valida y normaliza lo que devolvió el sandbox. Falla cerrado: una llamada desconocida es error.

    El sandbox es un **proceso aparte**: lo que escribe en su salida se trata como dato externo, no
    como algo de confianza. Cada llamada se comprueba antes de traducirla, y una que no encaje se
    rechaza en vez de ignorarse.
    """
    if not isinstance(raw, (list, tuple)):
        raise CallError(f"se esperaba una lista de llamadas, llegó {type(raw).__name__}")
    calls: list[dict] = []
    for index, item in enumerate(raw):
        if not isinstance(item, dict):
            raise CallError(f"la llamada {index} no es un objeto")
        kind = item.get("kind")
        if kind not in CALL_KINDS:
            raise CallError(f"la llamada {index} tiene un tipo desconocido: {kind!r}")
        call = dict(item)
        if "speed_pct" in call:
            # Multiplicador **solo para ese movimiento** (1..100): `None` = el de la configuración.
            if call["speed_pct"] is None:
                call.pop("speed_pct")
            else:
                percent = int(call["speed_pct"])
                if not 1 <= percent <= 100:
                    raise CallError(
                        f"la llamada {index} pide velocidad {percent} %, fuera de 1..100"
                    )
                call["speed_pct"] = percent
        if kind == "move_to":
            _require_str(call, "point", index)
        elif kind == "move_joints":
            values = call.get("deg")
            if not isinstance(values, (list, tuple)) or len(values) != 6:
                raise CallError(f"la llamada {index} necesita seis ángulos")
            call["deg"] = [float(value) for value in values]
        elif kind == "move_joint":
            # Movimiento **parcial**: solo un eje. Los otros cinco son «los que ya tengan», y eso solo
            # se puede resolver donde se conoce la posición de partida (el planificador o la
            # simulación), así que aquí se conserva tal cual.
            joint = int(call.get("joint", -1))
            if not 0 <= joint <= 5:
                raise CallError(f"la llamada {index} mueve una articulación fuera de J1..J6")
            call["joint"] = joint
            call["deg"] = float(call.get("deg", 0.0))
        elif kind == "wait":
            seconds = float(call.get("seconds", 0.0))
            if not 0.0 <= seconds <= 600.0:
                raise CallError(f"la llamada {index} espera {seconds} s, fuera de 0..600")
            call["seconds"] = seconds
        elif kind == "wait_input":
            channel = int(call.get("channel", 0))
            if channel not in (1, 2, 3):
                raise CallError(f"la llamada {index} espera una entrada fuera de 1..3")
            timeout_s = float(call.get("timeout_s", 5.0))
            if not 0.0 <= timeout_s <= 600.0:
                raise CallError(f"la llamada {index} espera entrada {timeout_s} s, fuera de 0..600")
            call["channel"] = channel
            call["expected"] = bool(call.get("expected", True))
            call["timeout_s"] = timeout_s
        elif kind == "move_cartesian":
            axis = str(call.get("axis", "")).strip().upper()
            if axis not in ("X", "Y", "Z", "RX", "RY", "RZ"):
                raise CallError(f"la llamada {index} pide eje cartesiano inválido: {axis!r}")
            frame = str(call.get("frame", "user")).strip().lower()
            if frame not in ("user", "tool"):
                raise CallError(f"la llamada {index} pide marco inválido: {frame!r}")
            call["axis"] = axis
            call["delta"] = float(call.get("delta", 0.0))
            call["frame"] = frame
        elif kind == "gripper":
            call["closed"] = bool(call.get("closed", True))
        elif kind == "output":
            oid = int(call.get("output_id", 0))
            if oid not in (1, 2, 3):
                raise CallError(f"la llamada {index} usa una salida fuera de 1..3: {oid}")
            call["output_id"] = oid
            call["on"] = bool(call.get("on", True))
        elif kind == "stepper":
            steps = int(call.get("steps", 0))
            if steps == 0:
                raise CallError(f"la llamada {index} pide mover el stepper 0 pasos")
            speed_s = int(call.get("speed_steps_s", 400))
            if not 1 <= speed_s <= 5000:
                raise CallError(f"la llamada {index} pide velocidad de stepper inválida: {speed_s}")
            call["steps"] = steps
            call["speed_steps_s"] = speed_s
        elif kind == "led":
            ring = int(call.get("ring", 2))
            rgb = call.get("rgb")
            if ring not in (0, 1, 2) or not isinstance(rgb, (list, tuple)) or len(rgb) != 3:
                raise CallError(f"la llamada {index} pide un color inválido")
            call["ring"] = ring
            call["rgb"] = [max(0, min(255, int(value))) for value in rgb]
        elif kind == "loop_start":
            count = int(call.get("count", 0))
            if not 1 <= count <= 65_534:
                raise CallError(f"la llamada {index} repite {count} veces, fuera de 1..65534")
            call["count"] = count
        elif kind == "speed":
            percent = int(call.get("percent", 100))
            if not 1 <= percent <= 100:
                raise CallError(f"la llamada {index} pide velocidad {percent} %, fuera de 1..100")
            call["percent"] = percent
        calls.append(call)
    return calls


def _require_str(call: dict, field: str, index: int) -> None:
    if not isinstance(call.get(field), str) or not call[field].strip():
        raise CallError(f"la llamada {index} necesita «{field}» con un nombre")


def calls_to_parts(calls, waypoints, duration_s: float = MOVE_DURATION_S) -> list[tuple]:
    """Traduce las llamadas a los **mismos tramos** que compila el panel de Programas (`EDU-01`).

    ``waypoints`` es el mapa ``nombre → grados`` de los puntos guardados. Se lanza `CallError` si un
    punto ya no existe: no se compila a medias ni se sustituye por ceros.
    """
    points = dict(waypoints)
    parts: list[tuple] = []
    speed: int | None = None
    for call in normalize_calls(calls):
        kind = call["kind"]
        # El multiplicador de un movimiento es el suyo si lo trae, y si no el último `speed()`.
        own_speed = call.get("speed_pct")
        move_speed = speed if own_speed is None else int(own_speed)
        if kind == "move_to":
            degrees = points.get(call["point"])
            if degrees is None:
                raise CallError(
                    f"el punto «{call['point']}» no está guardado: guárdalo o cambia el script"
                )
            parts.append(_move_part(tuple(float(v) for v in degrees), duration_s, move_speed))
        elif kind == "move_joints":
            parts.append(_move_part(tuple(call["deg"]), duration_s, move_speed))
        elif kind == "move_joint":
            # Tramo **parcial**: lo resuelve el planificador, que es quien conoce la posición de
            # partida y va encadenando los objetivos (`MotionExecutor.plan_sequence`).
            parts.append(("move_joint", int(call["joint"]), float(call["deg"]), move_speed))
        elif kind == "wait":
            parts.append(("wait", float(call["seconds"])))
        elif kind == "wait_input":
            parts.append(
                (
                    "wait_input",
                    int(call["channel"]),
                    1 if call["expected"] else 0,
                    int(round(float(call["timeout_s"]) * 1000.0)),
                )
            )
        elif kind == "gripper":
            parts.append(("output", OUTPUT_GRIPPER, 1 if call["closed"] else 0))
        elif kind == "output":
            parts.append(("output", int(call["output_id"]), 1 if call["on"] else 0))
        elif kind == "stepper":
            parts.append(("stepper", int(call["steps"]), int(call["speed_steps_s"])))
        elif kind == "led":
            ring = int(call["ring"])
            red, green, blue = call["rgb"]
            parts.append(("led", ring, red, green, blue))
        elif kind == "loop_start":
            parts.append(("loop_start", int(call["count"])))
        elif kind == "loop_end":
            parts.append(("loop_end",))
        elif kind == "speed":
            speed = int(call["percent"])
        # `run` no es una instrucción: es la petición de ejecutar, y la decide quien llama.
    return parts


def _move_part(degrees, duration_s: float, speed_pct: int | None) -> tuple:
    """Tramo de movimiento. El multiplicador se arrastra como cuarto campo (opcional) para que el
    planificador lo aplique **solo a ese movimiento**."""
    if speed_pct is None:
        return ("move", degrees, duration_s)
    return ("move", degrees, duration_s, speed_pct)


def calls_to_playback(
    calls, waypoints, duration_s: float = MOVE_DURATION_S, start_deg=None
) -> list[tuple]:
    """Pasos para el gemelo, con los bucles **expandidos** (el reproductor no tiene bucles).

    Los pasos que el gemelo no dibuja (gripper y color) se conservan para que el orden y el recuento
    sean los reales. ``start_deg`` es la posición de partida en grados: es lo que permite resolver un
    «mover una articulación» (los otros cinco ejes se quedan donde estaban). Si hace falta y no se
    conoce, se lanza `CallError` en vez de inventarse los cinco ángulos.

    Si la expansión supera `MAX_SIMULATED_TRACKS` se lanza `CallError` con el motivo.
    """
    points = dict(waypoints)
    steps: list[tuple] = []
    state = {"deg": None if start_deg is None else [float(v) for v in start_deg]}
    _expand(normalize_calls(calls), points, float(duration_s), steps, state)
    return steps


def _expand(calls: list[dict], points: dict, duration_s: float, steps: list[tuple], state) -> None:
    """Recorre las llamadas **por índice** para poder saltar el cuerpo de un bucle ya expandido.

    Recorrerlas con un ``for`` volvería a visitar el cuerpo del bucle después de expandirlo, y cada
    tramo se reproduciría de más (era el mismo defecto que tenía la expansión de los bloques).
    """
    index = 0
    while index < len(calls):
        call = calls[index]
        kind = call["kind"]
        if kind == "loop_start":
            body, next_index = _loop_body(calls, index)
            for _ in range(int(call["count"])):
                _expand(body, points, duration_s, steps, state)
            index = next_index
            continue
        if kind == "loop_end":
            index += 1
            continue
        marker = _marker(call, points, duration_s, state)
        if marker is not None:
            steps.append(marker)
            if len(steps) > MAX_SIMULATED_TRACKS:
                raise CallError(
                    f"la simulación tendría más de {MAX_SIMULATED_TRACKS} tramos: baja las "
                    "repeticiones para verla en el gemelo (en el robot sí se ejecuta completa)"
                )
        index += 1


def _loop_body(calls: list[dict], start: int) -> tuple[list[dict], int]:
    """Cuerpo del bucle que abre ``calls[start]`` y el índice de la llamada siguiente a su cierre."""
    depth = 0
    body: list[dict] = []
    for index in range(start, len(calls)):
        kind = calls[index]["kind"]
        if kind == "loop_start":
            depth += 1
            if depth == 1:
                continue
        elif kind == "loop_end":
            depth -= 1
            if depth == 0:
                return body, index + 1
        body.append(calls[index])
    raise CallError("hay un «repetir» sin cerrar: revisa el script")


def _marker(call: dict, points: dict, duration_s: float, state) -> tuple | None:
    """Un paso de reproducción, o ``None`` si la llamada no se dibuja (velocidad, ejecución).

    ``state["deg"]`` guarda el último objetivo conocido: es lo que hace que un movimiento parcial se
    resuelva sobre la posición anterior y no sobre ceros inventados.
    """
    kind = call["kind"]
    if kind == "move_to":
        degrees = points.get(call["point"])
        if degrees is None:
            raise CallError(
                f"el punto «{call['point']}» no está guardado: guárdalo o cambia el script"
            )
        return _full_move(tuple(float(v) for v in degrees), duration_s, state)
    if kind == "move_joints":
        return _full_move(tuple(call["deg"]), duration_s, state)
    if kind == "move_joint":
        if state["deg"] is None:
            raise CallError(
                "el script mueve una sola articulación y no se sabe dónde están las demás: "
                "empieza con un movimiento completo o indica la posición de partida"
            )
        target = list(state["deg"])
        target[int(call["joint"])] = float(call["deg"])
        return _full_move(tuple(target), duration_s, state)
    if kind == "wait":
        return ("wait", float(call["seconds"]))
    if kind == "wait_input":
        return ("wait_input", int(call["channel"]), 1 if call["expected"] else 0)
    if kind == "gripper":
        return ("output", 1 if call["closed"] else 0)
    if kind == "output":
        return ("output_ch", int(call["output_id"]), 1 if call["on"] else 0)
    if kind == "stepper":
        return ("stepper", int(call["steps"]), int(call["speed_steps_s"]))
    if kind == "led":
        ring = int(call["ring"])
        red, green, blue = (int(value) for value in call["rgb"])
        return ("led", ring, red, green, blue)
    return None


def _full_move(degrees: tuple, duration_s: float, state) -> tuple:
    state["deg"] = [float(value) for value in degrees]
    return ("move", degrees, duration_s)


def describe_calls(calls) -> list[str]:
    """Una línea por llamada, para la consola del panel y el registro de eventos."""
    lines: list[str] = []
    for call in normalize_calls(calls):
        kind = call["kind"]
        if kind == "move_to":
            lines.append(f"mover a «{call['point']}»")
        elif kind == "move_joints":
            angles = ", ".join(f"{value:+.1f}°" for value in call["deg"])
            lines.append(f"mover articulaciones a {angles}")
        elif kind == "move_joint":
            lines.append(f"mover J{int(call['joint']) + 1} a {float(call['deg']):+.1f}°")
        elif kind == "move_cartesian":
            lines.append(
                f"desplazar {call['axis']} {float(call['delta']):+.1f} ({call['frame']})"
            )
        elif kind == "wait":
            lines.append(f"esperar {call['seconds']:.2f} s")
        elif kind == "wait_input":
            ch_names = {1: "IN1", 2: "IN2", 3: "GRIPPER_IN"}
            lvl = "ALTO" if call["expected"] else "BAJO"
            lines.append(
                f"esperar {ch_names.get(int(call['channel']), call['channel'])} == {lvl} "
                f"(máx {float(call['timeout_s']):.1f} s)"
            )
        elif kind == "gripper":
            lines.append("gripper: cerrar" if call["closed"] else "gripper: abrir")
        elif kind == "output":
            out_names = {1: "OUT1", 2: "OUT2", 3: "GRIPPER_OUT"}
            lines.append(
                f"salida {out_names.get(int(call['output_id']), call['output_id'])}: "
                f"{'ON' if call['on'] else 'OFF'}"
            )
        elif kind == "stepper":
            lines.append(
                f"stepper {int(call['steps']):+d} pasos a {int(call['speed_steps_s'])} pasos/s"
            )
        elif kind == "led":
            red, green, blue = call["rgb"]
            lines.append(f"LED aro {call['ring']}: {red},{green},{blue}")
        elif kind == "loop_start":
            lines.append(f"repetir {call['count']} veces")
        elif kind == "loop_end":
            lines.append("fin del bucle")
        elif kind == "speed":
            lines.append(f"velocidad {call['percent']} %")
        else:
            lines.append("ejecutar el programa")
    return lines

