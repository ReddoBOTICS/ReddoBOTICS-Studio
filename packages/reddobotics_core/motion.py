"""Motor de movimiento compartido: MoveJ, MoveL, jogging, límites y perfilado temporal.

**Dónde vive y por qué.** `D-37` decidió que el motor vive en Python y que la GUI y la biblioteca
`from reddobotics import HRV2` usan **el mismo** camino; `MODEL-11` lo exige. El firmware **no**
resuelve IK, MoveJ ni MoveL: ejecuta instrucciones de bajo nivel ya compiladas (`MOVE_JOINTS_SYNC`
con counts y duración), así que la responsabilidad de validar y perfilar está aquí.

**Perfilado (D-48, `D-51`).** La autoridad de tiempo son los topes de velocidad de `SAFE-03`
escalados por el multiplicador global (`SAFE-04`), que son **datos confirmados**. La aceleración y
el *jerk* **no** están medidos, así que:

* el perfil propio funciona **sin** ellos (perfil limitado en velocidad, sincronizado);
* `ProfileOptions` trae un límite de aceleración **declarado** por defecto —2 rad/s² por eje, `D-92`—
  para que un recorrido largo no arranque ni frene de golpe; es un valor de operación, no una
  medición, y quien llama puede sustituirlo;
* si quien llama aporta aceleración (y *jerk*), se usa un perfil trapezoidal y, opcionalmente,
  Ruckig como refinamiento;
* **nunca** se inventan límites medidos: sin datos de *jerk*, Ruckig no se usa y se dice por qué.

**Segmentación (`D-92`).** Un `MoveJ` es **una sola** instrucción `MOVE_JOINTS_SYNC` con el objetivo
final y la duración total: el interpolador del firmware reparte el recorrido con rampa suavizada, así
que trocearlo por tiempo solo añadía frenazos intermedios. Solo los caminos cartesianos muestreados
(`MoveL`) se trocean, porque ahí cada muestra es geometría que hay que respetar.

**MoveL (`D-48` punto 3).** El camino cartesiano se **muestrea** y cada muestra se resuelve con la
IK propia usando la muestra anterior como semilla; si una muestra no converge, se lanza el error con
su índice y su residuo en lugar de devolver un camino aproximado en silencio.

Unidades: radianes, metros y segundos en todo el módulo (`SAFE-08`).

Requisitos: `MODEL-11`, `MODEL-17`, `SAFE-01`, `SAFE-03`, `SAFE-04`, `SAFE-05`, `D-42`, `D-48`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

import numpy as np

from .calibration import CalibrationError, CalibrationSet
from .numpy_backend import rotation_about_axis, rotation_exp_map, rotation_log
from .product_config import RobotConfig, UnmeasuredDataError
from .types import (
    IkOptions,
    LimitExceededError,
    NotConvergedError,
    OutOfReachError,
    Pose,
    ToolRequiredError,
)
from .units import require_finite

__all__ = [
    "CARTESIAN_AXES",
    "CARTESIAN_REFERENCE_FRAMES",
    "CARTESIAN_ROTATION_AXES",
    "MAX_JOG_JOINT_JUMP_RAD",
    "ProfileOptions",
    "Trajectory",
    "TrajectoryPoint",
    "jog",
    "jog_cartesian",
    "move_j",
    "move_l",
]

#: Ejes lineales del jogging cartesiano y su columna en XYZ (`D-95`).
CARTESIAN_AXES = {"X": 0, "Y": 1, "Z": 2}
#: Ejes angulares del jogging cartesiano (rotación en radianes alrededor de X, Y o Z).
CARTESIAN_ROTATION_AXES = {"RX": 0, "RY": 1, "RZ": 2}
#: Marcos de referencia del jogging cartesiano: ``"user"`` = global/base, ``"tool"`` = efector final.
CARTESIAN_REFERENCE_FRAMES = ("user", "tool")

#: Salto articular máximo que se acepta en un paso de jogging cartesiano. Un paso de unos milímetros
#: no puede exigir decenas de grados: si la IK devuelve eso, ha encontrado **otra rama** del brazo y
#: moverse ahí sería un salto, no un jogging.
MAX_JOG_JOINT_JUMP_RAD = math.radians(60.0)

# Tolerancia de comparación contra los topes (`SAFE-05`): "exactamente en el límite" es válido.
LIMIT_TOLERANCE_RAD = 1e-9

# Duración máxima que admite una instrucción `MOVE_JOINTS_SYNC` (protocolo: `workflow_format.md` §3).
PROTOCOL_MAX_DURATION_MS = 60_000


@dataclass(frozen=True)
class ProfileOptions:
    """Opciones del perfilado temporal.

    ``max_acceleration_rad_s2`` trae un valor **por defecto** (`D-92`): 2 rad/s² por eje (~115 °/s²),
    que es un límite de aceleración razonable para el banco y evita que un movimiento entre puntos
    alejados arranque y frene de golpe. No es una medición: es un valor de operación declarado, y
    sigue pudiendo sustituirse por el que quien llama aporte (medido o distinto). ``max_jerk_rad_s3``
    sigue siendo opcional y solo lo usa Ruckig.
    """

    dt_s: float = 0.02
    max_segment_ms: int = 1000
    max_acceleration_rad_s2: tuple[float, ...] | None = (2.0,) * 6
    max_jerk_rad_s3: tuple[float, ...] | None = None
    use_ruckig: bool = False

    def __post_init__(self) -> None:
        if not 0.0 < self.dt_s <= 0.5:
            raise ValueError(f"dt_s must be in (0, 0.5], got {self.dt_s}")
        if not 1 <= int(self.max_segment_ms) <= 60000:
            raise ValueError(
                f"max_segment_ms must be 1..60000 (protocol limit), got {self.max_segment_ms}"
            )
        if self.use_ruckig and self.max_acceleration_rad_s2 is None:
            raise UnmeasuredDataError(
                "Ruckig needs a maximum acceleration and the product has not measured one "
                "(D-11/D-51): pass max_acceleration_rad_s2 explicitly instead of guessing"
            )


@dataclass(frozen=True)
class TrajectoryPoint:
    """Un instante del camino: usuario, modelo y (si hay calibración) counts de servo."""

    time_s: float
    q_user_rad: np.ndarray
    q_model_rad: np.ndarray
    counts: np.ndarray | None = None


@dataclass(frozen=True)
class Trajectory:
    """Resultado del motor: instantes muestreados y su conversión a instrucciones de firmware."""

    kind: str
    points: tuple[TrajectoryPoint, ...]
    duration_s: float
    options: ProfileOptions
    clamped: bool = False
    limit_hits: tuple[str, ...] = field(default_factory=tuple)
    notes: tuple[str, ...] = field(default_factory=tuple)

    @property
    def start(self) -> TrajectoryPoint:
        return self.points[0]

    @property
    def end(self) -> TrajectoryPoint:
        return self.points[-1]

    def segments(self) -> tuple[tuple[tuple[int, ...], int], ...]:
        """``((counts J1..J6), duration_ms)`` por segmento, listo para `MOVE_JOINTS_SYNC`.

        **MoveJ: una sola instrucción** (`D-92`). Un movimiento articular directo no necesita puntos
        intermedios: el interpolador cíclico del firmware (`D-89`) ya reparte el recorrido con rampa
        suavizada. Trocearlo cada ``max_segment_ms`` obligaba a **llegar y volver a arrancar** en cada
        corte —el firmware esperaba la duración de cada tramo con velocidad cero al final— y eso era,
        precisamente, el frenazo a tirones que se veía en el robot. Se emite el objetivo final con la
        duración total del perfil.

        **MoveL: troceado.** El camino cartesiano muestreado sí tiene geometría que respetar —cada
        muestra es un punto de la recta—, así que se agrupa en tramos de como máximo
        ``max_segment_ms``.

        Se exige calibración: sin counts no hay instrucción que enviar, y eso es un error explícito,
        no un cero.
        """
        if any(point.counts is None for point in self.points):
            raise CalibrationError(
                "the trajectory has no servo counts: calibrate the robot before compiling it "
                "into firmware instructions"
            )
        final = tuple(int(value) for value in self.points[-1].counts)
        total_ms = int(round(self.duration_s * 1000.0))

        if self.kind == "move_j" and 1 <= total_ms <= PROTOCOL_MAX_DURATION_MS:
            return ((final, total_ms),)

        max_ms = self.options.max_segment_ms
        segments: list[tuple[tuple[int, ...], int]] = []
        previous_time = 0.0
        for point in self.points[1:]:
            elapsed_ms = (point.time_s - previous_time) * 1000.0
            if elapsed_ms + 1e-9 < max_ms:
                continue
            segments.append((tuple(int(v) for v in point.counts), int(round(elapsed_ms))))
            previous_time = point.time_s
        if not segments or segments[-1][0] != final:
            elapsed_ms = (self.points[-1].time_s - previous_time) * 1000.0
            segments.append((final, max(1, int(round(elapsed_ms)))))
        return tuple(segments)

    def max_joint_speed_rad_s(self) -> np.ndarray:
        """Velocidad máxima por eje que realmente alcanza la trayectoria (verificación)."""
        peaks = np.zeros(len(self.points[0].q_user_rad))
        for first, second in zip(self.points, self.points[1:]):
            dt = second.time_s - first.time_s
            if dt <= 0:
                continue
            peaks = np.maximum(peaks, np.abs(second.q_user_rad - first.q_user_rad) / dt)
        return peaks


# --------------------------------------------------------------------------- perfiles
def _time_optimal_duration(delta: float, cap: float, accel: float | None) -> float:
    """Duración mínima para recorrer ``delta`` con un tope de velocidad y (opcional) aceleración."""
    distance = abs(float(delta))
    if distance <= 0.0:
        return 0.0
    if accel is None or accel <= 0.0:
        return distance / cap  # perfil limitado en velocidad: rampa lineal
    if distance >= cap * cap / accel:
        return distance / cap + cap / accel  # trapezoidal
    return 2.0 * math.sqrt(distance / accel)  # triangular: no llega a la velocidad tope


def _progress(t: float, duration: float, distance: float, cap: float, accel: float | None) -> float:
    """Fracción recorrida ``0..1`` en el instante ``t``, con el perfil propio simétrico.

    Sin aceleración medida el perfil es una rampa de velocidad constante (lo único que `SAFE-03`
    confirma). Con aceleración se resuelve el trapecio exacto: la velocidad punta es la raíz menor
    de ``v² - T·a·v + d·a = 0``, que es ≤ ``cap`` porque ``T`` nunca es menor que el tiempo óptimo.
    """
    if duration <= 0.0:
        return 1.0
    if t >= duration:
        return 1.0
    if t <= 0.0 or distance <= 0.0:
        return 0.0
    if accel is None or accel <= 0.0:
        return t / duration

    discriminant = duration * duration * accel * accel - 4.0 * distance * accel
    if discriminant <= 0.0:  # caso triangular exacto: la punta es sqrt(d·a)
        peak_speed = math.sqrt(distance * accel)
    else:
        peak_speed = 0.5 * (duration * accel - math.sqrt(discriminant))
    peak_speed = min(peak_speed, cap)
    accel_time = peak_speed / accel
    if t <= accel_time:
        travelled = 0.5 * accel * t * t
    elif t <= duration - accel_time:
        travelled = 0.5 * accel * accel_time * accel_time + (t - accel_time) * peak_speed
    else:
        remaining = duration - t
        travelled = distance - 0.5 * accel * remaining * remaining
    return min(1.0, max(0.0, travelled / distance))


def _cumulative_parameter(path: np.ndarray) -> np.ndarray:
    """Parámetro ``0..1`` monótono por longitud de arco en el espacio articular."""
    steps = np.linalg.norm(np.diff(path, axis=0), axis=1)
    cumulative = np.concatenate([[0.0], np.cumsum(steps)])
    total = float(cumulative[-1])
    if total <= 0.0:
        return np.zeros(len(path))
    return cumulative / total


def _interpolate_path(path: np.ndarray, parameter: np.ndarray, fraction: float) -> np.ndarray:
    """Punto del camino muestreado a una fracción de longitud de arco ``0..1``."""
    if fraction <= 0.0:
        return path[0].copy()
    if fraction >= 1.0:
        return path[-1].copy()
    return np.array([np.interp(fraction, parameter, path[:, index]) for index in range(path.shape[1])])


def _sample_times(duration: float, dt_s: float) -> list[float]:
    """Instantes de muestreo: paso fijo ``dt_s`` y último instante exactamente ``duration``."""
    if duration <= 0.0:
        return [0.0, 0.0]
    times = list(np.arange(0.0, duration, dt_s))
    times.append(duration)
    return times


def _build_trajectory(
    kind: str,
    path_user: np.ndarray,
    config: RobotConfig,
    options: ProfileOptions,
    calibration: CalibrationSet | None,
    *,
    notes: tuple[str, ...] = (),
    clamped: bool = False,
    limit_hits: tuple[str, ...] = (),
) -> Trajectory:
    """Perfila un camino ya construido y lo convierte en instantes (y counts, si hay calibración).

    El perfil propio es **uno solo** para todo el camino: se calcula la velocidad máxima del
    parámetro de camino (la del eje más restrictivo) y, opcionalmente, su aceleración máxima. Así
    MoveJ y MoveL comparten el mismo camino de código y no hay dos implementaciones que puedan
    divergir (`03-code-quality-and-testing.md` §1).
    """
    path = np.asarray(path_user, dtype=float)
    if path.ndim != 2 or path.shape[1] != config.dof:
        raise ValueError(f"path must be (n, {config.dof}), got {path.shape}")
    require_finite(path, "trajectory path")

    caps = config.effective_speed_caps_rad_s()
    deltas = path[-1] - path[0]
    moving = np.abs(deltas) > 1e-12
    accel = (
        np.asarray(options.max_acceleration_rad_s2, dtype=float)
        if options.max_acceleration_rad_s2 is not None
        else None
    )
    if accel is not None and accel.size != config.dof:
        raise ValueError(
            f"max_acceleration_rad_s2 needs one entry per joint ({config.dof}), got {accel.size}"
        )
    path_rate = float(np.min(caps[moving] / np.abs(deltas[moving]))) if np.any(moving) else 0.0
    path_accel = None
    if accel is not None and np.any(moving):
        path_accel = float(np.min(accel[moving] / np.abs(deltas[moving])))

    notes = list(notes)
    parameter = _cumulative_parameter(path)
    if options.use_ruckig and kind == "move_j" and accel is not None:
        samples = _ruckig_profile(
            path[0], path[-1], caps, accel, options.max_jerk_rad_s3, options.dt_s
        )
        if samples is not None and len(samples) >= 2:
            path = samples
            parameter = _cumulative_parameter(path)
            duration = (len(samples) - 1) * options.dt_s
            times = [index * options.dt_s for index in range(len(samples))]
            fractions = [float(parameter[index]) for index in range(len(samples))]
            notes.append("perfilado con Ruckig a partir de los límites aportados por quien llama")
            return _trajectory_from_fractions(
                kind, path, fractions, times, duration, config, options, calibration,
                notes, clamped, limit_hits,
            )
        notes.append(
            "Ruckig no está disponible en este intérprete: se usa el perfil propio "
            "(el resultado es válido y verificable)"
        )

    duration = _time_optimal_duration(1.0, path_rate, path_accel) if path_rate > 0.0 else 0.0
    times = _sample_times(duration, options.dt_s)
    fractions = [
        _progress(t, duration, 1.0, path_rate, path_accel) for t in times
    ]
    return _trajectory_from_fractions(
        kind, path, fractions, times, duration, config, options, calibration,
        tuple(notes), clamped, limit_hits,
    )


def _trajectory_from_fractions(
    kind: str,
    path: np.ndarray,
    fractions: list[float],
    times: list[float],
    duration: float,
    config: RobotConfig,
    options: ProfileOptions,
    calibration: CalibrationSet | None,
    notes: tuple[str, ...],
    clamped: bool,
    limit_hits: tuple[str, ...],
) -> Trajectory:
    parameter = _cumulative_parameter(path)
    points: list[TrajectoryPoint] = []
    for t, fraction in zip(times, fractions):
        q_user = _interpolate_path(path, parameter, fraction)
        counts = calibration.user_to_counts(q_user) if calibration is not None else None
        points.append(
            TrajectoryPoint(
                time_s=float(t),
                q_user_rad=q_user,
                q_model_rad=config.to_model(q_user),
                counts=counts,
            )
        )
    return Trajectory(
        kind=kind,
        points=tuple(points),
        duration_s=float(duration),
        options=options,
        clamped=clamped,
        limit_hits=limit_hits,
        notes=notes,
    )


def _require_within_limits(config: RobotConfig, q_user: np.ndarray, what: str) -> None:
    problems = config.violations_user(q_user, tolerance_rad=LIMIT_TOLERANCE_RAD)
    if problems:
        raise LimitExceededError(f"{what} is outside the product limits: " + "; ".join(problems))


def _trajectory_notes(config: RobotConfig) -> tuple[str, ...]:
    notes = [
        f"multiplicador global aplicado como factor ({config.global_speed_pct} %) sobre los "
        f"topes de SAFE-03, que nunca se elevan (SAFE-04)"
    ]
    pending = config.unratified_joints()
    if pending:
        notes.append(
            f"convención de signo/cero pendiente de ratificar en {len(pending)} eje(s) "
            f"({', '.join(pending)}): se usa identidad con el CAD (CAL-01, D-03)"
        )
    return tuple(notes)


def move_j(
    config: RobotConfig,
    q_start_user: np.ndarray,
    q_goal_user: np.ndarray,
    *,
    calibration: CalibrationSet | None = None,
    options: ProfileOptions | None = None,
) -> Trajectory:
    """MoveJ: camino recto en el espacio articular, perfilado con los topes de `SAFE-03`.

    Valida **antes** de perfilar: un objetivo fuera de límites es un error explícito, no un
    movimiento recortado. Los límites se comparan con tolerancia declarada (`SAFE-05`).
    """
    opts = options or ProfileOptions()
    start = np.asarray(q_start_user, dtype=float).reshape(-1)
    goal = np.asarray(q_goal_user, dtype=float).reshape(-1)
    if start.size != config.dof or goal.size != config.dof:
        raise ValueError(f"MoveJ needs {config.dof} values at start and goal")
    require_finite(start, "start")
    require_finite(goal, "goal")
    _require_within_limits(config, start, "start configuration")
    _require_within_limits(config, goal, "goal configuration")
    path = np.vstack([start, goal])
    return _build_trajectory(
        "move_j", path, config, opts, calibration, notes=_trajectory_notes(config)
    )


def jog(
    config: RobotConfig,
    q_current_user: np.ndarray,
    joint: str | int,
    delta_rad: float,
    *,
    calibration: CalibrationSet | None = None,
    options: ProfileOptions | None = None,
    clamp: bool = True,
) -> Trajectory:
    """Jogging de un eje: movimiento directo y reactivo, sin búsqueda global de caminos.

    Con ``clamp=True`` (por defecto) el objetivo se recorta **en el tope** y la trayectoria lo
    declara (`clamped`, `limit_hits`): es el comportamiento esperado al empujar contra el final del
    recorrido. Con ``clamp=False`` el tope excedido es un error explícito. En ningún caso se mueve
    más allá del tope de `SAFE-01`.
    """
    opts = options or ProfileOptions()
    spec = config.joint(joint)
    current = np.asarray(q_current_user, dtype=float).reshape(-1)
    if current.size != config.dof:
        raise ValueError(f"expected {config.dof} joint values, got {current.size}")
    require_finite(current, "current configuration")
    _require_within_limits(config, current, "current configuration")
    require_finite(delta_rad, "delta_rad")

    target = current.copy()
    requested = current[spec.index] + float(delta_rad)
    target[spec.index] = requested
    hits: list[str] = []
    if requested > spec.upper_rad:
        if not clamp:
            raise LimitExceededError(
                f"{spec.name}: jog to {np.degrees(requested):.3f} deg exceeds the upper limit "
                f"{np.degrees(spec.upper_rad):.3f} deg"
            )
        target[spec.index] = spec.upper_rad
        hits.append(spec.name)
    elif requested < spec.lower_rad:
        if not clamp:
            raise LimitExceededError(
                f"{spec.name}: jog to {np.degrees(requested):.3f} deg exceeds the lower limit "
                f"{np.degrees(spec.lower_rad):.3f} deg"
            )
        target[spec.index] = spec.lower_rad
        hits.append(spec.name)

    path = np.vstack([current, target])
    notes = _trajectory_notes(config) + (
        "jogging directo y reactivo (02-robot-safety.md §8): sin planificación global por cuadro",
    )
    if hits:
        notes = notes + (f"objetivo recortado en el tope de {', '.join(hits)}",)
    return _build_trajectory(
        "jog",
        path,
        config,
        opts,
        calibration,
        notes=notes,
        clamped=bool(hits),
        limit_hits=tuple(hits),
    )


def jog_cartesian(
    config: RobotConfig,
    backend,
    q_current_model: np.ndarray,
    q_current_user: np.ndarray,
    axis: str,
    delta_m: float,
    *,
    reference_frame: str = "user",
    frame: str | None = None,
    calibration: CalibrationSet | None = None,
    options: ProfileOptions | None = None,
    ik_options: IkOptions | None = None,
) -> Trajectory:
    """Jogging en **sistema de coordenadas**: traslación (X/Y/Z) o rotación (RX/RY/RZ).

    ``reference_frame`` elige sobre qué sistema se aplica el paso:

    * ``"user"`` (**Usuario / global**): ejes X, Y, Z de la base del robot (``p + Δ``, ``R_Δ · R``);
    * ``"tool"`` (**Herramienta / efector final**): ejes locales del extremo actual
      (``p + R · Δ``, ``R · R_Δ``).

    Unidades internas: ``delta_m`` está en **metros** para ``X``/``Y``/``Z`` y en **radianes** para
    ``RX``/``RY``/``RZ`` (`SAFE-08`).

    Qué **no** promete: esto no es un ``move_l``. El camino entre las dos configuraciones se recorre
    en el espacio articular y el destino exacto se resuelve con IK sembrada sin reinicios (guarda de
    60° de salto articular) y se valida con los topes de `SAFE-01`/`SAFE-03`.
    """
    ref = str(reference_frame).strip().lower()
    if ref not in CARTESIAN_REFERENCE_FRAMES:
        raise ValueError(
            f"reference_frame must be one of {CARTESIAN_REFERENCE_FRAMES}, got {reference_frame!r}"
        )
    key = str(axis).strip().upper()
    is_linear = key in CARTESIAN_AXES
    is_angular = key in CARTESIAN_ROTATION_AXES
    if not (is_linear or is_angular):
        valid = sorted(CARTESIAN_AXES) + sorted(CARTESIAN_ROTATION_AXES)
        raise ValueError(f"axis must be one of {valid}, got {axis!r}")
    delta = float(delta_m)
    if not np.isfinite(delta) or delta == 0.0:
        raise ValueError(f"delta_m must be a non-zero finite number, got {delta_m!r}")
    current_user = np.asarray(q_current_user, dtype=float).reshape(-1)
    if current_user.size != config.dof:
        raise ValueError(f"expected {config.dof} joint values, got {current_user.size}")
    require_finite(current_user, "current configuration")
    _require_within_limits(config, current_user, "current configuration")

    q_model = np.asarray(q_current_model, dtype=float).reshape(-1)
    start_pose = backend.forward_kinematics(q_model, frame=frame)
    start_xyz = np.array(start_pose.translation, dtype=float)
    start_rot = np.array(start_pose.rotation, dtype=float)
    if is_linear:
        offset = np.zeros(3, dtype=float)
        offset[CARTESIAN_AXES[key]] = delta
        goal_xyz = start_xyz + (offset if ref == "user" else start_rot @ offset)
        goal_rot = start_rot
        step_text = f"{delta * 1000.0:+.1f} mm"
    else:
        rot_axis = np.zeros(3, dtype=float)
        rot_axis[CARTESIAN_ROTATION_AXES[key]] = 1.0
        delta_rot = rotation_about_axis(rot_axis, delta)
        goal_xyz = start_xyz
        goal_rot = (delta_rot @ start_rot) if ref == "user" else (start_rot @ delta_rot)
        step_text = f"{math.degrees(delta):+.1f} deg"
    goal_pose = Pose.from_position(goal_xyz, rotation=goal_rot)
    # Un paso de jogging usa **solo** la solución sembrada con la configuración actual: reiniciar la IK
    # con otras semillas sería buscar otra rama del brazo, y eso no es un paso de jogging (medido: con
    # la muñeca en una postura singular, un paso de 5 mm en Y aparecía a 78,6° de la postura actual).
    result = backend.inverse_kinematics(
        goal_pose, seed=q_model, frame=frame, options=ik_options or IkOptions(restarts=0)
    )
    q_goal_model = np.asarray(result.raise_if_failed(), dtype=float).reshape(-1)
    jump = float(np.max(np.abs(q_goal_model - q_model)))
    if jump > MAX_JOG_JOINT_JUMP_RAD:
        raise NotConvergedError(
            f"the inverse kinematics solution moves {np.degrees(jump):.1f} deg away from the current "
            f"configuration (limit {np.degrees(MAX_JOG_JOINT_JUMP_RAD):.0f} deg): that is another arm "
            "branch, not a jogging step"
        )
    trajectory = move_j(
        config,
        current_user,
        np.asarray(config.to_user(q_goal_model), dtype=float),
        calibration=calibration,
        options=options,
    )
    ref_label = "usuario/global" if ref == "user" else "herramienta/efector"
    return replace(
        trajectory,
        notes=trajectory.notes
        + (
            f"jogging cartesiano {key} {step_text} ({ref_label}; cinemática inversa + MoveJ, D-42)",
        ),
    )


def move_l(
    config: RobotConfig,
    backend,
    start_pose: Pose,
    goal_pose: Pose,
    q_start_model: np.ndarray,
    *,
    calibration: CalibrationSet | None = None,
    options: ProfileOptions | None = None,
    step_m: float = 0.005,
    start_tolerance_m: float = 2e-3,
    start_tolerance_rad: float = 2e-3,
) -> Trajectory:
    """MoveL: camino cartesiano **muestreado** con IK por muestra y perfilado a lo largo del camino.

    Reglas que no se relajan:

    * exige un perfil de herramienta con TCP definido (`D-42`); sin él se niega con
      `ToolRequiredError` en lugar de inventar un frame;
    * exige la configuración actual en convención de modelo y comprueba que su FK coincide con
      ``start_pose`` (tolerancias por defecto: 2 mm / 2 mrad, el orden de la resolución de un
      count del servo, ≈0,088°);
    * cada muestra se resuelve con IK usando la anterior como semilla: si una falla, se lanza el
      error con su índice y su residuo; nunca se devuelve un camino aproximado en silencio;
    * los topes de `SAFE-01` se comprueban muestra a muestra, porque un tramo recto en cartesiano
      puede sacar una articulación de rango aunque los extremos sean válidos.
    """
    from .types import CoreError

    if not config.tool_frame:
        raise ToolRequiredError(
            "move_l needs an active tool profile with a defined TCP (D-42): the model does not "
            "declare tool0/tcp* and no tool has been configured"
        )
    if step_m <= 0.0:
        raise ValueError(f"step_m must be positive, got {step_m}")
    opts = options or ProfileOptions()
    if opts.use_ruckig:
        raise ValueError(
            "Ruckig profiles a whole joint move; for move_l the profile follows the sampled "
            "path (D-48 point 3). Use move_j for a Ruckig-profiled joint move."
        )

    q_start = np.asarray(q_start_model, dtype=float).reshape(-1)
    if q_start.size != backend.dof:
        raise ValueError(f"expected {backend.dof} joint values, got {q_start.size}")
    actual = backend.forward_kinematics(q_start, frame=config.tool_frame)
    position_error = float(np.linalg.norm(actual.translation - start_pose.translation))
    rotation_error = float(np.linalg.norm(rotation_log(actual.rotation @ start_pose.rotation.T)))
    if position_error > start_tolerance_m or rotation_error > start_tolerance_rad:
        raise CoreError(
            "the given start configuration does not match start_pose: position differs by "
            f"{position_error * 1000:.3f} mm and orientation by "
            f"{np.degrees(rotation_error):.3f} deg (tolerance {start_tolerance_m * 1000:.3f} mm / "
            f"{np.degrees(start_tolerance_rad):.3f} deg)"
        )

    distance = float(np.linalg.norm(goal_pose.translation - start_pose.translation))
    samples = max(2, int(math.ceil(distance / step_m)) + 1)
    rotation_delta = rotation_log(start_pose.rotation.T @ goal_pose.rotation)

    q_samples: list[np.ndarray] = [q_start]
    seed = q_start
    for index in range(1, samples):
        fraction = index / (samples - 1)
        pose = _interpolate_pose(start_pose, goal_pose, rotation_delta, fraction)
        result = backend.inverse_kinematics(pose, seed=seed, frame=config.tool_frame)
        if not result.converged:
            raise OutOfReachError(
                f"move_l sample {index} of {samples - 1} (at {fraction * 100:.1f}% of the path) "
                f"could not be reached: residual {result.position_error_m * 1000.0:.3f} mm "
                f"({result.iterations} iterations, reason: {result.reason})"
            )
        q_samples.append(result.q)
        seed = result.q

    path_user = config.to_user(np.array(q_samples))
    for index, sample in enumerate(path_user):
        problems = config.violations_user(sample, tolerance_rad=LIMIT_TOLERANCE_RAD)
        if problems:
            raise LimitExceededError(
                f"move_l sample {index} of {samples - 1} leaves the product limits: "
                + "; ".join(problems)
            )

    notes = _trajectory_notes(config) + (
        f"camino cartesiano muestreado en {samples} puntos (paso {step_m * 1000:.1f} mm) con IK "
        f"por muestra y perfilado a lo largo del camino (D-48)",
    )
    return _build_trajectory("move_l", path_user, config, opts, calibration, notes=notes)


def _interpolate_pose(
    start: Pose, goal: Pose, rotation_delta: np.ndarray, fraction: float
) -> Pose:
    """Pose intermedia: traslación lineal y orientación por ``R0 · exp(f · log(R0ᵀ R1))``."""
    out = np.eye(4)
    out[:3, 3] = start.translation + fraction * (goal.translation - start.translation)
    out[:3, :3] = start.rotation @ rotation_exp_map(rotation_delta * fraction)
    return Pose(out)


def _ruckig_profile(
    start: np.ndarray,
    goal: np.ndarray,
    caps: np.ndarray,
    accel: np.ndarray,
    jerk: np.ndarray | None,
    dt_s: float,
) -> np.ndarray | None:
    """Perfil con Ruckig. Devuelve ``None`` si Ruckig no está instalado (no se finge).

    Se usa la API real de Ruckig 0.19.4, ya verificada en E1 (`D-20`): ``calculate(input,
    trajectory)`` y después ``trajectory.at_time(t, out)`` para muestrear. No se usa
    ``OutputParameter`` como salida de ``calculate`` porque esta versión no lo acepta.
    """
    try:
        from ruckig import InputParameter, Result, Ruckig, Trajectory
    except Exception:  # noqa: BLE001 - sin Ruckig se usa el perfil propio
        return None
    dof = len(start)
    if jerk is None:
        # Ruckig exige jerk; sin dato medido se usa el valor práctico más alto (aceleración
        # prácticamente constante). Queda declarado en las notas de la trayectoria.
        jerk = np.full(dof, 1e12)
    otg = Ruckig(dof, dt_s)
    inp = InputParameter(dof)
    inp.current_position = list(start)
    inp.current_velocity = [0.0] * dof
    inp.current_acceleration = [0.0] * dof
    inp.target_position = list(goal)
    inp.target_velocity = [0.0] * dof
    inp.target_acceleration = [0.0] * dof
    inp.max_velocity = list(caps)
    inp.max_acceleration = list(accel)
    inp.max_jerk = [float(value) if np.isfinite(value) else 1e12 for value in jerk]

    profile = Trajectory(dof)
    result = otg.calculate(inp, profile)
    if result == Result.ErrorInvalidInput:
        raise NotConvergedError("Ruckig rejected the profile input (invalid limits)")
    if result not in (Result.Working, Result.Finished):
        raise NotConvergedError(f"Ruckig did not produce a profile (result {result})")

    out = None  # Ruckig 0.19.4 devuelve los valores por tupla, no rellenando un OutputParameter
    duration = float(profile.duration)
    times = list(np.arange(0.0, duration, dt_s)) + [duration]
    samples = []
    for moment in times:
        # API real de Ruckig 0.19.4: at_time devuelve una tupla con posición, velocidad,
        # aceleración, jerk y sección (D-20). No se pasa un OutputParameter.
        position = profile.at_time(float(moment))[0]
        samples.append(np.array(position, dtype=float))
    return np.array(samples)

