"""Shared model/motion core: contracts, URDF reading and pluggable backends.

Nothing here imports Qt, pySerial or any GUI module: the GUI, the developer library and
the tests all consume this package, so MoveJ/MoveL/IK exist once (`MODEL-11`).

Backends:

* ``numpy`` (default, MVP): URDF chain + FK + Jacobian + damped IK, numpy only.
* ``pinocchio`` (optional, development): same contract on top of Pinocchio by
  conda-forge. Imported lazily; the pip-only install keeps working (`D-33`).
"""

from .types import (
    BackendUnavailableError,
    CoreError,
    IkOptions,
    IkResult,
    JointInfo,
    LimitExceededError,
    MeshReadError,
    MissingFrameError,
    ModelInfo,
    NotConvergedError,
    OutOfReachError,
    Pose,
    ToolRequiredError,
    UrdfParseError,
)
from .numpy_backend import NumpyModelBackend, rotation_about_axis, rotation_exp_map, rotation_log
from .collision import (
    CollisionReport,
    LinkHull,
    SimplifiedCollisionModel,
    read_binary_stl,
)
from .calibration import (
    CALIBRATION_SCHEMA,
    COUNTS_PER_REV,
    CalibrationError,
    CalibrationSet,
    JointCalibration,
    counts_per_rad_from_rev,
)
from .calibration_capture import (
    DEFAULT_ZERO_COUNTS,
    LIMIT_OVERRUN_CLAMP_DEG,
    NO_READING_SENTINELS,
    WRAP_JUMP_THRESHOLD,
    JointReading,
    RangeCapture,
    is_no_reading,
    is_usable_reading,
)
from .product_config import (
    HRV2_CONFIG,
    JointSpec,
    LinkMass,
    MassProfile,
    RobotConfig,
    UnmeasuredDataError,
)
from .motion import (
    CARTESIAN_AXES,
    CARTESIAN_REFERENCE_FRAMES,
    CARTESIAN_ROTATION_AXES,
    MAX_JOG_JOINT_JUMP_RAD,
    ProfileOptions,
    Trajectory,
    TrajectoryPoint,
    jog,
    jog_cartesian,
    move_j,
    move_l,
)
from .units import deg, format_deg, format_mm, m, mm, rad, require_finite
from .paths import bundle_root, is_frozen, runtime_root
from .model_import import (
    MANIFEST_NAME,
    MANIFEST_SCHEMA,
    URDF_NAME,
    ImportReport,
    ImportedFile,
    ModelImportError,
    RewrittenReference,
    ValidationIssue,
    import_model,
    load_manifest,
    validate_model_package,
)
from .urdf_loader import (
    JointRecord,
    ParsedUrdf,
    build_model_info,
    matrix_to_rpy,
    parse_collisions,
    parse_urdf,
    parse_visuals,
    rpy_to_matrix,
)
from .waypoints import Waypoint, WaypointError, WaypointStore, default_waypoints_path

__all__ = [
    "BackendUnavailableError",
    "CALIBRATION_SCHEMA",
    "CARTESIAN_AXES",
    "CARTESIAN_REFERENCE_FRAMES",
    "CARTESIAN_ROTATION_AXES",
    "COUNTS_PER_REV",
    "counts_per_rad_from_rev",
    "CalibrationError",
    "CalibrationSet",
    "CollisionReport",
    "DEFAULT_ZERO_COUNTS",
    "CoreError",
    "HRV2_CONFIG",
    "IkOptions",
    "IkResult",
    "ImportReport",
    "ImportedFile",
    "JointCalibration",
    "JointInfo",
    "JointReading",
    "JointRecord",
    "JointSpec",
    "LIMIT_OVERRUN_CLAMP_DEG",
    "LimitExceededError",
    "LinkHull",
    "LinkMass",
    "MANIFEST_NAME",
    "MANIFEST_SCHEMA",
    "MAX_JOG_JOINT_JUMP_RAD",
    "MassProfile",
    "MeshReadError",
    "MissingFrameError",
    "ModelImportError",
    "ModelInfo",
    "NO_READING_SENTINELS",
    "NotConvergedError",
    "NumpyModelBackend",
    "OutOfReachError",
    "ParsedUrdf",
    "Pose",
    "ProfileOptions",
    "RangeCapture",
    "RewrittenReference",
    "RobotConfig",
    "SimplifiedCollisionModel",
    "ToolRequiredError",
    "Trajectory",
    "TrajectoryPoint",
    "UnmeasuredDataError",
    "UrdfParseError",
    "URDF_NAME",
    "ValidationIssue",
    "WRAP_JUMP_THRESHOLD",
    "Waypoint",
    "WaypointError",
    "bundle_root",
    "is_frozen",
    "runtime_root",
    "WaypointStore",
    "available_backends",
    "build_model_info",
    "create_backend",
    "default_backend",
    "default_waypoints_path",
    "deg",
    "format_deg",
    "format_mm",
    "import_model",
    "is_no_reading",
    "is_usable_reading",
    "jog",
    "jog_cartesian",
    "load_manifest",
    "m",
    "matrix_to_rpy",
    "mm",
    "move_j",
    "move_l",
    "parse_collisions",
    "parse_urdf",
    "parse_visuals",
    "rad",
    "read_binary_stl",
    "require_finite",
    "rotation_about_axis",
    "rotation_exp_map",
    "rotation_log",
    "rpy_to_matrix",
    "validate_model_package",
]


def available_backends() -> dict[str, bool]:
    """Which backends can actually be constructed in this interpreter.

    The optional backend is probed by importing it, so a name-collision stub (the pip
    ``pinocchio`` package) is reported as unavailable instead of being trusted.
    """
    result = {"numpy": True}
    try:
        from .pinocchio_backend import pinocchio_available

        result["pinocchio"] = bool(pinocchio_available())
    except Exception:  # noqa: BLE001 - any failure means "not available"
        result["pinocchio"] = False
    return result


def create_backend(urdf_path, name: str = "numpy"):
    """Build the requested backend for ``urdf_path``.

    Raises :class:`BackendUnavailableError` with a clear message when an optional backend
    cannot be imported, and ``ValueError`` for an unknown name.
    """
    if name == "numpy":
        return NumpyModelBackend(urdf_path)
    if name == "pinocchio":
        from .pinocchio_backend import PinocchioBackend  # lazy: keeps pip-only installs working

        return PinocchioBackend(urdf_path)
    raise ValueError(f"unknown backend {name!r}; available: {sorted(available_backends())}")


def default_backend(urdf_path):
    """Backend used by the product: the numpy one, always available and packageable."""
    return create_backend(urdf_path, "numpy")
