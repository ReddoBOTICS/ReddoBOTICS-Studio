"""Contracts shared by every model/motion backend.

The GUI, the developer library and the tests depend on **these** types, never on a
specific backend (own numpy stack, Pinocchio, ...). That is what keeps the motion engine
single-sourced and lets the native backend be swapped without touching the GUI
(`MODEL-11`, `MODEL-18`, `D-33`).

Units: metres, radians, seconds internally. The GUI converts to mm/degrees.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Sequence

import numpy as np

__all__ = [
    "CoreError",
    "UrdfParseError",
    "MissingFrameError",
    "BackendUnavailableError",
    "MeshReadError",
    "LimitExceededError",
    "ToolRequiredError",
    "OutOfReachError",
    "NotConvergedError",
    "JointInfo",
    "ModelInfo",
    "Pose",
    "IkOptions",
    "IkResult",
]


class CoreError(Exception):
    """Base class for every error raised by the shared core."""


class UrdfParseError(CoreError):
    """The URDF could not be read, is malformed, or its tree is inconsistent."""


class MissingFrameError(CoreError):
    """A frame (tool/TCP, link, camera) does not exist in the model.

    The contract forbids inventing frames: if the TCP is not in the model and no tool
    profile defines it, this is the error the caller must see.
    """


class BackendUnavailableError(CoreError):
    """An optional backend (for example Pinocchio by conda-forge) is not importable."""


class MeshReadError(CoreError):
    """A mesh file could not be read: missing, truncated or not binary STL."""


class LimitExceededError(CoreError):
    """A joint target or a path sample leaves the product limits (`SAFE-01`)."""


class ToolRequiredError(CoreError):
    """An operation needs an active tool profile with a defined TCP (`D-42`)."""


class OutOfReachError(CoreError):
    """The target is outside the workspace: IK converged to its best and stayed far."""


class NotConvergedError(CoreError):
    """IK hit the iteration limit while still making progress."""


@dataclass(frozen=True)
class JointInfo:
    """One movable joint of the kinematic chain."""

    name: str
    index: int
    joint_type: str            # "revolute" | "continuous"
    axis: tuple[float, float, float]
    lower: float | None        # radians, None for continuous
    upper: float | None
    has_limits: bool

    @property
    def range_deg(self) -> tuple[float, float] | None:
        if self.lower is None or self.upper is None:
            return None
        return (float(np.degrees(self.lower)), float(np.degrees(self.upper)))


@dataclass(frozen=True)
class ModelInfo:
    """What the model declares. Nothing here is inferred from a CAD convention."""

    name: str
    source: str
    dof: int
    joints: tuple[JointInfo, ...]
    frames: tuple[str, ...]
    base_link: str
    leaf_link: str
    has_tcp_frame: bool
    tcp_frame_name: str | None
    warnings: tuple[str, ...] = field(default_factory=tuple)

    def joint(self, name: str) -> JointInfo:
        for item in self.joints:
            if item.name == name:
                return item
        raise MissingFrameError(f"joint {name!r} is not part of the model")


class Pose:
    """Rigid transform as a 4x4 homogeneous matrix (metres, radians)."""

    __slots__ = ("matrix",)

    def __init__(self, matrix: np.ndarray | None = None) -> None:
        if matrix is None:
            matrix = np.eye(4)
        array = np.asarray(matrix, dtype=float)
        if array.shape != (4, 4):
            raise ValueError(f"a pose must be 4x4, got {array.shape}")
        self.matrix = array

    @classmethod
    def from_position(cls, xyz: Sequence[float], rotation: np.ndarray | None = None) -> "Pose":
        pose = cls()
        pose.matrix[:3, 3] = np.asarray(xyz, dtype=float)
        if rotation is not None:
            pose.matrix[:3, :3] = np.asarray(rotation, dtype=float)
        return pose

    @property
    def translation(self) -> np.ndarray:
        return self.matrix[:3, 3].copy()

    @property
    def rotation(self) -> np.ndarray:
        return self.matrix[:3, :3].copy()

    def copy(self) -> "Pose":
        return Pose(self.matrix.copy())

    def inverse(self) -> "Pose":
        out = np.eye(4)
        out[:3, :3] = self.matrix[:3, :3].T
        out[:3, 3] = -self.matrix[:3, :3].T @ self.matrix[:3, 3]
        return Pose(out)

    def __matmul__(self, other: "Pose") -> "Pose":
        return Pose(self.matrix @ other.matrix)

    def __repr__(self) -> str:  # pragma: no cover - debugging aid
        xyz = ", ".join(f"{v:.4f}" for v in self.translation)
        return f"Pose(xyz=[{xyz}])"


@dataclass(frozen=True)
class IkOptions:
    """Parameters of an IK solve. Defaults follow `D-21`."""

    max_iterations: int = 200
    tolerance_m: float = 1e-6
    tolerance_rad: float = 1e-6
    damping: float = 1e-4
    restarts: int = 3
    step_limit_rad: float = 0.35
    respect_limits: bool = True
    position_only: bool = False


@dataclass(frozen=True)
class IkResult:
    """Outcome of an IK solve. Never claims success without meeting the tolerance."""

    q: np.ndarray
    converged: bool
    iterations: int
    restarts_used: int
    position_error_m: float
    orientation_error_rad: float
    reason: str = ""

    def raise_if_failed(self, out_of_reach_threshold_m: float = 0.05) -> np.ndarray:
        """Return ``q`` or raise the precise error: unreachable vs not converged."""
        if self.converged:
            return self.q
        if self.position_error_m > out_of_reach_threshold_m:
            raise OutOfReachError(
                f"target is out of reach: residual {self.position_error_m * 1000:.2f} mm"
            )
        raise NotConvergedError(
            f"IK did not converge in {self.iterations} iterations "
            f"(position {self.position_error_m * 1000:.3f} mm, "
            f"orientation {np.degrees(self.orientation_error_rad):.3f} deg)"
        )
