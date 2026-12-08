"""Optional Pinocchio backend (conda-forge). Same contract as the numpy backend.

Pinocchio is **not** a product dependency: it is a development backend evaluated in the
conda environment (`D-33`). The import is lazy so the pip-only installation keeps
working, and a missing backend produces a clear error instead of a confusing
``ModuleNotFoundError`` deep inside the core.

Model metadata (joints, limits, frames, warnings) is produced by the shared
``urdf_loader`` so both backends describe the model identically; Pinocchio is used only
for the mathematics.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

from .types import BackendUnavailableError, IkOptions, IkResult, MissingFrameError, ModelInfo, Pose
from .urdf_loader import build_model_info, parse_urdf

__all__ = ["PinocchioBackend", "pinocchio_available", "pinocchio_version"]


def _import_pinocchio():
    try:
        import pinocchio as pin  # noqa: PLC0415 - intentionally lazy
    except Exception as exc:  # noqa: BLE001 - report the real reason
        raise BackendUnavailableError(
            "Pinocchio is not importable in this interpreter. Install it with "
            "conda-forge (see docs/validation/pinocchio_roboplan_eval.md) or use the "
            f"numpy backend. Original error: {type(exc).__name__}: {exc}"
        ) from exc
    if not hasattr(pin, "buildModelFromUrdf"):
        raise BackendUnavailableError(
            "the imported 'pinocchio' module has no buildModelFromUrdf: it is the PyPI "
            "name-collision stub, not the robotics library"
        )
    return pin


def pinocchio_available() -> bool:
    """True only when the real robotics library imports in this interpreter."""
    try:
        _import_pinocchio()
    except BackendUnavailableError:
        return False
    return True


def pinocchio_version() -> str | None:
    try:
        pin = _import_pinocchio()
    except BackendUnavailableError:
        return None
    return str(getattr(pin, "__version__", "unknown"))


class PinocchioBackend:
    """Adapter that exposes Pinocchio through the shared model/motion contract."""

    backend_name = "pinocchio"

    def __init__(self, urdf_path: str | Path) -> None:
        self._pin = _import_pinocchio()
        self._parsed = parse_urdf(urdf_path)
        self._info: ModelInfo = build_model_info(self._parsed)
        self._model = self._pin.buildModelFromUrdf(str(urdf_path))
        self._data = self._model.createData()
        self._neutral = self._pin.neutral(self._model)
        self._default_frame = self._parsed.leaf_link
        self._frame_cache: dict[str, int] = {}

    # ------------------------------------------------------------------ model
    @property
    def info(self) -> ModelInfo:
        return self._info

    @property
    def dof(self) -> int:
        return self._info.dof

    def joint_limits(self) -> np.ndarray:
        return np.column_stack(
            [
                np.asarray(self._model.lowerPositionLimit[: self.dof], dtype=float),
                np.asarray(self._model.upperPositionLimit[: self.dof], dtype=float),
            ]
        )

    def clip_to_limits(self, q: np.ndarray) -> np.ndarray:
        limits = self.joint_limits()
        return np.clip(np.asarray(q, dtype=float), limits[:, 0], limits[:, 1])

    def _frame_id(self, frame: str | None) -> int:
        name = self._default_frame if frame is None else frame
        if name not in self._frame_cache:
            frame_id = int(self._model.getFrameId(name))
            if frame_id >= len(self._model.frames):
                raise MissingFrameError(f"frame {name!r} is not declared in the model")
            self._frame_cache[name] = frame_id
        return self._frame_cache[name]

    def _configuration(self, q: np.ndarray) -> np.ndarray:
        """Map a dof-length joint vector onto Pinocchio's configuration space."""
        q = np.asarray(q, dtype=float).reshape(-1)
        if q.size != self.dof:
            raise ValueError(f"expected {self.dof} joint values, got {q.size}")
        return self._pin.integrate(self._model, self._neutral, q)

    # ------------------------------------------------------------- kinematics
    def forward_kinematics(self, q: np.ndarray, frame: str | None = None) -> Pose:
        configuration = self._configuration(q)
        self._pin.forwardKinematics(self._model, self._data, configuration)
        self._pin.updateFramePlacements(self._model, self._data)
        placement = self._data.oMf[self._frame_id(frame)]
        return Pose(np.asarray(placement.homogeneous, dtype=float))

    def jacobian(self, q: np.ndarray, frame: str | None = None) -> np.ndarray:
        configuration = self._configuration(q)
        jacobian = self._pin.computeFrameJacobian(
            self._model, self._data, configuration, self._frame_id(frame), self._pin.ReferenceFrame.LOCAL_WORLD_ALIGNED
        )
        return np.asarray(jacobian, dtype=float)[:, : self.dof]

    # ---------------------------------------------------------------------- IK
    def _nominal_seed(self) -> np.ndarray:
        pattern = np.zeros(self.dof)
        shape = np.array([0.0, -0.35, 0.70, 0.0, 0.35, 0.0])
        take = min(self.dof, shape.size)
        pattern[:take] = shape[:take]
        return self.clip_to_limits(pattern)

    def _random_seed(self, rng: np.random.Generator) -> np.ndarray:
        limits = self.joint_limits()
        low = np.where(np.isfinite(limits[:, 0]), limits[:, 0], -0.5)
        high = np.where(np.isfinite(limits[:, 1]), limits[:, 1], 0.5)
        return low + rng.random(self.dof) * (high - low)

    def inverse_kinematics(
        self,
        target: Pose,
        seed: np.ndarray | None = None,
        frame: str | None = None,
        options: IkOptions | None = None,
    ) -> IkResult:
        """Damped least squares on Pinocchio's Jacobian, with the same honest reporting."""
        from .numpy_backend import rotation_log  # shared error definition

        options = options or IkOptions()
        target_matrix = np.asarray(target.matrix, dtype=float)
        frame_id = self._frame_id(frame)
        rng = np.random.default_rng(0xC0FFEE)

        seeds = [self._nominal_seed() if seed is None else np.asarray(seed, dtype=float).reshape(-1)]
        for _ in range(max(0, options.restarts)):
            seeds.append(self._random_seed(rng))

        best = IkResult(
            q=self.clip_to_limits(seeds[0]),
            converged=False,
            iterations=0,
            restarts_used=0,
            position_error_m=float("inf"),
            orientation_error_rad=float("inf"),
            reason="not started",
        )
        for restart_index, start in enumerate(seeds):
            q = self.clip_to_limits(start)
            iterations = 0
            for iterations in range(1, options.max_iterations + 1):
                configuration = self._pin.integrate(self._model, self._neutral, q)
                self._pin.forwardKinematics(self._model, self._data, configuration)
                self._pin.updateFramePlacement(self._model, self._data, frame_id)
                placement = self._data.oMf[frame_id]
                position_error = target_matrix[:3, 3] - np.asarray(placement.translation, dtype=float)
                position_norm = float(np.linalg.norm(position_error))
                if options.position_only:
                    orientation_error = np.zeros(3, dtype=float)
                    orientation_norm = 0.0
                    met = position_norm <= options.tolerance_m
                    improved = position_norm < best.position_error_m
                else:
                    orientation_error = rotation_log(
                        target_matrix[:3, :3] @ np.asarray(placement.rotation, dtype=float).T
                    )
                    orientation_norm = float(np.linalg.norm(orientation_error))
                    met = (
                        position_norm <= options.tolerance_m
                        and orientation_norm <= options.tolerance_rad
                    )
                    improved = (
                        position_norm < best.position_error_m
                        and orientation_norm < max(best.orientation_error_rad, 1e-3)
                    )

                if met:
                    return IkResult(
                        q=q,
                        converged=True,
                        iterations=iterations,
                        restarts_used=restart_index,
                        position_error_m=position_norm,
                        orientation_error_rad=orientation_norm,
                        reason="tolerance met",
                    )
                if improved:
                    best = IkResult(
                        q=q.copy(),
                        converged=False,
                        iterations=iterations,
                        restarts_used=restart_index,
                        position_error_m=position_norm,
                        orientation_error_rad=orientation_norm,
                        reason="improving",
                    )

                if options.position_only:
                    error = position_error
                    jacobian = self.jacobian(q, frame)[:3, :]
                else:
                    error = np.concatenate([position_error, orientation_error])
                    jacobian = self.jacobian(q, frame)
                lhs = jacobian.T @ jacobian + options.damping * np.eye(self.dof)
                try:
                    dq = np.linalg.solve(lhs, jacobian.T @ error)
                except np.linalg.LinAlgError:  # pragma: no cover
                    dq = np.linalg.lstsq(lhs, jacobian.T @ error, rcond=None)[0]
                step = float(np.linalg.norm(dq))
                if step > options.step_limit_rad:
                    dq = dq * (options.step_limit_rad / step)
                q = self.clip_to_limits(q + dq) if options.respect_limits else q + dq

        return IkResult(
            q=best.q,
            converged=False,
            iterations=best.iterations,
            restarts_used=len(seeds) - 1,
            position_error_m=best.position_error_m,
            orientation_error_rad=best.orientation_error_rad,
            reason="iteration limit reached",
        )

    def solve_ik_or_raise(
        self,
        target: Pose,
        seed: np.ndarray | None = None,
        frame: str | None = None,
        options: IkOptions | None = None,
    ) -> np.ndarray:
        result = self.inverse_kinematics(target, seed=seed, frame=frame, options=options)
        return result.raise_if_failed()

    def link_poses(self, q: np.ndarray) -> dict[str, Pose]:
        """Pose of every link of the chain in the base frame (used by the 3D twin)."""
        configuration = self._configuration(q)
        self._pin.forwardKinematics(self._model, self._data, configuration)
        self._pin.updateFramePlacements(self._model, self._data)
        poses: dict[str, Pose] = {}
        for link in self._info.frames:
            frame_id = int(self._model.getFrameId(link))
            if frame_id >= len(self._model.frames):
                continue  # not a frame in this model: skipped instead of invented
            poses[link] = Pose(np.asarray(self._data.oMf[frame_id].homogeneous, dtype=float))
        return poses

    def link_joint_map(self) -> dict[str, str]:
        """``{link: movable joint}`` from the URDF chain (no name-guessing heuristics)."""
        return {joint.child: joint.name for joint in self._parsed.chain if joint.is_movable}
