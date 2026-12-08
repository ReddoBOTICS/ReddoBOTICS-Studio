"""Own model/motion backend: URDF chain + FK + geometric Jacobian + damped IK.

Deliberately numpy-only (no scipy) so the core stays light and packaging-friendly. It is
the MVP backend; the Pinocchio adapter implements the same contract for comparison.

IK follows `D-21`: non-degenerate seed, Levenberg-Marquardt damping, bounded steps,
optional restarts, joint-limit clamping and an **explicit** failure when the target is
unreachable (never a silent approximate answer).
"""

from __future__ import annotations

import time
from pathlib import Path

import numpy as np

from .types import (
    IkOptions,
    IkResult,
    MissingFrameError,
    ModelInfo,
    Pose,
)
from .urdf_loader import JointRecord, ParsedUrdf, build_model_info, parse_urdf, rpy_to_matrix

__all__ = ["NumpyModelBackend", "rotation_about_axis", "rotation_exp_map", "rotation_log"]


def rotation_about_axis(axis: np.ndarray, angle: float) -> np.ndarray:
    """Rodrigues rotation matrix for a unit ``axis`` and ``angle`` in radians."""
    x, y, z = axis
    c, s = np.cos(angle), np.sin(angle)
    one_c = 1.0 - c
    return np.array(
        [
            [c + x * x * one_c, x * y * one_c - z * s, x * z * one_c + y * s],
            [y * x * one_c + z * s, c + y * y * one_c, y * z * one_c - x * s],
            [z * x * one_c - y * s, z * y * one_c + x * s, c + z * z * one_c],
        ]
    )


def rotation_exp_map(rotation_vector: np.ndarray) -> np.ndarray:
    """Inverse of :func:`rotation_log`: rotation matrix of an axis*angle vector.

    Used by MoveL to interpolate orientation along a Cartesian path without inventing a
    quaternion convention: ``R(t) = R0 @ exp_map(t * log(R0^T R1))``.
    """
    vector = np.asarray(rotation_vector, dtype=float).reshape(3)
    angle = float(np.linalg.norm(vector))
    if angle < 1e-12:
        return np.eye(3)
    return rotation_about_axis(vector / angle, angle)


def rotation_log(rotation: np.ndarray) -> np.ndarray:
    """Rotation vector (axis * angle) of a rotation matrix, numerically safe."""
    trace = float(np.trace(rotation))
    cos_angle = max(-1.0, min(1.0, (trace - 1.0) / 2.0))
    angle = float(np.arccos(cos_angle))
    if angle < 1e-9:
        return np.zeros(3)
    if abs(np.pi - angle) < 1e-6:
        # Near pi: use the symmetric part to recover the axis robustly.
        axis = np.sqrt(np.maximum((np.diag(rotation) + 1.0) / 2.0, 0.0))
        if rotation[2, 1] - rotation[1, 2] < 0:
            axis[0] = -axis[0]
        if rotation[0, 2] - rotation[2, 0] < 0:
            axis[1] = -axis[1]
        if rotation[1, 0] - rotation[0, 1] < 0:
            axis[2] = -axis[2]
        norm = float(np.linalg.norm(axis))
        if norm < 1e-12:
            return np.zeros(3)
        return axis / norm * angle
    factor = angle / (2.0 * np.sin(angle))
    return factor * np.array(
        [
            rotation[2, 1] - rotation[1, 2],
            rotation[0, 2] - rotation[2, 0],
            rotation[1, 0] - rotation[0, 1],
        ]
    )


class NumpyModelBackend:
    """Reference implementation of the model/motion contract."""

    backend_name = "numpy"

    def __init__(self, urdf_path: str | Path) -> None:
        self._parsed: ParsedUrdf = parse_urdf(urdf_path)
        self._info: ModelInfo = build_model_info(self._parsed)
        self._movable: list[JointRecord] = [j for j in self._parsed.chain if j.is_movable]
        self._moves_index: dict[str, int] = {j.name: i for i, j in enumerate(self._movable)}

    # ------------------------------------------------------------------ model
    @property
    def info(self) -> ModelInfo:
        return self._info

    @property
    def dof(self) -> int:
        return self._info.dof

    def joint_limits(self) -> np.ndarray:
        """``(dof, 2)`` array with ``(lower, upper)`` per joint; infinite when continuous."""
        limits = np.zeros((self.dof, 2))
        for joint in self._info.joints:
            limits[joint.index] = (
                -np.inf if joint.lower is None else joint.lower,
                np.inf if joint.upper is None else joint.upper,
            )
        return limits

    def clip_to_limits(self, q: np.ndarray) -> np.ndarray:
        limits = self.joint_limits()
        return np.clip(np.asarray(q, dtype=float), limits[:, 0], limits[:, 1])

    def _frame_chain_index(self, frame: str | None) -> int | None:
        """Return the chain position whose accumulated transform is ``frame``."""
        if frame is None:
            return None  # the leaf link
        if frame == self._parsed.leaf_link:
            return None
        if frame not in self._parsed.links:
            raise MissingFrameError(f"frame {frame!r} is not declared in the model")
        for index, joint in enumerate(self._parsed.chain):
            if joint.child == frame:
                return index
        raise MissingFrameError(
            f"frame {frame!r} exists in the URDF but is not on the serial chain of the arm"
        )

    # ------------------------------------------------------------- kinematics
    def _link_poses(self, q: np.ndarray) -> list[np.ndarray]:
        """Accumulated transforms after each chain element (index -1 is the base)."""
        transforms: list[np.ndarray] = []
        transform = np.eye(4)
        transforms.append(transform.copy())  # base link
        for joint in self._parsed.chain:
            step = np.eye(4)
            step[:3, :3] = rpy_to_matrix(joint.origin_rpy)
            step[:3, 3] = joint.origin_xyz
            transform = transform @ step
            if joint.is_movable:
                index = self._moves_index[joint.name]
                rotation = np.eye(4)
                rotation[:3, :3] = rotation_about_axis(np.asarray(joint.axis, dtype=float), float(q[index]))
                transform = transform @ rotation
            transforms.append(transform.copy())
        return transforms

    def forward_kinematics(self, q: np.ndarray, frame: str | None = None) -> Pose:
        """Pose of ``frame`` (default: the leaf link) in the base frame."""
        q = np.asarray(q, dtype=float).reshape(-1)
        if q.size != self.dof:
            raise ValueError(f"expected {self.dof} joint values, got {q.size}")
        index = self._frame_chain_index(frame)
        transforms = self._link_poses(q)
        return Pose(transforms[-1] if index is None else transforms[index + 1])

    def jacobian(self, q: np.ndarray, frame: str | None = None) -> np.ndarray:
        """Geometric Jacobian (6 x dof) at ``frame``'s origin, expressed in the base frame."""
        q = np.asarray(q, dtype=float).reshape(-1)
        if q.size != self.dof:
            raise ValueError(f"expected {self.dof} joint values, got {q.size}")
        index = self._frame_chain_index(frame)

        transform = np.eye(4)
        transform_after: list[np.ndarray] = []
        columns: list[tuple[int, np.ndarray, np.ndarray, bool]] = []
        for joint in self._parsed.chain:
            step = np.eye(4)
            step[:3, :3] = rpy_to_matrix(joint.origin_rpy)
            step[:3, 3] = joint.origin_xyz
            transform = transform @ step
            if joint.is_movable:
                column = self._moves_index[joint.name]
                axis_world = transform[:3, :3] @ np.asarray(joint.axis, dtype=float)
                columns.append(
                    (
                        column,
                        axis_world.copy(),
                        transform[:3, 3].copy(),
                        joint.joint_type == "revolute",
                    )
                )
                rotation = np.eye(4)
                rotation[:3, :3] = rotation_about_axis(
                    np.asarray(joint.axis, dtype=float), float(q[column])
                )
                transform = transform @ rotation
            transform_after.append(transform.copy())

        end_position = transform_after[-1][:3, 3] if index is None else transform_after[index][:3, 3]
        jacobian = np.zeros((6, self.dof))
        for column, axis_world, joint_position, revolute in columns:
            if revolute:
                jacobian[:3, column] = np.cross(axis_world, end_position - joint_position)
                jacobian[3:, column] = axis_world
            else:  # prismatic
                jacobian[:3, column] = axis_world
        return jacobian

    # ---------------------------------------------------------------------- IK
    def _nominal_seed(self) -> np.ndarray:
        """Folded, non-degenerate seed: the zero configuration is a singularity (`D-21`)."""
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
        """Solve IK and report honestly whether the tolerance was met."""
        options = options or IkOptions()
        target_matrix = np.asarray(target.matrix, dtype=float)
        rng = np.random.default_rng(0xC0FFEE)  # fixed seed: reproducible restarts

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
                current = self.forward_kinematics(q, frame).matrix
                position_error = target_matrix[:3, 3] - current[:3, 3]
                position_norm = float(np.linalg.norm(position_error))
                if options.position_only:
                    orientation_error = np.zeros(3, dtype=float)
                    orientation_norm = 0.0
                    met = position_norm <= options.tolerance_m
                    improved = position_norm < best.position_error_m
                else:
                    orientation_error = rotation_log(target_matrix[:3, :3] @ current[:3, :3].T)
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
                except np.linalg.LinAlgError:  # pragma: no cover - singular system
                    dq = np.linalg.lstsq(lhs, jacobian.T @ error, rcond=None)[0]
                step = float(np.linalg.norm(dq))
                if step > options.step_limit_rad:
                    dq = dq * (options.step_limit_rad / step)
                candidate = q + dq
                q = self.clip_to_limits(candidate) if options.respect_limits else candidate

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
        """IK that raises ``OutOfReachError``/``NotConvergedError`` instead of returning junk."""
        result = self.inverse_kinematics(target, seed=seed, frame=frame, options=options)
        return result.raise_if_failed()

    def solve_timed(self, q: np.ndarray, frame: str | None = None) -> tuple[Pose, float]:
        """FK plus wall-clock time in milliseconds (used by the performance tests)."""
        start = time.perf_counter()
        pose = self.forward_kinematics(q, frame)
        return pose, (time.perf_counter() - start) * 1000.0

    def link_poses(self, q: np.ndarray) -> dict[str, Pose]:
        """Pose of every link of the chain in the base frame (used by the 3D twin)."""
        q = np.asarray(q, dtype=float).reshape(-1)
        if q.size != self.dof:
            raise ValueError(f"expected {self.dof} joint values, got {q.size}")
        transforms = self._link_poses(q)
        poses = {self._parsed.base_link: Pose(transforms[0])}
        for index, joint in enumerate(self._parsed.chain):
            poses[joint.child] = Pose(transforms[index + 1])
        return poses

    def link_joint_map(self) -> dict[str, str]:
        """``{link: movable joint}`` from the URDF chain (no name-guessing heuristics)."""
        return {joint.child: joint.name for joint in self._parsed.chain if joint.is_movable}
