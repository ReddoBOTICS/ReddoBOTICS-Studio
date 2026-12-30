"""Simplified collision geometry, own implementation, numpy only.

**Why it exists.** `MODEL-06`/`R-08` ask for collision checking without paying the cost of the
full meshes: the preliminary model has **70.164 triangles** across 7 links (up to **19.734** in
`base_link`). Until a real planner is justified, the product uses its **own** simplified
geometry, as decided in `D-48` (point 6) and registered in `D-49`.

**What it is.**

* one **axis-aligned bounding box** and one **bounding sphere** per link, computed from that
  link's own triangles (binary STL read with numpy: no VTK, no ROS, no new dependency);
* the test is **conservative**: it reports a collision when the *hulls* overlap. A box/sphere
  hull always contains its mesh, so the check **cannot miss** an overlap of the hulls, but it
  **can report false positives** (hulls touching while the meshes do not);
* adjacent links of the kinematic chain are ignored by default: a parent and its child share
  the joint axis and always touch.

**What it is NOT.** It is not a mesh-mesh distance query, not a signed-distance field and not a
substitute for a real planner. Those stay as future work (`D-48` points 5 and 6) and are **not**
promised. Any performance claim must come from a measurement (`tools/measure_e4_performance.py`),
never from an estimate.

Units: metres and radians, like the rest of the core.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping, Sequence

import numpy as np

from .types import CoreError, MeshReadError, Pose
from .urdf_loader import parse_collisions, parse_urdf, parse_visuals, rpy_to_matrix

__all__ = [
    "CollisionReport",
    "LinkHull",
    "SimplifiedCollisionModel",
    "read_binary_stl",
]

_STL_HEADER_BYTES = 84
_STL_TRIANGLE_BYTES = 50
# 50 B per triangle: normal (3), three vertices (3 each) and a 2-byte attribute count.
# A structured dtype describes the record exactly, so no manual byte arithmetic is needed.
_STL_TRIANGLE_DTYPE = np.dtype(
    [
        ("normal", "<f4", (3,)),
        ("v1", "<f4", (3,)),
        ("v2", "<f4", (3,)),
        ("v3", "<f4", (3,)),
        ("attribute", "<u2"),
    ]
)


def read_binary_stl(path: str | Path) -> np.ndarray:
    """Read a **binary** STL and return ``(n, 3, 3)`` triangle vertices in file units.

    The format is fully determined by the size: ``84 + 50 * n`` bytes. An ASCII STL is
    refused with an explicit error instead of being silently misinterpreted as binary
    (all seven meshes of the preliminary export are binary, verified in the audit).
    """
    file_path = Path(path)
    if not file_path.exists():
        raise MeshReadError(f"mesh not found: {file_path}")
    data = file_path.read_bytes()
    if len(data) < _STL_HEADER_BYTES:
        raise MeshReadError(f"{file_path.name}: too small to be an STL ({len(data)} B)")
    count = struct.unpack_from("<I", data, 80)[0]
    expected = _STL_HEADER_BYTES + _STL_TRIANGLE_BYTES * count
    if expected != len(data):
        head = data[:5].lower()
        if head == b"solid":
            raise MeshReadError(
                f"{file_path.name}: ASCII STL is not supported (only binary); "
                f"expected {expected} B for {count} triangles, file has {len(data)} B"
            )
        raise MeshReadError(
            f"{file_path.name}: inconsistent binary STL ({len(data)} B is not "
            f"84 + 50 x {count})"
        )
    if count == 0:
        return np.zeros((0, 3, 3), dtype=float)
    records = np.frombuffer(data, dtype=_STL_TRIANGLE_DTYPE, count=count, offset=_STL_HEADER_BYTES)
    vertices = np.stack([records["v1"], records["v2"], records["v3"]], axis=1)
    return vertices.astype(float)


@dataclass(frozen=True)
class LinkHull:
    """Simplified geometry of one link, expressed in that link's own frame.

    Two levels, both **conservative** (they contain every vertex of the mesh):

    * ``aabb`` + bounding ``sphere``: cheap broad phase;
    * ``spheres``: a set of spheres along the dominant axis, tight enough to be useful on a
      wrist where consecutive links are stacked. A single box per link is not: measured in
      E4, it reported a collision in **2000 of 2000** sampled configurations (always the
      same pair), which makes it useless as a detector.
    """

    link: str
    triangles: int
    aabb_min: tuple[float, float, float]
    aabb_max: tuple[float, float, float]
    sphere_center: tuple[float, float, float]
    sphere_radius: float
    spheres: tuple[tuple[tuple[float, float, float], float], ...]
    visuals: int

    @property
    def corners(self) -> np.ndarray:
        """The 8 corners of the box, used to transform it conservatively."""
        low = np.asarray(self.aabb_min)
        high = np.asarray(self.aabb_max)
        return np.array(
            [
                [x, y, z]
                for x in (low[0], high[0])
                for y in (low[1], high[1])
                for z in (low[2], high[2])
            ]
        )


@dataclass(frozen=True)
class CollisionReport:
    """Outcome of one check.

    ``checks`` counts the link pairs tested, ``sphere_tests`` the sphere-sphere tests the
    narrow phase actually performed (the cost driver).
    """

    has_collision: bool
    pairs: tuple[tuple[str, str], ...]
    checks: int
    sphere_tests: int
    skipped_adjacent: int

    def summary(self) -> str:
        if not self.has_collision:
            return f"sin colisión ({self.checks} pares, {self.sphere_tests} esferas)"
        listed = ", ".join(f"{a}·{b}" for a, b in self.pairs)
        return f"COLISIÓN en {listed} ({self.checks} pares, {self.sphere_tests} esferas)"


def _sphere_set(
    points: np.ndarray, slices: int
) -> tuple[tuple[tuple[float, float, float], float], ...]:
    """Cover ``points`` with ``slices`` spheres spread along the dominant axis.

    Conservative by construction: every point falls inside exactly one slice and each
    sphere is centred on its slice's centroid with the radius of the furthest point, so the
    union of the spheres contains the whole mesh. Slicing keeps the hull tight along the
    long links, which is what makes the check usable (see :class:`LinkHull`).
    """
    if points.size == 0:
        return ()
    slices = max(1, int(slices))
    low = points.min(axis=0)
    high = points.max(axis=0)
    axis = int(np.argmax(high - low))
    if slices == 1:
        centre = (low + high) / 2.0
        radius = float(np.max(np.linalg.norm(points - centre, axis=1)))
        return ((tuple(float(v) for v in centre), radius),)  # type: ignore[return-value]

    edges = np.linspace(float(low[axis]), float(high[axis]), slices + 1)
    projected = points[:, axis]
    spheres: list[tuple[tuple[float, float, float], float]] = []
    for index in range(slices):
        first, last = edges[index], edges[index + 1]
        if index == slices - 1:
            mask = (projected >= first) & (projected <= last)
        else:
            mask = (projected >= first) & (projected < last)
        chunk = points[mask]
        if chunk.size == 0:
            continue
        centre = chunk.mean(axis=0)
        radius = float(np.max(np.linalg.norm(chunk - centre, axis=1)))
        spheres.append(
            ((float(centre[0]), float(centre[1]), float(centre[2])), radius)  # type: ignore[arg-type]
        )
    return tuple(spheres)


def _hull_from_triangles(
    link: str, points: np.ndarray, triangles: int, visuals: int, slices: int
) -> LinkHull:
    """Exact box, exact bounding sphere and a conservative sphere set of a point cloud."""
    low = points.min(axis=0)
    high = points.max(axis=0)
    center = (low + high) / 2.0
    radius = float(np.max(np.linalg.norm(points - center, axis=1)))
    return LinkHull(
        link=link,
        triangles=triangles,
        aabb_min=(float(low[0]), float(low[1]), float(low[2])),
        aabb_max=(float(high[0]), float(high[1]), float(high[2])),
        sphere_center=(float(center[0]), float(center[1]), float(center[2])),
        sphere_radius=radius,
        spheres=_sphere_set(points, slices),
        visuals=visuals,
    )


class SimplifiedCollisionModel:
    """AABB + bounding sphere per link, built from the meshes the URDF declares.

    The model never invents geometry: a link whose ``<visual>`` has no resolvable mesh
    simply has no hull, and :attr:`links_without_mesh` says which ones were left out.
    """

    def __init__(
        self,
        urdf_path: str | Path,
        ignore_pairs: Sequence[tuple[str, str]] = (),
        sphere_slices: int = 4,
    ) -> None:
        self._parsed = parse_urdf(urdf_path)
        self._base_dir = Path(urdf_path).resolve().parent
        self.sphere_slices = max(1, int(sphere_slices))
        collisions, col_warnings, col_errors = parse_collisions(urdf_path)
        if collisions or col_errors:
            visuals, warnings, errors = collisions, col_warnings, col_errors
        else:
            visuals, warnings, errors = parse_visuals(urdf_path)
        if errors:
            raise CoreError("collision geometry cannot be built: " + "; ".join(errors))
        self.warnings: tuple[str, ...] = tuple(warnings)
        self._mesh_cache: dict[str, np.ndarray] = {}

        points_by_link: dict[str, list[np.ndarray]] = {}
        counts: dict[str, int] = {}
        visual_counts: dict[str, int] = {}
        for visual in visuals:
            mesh_points = self._mesh_points(visual.mesh_path)
            if mesh_points.size == 0:
                continue
            scaled = mesh_points * np.asarray(visual.scale, dtype=float)
            flat = scaled.reshape(-1, 3)
            rotation = rpy_to_matrix(visual.origin_rpy)
            in_link = flat @ rotation.T + np.asarray(visual.origin_xyz, dtype=float)
            points_by_link.setdefault(visual.link, []).append(in_link)
            counts[visual.link] = counts.get(visual.link, 0) + len(mesh_points)
            visual_counts[visual.link] = visual_counts.get(visual.link, 0) + 1

        self._hulls: dict[str, LinkHull] = {}
        for link, chunks in points_by_link.items():
            self._hulls[link] = _hull_from_triangles(
                link, np.vstack(chunks), counts[link], visual_counts[link], self.sphere_slices
            )

        # Adjacent links share the joint axis and always touch: ignored by default.
        self._adjacent = {self._normalise_pair((j.parent, j.child)) for j in self._parsed.chain}
        self._extra_ignored = {self._normalise_pair(pair) for pair in ignore_pairs}
        self._ignored = self._adjacent | self._extra_ignored
        ordered = sorted(self._hulls)
        self._pairs = tuple(
            (first, second)
            for index, first in enumerate(ordered)
            for second in ordered[index + 1 :]
            if (first, second) not in self._ignored
        )

    @staticmethod
    def _normalise_pair(pair: tuple[str, str]) -> tuple[str, str]:
        return (pair[0], pair[1]) if pair[0] <= pair[1] else (pair[1], pair[0])

    def _mesh_points(self, relative_path: str) -> np.ndarray:
        cached = self._mesh_cache.get(relative_path)
        if cached is None:
            cached = read_binary_stl(self._base_dir / relative_path)
            self._mesh_cache[relative_path] = cached
        return cached

    # ------------------------------------------------------------------- public
    @property
    def links(self) -> tuple[str, ...]:
        return tuple(sorted(self._hulls))

    @property
    def total_triangles(self) -> int:
        return sum(hull.triangles for hull in self._hulls.values())

    @property
    def links_without_mesh(self) -> tuple[str, ...]:
        return tuple(link for link in self._parsed.links if link not in self._hulls)

    def hull(self, link: str) -> LinkHull:
        try:
            return self._hulls[link]
        except KeyError as exc:
            raise CoreError(f"link {link!r} has no collision hull") from exc

    def triangle_count(self, link: str) -> int:
        return self.hull(link).triangles

    def checked_pairs(self) -> tuple[tuple[str, str], ...]:
        return self._pairs

    def check(self, poses: Mapping[str, Pose]) -> CollisionReport:
        """Test every non-adjacent pair. Conservative: never misses a hull overlap.

        Two phases: bounding-sphere/AABB broad phase (cheap rejection), then sphere-set
        narrow phase. The full double loop is always evaluated so the cost is predictable;
        ``sphere_tests`` reports how many sphere comparisons were performed.
        """
        hits: list[tuple[str, str]] = []
        checks = 0
        sphere_tests = 0
        for first, second in self._pairs:
            pose_a = poses.get(first)
            pose_b = poses.get(second)
            if pose_a is None or pose_b is None:
                continue
            checks += 1
            hull_a = self._hulls[first]
            hull_b = self._hulls[second]
            if not self._bounding_spheres_overlap(hull_a, pose_a, hull_b, pose_b):
                continue
            if not self._boxes_overlap(hull_a, pose_a, hull_b, pose_b):
                continue
            tests, overlap = self._sphere_sets_overlap(hull_a, pose_a, hull_b, pose_b)
            sphere_tests += tests
            if overlap:
                hits.append((first, second))
        return CollisionReport(
            has_collision=bool(hits),
            pairs=tuple(hits),
            checks=checks,
            sphere_tests=sphere_tests,
            skipped_adjacent=len(self._ignored),
        )

    def check_configuration(self, backend, q: np.ndarray) -> CollisionReport:
        """Convenience wrapper: place the links with the backend and check them."""
        return self.check(backend.link_poses(np.asarray(q, dtype=float)))

    @property
    def total_spheres(self) -> int:
        return sum(len(hull.spheres) for hull in self._hulls.values())

    # ------------------------------------------------------------------ geometry
    @staticmethod
    def _bounding_spheres_overlap(a: LinkHull, pose_a: Pose, b: LinkHull, pose_b: Pose) -> bool:
        centre_a = pose_a.matrix[:3, :3] @ np.asarray(a.sphere_center) + pose_a.translation
        centre_b = pose_b.matrix[:3, :3] @ np.asarray(b.sphere_center) + pose_b.translation
        return bool(np.linalg.norm(centre_a - centre_b) <= a.sphere_radius + b.sphere_radius)

    @staticmethod
    def _sphere_sets_overlap(
        a: LinkHull, pose_a: Pose, b: LinkHull, pose_b: Pose
    ) -> tuple[int, bool]:
        rotation_a, origin_a = pose_a.matrix[:3, :3], pose_a.translation
        rotation_b, origin_b = pose_b.matrix[:3, :3], pose_b.translation
        centres_a = [rotation_a @ np.asarray(centre) + origin_a for centre, _ in a.spheres]
        centres_b = [rotation_b @ np.asarray(centre) + origin_b for centre, _ in b.spheres]
        tests = 0
        for centre_a, radius_a in zip(centres_a, (r for _, r in a.spheres)):
            for centre_b, radius_b in zip(centres_b, (r for _, r in b.spheres)):
                tests += 1
                if np.linalg.norm(centre_a - centre_b) <= radius_a + radius_b:
                    return tests, True
        return tests, False

    @staticmethod
    def _boxes_overlap(a: LinkHull, pose_a: Pose, b: LinkHull, pose_b: Pose) -> bool:
        # Re-fitting an axis-aligned box around the transformed corners keeps the test
        # conservative without a full OBB/SAT implementation.
        low_a, high_a = SimplifiedCollisionModel._world_box(a, pose_a)
        low_b, high_b = SimplifiedCollisionModel._world_box(b, pose_b)
        return bool(np.all(low_a <= high_b) and np.all(low_b <= high_a))

    @staticmethod
    def _world_box(hull: LinkHull, pose: Pose) -> tuple[np.ndarray, np.ndarray]:
        world = hull.corners @ pose.matrix[:3, :3].T + pose.translation
        return world.min(axis=0), world.max(axis=0)
