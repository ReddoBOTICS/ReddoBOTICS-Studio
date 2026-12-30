"""Minimal URDF reader for the HRV2 kinematic chain.

No ROS, no external parser: ``xml.etree`` plus numpy. It reads what the document
declares and **never invents** geometry, limits or frames. If the model has no tool
frame, the model info says so instead of fabricating a TCP (`D-04b`, `MODEL-13`).

Only the kinematic chain is built here. Meshes are the visual layer's business (E4) and
this module never resolves ``package://`` paths.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .types import JointInfo, ModelInfo, UrdfParseError

__all__ = [
    "JointRecord",
    "ParsedUrdf",
    "VisualRecord",
    "parse_urdf",
    "parse_visuals",
    "parse_collisions",
    "rpy_to_matrix",
    "matrix_to_rpy",
    "build_model_info",
]

MOVABLE_TYPES = ("revolute", "continuous", "prismatic")


@dataclass(frozen=True)
class JointRecord:
    """One ``<joint>`` as declared in the URDF."""

    name: str
    joint_type: str
    parent: str
    child: str
    origin_xyz: tuple[float, float, float]
    origin_rpy: tuple[float, float, float]
    axis: tuple[float, float, float]
    lower: float | None
    upper: float | None

    @property
    def is_movable(self) -> bool:
        return self.joint_type in MOVABLE_TYPES

    @property
    def is_fixed(self) -> bool:
        return self.joint_type == "fixed"


@dataclass(frozen=True)
class ParsedUrdf:
    """Result of reading a URDF: name, tree and the serial chain of the arm."""

    name: str
    source: str
    base_link: str
    leaf_link: str
    chain: tuple[JointRecord, ...]
    links: tuple[str, ...]
    warnings: tuple[str, ...]


def rpy_to_matrix(rpy: tuple[float, float, float]) -> np.ndarray:
    """URDF fixed-axis roll-pitch-yaw: R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    roll, pitch, yaw = (float(v) for v in rpy)
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def matrix_to_rpy(rotation: np.ndarray) -> tuple[float, float, float]:
    """Inversa de :func:`rpy_to_matrix`: devuelve ``(roll, pitch, yaw)`` en radianes."""
    mat = np.asarray(rotation, dtype=float)
    sy = -float(mat[2, 0])
    cy = float(np.hypot(mat[0, 0], mat[1, 0]))
    if cy > 1e-9:
        roll = float(np.arctan2(mat[2, 1], mat[2, 2]))
        pitch = float(np.arctan2(sy, cy))
        yaw = float(np.arctan2(mat[1, 0], mat[0, 0]))
    else:
        roll = 0.0
        pitch = float(np.arctan2(sy, cy))
        yaw = float(np.arctan2(-mat[0, 1], mat[1, 1]))
    return (roll, pitch, yaw)


def _numbers(text: str | None, count: int, field: str, joint: str) -> tuple[float, ...]:
    if text is None:
        return tuple(0.0 for _ in range(count))
    parts = text.replace(",", " ").split()
    if len(parts) != count:
        raise UrdfParseError(f"joint {joint!r}: {field} needs {count} numbers, got {len(parts)}")
    try:
        return tuple(float(p) for p in parts)
    except ValueError as exc:
        raise UrdfParseError(f"joint {joint!r}: {field} has a non-numeric value: {text!r}") from exc


def _parse_joint(element: ET.Element, index: int) -> JointRecord:
    name = element.get("name") or f"unnamed_{index}"
    joint_type = (element.get("type") or "").strip()
    if not joint_type:
        raise UrdfParseError(f"joint {name!r} has no type")
    if joint_type not in MOVABLE_TYPES + ("fixed", "floating", "planar"):
        raise UrdfParseError(f"joint {name!r} has unsupported type {joint_type!r}")
    parent = element.find("parent")
    child = element.find("child")
    if parent is None or child is None:
        raise UrdfParseError(f"joint {name!r} is missing <parent> or <child>")
    parent_link = parent.get("link")
    child_link = child.get("link")
    if not parent_link or not child_link:
        raise UrdfParseError(f"joint {name!r}: <parent>/<child> without link attribute")

    origin = element.find("origin")
    xyz = _numbers(origin.get("xyz") if origin is not None else None, 3, "origin xyz", name)
    rpy = _numbers(origin.get("rpy") if origin is not None else None, 3, "origin rpy", name)

    axis_element = element.find("axis")
    if axis_element is not None:
        axis = _numbers(axis_element.get("xyz"), 3, "axis xyz", name)
        norm = float(np.linalg.norm(axis))
        if norm < 1e-12:
            raise UrdfParseError(f"joint {name!r}: axis is a zero vector")
        axis = tuple(v / norm for v in axis)
    else:
        axis = (1.0, 0.0, 0.0)  # URDF default axis

    limit = element.find("limit")
    lower = upper = None
    if joint_type in ("revolute", "prismatic"):
        if limit is None:
            raise UrdfParseError(f"joint {name!r} of type {joint_type} has no <limit>")
        try:
            lower = float(limit.get("lower", "nan"))
            upper = float(limit.get("upper", "nan"))
        except ValueError as exc:
            raise UrdfParseError(f"joint {name!r}: limit is not numeric") from exc
        if not np.isfinite(lower) or not np.isfinite(upper):
            raise UrdfParseError(f"joint {name!r}: limit must be finite for type {joint_type}")
        if lower >= upper:
            raise UrdfParseError(f"joint {name!r}: lower limit >= upper limit")
    return JointRecord(
        name=name,
        joint_type=joint_type,
        parent=parent_link,
        child=child_link,
        origin_xyz=xyz,  # type: ignore[arg-type]
        origin_rpy=rpy,  # type: ignore[arg-type]
        axis=axis,  # type: ignore[arg-type]
        lower=lower,
        upper=upper,
    )


def _movable_in_subtree(
    link: str, children: dict[str, list[JointRecord]], seen: frozenset[str]
) -> int:
    """Count movable joints below ``link`` (used to pick the arm branch)."""
    total = 0
    for joint in children.get(link, []):
        if joint.child in seen:
            continue
        if joint.is_movable:
            total += 1
        total += _movable_in_subtree(joint.child, children, seen | {joint.child})
    return total


def parse_urdf(path: str | Path) -> ParsedUrdf:
    """Read a URDF and return its serial chain.

    Raises :class:`UrdfParseError` for a malformed file, an inconsistent tree, a cycle or
    an unsupported joint type. Warnings (ignored branches, collapsed fixed joints, no
    tool frame) are reported in the result instead of being hidden.
    """
    source = str(path)
    file_path = Path(path)
    if not file_path.exists():
        raise UrdfParseError(f"URDF not found: {source}")
    try:
        tree = ET.parse(file_path)
    except ET.ParseError as exc:
        raise UrdfParseError(f"{source} is not well-formed XML: {exc}") from exc
    root = tree.getroot()
    if root.tag != "robot":
        raise UrdfParseError(f"{source}: root element is <{root.tag}>, expected <robot>")

    links = [element.get("name") for element in root.findall("link")]
    if not links or any(name is None for name in links):
        raise UrdfParseError(f"{source}: every <link> needs a name")
    links = [name for name in links if name is not None]

    joint_elements = root.findall("joint")
    if not joint_elements:
        raise UrdfParseError(f"{source}: the model has no joints")
    joints = [_parse_joint(element, index) for index, element in enumerate(joint_elements)]

    children: dict[str, list[JointRecord]] = {}
    child_links = set()
    for joint in joints:
        children.setdefault(joint.parent, []).append(joint)
        child_links.add(joint.child)

    roots = [name for name in links if name not in child_links]
    if not roots:
        raise UrdfParseError(f"{source}: no root link (the tree has a cycle)")
    if len(roots) > 1:
        raise UrdfParseError(f"{source}: multiple root links {roots}; the model is not a single tree")
    base_link = roots[0]

    warnings: list[str] = []
    chain: list[JointRecord] = []
    current = base_link
    visited = {base_link}
    for _ in range(64):
        candidates = [joint for joint in children.get(current, []) if joint.child not in visited]
        if not candidates:
            break
        if len(candidates) > 1:
            best = max(candidates, key=lambda j: _movable_in_subtree(j.child, children, frozenset({j.child})))
            ignored = [j.name for j in candidates if j is not best]
            warnings.append(
                f"branch at {current!r}: following {best.name!r}, ignoring {ignored}"
            )
            chosen = best
        else:
            chosen = candidates[0]
        visited.add(chosen.child)
        chain.append(chosen)
        current = chosen.child
    else:
        raise UrdfParseError(f"{source}: chain longer than 64 joints; the tree looks malformed")

    if not any(joint.is_movable for joint in chain):
        raise UrdfParseError(f"{source}: the chain has no movable joint")
    fixed = [joint.name for joint in chain if joint.is_fixed]
    if fixed:
        warnings.append(f"fixed joints collapsed into the base transform: {fixed}")
    continuous = [joint.name for joint in chain if joint.joint_type == "continuous"]
    if continuous:
        warnings.append(f"continuous joints without limits: {continuous}")

    return ParsedUrdf(
        name=root.get("name") or file_path.stem,
        source=source,
        base_link=base_link,
        leaf_link=current,
        chain=tuple(chain),
        links=tuple(links),
        warnings=tuple(warnings),
    )


@dataclass(frozen=True)
class VisualRecord:
    """One ``<visual>`` mesh of a link, with the transform relative to that link."""

    link: str
    mesh_path: str          # as declared in the URDF (portable relative path or resolved)
    origin_xyz: tuple[float, float, float]
    origin_rpy: tuple[float, float, float]
    scale: tuple[float, float, float]
    color: tuple[float, float, float] | None


def _parse_link_meshes(
    path: str | Path,
    tag: str,
) -> tuple[tuple[VisualRecord, ...], tuple[str, ...], tuple[str, ...]]:
    """Read ``<visual>`` or ``<collision>`` meshes of a URDF."""
    file_path = Path(path)
    if not file_path.exists():
        raise UrdfParseError(f"URDF not found: {file_path}")
    try:
        root = ET.parse(file_path).getroot()
    except ET.ParseError as exc:
        raise UrdfParseError(f"{file_path} is not well-formed XML: {exc}") from exc
    if root.tag != "robot":
        raise UrdfParseError(f"{file_path}: root element is <{root.tag}>, expected <robot>")

    base_dir = file_path.parent
    records: list[VisualRecord] = []
    warnings: list[str] = []
    errors: list[str] = []
    for link_element in root.findall("link"):
        link_name = link_element.get("name") or "unnamed"
        for element in link_element.findall(tag):
            origin = element.find("origin")
            xyz = _numbers(
                origin.get("xyz") if origin is not None else None, 3, f"{tag} origin xyz", link_name
            )
            rpy = _numbers(
                origin.get("rpy") if origin is not None else None, 3, f"{tag} origin rpy", link_name
            )
            color: tuple[float, float, float] | None = None
            if tag == "visual":
                material = element.find("material")
                if material is not None:
                    color_element = material.find("color")
                    if color_element is not None and color_element.get("rgba"):
                        rgba = _numbers(color_element.get("rgba"), 4, "material rgba", link_name)
                        color = (rgba[0], rgba[1], rgba[2])

            geometry = element.find("geometry")
            if geometry is None:
                warnings.append(f"link {link_name!r}: <{tag}> without <geometry>")
                continue
            mesh_element = geometry.find("mesh")
            if mesh_element is None:
                kinds = [child.tag for child in geometry]
                warnings.append(
                    f"link {link_name!r}: non-mesh geometry {kinds or ['(empty)']} is not rendered"
                )
                continue
            declared = (mesh_element.get("filename") or "").strip()
            if not declared:
                errors.append(f"link {link_name!r}: <mesh> without filename")
                continue
            if declared.startswith(("package://", "file://")):
                errors.append(
                    f"link {link_name!r}: mesh reference {declared!r} is not portable; "
                    "import the model first so paths become relative"
                )
                continue
            mesh_path = Path(declared)
            if mesh_path.is_absolute():
                errors.append(f"link {link_name!r}: absolute mesh path {declared!r} is not portable")
                continue
            resolved = base_dir / mesh_path
            if not resolved.exists():
                errors.append(f"link {link_name!r}: mesh not found: {resolved}")
                continue
            # URDF default for <mesh scale> is 1 (identity), NOT 0. `_numbers` cannot be used
            # directly: it returns zeros for a missing attribute, which is right for an
            # origin but would collapse every mesh to a single point here (defect found by
            # the collision-geometry module in E4 and fixed here).
            scale_attribute = mesh_element.get("scale")
            scale = (
                (1.0, 1.0, 1.0)
                if scale_attribute is None
                else _numbers(scale_attribute, 3, "mesh scale", link_name)
            )
            records.append(
                VisualRecord(
                    link=link_name,
                    mesh_path=str(mesh_path).replace("\\", "/"),
                    origin_xyz=xyz,  # type: ignore[arg-type]
                    origin_rpy=rpy,  # type: ignore[arg-type]
                    scale=scale,  # type: ignore[arg-type]
                    color=color,
                )
            )
    return tuple(records), tuple(warnings), tuple(errors)


def parse_visuals(
    path: str | Path,
) -> tuple[tuple[VisualRecord, ...], tuple[str, ...], tuple[str, ...]]:
    """Read the visual meshes of a URDF.

    Returns ``(visuals, warnings, errors)``. Meshes declared with a relative path are
    resolved against the URDF directory (the imported packages guarantee that layout).
    Non-mesh geometry (box/cylinder/sphere) is reported as a warning instead of being
    silently ignored, because the twin would otherwise show an incomplete robot.
    """
    return _parse_link_meshes(path, "visual")


def parse_collisions(
    path: str | Path,
) -> tuple[tuple[VisualRecord, ...], tuple[str, ...], tuple[str, ...]]:
    """Read the ``<collision>`` meshes of a URDF with the same portability rules as visuals."""
    return _parse_link_meshes(path, "collision")


def build_model_info(parsed: ParsedUrdf) -> ModelInfo:
    joints: list[JointInfo] = []
    index = 0
    for joint in parsed.chain:
        if not joint.is_movable:
            continue
        joints.append(
            JointInfo(
                name=joint.name,
                index=index,
                joint_type=joint.joint_type,
                axis=joint.axis,
                lower=joint.lower,
                upper=joint.upper,
                has_limits=joint.lower is not None and joint.upper is not None,
            )
        )
        index += 1

    tcp_candidates = [name for name in parsed.links if name == "tool0" or name.startswith("tcp")]
    warnings = list(parsed.warnings)
    if not tcp_candidates:
        warnings.append(
            "no tool frame declared (expected 'tool0' or 'tcp*'); MoveL needs a configured "
            "tool profile and must not invent a TCP"
        )
    return ModelInfo(
        name=parsed.name,
        source=parsed.source,
        dof=len(joints),
        joints=tuple(joints),
        frames=parsed.links,
        base_link=parsed.base_link,
        leaf_link=parsed.leaf_link,
        has_tcp_frame=bool(tcp_candidates),
        tcp_frame_name=tcp_candidates[0] if tcp_candidates else None,
        warnings=tuple(warnings),
    )
