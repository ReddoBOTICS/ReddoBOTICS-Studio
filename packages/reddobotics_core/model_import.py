"""Import a URDF model (plus its meshes) into ``assets/robot_models/`` as a portable package.

Why this exists: the application must **not** depend on ``URDF_Files/`` (temporary test
material, `D-16`). A model is imported once, gets a manifest with hashes and provenance,
and from then on the app loads the imported copy. The source is opened **read-only** and
never modified.

What an import guarantees:

* every referenced resource is copied inside the package and referenced with a **relative**
  path (no ``package://``, no ``file://``, no absolute paths left);
* a ``manifest.json`` records schema, name, provenance, sizes and SHA-256 of every file;
* the imported URDF is validated with the shared core before the import is declared OK;
* re-importing identical content is a no-op ("up to date") unless ``overwrite`` is set.
"""

from __future__ import annotations

import hashlib
import json
import re
import shutil
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from xml.etree import ElementTree as ET

from .types import CoreError
from .urdf_loader import build_model_info, parse_urdf

__all__ = [
    "ModelImportError",
    "ImportReport",
    "ImportedFile",
    "RewrittenReference",
    "ValidationIssue",
    "import_model",
    "validate_model_package",
    "load_manifest",
    "MANIFEST_SCHEMA",
]

MANIFEST_SCHEMA = "reddobotics.model/1"
MANIFEST_NAME = "manifest.json"
URDF_NAME = "model.urdf"

_REFERENCE_RE = re.compile(r"""filename\s*=\s*(?P<quote>["'])(?P<value>[^"']*)(?P=quote)""")
_FORBIDDEN_SCHEMES = ("package://", "file://")
_ABSOLUTE_RE = re.compile(r"^(?:[A-Za-z]:[\\/]|\\\\|/)")


class ModelImportError(CoreError):
    """The model could not be imported (missing file, unresolvable resource, ...)."""


@dataclass(frozen=True)
class ImportedFile:
    path: str
    sha256: str
    bytes: int


@dataclass(frozen=True)
class RewrittenReference:
    original: str
    resolved: str
    portable: str


@dataclass(frozen=True)
class ValidationIssue:
    severity: str  # "error" | "warning"
    message: str


@dataclass
class ImportReport:
    name: str
    destination: str
    source_urdf: str
    source_sha256: str
    urdf_relative: str
    urdf_sha256: str
    dry_run: bool
    up_to_date: bool
    files: list[ImportedFile] = field(default_factory=list)
    rewritten: list[RewrittenReference] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    errors: list[str] = field(default_factory=list)
    dof: int = 0
    joints: list[str] = field(default_factory=list)
    has_tcp_frame: bool = False
    total_bytes: int = 0

    @property
    def ok(self) -> bool:
        return not self.errors

    def to_dict(self) -> dict:
        return {
            "name": self.name,
            "destination": self.destination,
            "source_urdf": self.source_urdf,
            "source_sha256": self.source_sha256,
            "urdf_relative": self.urdf_relative,
            "urdf_sha256": self.urdf_sha256,
            "dry_run": self.dry_run,
            "up_to_date": self.up_to_date,
            "dof": self.dof,
            "joints": self.joints,
            "has_tcp_frame": self.has_tcp_frame,
            "total_bytes": self.total_bytes,
            "files": [{"path": f.path, "sha256": f.sha256, "bytes": f.bytes} for f in self.files],
            "rewritten": [
                {"original": r.original, "resolved": r.resolved, "portable": r.portable}
                for r in self.rewritten
            ],
            "warnings": self.warnings,
            "errors": self.errors,
        }


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(65536), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _find_package_root(urdf_dir: Path, package_name: str) -> Path | None:
    """Walk upwards looking for the ``package.xml`` that declares ``package_name``."""
    for candidate in [urdf_dir, *urdf_dir.parents]:
        package_xml = candidate / "package.xml"
        if not package_xml.exists():
            continue
        try:
            root = ET.parse(package_xml).getroot()
        except ET.ParseError:
            continue
        name_element = root.find("name")
        if name_element is not None and (name_element.text or "").strip() == package_name:
            return candidate
    return None


def _resolve_reference(raw: str, urdf_dir: Path) -> tuple[Path, str | None]:
    """Resolve one ``filename`` value to a local path.

    Returns ``(path, warning)``. Supported forms: ``package://<pkg>/<rest>``, ``file://``,
    relative paths and absolute paths (copied, with a portability warning).
    """
    value = raw.strip()
    if value.startswith("package://"):
        rest = value[len("package://") :]
        package_name, _, relative = rest.partition("/")
        if not relative:
            raise ModelImportError(f"cannot resolve {raw!r}: no path after the package name")
        package_root = _find_package_root(urdf_dir, package_name)
        if package_root is None:
            raise ModelImportError(
                f"cannot resolve {raw!r}: no package.xml declaring {package_name!r} was found "
                f"from {urdf_dir} upwards"
            )
        return package_root / relative, None
    if value.startswith("file://"):
        cleaned = value[len("file://") :]
        if cleaned.startswith("/") and re.match(r"^/[A-Za-z]:", cleaned):
            cleaned = cleaned[1:]  # file:///C:/... -> C:/...
        return Path(cleaned), None
    path = Path(value)
    if path.is_absolute():
        return path, f"absolute path {value!r} copied and rewritten to a relative path"
    return urdf_dir / path, None


def _nearest_package_root(urdf_dir: Path) -> Path:
    """Root used to keep the original layout (meshes/... stays meshes/...)."""
    for candidate in [urdf_dir, *urdf_dir.parents]:
        if (candidate / "package.xml").exists():
            return candidate
    return urdf_dir


def _portable_path(resolved: Path, layout_root: Path) -> Path:
    try:
        return resolved.resolve().relative_to(layout_root.resolve())
    except ValueError:
        return Path("meshes") / resolved.name


def load_manifest(package_dir: str | Path) -> dict:
    path = Path(package_dir) / MANIFEST_NAME
    if not path.exists():
        raise ModelImportError(
            f"{package_dir} has no {MANIFEST_NAME}; it was not imported by this tool"
        )
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError as exc:
        raise ModelImportError(f"{path} is not valid JSON: {exc}") from exc


def validate_model_package(package_dir: str | Path, require_manifest: bool = True) -> list[ValidationIssue]:
    """Check an imported package: parseable URDF, portable references, matching hashes.

    ``require_manifest=False`` is used *during* an import, before the manifest is written:
    it validates the content (URDF + resources) without demanding the file that the
    importer is about to create.
    """
    issues: list[ValidationIssue] = []
    directory = Path(package_dir)
    urdf = directory / URDF_NAME
    if not urdf.exists():
        issues.append(ValidationIssue("error", f"{URDF_NAME} is missing"))
        return issues
    text = urdf.read_text(encoding="utf-8", errors="replace")

    try:
        info = build_model_info(parse_urdf(urdf))
        for warning in info.warnings:
            issues.append(ValidationIssue("warning", warning))
    except CoreError as exc:
        issues.append(ValidationIssue("error", f"URDF does not parse: {exc}"))

    for forbidden in _FORBIDDEN_SCHEMES:
        if forbidden in text:
            issues.append(ValidationIssue("error", f"the URDF still contains {forbidden!r}"))
    for match in _REFERENCE_RE.finditer(text):
        value = match.group("value")
        if "URDF_Files" in value:
            issues.append(
                ValidationIssue(
                    "error",
                    f"the URDF references the temporary URDF_Files/ folder: {value!r}",
                )
            )
            continue
        if _ABSOLUTE_RE.match(value.strip()):
            issues.append(ValidationIssue("error", f"absolute reference left in the URDF: {value!r}"))
            continue
        if not (directory / value).exists():
            issues.append(ValidationIssue("error", f"referenced file is missing: {value!r}"))

    if not require_manifest:
        return issues

    try:
        manifest = load_manifest(directory)
    except ModelImportError as exc:
        issues.append(ValidationIssue("error", str(exc)))
        return issues
    if manifest.get("schema") != MANIFEST_SCHEMA:
        issues.append(
            ValidationIssue("error", f"unexpected manifest schema {manifest.get('schema')!r}")
        )
    for entry in manifest.get("files", []):
        target = directory / entry["path"]
        if not target.exists():
            issues.append(ValidationIssue("error", f"manifest lists a missing file: {entry['path']}"))
        elif _sha256(target) != entry["sha256"]:
            issues.append(ValidationIssue("error", f"hash mismatch for {entry['path']}"))
    if _sha256(urdf) != manifest.get("urdf_sha256"):
        issues.append(ValidationIssue("error", f"hash mismatch for {URDF_NAME}"))
    return issues


def import_model(
    source_urdf: str | Path,
    destination_root: str | Path,
    name: str | None = None,
    overwrite: bool = False,
    dry_run: bool = False,
    copy_meshes: bool = True,
) -> ImportReport:
    """Import ``source_urdf`` into ``destination_root/<name>`` as a portable package.

    The source is only read, never modified. Returns an :class:`ImportReport`; always check
    ``report.ok`` before trusting the result.
    """
    source = Path(source_urdf).resolve()
    if not source.exists():
        raise ModelImportError(f"source URDF not found: {source}")
    if source.suffix.lower() != ".urdf":
        raise ModelImportError(f"source must be a .urdf file, got {source.suffix!r}")

    source_sha = _sha256(source)
    model_name = name or source.stem
    destination = Path(destination_root) / model_name
    manifest_path = destination / MANIFEST_NAME

    report = ImportReport(
        name=model_name,
        destination=str(destination),
        source_urdf=str(source),
        source_sha256=source_sha,
        urdf_relative=URDF_NAME,
        urdf_sha256="",
        dry_run=dry_run,
        up_to_date=False,
    )

    if manifest_path.exists() and not overwrite:
        try:
            existing = json.loads(manifest_path.read_text(encoding="utf-8"))
        except json.JSONDecodeError:
            existing = {}
        if existing.get("source_sha256") == source_sha:
            report.up_to_date = True
            report.urdf_sha256 = str(existing.get("urdf_sha256", ""))
            report.files = [ImportedFile(**entry) for entry in existing.get("files", [])]
            report.total_bytes = int(existing.get("total_bytes", 0))
            report.dof = int(existing.get("dof", 0))
            report.joints = list(existing.get("joints", []))
            report.warnings.append("the imported model is already up to date; nothing was written")
            return report
        raise ModelImportError(
            f"{destination} already exists with different content; re-run with overwrite=True "
            "to replace it"
        )

    urdf_dir = source.parent
    layout_root = _nearest_package_root(urdf_dir)
    text = source.read_text(encoding="utf-8")
    replacements: list[tuple[int, int, str]] = []
    seen: dict[Path, str] = {}

    for match in _REFERENCE_RE.finditer(text):
        raw = match.group("value")
        try:
            resolved, warning = _resolve_reference(raw, urdf_dir)
        except ModelImportError as exc:
            report.errors.append(str(exc))
            continue
        if warning:
            report.warnings.append(warning)
        if not resolved.exists():
            report.errors.append(f"referenced file not found: {raw!r} -> {resolved}")
            continue
        portable = _portable_path(resolved, layout_root).as_posix()
        replacements.append((match.start("value"), match.end("value"), portable))
        resolved_real = resolved.resolve()
        seen[resolved_real] = portable
        # Keep sibling material/color sidecars (e.g. .mtl and pre-baked colored .vtp)
        # alongside referenced .obj meshes so colored models stay self-contained.
        if resolved_real.suffix.lower() == ".obj":
            for sidecar_ext in (".mtl", ".vtp"):
                sidecar = resolved_real.with_suffix(sidecar_ext)
                if sidecar.is_file() and sidecar not in seen:
                    seen[sidecar] = _portable_path(sidecar, layout_root).as_posix()
        report.rewritten.append(
            RewrittenReference(original=raw, resolved=str(resolved), portable=portable)
        )

    if report.errors:
        return report  # nothing is written when a resource cannot be resolved

    rewritten_text = text
    for start, end, portable in sorted(replacements, key=lambda item: item[0], reverse=True):
        rewritten_text = rewritten_text[:start] + portable + rewritten_text[end:]

    try:
        info = build_model_info(parse_urdf(source))
        report.dof = info.dof
        report.joints = [joint.name for joint in info.joints]
        report.has_tcp_frame = info.has_tcp_frame
        report.warnings.extend(info.warnings)
    except CoreError as exc:
        report.errors.append(f"the source URDF does not parse: {exc}")
        return report

    if dry_run:
        report.urdf_sha256 = hashlib.sha256(rewritten_text.encode("utf-8")).hexdigest()
        for resolved, portable in sorted(seen.items(), key=lambda item: item[1]):
            report.files.append(
                ImportedFile(path=portable, sha256=_sha256(resolved), bytes=resolved.stat().st_size)
            )
        report.total_bytes = sum(entry.bytes for entry in report.files)
        return report

    if destination.exists():
        if not overwrite:
            raise ModelImportError(f"{destination} already exists; pass overwrite=True")
        shutil.rmtree(destination)
    destination.mkdir(parents=True, exist_ok=True)

    urdf_target = destination / URDF_NAME
    urdf_target.write_text(rewritten_text, encoding="utf-8")
    report.urdf_sha256 = _sha256(urdf_target)

    if copy_meshes:
        for resolved, portable in sorted(seen.items(), key=lambda item: item[1]):
            target = destination / portable
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(resolved, target)
            report.files.append(
                ImportedFile(path=portable, sha256=_sha256(target), bytes=target.stat().st_size)
            )
        report.total_bytes = sum(entry.bytes for entry in report.files)

    # Validate the content BEFORE writing the manifest: a package that fails here is
    # removed, so a half-imported folder never looks usable.
    issues = validate_model_package(destination, require_manifest=False)
    report.errors.extend(issue.message for issue in issues if issue.severity == "error")
    report.warnings.extend(issue.message for issue in issues if issue.severity == "warning")
    if report.errors:
        shutil.rmtree(destination, ignore_errors=True)
        report.warnings.append("the incomplete import was removed")
        report.warnings = list(dict.fromkeys(report.warnings))
        return report

    report.warnings = list(dict.fromkeys(report.warnings))  # one line per distinct warning

    # Fields that the E0 guide asked for, now emitted by the importer.
    package_names = [
        r.original[len("package://") :].split("/", 1)[0]
        for r in report.rewritten
        if r.original.startswith("package://")
    ]
    joint_limits: dict[str, list[float] | None] = {}
    for joint in info.joints:
        joint_limits[joint.name] = (
            [round(joint.range_deg[0], 6), round(joint.range_deg[1], 6)]
            if joint.range_deg is not None
            else None
        )
    checksums = {entry.path: entry.sha256 for entry in report.files}
    checksums[URDF_NAME] = report.urdf_sha256

    manifest = {
        "schema": MANIFEST_SCHEMA,
        "format_version": "1",
        "name": model_name,
        "display_name": model_name,
        "package_name": package_names[0] if package_names else None,
        "source_urdf": str(source),
        "source_sha256": source_sha,
        "imported_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "urdf": URDF_NAME,
        "urdf_sha256": report.urdf_sha256,
        "units": "metres",
        "dof": report.dof,
        "joints": report.joints,
        "joint_limits": joint_limits,
        "tool_frames": [info.tcp_frame_name] if info.tcp_frame_name else [],
        "has_tcp_frame": report.has_tcp_frame,
        "total_bytes": report.total_bytes,
        "files": [{"path": f.path, "sha256": f.sha256, "bytes": f.bytes} for f in report.files],
        "checksum_sha256": checksums,
        "rewritten_references": [
            {"original": r.original, "portable": r.portable} for r in report.rewritten
        ],
        "provenance": {
            "source_urdf": str(source),
            "source_sha256": source_sha,
            "imported_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
            "tool": "tools/import_robot_model.py",
        },
        "warnings": report.warnings,
    }
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")

    # Full validation now that the manifest exists (hashes included).
    issues = validate_model_package(destination)
    report.errors.extend(issue.message for issue in issues if issue.severity == "error")
    report.warnings.extend(issue.message for issue in issues if issue.severity == "warning")
    if report.errors:
        manifest_path.unlink(missing_ok=True)  # never leave a manifest for a broken package
    report.warnings = list(dict.fromkeys(report.warnings))
    return report
