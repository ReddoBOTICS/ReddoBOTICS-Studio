"""Iconos SVG con contrato verificado (`GUI-08`, `01-project-principles.md` §7).

El contrato está en `docs/ui/icon_inventory.md`: `viewBox="0 0 24 24"`, trazo fino de 1,5 px,
`currentColor` (el color lo pone el tema, nunca el archivo), sin fondos ni degradados, y nombres por
**significado** (`ic_emergency_stop_filled.svg`, no `ic_octagon.svg`).

Consecuencias de implementarlo así:

* un icono nuevo que respete el contrato se usa **sin tocar código** (basta copiarlo en
  `assets/icons/`);
* un archivo que incumpla el contrato **no** se carga en silencio: se detecta y se reporta;
* si falta un icono, se dibuja un marcador visible en lugar de dejar el botón vacío.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from pathlib import Path

from reddobotics_core import bundle_root, runtime_root

from .tokens import DEFAULT_THEME, token

__all__ = [
    "CONTRACT_STROKE_WIDTH",
    "CONTRACT_VIEWBOX",
    "IconContractError",
    "IconInfo",
    "IconSet",
    "default_icons_root",
    "icon_color_for_theme",
]


def icon_color_for_theme(theme: str = DEFAULT_THEME) -> str:
    """Color de los iconos SVG según el tema: `#FFC000` en oscuro, tinta oscura en claro."""
    if theme == "dark":
        return token("color-brand-primary", "dark")
    return token("color-text-primary", theme)

CONTRACT_VIEWBOX = "0 0 24 24"
CONTRACT_STROKE_WIDTH = "1.5"

_VIEWBOX_RE = re.compile(r'viewBox\s*=\s*"([^"]+)"')
_STROKE_RE = re.compile(r'stroke-width\s*=\s*"([^"]+)"')
_NAME_RE = re.compile(r"^ic_[a-z0-9_]+(_outline|_filled|_off|_alert)?\.svg$")
# Marcas de que el archivo se sale del contrato.
_FORBIDDEN = ("<linearGradient", "<radialGradient", "<image", "<filter")

PLACEHOLDER_SVG = (
    f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="{CONTRACT_VIEWBOX}" fill="none" '
    f'stroke="currentColor" stroke-width="{CONTRACT_STROKE_WIDTH}" stroke-linecap="round" '
    'stroke-linejoin="round"><path d="M12 5v14M5 12h14"/></svg>'
)


class IconContractError(ValueError):
    """El archivo existe pero incumple el contrato de iconos."""


@dataclass(frozen=True)
class IconInfo:
    """Icono disponible: nombre lógico (sin extensión) y archivo real."""

    name: str
    path: Path

    @property
    def variant(self) -> str:
        return self.path.stem.rsplit("_", 1)[-1]


def default_icons_root() -> Path:
    """`assets/icons/` junto al ejecutable si existe, o empaquetado en el bundle."""
    runtime = runtime_root() / "assets" / "icons"
    if runtime.is_dir():
        return runtime
    return bundle_root() / "assets" / "icons"


class IconSet:
    """Carga y valida los SVG del contrato, con caché en memoria."""

    def __init__(self, root: str | Path | None = None) -> None:
        self.root = Path(root) if root is not None else default_icons_root()
        self._cache: dict[str, str] = {}

    # ------------------------------------------------------------------ catálogo
    def files(self) -> tuple[Path, ...]:
        if not self.root.is_dir():
            return ()
        return tuple(sorted(self.root.glob("ic_*.svg")))

    def names(self) -> tuple[str, ...]:
        """Nombres lógicos disponibles (``ic_link``, ``ic_link_alert``…)."""
        return tuple(path.stem for path in self.files())

    def info(self, name: str) -> IconInfo | None:
        """Resuelve un nombre lógico, admitiendo el nombre base si solo hay una variante."""
        direct = self.root / f"{name}.svg"
        if direct.is_file():
            return IconInfo(name=name, path=direct)
        candidates = sorted(self.root.glob(f"{name}_*.svg"))
        if len(candidates) == 1:
            return IconInfo(name=candidates[0].stem, path=candidates[0])
        return None

    # ------------------------------------------------------------------ contrato
    def problems(self, path: str | Path) -> list[str]:
        """Problemas de contrato de un archivo; lista vacía significa "conforme"."""
        path = Path(path)
        found: list[str] = []
        if not _NAME_RE.match(path.name):
            found.append(f"nombre fuera del contrato: {path.name}")
        text = path.read_text(encoding="utf-8")
        viewbox = _VIEWBOX_RE.search(text)
        if viewbox is None or viewbox.group(1) != CONTRACT_VIEWBOX:
            found.append(f"viewBox distinto de {CONTRACT_VIEWBOX!r}")
        stroke = _STROKE_RE.search(text)
        if stroke is None or stroke.group(1) != CONTRACT_STROKE_WIDTH:
            found.append(f"stroke-width distinto de {CONTRACT_STROKE_WIDTH!r}")
        if "currentColor" not in text:
            found.append("no usa currentColor (el color debe ponerlo el tema)")
        for marker in _FORBIDDEN:
            if marker in text:
                found.append(f"contiene {marker}, prohibido por el contrato")
        return found

    def validate_all(self) -> dict[str, list[str]]:
        """Informe de todos los archivos: solo incluye los que tienen problemas."""
        report: dict[str, list[str]] = {}
        for path in self.files():
            problems = self.problems(path)
            if problems:
                report[path.name] = problems
        return report

    # ------------------------------------------------------------------ carga
    def svg(self, name: str) -> str:
        """SVG del icono; lanza ``IconContractError`` si incumple, marcador si no existe."""
        if name in self._cache:
            return self._cache[name]
        info = self.info(name)
        if info is None:
            # Un icono ausente no puede romper la aplicación: se dibuja un marcador visible.
            return PLACEHOLDER_SVG
        problems = self.problems(info.path)
        if problems:
            raise IconContractError(f"{info.path.name}: " + "; ".join(problems))
        text = info.path.read_text(encoding="utf-8").strip()
        self._cache[name] = text
        return text

    def qicon(
        self,
        name: str,
        size: int = 24,
        *,
        color: str | None = None,
        theme: str | None = None,
    ):
        """``QIcon`` desde el SVG del contrato con fondo transparente y color acorde al tema."""
        from PySide6.QtCore import QByteArray, Qt
        from PySide6.QtGui import QIcon, QPainter, QPixmap
        from PySide6.QtSvg import QSvgRenderer

        resolved_color = (
            color
            if color is not None
            else (
                icon_color_for_theme(theme)
                if theme is not None
                else token("color-text-primary", DEFAULT_THEME)
            )
        )
        svg_text = self.svg(name).replace("currentColor", resolved_color)
        renderer = QSvgRenderer(QByteArray(svg_text.encode("utf-8")))
        pixmap = QPixmap(size, size)
        pixmap.fill(Qt.GlobalColor.transparent)
        painter = QPainter(pixmap)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        renderer.render(painter)
        painter.end()
        return QIcon(pixmap)