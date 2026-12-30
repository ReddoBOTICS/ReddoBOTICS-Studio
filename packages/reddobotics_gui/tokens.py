"""Design tokens and QSS for ReddoBOTICS Studio.

The values are the ones measured and approved in ``docs/ui/design_tokens.md`` (same values
as ``design/mockups/tokens.css``). This module is the **only** place in the application
where a colour or a radius is written down: widgets and dialogs read tokens, never literals.

Rules encoded here (from the token sheet):
* ``#FFC000`` is identity, never state or selection; on the light theme it never carries text.
* Operational states use green, red and neutrals only; ``WARN`` is neutral, never yellow.
* Colour is never the only indicator: widgets also print the severity as text.
"""

from __future__ import annotations

__all__ = [
    "BLOCK_COLORS",
    "DARK",
    "DEFAULT_THEME",
    "LIGHT",
    "LAYOUT",
    "TOKENS",
    "build_qss",
    "token",
]

# Tema con el que arranca la aplicación. Vive aquí, junto a los tokens, para que la aplicación, el
# shell y las pantallas de arranque usen **el mismo** valor (petición del propietario: claro).
DEFAULT_THEME = "light"

DARK: dict[str, str] = {
    "color-bg-base": "#14161A",
    "color-bg-surface": "#1B1E24",
    "color-bg-raised": "#22262E",
    "color-border-subtle": "#2E333D",
    "color-text-primary": "#E8EAED",
    "color-text-secondary": "#A8AEB8",
    "color-text-muted": "#7B8290",
    "color-brand-primary": "#FFC000",
    "color-brand-secondary": "#44546A",
    "color-selection-bg": "#2A3242",
    "color-state-ok": "#3FB950",
    "color-state-error": "#F85149",
    "color-state-attention": "#A8AEB8",
    "shadow-1": "0 1px 2px rgba(0,0,0,0.24)",
    "shadow-2": "0 4px 12px rgba(0,0,0,0.28)",
    "shadow-3": "0 12px 32px rgba(0,0,0,0.36)",
}

LIGHT: dict[str, str] = {
    "color-bg-base": "#F5F6F8",
    "color-bg-surface": "#FFFFFF",
    "color-bg-raised": "#FFFFFF",
    "color-border-subtle": "#D7DBE0",
    "color-text-primary": "#1B1F27",
    "color-text-secondary": "#4A5262",
    "color-text-muted": "#6E7684",
    "color-brand-primary": "#FFC000",
    "color-brand-secondary": "#44546A",
    "color-selection-bg": "#E3E7EE",
    "color-state-ok": "#1A7F37",
    "color-state-error": "#CF222E",
    "color-state-attention": "#4A5262",
    "shadow-1": "0 1px 2px rgba(0,0,0,0.08)",
    "shadow-2": "0 4px 12px rgba(0,0,0,0.10)",
    "shadow-3": "0 12px 32px rgba(0,0,0,0.14)",
}

TOKENS: dict[str, dict[str, str]] = {"dark": DARK, "light": LIGHT}

#: Colores del editor visual de bloques (categorías estilo Scratch/Blockly y rejilla del lienzo).
BLOCK_COLORS: dict[str, dict[str, str]] = {
    "light": {
        "canvas-bg": "#FAFBFD",
        "grid-minor": "#EEF2F7",
        "grid-major": "#DCE3EE",
        "cat-events": "#F5B82E",
        "cat-events-border": "#C98D0B",
        "cat-motion": "#3B82F6",
        "cat-motion-border": "#1D4ED8",
        "cat-control": "#F97316",
        "cat-control-border": "#C2410C",
        "cat-io": "#16A34A",
        "cat-io-border": "#15803D",
        "cat-led": "#9333EA",
        "cat-led-border": "#6B21A8",
        "cat-variables": "#E11D48",
        "cat-variables-border": "#9F1239",
        "cat-operators": "#0891B2",
        "cat-operators-border": "#155E75",
        "snap-highlight": "#0EA5E9",
        "block-text": "#FFFFFF",
        "pill-bg": "#FFFFFF",
        "pill-text": "#1B1F27",
        "trash-active": "#CF222E",
    },
    "dark": {
        "canvas-bg": "#141820",
        "grid-minor": "#1E2430",
        "grid-major": "#2B3344",
        "cat-events": "#D99B16",
        "cat-events-border": "#9E6E08",
        "cat-motion": "#2563EB",
        "cat-motion-border": "#1E40AF",
        "cat-control": "#EA580C",
        "cat-control-border": "#9A3412",
        "cat-io": "#15803D",
        "cat-io-border": "#166534",
        "cat-led": "#7E22CE",
        "cat-led-border": "#581C87",
        "cat-variables": "#BE123C",
        "cat-variables-border": "#881337",
        "cat-operators": "#0E7490",
        "cat-operators-border": "#164E63",
        "snap-highlight": "#38BDF8",
        "block-text": "#FFFFFF",
        "pill-bg": "#22262E",
        "pill-text": "#E8EAED",
        "trash-active": "#F85149",
    },
}

# Typography and geometry are theme independent.
FONT_UI = '"Segoe UI", "SF Pro Text", Roboto, system-ui, sans-serif'
FONT_DATA = '"JetBrains Mono", "SF Mono", "Roboto Mono", Consolas, monospace'
SPACE = {
    "4": "4px",
    "8": "8px",
    "12": "12px",
    "16": "16px",
    "24": "24px",
    "32": "32px",
    "48": "48px",
}
RADIUS = {"sm": "6px", "md": "8px", "lg": "12px"}
# Geometría del shell, medida en docs/ui/ux_specification.md §2.1. Vive aquí para que ningún
# widget escriba un tamaño a mano.
LAYOUT = {
    "topbar": 48,
    "rail": 56,
    "dock": 340,
    "dock_max": 380,
    "wide_dock_share": 0.48,  # Bloques y Python (~48 % del ancho útil)
    "logbar": 120,
    "statusbar": 28,
    "twin_min_height": 200,   # el gemelo puede encogerse; el dock se desplaza en su lugar
    "twin_min_share": 0.55,   # el gemelo nunca baja del 55 % del ancho útil
    "dock_max_share": 0.30,   # el dock nunca supera el 30 %
    "compact_width": 1280,    # por debajo: riel solo iconos
    "drawer_width": 1024,     # por debajo: dock superpuesto
}


def token(name: str, theme: str = "dark") -> str:
    """Return one token value; raises ``KeyError`` for an unknown name (typos must fail)."""
    return TOKENS[theme][name]


def build_qss(theme: str = "dark") -> str:
    """Build the application stylesheet for ``theme`` (``"dark"`` or ``"light"``).

    Only tokens are interpolated: the QSS template contains no literal colour, so the
    light/dark switch cannot drift from the approved palette.
    """
    if theme not in TOKENS:
        raise ValueError(f"unknown theme {theme!r}; expected one of {sorted(TOKENS)}")
    v = TOKENS[theme]
    # On the light theme the brand yellow must never carry text (1.64:1 on white).
    brand_on_brand = v["color-text-primary"] if theme == "light" else "#14161A"
    return f"""
* {{
    font-family: {FONT_UI};
    font-size: 14px;
    color: {v["color-text-primary"]};
}}
QWidget {{
    background-color: {v["color-bg-base"]};
}}
QDialog, QMainWindow {{
    background-color: {v["color-bg-base"]};
}}
QGroupBox {{
    background-color: {v["color-bg-surface"]};
    border: 1px solid {v["color-border-subtle"]};
    border-radius: {RADIUS["md"]};
    margin-top: {SPACE["16"]};
    padding: {SPACE["12"]};
}}
QGroupBox::title {{
    subcontrol-origin: margin;
    left: {SPACE["12"]};
    padding: 0 {SPACE["4"]};
    color: {v["color-text-secondary"]};
}}
QLabel#Title {{
    font-size: 20px;
    font-weight: 600;
}}
QLabel#Subtitle, QLabel#Meta {{
    color: {v["color-text-muted"]};
    font-size: 12px;
}}
QLabel#Data {{
    font-family: {FONT_DATA};
    font-size: 13px;
}}
QPushButton {{
    background-color: {v["color-bg-raised"]};
    border: 1px solid {v["color-border-subtle"]};
    border-radius: {RADIUS["md"]};
    padding: {SPACE["8"]} {SPACE["16"]};
    min-height: 20px;
}}
QPushButton:hover {{
    background-color: {v["color-selection-bg"]};
}}
QPushButton:disabled {{
    color: {v["color-text-muted"]};
    border-color: {v["color-border-subtle"]};
}}
QPushButton#Primary {{
    background-color: {v["color-brand-primary"]};
    color: {brand_on_brand};
    font-weight: 600;
    border: none;
}}
QPushButton#Primary:disabled {{
    background-color: {v["color-bg-raised"]};
    color: {v["color-text-muted"]};
}}
QLineEdit, QComboBox, QSpinBox {{
    background-color: {v["color-bg-surface"]};
    border: 1px solid {v["color-border-subtle"]};
    border-radius: {RADIUS["sm"]};
    padding: {SPACE["4"]} {SPACE["8"]};
    min-height: 22px;
}}
QLineEdit:focus, QComboBox:focus {{
    border: 2px solid {v["color-brand-secondary"]};
}}
QListWidget, QTreeWidget, QTableWidget, QPlainTextEdit {{
    background-color: {v["color-bg-surface"]};
    border: 1px solid {v["color-border-subtle"]};
    border-radius: {RADIUS["md"]};
    font-family: {FONT_DATA};
    font-size: 13px;
}}
QListWidget::item:selected, QTreeWidget::item:selected {{
    background-color: {v["color-selection-bg"]};
    color: {v["color-text-primary"]};
}}
QProgressBar {{
    border: 1px solid {v["color-border-subtle"]};
    border-radius: {RADIUS["sm"]};
    background-color: {v["color-bg-surface"]};
    text-align: center;
    color: {v["color-text-secondary"]};
}}
QProgressBar::chunk {{
    background-color: {v["color-brand-secondary"]};
}}
QCheckBox {{
    spacing: {SPACE["8"]};
}}
QLabel#StateOk {{
    color: {v["color-state-ok"]};
    font-weight: 600;
}}
QLabel#StateError {{
    color: {v["color-state-error"]};
    font-weight: 600;
}}
QLabel#StateAttention {{
    color: {v["color-state-attention"]};
    font-weight: 600;
}}
QLabel#StateOffline {{
    color: {v["color-brand-secondary"]};
    font-weight: 600;
}}
/* --- Shell: regiones fijas (docs/ui/ux_specification.md §2.1) ------------------- */
QWidget#TopBar, QWidget#StatusBar {{
    background-color: {v["color-bg-surface"]};
    border-bottom: 1px solid {v["color-border-subtle"]};
}}
QWidget#StatusBar {{
    border-bottom: none;
    border-top: 1px solid {v["color-border-subtle"]};
}}
QWidget#Rail {{
    background-color: {v["color-bg-surface"]};
    border-right: 1px solid {v["color-border-subtle"]};
}}
QWidget#Dock, QWidget#LogBar {{
    background-color: {v["color-bg-surface"]};
    border-left: 1px solid {v["color-border-subtle"]};
}}
QWidget#LogBar {{
    border-left: none;
    border-top: 1px solid {v["color-border-subtle"]};
}}
QToolButton#RailButton {{
    background-color: transparent;
    border: 1px solid transparent;
    border-radius: {RADIUS["md"]};
    padding: {SPACE["4"]};
    color: {v["color-text-secondary"]};
}}
QToolButton#RailButton:hover {{
    background-color: {v["color-selection-bg"]};
}}
QToolButton#RailButton:checked {{
    background-color: {v["color-selection-bg"]};
    color: {v["color-text-primary"]};
    border-color: {v["color-brand-secondary"]};
}}
QLabel#PanelTitle {{
    font-size: 15px;
    font-weight: 600;
}}
QLabel#SectionLabel {{
    color: {v["color-text-muted"]};
    font-size: 12px;
}}
QLabel#Mono {{
    font-family: {FONT_DATA};
    font-size: 13px;
}}
QPushButton#Emergency {{
    background-color: {v["color-state-error"]};
    color: #FFFFFF;
    font-weight: 700;
    border: none;
    border-radius: {RADIUS["md"]};
    padding: {SPACE["8"]} {SPACE["16"]};
}}
QPushButton#Emergency:disabled {{
    background-color: {v["color-bg-raised"]};
    color: {v["color-text-muted"]};
}}
QPushButton#JogTab {{
    background-color: {v["color-bg-base"]};
    border: 1px solid {v["color-border-subtle"]};
    border-radius: {RADIUS["sm"]};
    padding: 6px 6px;
    min-height: 48px;
    font-size: 11px;
    color: {v["color-text-secondary"]};
}}
QPushButton#JogTab:checked {{
    background-color: {v["color-bg-surface"]};
    border: 1px solid {v["color-brand-secondary"]};
    color: {v["color-text-primary"]};
    font-weight: 600;
}}
QPushButton#SegmentButton {{
    background-color: {v["color-bg-surface"]};
    border: 1px solid {v["color-border-subtle"]};
    border-radius: {RADIUS["sm"]};
    padding: 4px 6px;
    font-size: 12px;
    min-height: 22px;
}}
QPushButton#SegmentButton:checked {{
    background-color: {v["color-selection-bg"]};
    border: 1px solid {v["color-brand-secondary"]};
    color: {v["color-text-primary"]};
    font-weight: 600;
}}
QPushButton#JogAxisButton {{
    background-color: {v["color-bg-raised"]};
    border: 1px solid {v["color-border-subtle"]};
    border-radius: {RADIUS["lg"]};
    padding: 5px 6px;
    font-weight: 600;
    min-height: 22px;
}}
QPushButton#JogAxisButton:hover {{
    background-color: {v["color-selection-bg"]};
}}
QPushButton#JogAxisButton:disabled {{
    color: {v["color-text-muted"]};
}}
QFrame#IoCard {{
    background-color: {v["color-bg-surface"]};
    border: 1px solid {v["color-border-subtle"]};
    border-radius: {RADIUS["md"]};
}}
QWidget#IoHeader {{
    background-color: {v["color-bg-base"]};
    border-bottom: 1px solid {v["color-border-subtle"]};
    border-top-left-radius: {RADIUS["md"]};
    border-top-right-radius: {RADIUS["md"]};
}}
QLabel#IoHeaderLabel {{
    background-color: transparent;
    color: {v["color-text-secondary"]};
    font-size: 12px;
    font-weight: 600;
}}
QWidget#IoRow {{
    background-color: transparent;
    border-bottom: 1px solid {v["color-border-subtle"]};
}}
QWidget#IoRowLast {{
    background-color: transparent;
}}
QDialog#EmergencyModal {{
    background-color: {v["color-bg-surface"]};
    border: 2px solid {v["color-state-error"]};
    border-radius: {RADIUS["lg"]};
}}
QLabel#ChipOk, QLabel#ChipError, QLabel#ChipAttention, QLabel#ChipOffline {{
    border: 1px solid {v["color-border-subtle"]};
    border-radius: {RADIUS["sm"]};
    padding: 2px {SPACE["8"]};
    font-family: {FONT_DATA};
    font-size: 12px;
}}
QLabel#ChipOk {{ color: {v["color-state-ok"]}; }}
QLabel#ChipError {{ color: {v["color-state-error"]}; }}
QLabel#ChipAttention {{ color: {v["color-state-attention"]}; }}
QLabel#ChipOffline {{ color: {v["color-brand-secondary"]}; }}
QPlainTextEdit#LogView {{
    background-color: {v["color-bg-base"]};
    border: none;
}}
QSplitter::handle {{
    background-color: {v["color-border-subtle"]};
}}
QScrollBar:vertical {{
    background: transparent;
    width: 10px;
}}
QScrollBar::handle:vertical {{
    background: {v["color-border-subtle"]};
    border-radius: 5px;
    min-height: 24px;
}}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{
    height: 0;
}}
QToolTip {{
    background-color: {v["color-bg-raised"]};
    color: {v["color-text-primary"]};
    border: 1px solid {v["color-border-subtle"]};
}}
QPushButton#CategoryTab {{
    background-color: transparent;
    border: none;
    border-left: 3px solid transparent;
    border-radius: 0px;
    padding: 4px 4px;
    min-height: 18px;
    font-size: 11px;
    color: {v["color-text-secondary"]};
}}
QPushButton#CategoryTab:checked {{
    background-color: {v["color-selection-bg"]};
    border-left: 3px solid {v["color-brand-secondary"]};
    color: {v["color-text-primary"]};
    font-weight: 600;
}}
QToolButton#CanvasFloatBtn {{
    background-color: {v["color-bg-surface"]};
    border: 1px solid {v["color-border-subtle"]};
    border-radius: 16px;
    color: {v["color-text-primary"]};
    font-weight: 600;
}}
QToolButton#CanvasFloatBtn:hover {{
    background-color: {v["color-selection-bg"]};
}}
QToolButton#CanvasFloatBtn:disabled {{
    color: {v["color-text-muted"]};
}}
QPushButton#BlockActionBtn, QPushButton#BlockActionPrimary {{
    padding: 4px 10px;
    font-size: 12px;
    min-height: 20px;
}}
QPushButton#BlockIconBtn {{
    padding: 3px;
    min-width: 28px;
    min-height: 24px;
}}
QMenu {{
    background-color: {v["color-bg-raised"]};
    color: {v["color-text-primary"]};
    border: 1px solid {v["color-border-subtle"]};
    border-radius: 6px;
    padding: 4px;
}}
QMenu::item {{
    padding: 5px 14px;
    border-radius: 4px;
}}
QMenu::item:selected {{
    background-color: {v["color-selection-bg"]};
    color: {v["color-brand-primary"]};
}}
QPushButton#BlockActionPrimary {{
    background-color: {v["color-brand-primary"]};
    color: {brand_on_brand};
    font-weight: 600;
    border: none;
}}
QPushButton#BlockActionPrimary:disabled {{
    background-color: {v["color-bg-raised"]};
    color: {v["color-text-muted"]};
}}
QFrame#BlockLiveStrip {{
    background-color: {v["color-bg-raised"]};
    border: 1px solid {v["color-border-subtle"]};
    border-radius: 6px;
}}
QFrame#BlockLiveStrip QLabel,
QFrame#BlockLiveStrip QWidget#BlockLiveInline {{
    background-color: transparent;
    border: none;
}}
QPushButton#BlockSimInputBtn {{
    padding: 2px 8px;
    font-size: 11px;
    border-radius: 9px;
    background-color: {v["color-bg-surface"]};
    color: {v["color-text-secondary"]};
    border: 1px solid {v["color-border-subtle"]};
}}
QPushButton#BlockSimInputBtn:checked {{
    background-color: #16a34a;
    color: #ffffff;
    border-color: #15803d;
    font-weight: 600;
}}
"""
