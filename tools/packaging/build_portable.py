"""Empaquetado portátil para Windows (PyInstaller `--onedir` + ZIP opcional).

Uso desde la raíz del repositorio::

    & prototypes/dependency_check/.venv/Scripts/python.exe tools/packaging/build_portable.py

Genera la carpeta autocontenida `dist/ReddoBOTICS Studio/` con `ReddoBOTICS Studio.exe`, todas
las dependencias empaquetadas (PySide6, VTK, PyVista, NumPy, SciPy, Ruckig, pySerial) y las
carpetas portables (`assets/`, `Calibraciones/`, `Proyectos Guardados/`).
"""

from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PACKAGING_DIR = Path(__file__).resolve().parent
APP_NAME = "ReddoBOTICS Studio"
LAUNCHER = PACKAGING_DIR / "launcher.py"
LOGO_PNG = ROOT / "Logo" / "ReddoBOTICS_Logo_UP.PNG"
ICON_ICO = ROOT / "build" / "reddobotics_studio.ico"


def _build_icon(target: Path) -> Path | None:
    """Convierte `Logo/ReddoBOTICS_Logo_UP.PNG` a `.ico` dentro de `build/` sin tocar `Logo/`."""
    if not LOGO_PNG.is_file():
        return None
    from PIL import Image

    target.parent.mkdir(parents=True, exist_ok=True)
    with Image.open(LOGO_PNG) as img:
        rgba = img.convert("RGBA")
        # Encuadra en lienzo cuadrado transparente para que el icono de Windows no se deforme.
        side = max(rgba.size)
        square = Image.new("RGBA", (side, side), (0, 0, 0, 0))
        offset = ((side - rgba.width) // 2, (side - rgba.height) // 2)
        square.paste(rgba, offset)
        square.save(
            target,
            format="ICO",
            sizes=[(256, 256), (128, 128), (64, 64), (48, 48), (32, 32), (16, 16)],
        )
    return target


def _prepare_portable_folders(dist_app_dir: Path) -> None:
    """Crea/copia las carpetas portables junto al `.exe` sin copiar secretos ni archivos temporales."""
    # Modelos por defecto visibles y editables junto al ejecutable (además de estar en _internal).
    models_src = ROOT / "assets" / "robot_models"
    models_dst = dist_app_dir / "assets" / "robot_models"
    if models_src.is_dir():
        if models_dst.exists():
            shutil.rmtree(models_dst)
        shutil.copytree(models_src, models_dst)

    # Carpetas vacías listas para el usuario portátil.
    cal_dir = dist_app_dir / "Calibraciones"
    cal_dir.mkdir(parents=True, exist_ok=True)
    cal_readme = ROOT / "Calibraciones" / "README.md"
    if cal_readme.is_file():
        shutil.copy2(cal_readme, cal_dir / "README.md")

    (dist_app_dir / "Proyectos Guardados" / "Bloques").mkdir(parents=True, exist_ok=True)
    (dist_app_dir / "Proyectos Guardados" / "Python").mkdir(parents=True, exist_ok=True)


def build(*, create_zip: bool = True) -> Path:
    icon_path = _build_icon(ICON_ICO)
    work_dir = ROOT / "build" / "pyinstaller"
    spec_dir = ROOT / "build"
    dist_dir = ROOT / "dist"

    cmd: list[str] = [
        sys.executable,
        "-m",
        "PyInstaller",
        "--noconfirm",
        "--clean",
        "--onedir",
        "--windowed",
        "--name",
        APP_NAME,
        "--paths",
        str(ROOT / "packages"),
        "--workpath",
        str(work_dir),
        "--specpath",
        str(spec_dir),
        "--distpath",
        str(dist_dir),
        "--add-data",
        f"{ROOT / 'assets' / 'icons'};assets/icons",
        "--add-data",
        f"{ROOT / 'assets' / 'robot_models'};assets/robot_models",
    ]
    if icon_path is not None and icon_path.is_file():
        cmd.extend(["--icon", str(icon_path)])

    hidden_imports = [
        "reddobotics",
        "reddobotics.calls",
        "reddobotics_core",
        "reddobotics_protocol",
        "reddobotics_transport",
        "reddobotics_sandbox",
        "reddobotics_sandbox.runner",
        "reddobotics_gui",
        "statistics",
        "fractions",
        "ruckig",
        "serial",
        "serial.tools",
        "serial.tools.list_ports",
        "serial.tools.list_ports_windows",
        "PySide6.QtSvg",
        "PySide6.QtOpenGL",
        "PySide6.QtOpenGLWidgets",
        "pyvistaqt",
        "vtkmodules.all",
        "vtkmodules.qt.QVTKRenderWindowInteractor",
        "scipy.spatial",
        "scipy.spatial.transform",
    ]
    for mod in hidden_imports:
        cmd.extend(["--hidden-import", mod])

    collect_submodules = [
        "reddobotics",
        "reddobotics_core",
        "reddobotics_protocol",
        "reddobotics_transport",
        "reddobotics_sandbox",
        "reddobotics_gui",
        "pyvista",
        "pyvistaqt",
        "vtkmodules",
    ]
    for pkg in collect_submodules:
        cmd.extend(["--collect-submodules", pkg])

    excludes = [
        "reddobotics_fake_firmware",
        "pinocchio",
        "PySide6.QtWebEngine",
        "PySide6.QtWebEngineCore",
        "PySide6.QtWebEngineWidgets",
        "PySide6.QtPdf",
        "PySide6.QtPdfWidgets",
        "PySide6.QtMultimedia",
        "PySide6.QtMultimediaWidgets",
        "PySide6.Qt3DCore",
        "PySide6.Qt3DRender",
        "PySide6.QtQuick",
        "PySide6.QtQml",
        "tkinter",
    ]
    for exc in excludes:
        cmd.extend(["--exclude-module", exc])

    cmd.append(str(LAUNCHER))
    print("Ejecutando PyInstaller...")
    subprocess.run(cmd, cwd=str(ROOT), check=True)

    app_dir = dist_dir / APP_NAME
    _prepare_portable_folders(app_dir)

    if create_zip:
        zip_base = dist_dir / "ReddoBOTICS-Studio-Windows-Portable"
        zip_file = shutil.make_archive(str(zip_base), "zip", root_dir=str(dist_dir), base_dir=APP_NAME)
        print(f"Archivo portable ZIP creado en: {zip_file}")
    print(f"Carpeta portable lista en: {app_dir}")
    return app_dir


def main() -> int:
    parser = argparse.ArgumentParser(description="Construye el ejecutable portátil de Windows.")
    parser.add_argument("--no-zip", action="store_true", help="No generar el archivo .zip")
    args = parser.parse_args()
    build(create_zip=not args.no_zip)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
