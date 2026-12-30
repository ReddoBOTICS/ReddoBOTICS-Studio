"""Empaquetado portátil multiplataforma (Windows, Linux y macOS) con PyInstaller.

Uso desde la raíz del repositorio::

    python tools/packaging/build_portable.py

Genera el paquete autocontenido dentro de `dist/` con todas las dependencias
(PySide6, VTK, PyVista, NumPy, SciPy, Ruckig, pySerial) y las carpetas portables
(`assets/robot_models/`, `Calibraciones/`, `Proyectos Guardados/`).
"""

from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PACKAGING_DIR = Path(__file__).resolve().parent
APP_NAME = "ReddoBOTICS Studio"
BUNDLE_ID = "com.reddobotics.studio"
LAUNCHER = PACKAGING_DIR / "launcher.py"
LOGO_PNG = ROOT / "Logo" / "ReddoBOTICS_Logo_UP.PNG"


def _build_icon(target_dir: Path) -> Path | None:
    """Convierte `Logo/ReddoBOTICS_Logo_UP.PNG` al formato nativo (.ico en Windows, .icns en macOS)."""
    if not LOGO_PNG.is_file():
        return None
    if sys.platform.startswith("win"):
        target = target_dir / "reddobotics_studio.ico"
        fmt = "ICO"
        sizes = [(256, 256), (128, 128), (64, 64), (48, 48), (32, 32), (16, 16)]
    elif sys.platform == "darwin":
        target = target_dir / "reddobotics_studio.icns"
        fmt = "ICNS"
        sizes = [(512, 512), (256, 256), (128, 128), (64, 64), (32, 32), (16, 16)]
    else:
        return None

    from PIL import Image

    target.parent.mkdir(parents=True, exist_ok=True)
    with Image.open(LOGO_PNG) as img:
        rgba = img.convert("RGBA")
        side = max(rgba.size)
        square = Image.new("RGBA", (side, side), (0, 0, 0, 0))
        offset = ((side - rgba.width) // 2, (side - rgba.height) // 2)
        square.paste(rgba, offset)
        square.save(target, format=fmt, sizes=sizes)
    return target


def _prepare_portable_folders(target_dir: Path) -> None:
    """Crea/copia las carpetas portables junto al ejecutable sin copiar datos privados."""
    models_src = ROOT / "assets" / "robot_models"
    models_dst = target_dir / "assets" / "robot_models"
    if models_src.is_dir():
        if models_dst.exists():
            shutil.rmtree(models_dst)
        shutil.copytree(models_src, models_dst)

    cal_dir = target_dir / "Calibraciones"
    cal_dir.mkdir(parents=True, exist_ok=True)
    cal_readme = ROOT / "Calibraciones" / "README.md"
    if cal_readme.is_file():
        shutil.copy2(cal_readme, cal_dir / "README.md")

    (target_dir / "Proyectos Guardados" / "Bloques").mkdir(parents=True, exist_ok=True)
    (target_dir / "Proyectos Guardados" / "Python").mkdir(parents=True, exist_ok=True)


def _platform_serial_imports() -> list[str]:
    if sys.platform.startswith("win"):
        return ["serial.tools.list_ports_windows"]
    if sys.platform == "darwin":
        return ["serial.tools.list_ports_posix", "serial.tools.list_ports_osx"]
    return ["serial.tools.list_ports_posix", "serial.tools.list_ports_linux"]


def _package_archive(dist_dir: Path) -> Path:
    if sys.platform.startswith("win"):
        zip_base = dist_dir / "ReddoBOTICS-Studio-Windows-Portable"
        return Path(
            shutil.make_archive(str(zip_base), "zip", root_dir=str(dist_dir), base_dir=APP_NAME)
        )
    if sys.platform == "darwin":
        bundle_folder = dist_dir / "ReddoBOTICS-Studio-macOS"
        if bundle_folder.exists():
            shutil.rmtree(bundle_folder)
        bundle_folder.mkdir(parents=True, exist_ok=True)
        app_bundle = dist_dir / f"{APP_NAME}.app"
        target_app = bundle_folder / f"{APP_NAME}.app"
        if app_bundle.is_dir():
            # `ditto` conserva symlinks y permisos de ejecución dentro del `.app`.
            subprocess.run(["ditto", str(app_bundle), str(target_app)], check=True)
        _prepare_portable_folders(bundle_folder)
        archive_path = dist_dir / "ReddoBOTICS-Studio-macOS-Portable.zip"
        if archive_path.exists():
            archive_path.unlink()
        subprocess.run(
            ["ditto", "-c", "-k", "--sequesterRsrc", "--keepParent", str(bundle_folder), str(archive_path)],
            check=True,
        )
        return archive_path
    tar_base = dist_dir / "ReddoBOTICS-Studio-Linux-Portable"
    return Path(
        shutil.make_archive(str(tar_base), "gztar", root_dir=str(dist_dir), base_dir=APP_NAME)
    )


def build(*, create_archive: bool = True) -> Path:
    work_dir = ROOT / "build" / "pyinstaller"
    spec_dir = ROOT / "build"
    dist_dir = ROOT / "dist"
    icon_path = _build_icon(spec_dir)
    sep = os.pathsep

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
        f"{ROOT / 'assets' / 'icons'}{sep}assets/icons",
        "--add-data",
        f"{ROOT / 'assets' / 'robot_models'}{sep}assets/robot_models",
    ]
    if (ROOT / "Logo").is_dir():
        cmd.extend(["--add-data", f"{ROOT / 'Logo'}{sep}Logo"])
    if sys.platform == "darwin":
        cmd.extend(["--osx-bundle-identifier", BUNDLE_ID])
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
        *_platform_serial_imports(),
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
    if app_dir.is_dir():
        _prepare_portable_folders(app_dir)

    if create_archive:
        archive = _package_archive(dist_dir)
        print(f"Paquete portable creado en: {archive}")
    print(f"Carpeta generada en: {app_dir}")
    return app_dir


def main() -> int:
    parser = argparse.ArgumentParser(description="Construye el ejecutable portátil multiplataforma.")
    parser.add_argument("--no-zip", action="store_true", help="No generar archivo comprimido (.zip/.tar.gz)")
    args = parser.parse_args()
    build(create_archive=not args.no_zip)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
