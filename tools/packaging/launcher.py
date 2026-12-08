"""Punto de entrada para el ejecutable portátil de Windows (PyInstaller)."""

from __future__ import annotations

import multiprocessing
import sys


def _main() -> int:
    multiprocessing.freeze_support()
    from reddobotics_gui.__main__ import main

    return int(main(sys.argv))


if __name__ == "__main__":
    raise SystemExit(_main())
