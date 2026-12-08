"""``python -m reddobotics_sandbox``: lee la petición por *stdin* y escribe el resultado por *stdout*."""

from __future__ import annotations

from .runner import main

if __name__ == "__main__":
    raise SystemExit(main())
