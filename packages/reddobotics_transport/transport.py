"""Byte transport used by the PC side of the link.

Two implementations:

* ``LoopbackTransport``: an in-process duplex pair so the whole session can be tested
  with no serial port and no hardware.
* ``SerialTransport``: pySerial over the FTDI link at 115200 8N1. pySerial is imported
  lazily so the test suite runs even on a machine without it.
"""

from __future__ import annotations

import os
import time
from collections import deque
from typing import Protocol, runtime_checkable

from .errors import TransportError

__all__ = [
    "LoopbackTransport",
    "SANDBOX_ENV",
    "SerialTransport",
    "Transport",
    "serial_access_locked",
]

#: Variable de entorno que **bloquea el puerto serie** en este proceso. La pone el sandbox educativo
#: (`reddobotics_sandbox`) al arrancar: la garantía de que el sandbox no puede mover el robot no
#: depende de lo que haga el script, sino de que aquí no hay enlace (`EDU-03`).
SANDBOX_ENV = "REDDOBOTICS_SANDBOX"


def serial_access_locked() -> bool:
    """¿Este proceso tiene prohibido abrir puertos serie? Lo decide `SANDBOX_ENV`."""
    return bool(os.environ.get(SANDBOX_ENV))


@runtime_checkable
class Transport(Protocol):
    """Minimal duplex byte pipe."""

    def write(self, data: bytes) -> None:
        ...

    def read(self, max_bytes: int, timeout_s: float) -> bytes:
        ...

    def close(self) -> None:
        ...

    @property
    def is_open(self) -> bool:
        ...


class LoopbackTransport:
    """In-memory duplex transport. One end is given to the PC, the other to the fake.

    ``write`` on one end is immediately readable on the peer, which makes handshake and
    timeout behaviour fully deterministic in tests.
    """

    def __init__(self, peer: "LoopbackTransport | None" = None, closed: bool = False) -> None:
        self._incoming: deque[int] = deque()
        self._peer = peer
        self._open = not closed
        if peer is not None:
            peer._peer = self

    @classmethod
    def pair(cls) -> tuple["LoopbackTransport", "LoopbackTransport"]:
        pc = cls()
        firmware = cls(peer=pc)
        pc._peer = firmware
        return pc, firmware

    def write(self, data: bytes) -> None:
        if not self._open or self._peer is None or not self._peer._open:
            raise TransportError("loopback link is closed")
        self._peer._incoming.extend(data)

    def read(self, max_bytes: int, timeout_s: float) -> bytes:
        if not self._open:
            return b""
        deadline = time.monotonic() + timeout_s
        while not self._incoming and time.monotonic() < deadline:
            time.sleep(0.0005)
        out = bytearray()
        while self._incoming and len(out) < max_bytes:
            out.append(self._incoming.popleft())
        return bytes(out)

    def close(self) -> None:
        self._open = False

    @property
    def is_open(self) -> bool:
        return self._open

    # Test helper: simulate the cable being unplugged in both directions.
    def disconnect(self) -> None:
        self.close()
        if self._peer is not None:
            self._peer.close()

    @property
    def pending_bytes(self) -> int:
        return len(self._incoming)


class SerialTransport:
    """pySerial transport for the real FTDI link (115200 8N1, no flow control)."""

    def __init__(self, port: str, baudrate: int = 115200, write_timeout_s: float = 0.5) -> None:
        if serial_access_locked():
            # El proceso del sandbox educativo no abre puertos: la barrera está aquí, no en el script
            # (`EDU-03`). Así, ni un script que se saliera de la lista blanca podría hablar con el
            # robot, porque el único camino al enlace pasa por este constructor.
            raise TransportError(
                f"el puerto serie está bloqueado en este proceso ({SANDBOX_ENV}, EDU-03): "
                "el sandbox educativo solo construye el programa"
            )
        try:
            import serial  # imported lazily: tests must run without pyserial installed
        except ImportError as exc:  # pragma: no cover - depends on the environment
            raise TransportError(
                "pyserial is required for SerialTransport; install it or use LoopbackTransport"
            ) from exc
        self._serial_module = serial
        self.port = port
        try:
            self._serial = serial.Serial(
                port=port,
                baudrate=baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0,
                write_timeout=write_timeout_s,
            )
        except serial.SerialException as exc:
            raise TransportError(f"could not open {port}: {exc}") from exc

    def write(self, data: bytes) -> None:
        if not self.is_open:
            raise TransportError("serial port is closed")
        try:
            self._serial.write(data)
        except self._serial_module.SerialException as exc:
            raise TransportError(f"write failed on {self.port}: {exc}") from exc

    def read(self, max_bytes: int, timeout_s: float) -> bytes:
        if not self.is_open:
            return b""
        deadline = time.monotonic() + timeout_s
        while True:
            try:
                waiting = self._serial.in_waiting
                if waiting:
                    return self._serial.read(min(waiting, max_bytes))
            except self._serial_module.SerialException as exc:
                raise TransportError(f"read failed on {self.port}: {exc}") from exc
            if time.monotonic() >= deadline:
                return b""
            time.sleep(0.001)

    def close(self) -> None:
        try:
            self._serial.close()
        except Exception:  # noqa: BLE001 - closing must never raise on cleanup
            pass

    @property
    def is_open(self) -> bool:
        return bool(getattr(self._serial, "is_open", False))
