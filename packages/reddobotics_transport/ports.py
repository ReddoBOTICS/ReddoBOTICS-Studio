"""Enumeración de puertos serie (único punto del proyecto que toca `pyserial`).

La pantalla de conexión necesita «Refrescar puertos» (`GUI-14`), pero **no** debe conocer `pyserial`
ni abrir puertos: la GUI es cliente del transporte. Por eso la enumeración vive aquí, con una
función pequeña y sin estado, fácil de sustituir en las pruebas.

Nunca se asume un puerto concreto (`COM3`): se enumeran los que existan y se dice cuál es cuál.
"""

from __future__ import annotations

from dataclasses import dataclass

__all__ = ["SerialPortInfo", "list_serial_ports"]


@dataclass(frozen=True)
class SerialPortInfo:
    """Un puerto serie disponible, con lo que el sistema operativo sabe de él."""

    device: str
    description: str = ""
    hwid: str = ""

    def label(self) -> str:
        """Texto para el selector: puerto + descripción legible."""
        if self.description and self.description != "n/a":
            return f"{self.device} — {self.description}"
        return self.device

    def is_likely_robot(self) -> bool:
        """Pista (no certeza) de que es el FTDI del robot. Nunca sustituye a la elección del usuario."""
        text = f"{self.description} {self.hwid}".lower()
        return any(marker in text for marker in ("ftdi", "cp210", "ch340", "usb serial", "silicon labs"))


def list_serial_ports() -> tuple[SerialPortInfo, ...]:
    """Puertos serie presentes ahora mismo, ordenados por nombre.

    Devuelve una tupla vacía si `pyserial` no está instalado o el sistema no expone puertos: la
    pantalla de conexión debe poder decir "no se detecta ningún puerto" sin caerse.
    """
    try:
        from serial.tools import list_ports
    except Exception:  # noqa: BLE001 - sin pyserial simplemente no hay puertos que enumerar
        return ()
    found = []
    for port in list_ports.comports():
        found.append(
            SerialPortInfo(
                device=port.device,
                description=getattr(port, "description", "") or "",
                hwid=getattr(port, "hwid", "") or "",
            )
        )
    return tuple(sorted(found, key=lambda info: info.device))
