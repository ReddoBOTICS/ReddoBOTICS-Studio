"""Modelo del *system log* (`GUI-10`, `GUI-11`, `02-robot-safety.md` §7).

Un evento del registro lleva **timestamp, severidad, componente, código, detalle y acción
sugerida**; el color nunca es el único indicador, así que cada evento se puede imprimir como una
línea de texto autocontenida (`LogEvent.line()`), y esa línea es la que usa la interfaz y la que se
exporta a un informe.

Este módulo es Python puro (sin Qt) a propósito: el registro se puede probar y usar sin interfaz.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from datetime import datetime
from typing import Callable, Iterable, Iterator

from .event_codes import SEVERITIES, SEVERITY_LABELS, spec_for

__all__ = ["EventLog", "LogEvent", "SEVERITY_LABELS"]

# Marca textual de severidad: nunca se depende del color (`GUI-11`).
_SEVERITY_PREFIX = {"INFO": "[INFO] ", "WARN": "[AVISO] ", "ERROR": "[ERROR] "}


@dataclass(frozen=True)
class LogEvent:
    """Un evento ya resuelto contra el catálogo."""

    timestamp: datetime
    code: str
    severity: str
    component: str
    detail: str
    action: str

    @property
    def label(self) -> str:
        """Etiqueta textual de la severidad (``INFO``/``AVISO``/``ERROR``)."""
        return SEVERITY_LABELS[self.severity]

    def line(self, with_date: bool = False) -> str:
        """Línea completa: timestamp, severidad, componente, código, detalle y acción."""
        stamp = self.timestamp.strftime("%Y-%m-%d %H:%M:%S" if with_date else "%H:%M:%S")
        return (
            f"{stamp} | {self.label:<5} | {self.component} | {self.code} | "
            f"{self.detail} | Acción: {self.action}"
        )

    def short(self) -> str:
        """Versión de una línea para la barra compacta del pie."""
        return f"{self.timestamp:%H:%M:%S} {_SEVERITY_PREFIX[self.severity]}{self.detail}"


@dataclass
class EventLog:
    """Registro acotado de eventos, con filtros por severidad y por componente.

    ``capacity`` evita que un bucle de errores agote la memoria: el registro es un anillo y los
    eventos más antiguos se descartan, pero se cuenta cuántos se descartaron para no mentir.
    """

    capacity: int = 2000
    clock: Callable[[], datetime] = datetime.now
    _events: deque[LogEvent] = field(default_factory=deque, repr=False)
    dropped: int = 0

    def __post_init__(self) -> None:
        if self.capacity < 1:
            raise ValueError("capacity debe ser >= 1")
        if not self._events:
            self._events = deque(maxlen=self.capacity)

    # ------------------------------------------------------------------ escritura
    def add(
        self,
        code: str,
        *,
        severity: str | None = None,
        detail_fields: dict | None = None,
        timestamp: datetime | None = None,
    ) -> LogEvent:
        """Registra un evento del catálogo. ``severity`` solo se usa si el catálogo la deja abierta."""
        spec = spec_for(code)
        effective = severity or spec.severity
        if effective not in SEVERITIES:
            raise ValueError(f"severidad no válida: {effective!r}")
        event = LogEvent(
            timestamp=timestamp or self.clock(),
            code=spec.code,
            severity=effective,
            component=spec.component,
            detail=spec.render_detail(**(detail_fields or {})),
            action=spec.action,
        )
        if len(self._events) == self.capacity:
            self.dropped += 1
        self._events.append(event)
        return event

    def clear(self) -> None:
        self._events.clear()

    # ------------------------------------------------------------------ lectura
    def __len__(self) -> int:
        return len(self._events)

    def __iter__(self) -> Iterator[LogEvent]:
        return iter(self._events)

    @property
    def events(self) -> tuple[LogEvent, ...]:
        return tuple(self._events)

    def last(self, count: int = 5) -> tuple[LogEvent, ...]:
        """Los últimos ``count`` eventos, del más antiguo al más reciente (barra compacta)."""
        if count <= 0:
            return ()
        return tuple(self._events)[-count:]

    def filtered(
        self,
        severities: Iterable[str] | None = None,
        component: str | None = None,
        text: str = "",
    ) -> tuple[LogEvent, ...]:
        """Eventos que cumplen los filtros del panel de diagnósticos."""
        wanted = set(severities) if severities else None
        needle = text.strip().lower()
        result = []
        for event in self._events:
            if wanted is not None and event.severity not in wanted:
                continue
            if component is not None and event.component != component:
                continue
            if needle and needle not in event.line(with_date=True).lower():
                continue
            result.append(event)
        return tuple(result)

    def counts(self) -> dict[str, int]:
        """Cuántos eventos hay de cada severidad (para la insignia de la barra de estado)."""
        counts = {severity: 0 for severity in SEVERITIES}
        for event in self._events:
            counts[event.severity] += 1
        return counts

    def has_errors(self) -> bool:
        return any(event.severity == "ERROR" for event in self._events)

    def to_text(self, severities: Iterable[str] | None = None) -> str:
        """Informe de texto exportable: una línea por evento, con la severidad escrita."""
        events = self.filtered(severities) if severities else self.events
        header = f"# Registro de eventos ReddoBOTICS Studio ({len(events)} de {len(self)} eventos)"
        return "\n".join([header, *(event.line(with_date=True) for event in events)])
