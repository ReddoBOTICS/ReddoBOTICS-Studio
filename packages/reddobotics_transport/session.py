"""Robot session: handshake, heartbeat, timeouts, retries and typed errors.

This is the single place that talks to the transport. The GUI, the developer library and
the tests all use this class, so the "one motion engine, one link" rule is not broken by a
second ad-hoc serial path.

Rules implemented here:

* A NACK is never retried and never hidden: it becomes a typed exception.
* Only timeouts/link losses are retried, at most ``max_retries`` times, reusing the same
  ``seq`` **and** the same ``cmd_id`` so the firmware deduplication window prevents a
  duplicated non-idempotent action.
* Losing the heartbeat marks the session as lost, refuses physical commands and cancels a
  pending EXECUTE confirmation (the GUI must not keep claiming CONNECTED).
"""

from __future__ import annotations

import secrets
import threading
import time
from collections import deque
from dataclasses import dataclass
from enum import Enum
from typing import Any, Callable, Sequence

from reddobotics_protocol import (
    MAX_CHUNK_BYTES,
    PROTO_VERSION,
    Frame,
    FrameParser,
    MsgType,
    ProtocolError,
    decode_payload,
    encode_calibration_write,
    encode_frame,
    encode_payload,
)
from reddobotics_protocol.codec import ErrorCode
from reddobotics_protocol.workflow import Program
from reddobotics_protocol.messages import (
    Ack,
    CalibrationData,
    CalibrationJoint,
    EmergencyEvent,
    Heartbeat,
    HeartbeatResp,
    Hello,
    HelloResp,
    Info,
    Nack,
    ProgramCommit,
    ProgramInfo,
    ProgramUploadBegin,
    ProgramUploadChunk,
    SetLed,
    SetOutput,
    Status,
)

from .errors import (
    HandshakeError,
    ProtocolRejectedError,
    RobotError,
    TimeoutError_,
    TransportError,
    error_for_code,
)
from .transport import Transport

__all__ = ["RobotSession", "SessionEvent", "SessionState", "TransportLostError"]


class TransportLostError(TransportError):
    """The link died mid-command (cable unplugged, port closed, board reset)."""


class SessionState(Enum):
    DISCONNECTED = "DISCONNECTED"
    CONNECTING = "CONNECTING"
    IDENTIFIED = "IDENTIFIED"        # handshake done, robot not calibrated
    OPERATIONAL = "OPERATIONAL"      # session alive and calibration valid
    EMERGENCY_BLOCKED = "EMERGENCY_BLOCKED"
    LOST = "LOST"                    # heartbeat expired: no longer connected


@dataclass(frozen=True)
class SessionEvent:
    """Unsolicited event received from the firmware."""

    name: str
    payload: Any = None


@dataclass
class _Pending:
    seq: int
    expected: frozenset
    deadline: float
    result: Any = None
    done: bool = False


class RobotSession:
    """Stateful, synchronous session over a :class:`Transport`."""

    def __init__(
        self,
        transport: Transport,
        client_version: tuple[int, int, int] = (1, 0, 0),
        response_timeout_ms: int = 500,
        slow_timeout_ms: int = 3000,
        heartbeat_timeout_ms: int = 1750,
        max_retries: int = 3,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._transport = transport
        #: Un solo hablante por enlace (`R-19`): ver `_exchange`. Reentrante porque las operaciones
        #: compuestas (`_exchange` → `_pump` → `drain_events`) lo toman anidadas.
        self._link_lock = threading.RLock()
        self._client_version = client_version
        self._response_timeout_s = response_timeout_ms / 1000.0
        self._slow_timeout_s = slow_timeout_ms / 1000.0
        self._heartbeat_timeout_s = heartbeat_timeout_ms / 1000.0
        self._max_retries = max_retries
        self._clock = clock

        self._parser = FrameParser()
        self._pending_frames: deque[Frame] = deque()
        self._events: deque[SessionEvent] = deque()
        self._state_events: deque[SessionEvent] = deque()
        self._seq = 0
        # Los `cmd_id` empiezan en un valor aleatorio para que una sesión nueva no repita los de la
        # anterior (la ventana de idempotencia del firmware se indexa por `cmd_id`, `R-21`).
        self._cmd_id = secrets.randbelow(0x0FFFFFFF)
        self._state = SessionState.DISCONNECTED
        self._last_keepalive = 0.0
        self.last_error: RobotError | None = None

        self.session_id: int | None = None
        self.hello: HelloResp | None = None
        self.info: Info | None = None
        self.last_status: Status | None = None
        self.pending_execute: bool = False
        self.emergency_latched: bool = False
        self._calibrated: bool = False
        self.last_rx_time: float = 0.0
        self.retries_used: int = 0

    # ------------------------------------------------------------------ state
    @property
    def state(self) -> SessionState:
        return self._state

    @property
    def connected(self) -> bool:
        return self._state in (
            SessionState.IDENTIFIED,
            SessionState.OPERATIONAL,
            SessionState.EMERGENCY_BLOCKED,
        )

    @property
    def calibrated(self) -> bool:
        # Refreshed on connect, on STATUS and after a calibration write; the firmware is
        # the authority, so this mirrors its last report instead of a local guess.
        return self._calibrated

    @property
    def emergency_active(self) -> bool:
        return self.emergency_latched or self._state is SessionState.EMERGENCY_BLOCKED

    @property
    def heartbeat_timeout_ms(self) -> int:
        """Ventana de latido configurada, en milisegundos.

        Existe para que quien informe de un timeout pueda decir **cuántos** milisegundos eran: el
        registro de la GUI mostraba la plantilla «Timeout de heartbeat ({timeout_ms} ms)» sin
        sustituir porque nadie exponía el valor real.
        """
        return int(round(self._heartbeat_timeout_s * 1000.0))

    def _set_state(self, state: SessionState) -> None:
        if state is not self._state:
            self._state = state
            self._state_events.append(SessionEvent(name="state_changed", payload=state.value))

    def drain_state_events(self) -> list[SessionEvent]:
        out = list(self._state_events)
        self._state_events.clear()
        return out

    def drain_events(self) -> list[SessionEvent]:
        out = list(self._events)
        self._events.clear()
        return out

    # -------------------------------------------------------------- sequences
    def _next_seq(self) -> int:
        self._seq = 1 if self._seq >= 0xFFFF else self._seq + 1
        return self._seq

    def new_cmd_id(self) -> int:
        """Monotonic command id for non-idempotent commands (never reused in a session).

        El primer `cmd_id` de cada sesión se toma de un valor **aleatorio** en vez de empezar en 1: el
        firmware guarda su ventana de idempotencia por `cmd_id`, así que numerar desde 1 hacía que una
        sesión nueva repitiera los identificadores de la anterior y recibiera su `ACK` cacheado sin
        ejecutar nada (`R-21`, medido: `PROGRAM_COMMIT` "aceptado" sin escribir el programa). El
        firmware limpia su ventana al abrir sesión; esto lo cubre también en el otro lado.
        """
        self._cmd_id += 1
        if self._cmd_id > 0xFFFFFFFF:
            raise RobotError("cmd_id exhausted; open a new session")
        return self._cmd_id

    # -------------------------------------------------------------- handshake
    def connect(self, timeout_ms: int | None = None) -> HelloResp:
        """Send HELLO and identify the robot. Raises a typed error if it fails."""
        self._set_state(SessionState.CONNECTING)
        payload = encode_payload(
            MsgType.HELLO,
            Hello(
                proto_version=PROTO_VERSION,
                client_major=self._client_version[0],
                client_minor=self._client_version[1],
                client_patch=self._client_version[2],
            ),
        )
        timeout = self._response_timeout_s if timeout_ms is None else timeout_ms / 1000.0
        try:
            reply = self._exchange(MsgType.HELLO, payload, frozenset({MsgType.HELLO_RESP}), timeout)
        except TimeoutError_ as exc:
            # Un firmware de **otra versión** no puede contestar: descarta la trama por su byte de
            # versión antes de poder negociar nada, así que el síntoma es silencio. El mensaje tiene
            # que decirlo, porque "no responde al saludo" a secas no ayuda a nadie (`D-77`).
            self._set_state(SessionState.DISCONNECTED)
            raise HandshakeError(
                f"el robot no respondió al saludo (HELLO) en {timeout * 1000:.0f} ms: comprueba el "
                "puerto y, si actualizaste la aplicación, vuelve a cargar el firmware de "
                f"firmware/ReddoBOTICS_HRV2 (esta aplicación habla protocolo v{PROTO_VERSION})"
            ) from exc
        if not isinstance(reply, HelloResp):
            self._set_state(SessionState.DISCONNECTED)
            raise HandshakeError("HELLO_RESP missing or malformed")
        if reply.proto_version != PROTO_VERSION:
            self._set_state(SessionState.DISCONNECTED)
            # Mensaje accionable: lo más probable es que la placa tenga el firmware anterior.
            raise HandshakeError(
                f"el robot habla protocolo v{reply.proto_version} y esta aplicación v{PROTO_VERSION}: "
                "vuelve a cargar el firmware de firmware/ReddoBOTICS_HRV2 con Arduino IDE"
            )
        if reply.session_id == 0:
            self._set_state(SessionState.DISCONNECTED)
            raise HandshakeError("firmware returned session_id 0")

        self.hello = reply
        self.session_id = reply.session_id
        self.emergency_latched = reply.emergency_level == 1
        self._calibrated = reply.calibrated == 1
        self.last_rx_time = self._clock()
        self.pending_execute = False  # a pending confirmation dies with the old session
        if self.emergency_latched:
            self._set_state(SessionState.EMERGENCY_BLOCKED)
        elif reply.calibrated == 1:
            self._set_state(SessionState.OPERATIONAL)
        else:
            self._set_state(SessionState.IDENTIFIED)
        return reply

    def close(self) -> None:
        with self._link_lock:  # no cerrar el puerto mientras hay una petición en curso
            self._transport.close()
            self.session_id = None
            self.pending_execute = False
            self._set_state(SessionState.DISCONNECTED)

    # ---------------------------------------------------------------- pumping
    def _pump(self, deadline: float) -> None:
        """Read whatever is available until the deadline, dispatching every frame."""
        while True:
            remaining = deadline - self._clock()
            if remaining <= 0:
                return
            if not self._transport.is_open:
                self._mark_lost(TransportLostError("transport closed"))
                return
            try:
                chunk = self._transport.read(512, min(remaining, 0.05))
            except TransportError as exc:
                self._mark_lost(exc)
                return
            if chunk:
                try:
                    frames = self._parser.feed(chunk)
                except ProtocolError as exc:  # pragma: no cover - defensive
                    self.last_error = exc
                    frames = []
                for frame in frames:
                    self._handle_frame(frame)
            else:
                time.sleep(0.001)

    def _handle_frame(self, frame: Frame) -> None:
        self.last_rx_time = self._clock()
        if frame.flags & 0x08:  # EVENT
            self._handle_event(frame)
            return
        self._pending_frames.append(frame)

    def _handle_event(self, frame: Frame) -> None:
        if frame.msg_type == MsgType.EMERGENCY_EVENT:
            event = decode_payload(MsgType.EMERGENCY_EVENT, frame.payload)
            if isinstance(event, EmergencyEvent):
                self.emergency_latched = event.latched == 1
                self._events.append(SessionEvent(name="emergency", payload=event))
                if self.emergency_latched:
                    self._set_state(SessionState.EMERGENCY_BLOCKED)
                elif self._state is SessionState.EMERGENCY_BLOCKED:
                    # Level low again but the firmware is still latched until CLEAR.
                    self._set_state(SessionState.OPERATIONAL if self.calibrated else SessionState.IDENTIFIED)
            return
        if frame.msg_type == MsgType.EXECUTE_EVENT:
            payload = frame.payload
            self.pending_execute = True
            self._events.append(
                SessionEvent(name="execute_request", payload=(payload[0] if len(payload) > 0 else 0,
                                                               payload[1] if len(payload) > 1 else 0))
            )
            return
        self._events.append(SessionEvent(name=f"event_{int(frame.msg_type):#04x}", payload=frame.payload))

    def _mark_lost(self, exc: TransportError) -> None:
        self.last_error = exc
        self.pending_execute = False  # never start something from a dead session
        self._events.append(SessionEvent(name="link_lost", payload=str(exc)))
        self._set_state(SessionState.LOST)

    def check_heartbeat_timeout(self) -> bool:
        """True when the link must be considered dead (no traffic for too long)."""
        if not self.connected:
            return False
        if self._clock() - self.last_rx_time > self._heartbeat_timeout_s:
            self._mark_lost(TransportLostError("heartbeat timeout"))
            return True
        return False

    def pump(self, timeout_s: float = 0.05) -> int:
        """Process incoming frames without sending anything (used by the GUI timer).

        Returns the number of new events (emergency, execute request, link lost) that were
        queued, so the caller knows when to refresh the UI.
        """
        with self._link_lock:  # lee del puerto: no puede solaparse con una petición en curso
            before = len(self._events)
            self._pump(self._clock() + timeout_s)
            return len(self._events) - before

    # --------------------------------------------------------------- requests
    def _require_connected(self) -> None:
        if self._state is SessionState.LOST:
            raise TransportLostError("session lost; reconnect before sending commands")
        if not self.connected:
            raise HandshakeError("no session: call connect() first")

    def _exchange(
        self,
        msg_type: int,
        payload: bytes,
        expected: frozenset,
        timeout_s: float,
        cmd_id: int = 0,
    ):
        """Send one request and return the decoded response.

        Toma el **candado del enlace**: el puerto serie no admite dos peticiones entrelazadas (una
        respuesta se mezclaría con la otra y las dos expirarían). Medido el 2026-10-29: la lectura de
        posiciones del bus desde otro hilo mientras el sondeo pedía estado desincronizó el enlace y el
        heartbeat se perdió con el robot perfectamente vivo (`R-19`). El candado es reentrante y deja
        ese fallo imposible, aunque hoy todo el I/O salga de un solo hilo.
        """
        with self._link_lock:
            return self._exchange_locked(msg_type, payload, expected, timeout_s, cmd_id)

    def _exchange_locked(
        self,
        msg_type: int,
        payload: bytes,
        expected: frozenset,
        timeout_s: float,
        cmd_id: int = 0,
    ):
        """Cuerpo de `_exchange`, ya con el enlace reservado.

        On timeout or link loss the request is retried with the **same** seq and cmd_id,
        which lets the firmware's deduplication window suppress a duplicated action.
        A NACK is definitive: it is mapped to a typed exception and never retried.
        """
        expected_with_acks = frozenset(set(expected) | {MsgType.ACK, MsgType.NACK})
        last_timeout = None
        for attempt in range(self._max_retries + 1):
            seq = self._next_seq()
            frame = encode_frame(msg_type, seq, payload, flags=0x01)
            try:
                self._transport.write(frame)
            except TransportError as exc:
                self._mark_lost(exc)
                last_timeout = TimeoutError_(f"write failed: {exc}")
                continue

            deadline = self._clock() + timeout_s
            while self._clock() < deadline:
                # Se bombea en rebanadas cortas: `_pump` consume el plazo completo por diseño,
                # y esperar el *timeout* entero por comando multiplicaba la latencia de una
                # subida de programa (y hacía expirar el heartbeat a mitad de la subida).
                self._pump(min(deadline, self._clock() + 0.005))
                if self._state is SessionState.LOST:
                    last_timeout = TimeoutError_("link lost while waiting for a response")
                    break
                match = None
                for _ in range(len(self._pending_frames)):
                    candidate = self._pending_frames.popleft()
                    if candidate.seq == seq and candidate.msg_type in expected_with_acks:
                        match = candidate
                        break
                    self._pending_frames.append(candidate)
                if match is None:
                    continue
                if match.msg_type == MsgType.NACK:
                    nack = decode_payload(MsgType.NACK, match.payload)
                    assert isinstance(nack, Nack)
                    raise error_for_code(nack.error_code, detail=nack.detail)
                if match.msg_type == MsgType.ACK:
                    ack = decode_payload(MsgType.ACK, match.payload)
                    assert isinstance(ack, Ack)
                    return ack
                return decode_payload(match.msg_type, match.payload)
            if last_timeout is None:
                last_timeout = TimeoutError_(
                    f"no response for msg type {int(msg_type):#04x} seq {seq} "
                    f"within {timeout_s * 1000:.0f} ms"
                )
            self.retries_used += 1
        raise last_timeout if last_timeout is not None else TimeoutError_("request failed")

    # ------------------------------------------------------------- heartbeat
    def heartbeat(self) -> HeartbeatResp:
        """Send a heartbeat. Call every 500 ms while the session must stay alive."""
        self._require_connected()
        payload = encode_payload(MsgType.HEARTBEAT, Heartbeat(self.session_id or 0))
        reply = self._exchange(
            MsgType.HEARTBEAT, payload, frozenset({MsgType.HEARTBEAT_RESP}), self._response_timeout_s
        )
        if isinstance(reply, HeartbeatResp):
            if reply.session_active != 1 or reply.session_id != self.session_id:
                self._mark_lost(TransportLostError("firmware reports the session is gone"))
                raise TransportLostError("firmware reports the session is gone")
            self.last_rx_time = self._clock()
        self._last_keepalive = self._clock()
        return reply

    def _keep_alive(self) -> None:
        """Late si hace falta, para que una operación larga no expire la sesión a mitad.

        El firmware cierra la sesión si no recibe `HEARTBEAT` dentro de su ventana. Una subida de
        programa son decenas de bloques (489 instrucciones = 92 bloques), así que la subida se
        late a sí misma en vez de depender de que otra parte de la aplicación envíe latidos.
        """
        if not self.connected:
            return
        if self._clock() - self._last_keepalive >= self._heartbeat_timeout_s / 2.0:
            self.heartbeat()

    # ------------------------------------------------------------- commands
    def _require_motion_allowed(self) -> None:
        """Local second barrier before spending a round-trip on a physical command."""
        self._require_connected()
        if self.emergency_active:
            from .errors import EmergencyActiveError

            raise EmergencyActiveError("emergency is active: physical commands are blocked")
        if not self.calibrated:
            from .errors import NotCalibratedError

            raise NotCalibratedError("robot is not calibrated: physical commands are blocked")

    def get_info(self) -> Info:
        self._require_connected()
        reply = self._exchange(
            MsgType.GET_INFO, b"", frozenset({MsgType.INFO}), self._response_timeout_s
        )
        if isinstance(reply, Info):
            self.info = reply
        return reply

    def get_status(self) -> Status:
        self._require_connected()
        reply = self._exchange(
            MsgType.GET_STATUS, b"", frozenset({MsgType.STATUS}), self._response_timeout_s
        )
        if isinstance(reply, Status):
            self.last_status = reply
            self.emergency_latched = reply.emergency_latched == 1
            self._calibrated = reply.calibrated == 1
            if self.emergency_latched:
                self._set_state(SessionState.EMERGENCY_BLOCKED)
            elif self.calibrated:
                self._set_state(SessionState.OPERATIONAL)
            else:
                self._set_state(SessionState.IDENTIFIED)
        return reply

    def set_output(self, output_id: int, value: bool) -> Ack:
        self._require_connected()
        cmd_id = self.new_cmd_id()
        payload = encode_payload(MsgType.SET_OUTPUT, SetOutput(output_id, 1 if value else 0, cmd_id))
        reply = self._exchange(MsgType.SET_OUTPUT, payload, frozenset(), self._response_timeout_s, cmd_id)
        assert isinstance(reply, Ack)
        return reply

    def set_led(self, ring: str, r: int, g: int, b: int, effect: int = 0) -> Ack:
        rings = {"lower": 0, "upper": 1, "both": 2}
        if ring not in rings:
            raise ValueError(f"unknown ring {ring!r}; expected one of {sorted(rings)}")
        self._require_connected()
        cmd_id = self.new_cmd_id()
        payload = encode_payload(MsgType.SET_LED, SetLed(rings[ring], effect, r, g, b, cmd_id))
        reply = self._exchange(MsgType.SET_LED, payload, frozenset(), self._response_timeout_s, cmd_id)
        assert isinstance(reply, Ack)
        return reply

    def set_stepper_enable(self, enable: bool) -> Ack:
        self._require_connected()
        cmd_id = self.new_cmd_id()
        payload = bytes([1 if enable else 0]) + cmd_id.to_bytes(4, "little")
        reply = self._exchange(
            MsgType.SET_STEPPER_ENABLE, payload, frozenset(), self._response_timeout_s, cmd_id
        )
        assert isinstance(reply, Ack)
        return reply

    def stepper_move_rel(self, steps: int, speed_steps_s: int) -> Ack:
        self._require_motion_allowed()
        cmd_id = self.new_cmd_id()
        payload = (steps & 0xFFFFFFFF).to_bytes(4, "little") + speed_steps_s.to_bytes(2, "little")
        payload += cmd_id.to_bytes(4, "little")
        reply = self._exchange(
            MsgType.STEPPER_MOVE_REL, payload, frozenset(), self._response_timeout_s, cmd_id
        )
        assert isinstance(reply, Ack)
        return reply

    def calibration_read(self) -> CalibrationData:
        self._require_connected()
        reply = self._exchange(
            MsgType.CALIBRATION_READ,
            b"",
            frozenset({MsgType.CALIBRATION_DATA}),
            self._slow_timeout_s,
        )
        assert isinstance(reply, CalibrationData)
        return reply

    def calibration_write(
        self,
        joints: list,
        servo_ids: Sequence[int] | None = None,
        counts_per_rev: Sequence[int] | None = None,
        calibrated: bool = True,
    ) -> Ack:
        """Escribe el bloque de calibración (**protocolo v2**: ejes + IDs de servo + escala).

        La carga útil la arma el codificador compartido (`encode_calibration_write`), no este
        método: así el firmware, el *fake* y la PC no tienen tres versiones del mismo formato.
        ``servo_ids``/``counts_per_rev`` son obligatorios: sin IDs el robot no puede leer la
        posición de ningún eje y sin escala no se sabe cuántos counts tiene una vuelta (`R-17`,
        `CAL-04`). ``0`` en `counts_per_rev` significa «escala sin ratificar».
        """
        self._require_connected()
        if servo_ids is None or counts_per_rev is None:
            raise ValueError(
                "CALIBRATION_WRITE v2 exige servo_ids y counts_per_rev: sin ellos el robot no "
                "puede leer posiciones ni conocer la escala (R-17, CAL-04)"
            )
        cmd_id = self.new_cmd_id()
        payload = encode_calibration_write(
            list(joints), list(servo_ids), list(counts_per_rev), calibrated, cmd_id
        )
        reply = self._exchange(
            MsgType.CALIBRATION_WRITE, payload, frozenset(), self._slow_timeout_s, cmd_id
        )
        assert isinstance(reply, Ack)
        # The firmware verified and stored the block; mirror its new state locally.
        self._calibrated = bool(calibrated)
        self._set_state(SessionState.OPERATIONAL if calibrated else SessionState.IDENTIFIED)
        return reply

    def emergency_clear(self) -> Ack:
        """Clear the software latch. The firmware refuses unless the input reads LOW."""
        self._require_connected()
        cmd_id = self.new_cmd_id()
        payload = cmd_id.to_bytes(4, "little")
        reply = self._exchange(
            MsgType.EMERGENCY_CLEAR, payload, frozenset(), self._response_timeout_s, cmd_id
        )
        assert isinstance(reply, Ack)
        self.emergency_latched = False
        self._set_state(SessionState.OPERATIONAL if self.calibrated else SessionState.IDENTIFIED)
        return reply

    def servo_scan(self, servo_ids: Sequence[int] | None = None):
        """Barrido de servos (`SERVO_SCAN`): qué servos transmiten y dónde están.

        Sin argumentos el firmware recorre los IDs 1..60 (descubrimiento, ~150 ms en el bus). Con
        ``servo_ids`` sondea **solo esos** (~20 ms con seis): es lo que usa la «Posición en vivo» del
        asistente de calibración para leer a menudo (`D-86`).
        """
        self._require_connected()
        if servo_ids is None:
            payload = b""
        else:
            ids = [int(value) for value in servo_ids]
            if not 1 <= len(ids) <= 8:
                raise ProtocolError(
                    ErrorCode.INVALID_ARGUMENT, f"el barrido admite 1..8 ids, llegaron {len(ids)}"
                )
            if any(value < 1 or value > 0xFD for value in ids):
                raise ProtocolError(ErrorCode.INVALID_ARGUMENT, f"ID de servo fuera de 1..253: {ids}")
            payload = bytes(ids)
        return self._exchange(
            MsgType.SERVO_SCAN, payload, frozenset({MsgType.SERVO_SCAN_RESP}), self._slow_timeout_s
        )

    def jog_step(self, joint_index: int, delta_counts: int, speed_dps: int) -> Ack:
        """Un paso de **jogging directo** (`D-88`): mueve un eje sin pasar por la EEPROM.

        Es lo que permite que mantener pulsado «+»/«−» mueva de forma continua: pasos pequeños y
        frecuentes. El firmware valida el rango calibrado y el tope de velocidad del eje; aquí solo se
        comprueba que los números son representables.
        """
        self._require_connected()
        if not 0 <= int(joint_index) <= 5:
            raise ProtocolError(ErrorCode.INVALID_ARGUMENT, f"eje fuera de 0..5: {joint_index}")
        if not -32768 <= int(delta_counts) <= 32767:
            raise ProtocolError(ErrorCode.INVALID_ARGUMENT, f"paso demasiado grande: {delta_counts}")
        if not 1 <= int(speed_dps) <= 65535:
            raise ProtocolError(ErrorCode.INVALID_ARGUMENT, f"velocidad fuera de rango: {speed_dps}")
        cmd_id = self.new_cmd_id()
        payload = (
            bytes([int(joint_index)])
            + int(delta_counts).to_bytes(2, "little", signed=True)
            + int(speed_dps).to_bytes(2, "little")
            + cmd_id.to_bytes(4, "little")
        )
        reply = self._exchange(
            MsgType.JOG_STEP, payload, frozenset(), self._response_timeout_s, cmd_id
        )
        assert isinstance(reply, Ack)
        return reply

    def program_stage(self, program: Program, chunk_size: int = MAX_CHUNK_BYTES) -> None:
        """Sube el programa al *staging* del robot **sin** confirmarlo en la EEPROM (`D-88`).

        Es la primera mitad de :meth:`program_upload`: `BEGIN` + bloques. Se usa para probar la
        secuencia en el robot (`PROGRAM_RUN_STAGED`) antes de decidir si se guarda. Una subida sin
        confirmar **no** toca el programa almacenado (`MEM-03`).
        """
        self._upload_staging(program, chunk_size)

    def program_run_staged(self) -> Ack:
        """Ejecuta el programa que quedó en *staging* (`D-88`): prueba sin escribir la EEPROM."""
        self._require_connected()
        cmd_id = self.new_cmd_id()
        reply = self._exchange(
            MsgType.PROGRAM_RUN_STAGED,
            cmd_id.to_bytes(4, "little"),
            frozenset(),
            self._response_timeout_s,
            cmd_id,
        )
        assert isinstance(reply, Ack)
        return reply

    def _upload_staging(self, program: Program, chunk_size: int) -> bytes:
        """`BEGIN` + bloques de ≤`chunk_size` B. Devuelve el flujo de instrucciones enviado."""
        if not 1 <= chunk_size <= MAX_CHUNK_BYTES:
            raise ValueError(
                f"chunk_size debe estar en 1..{MAX_CHUNK_BYTES} (límite del payload y de la página), "
                f"recibido {chunk_size}"
            )
        payload = program.instructions_payload()
        header = program.header()

        self._require_motion_allowed()
        begin = ProgramUploadBegin(
            program_id=program.program_id,
            instruction_count=len(program.instructions),
            loop_count=program.loop_count,
            payload_len=len(payload),
            crc32=header.crc32,
            cmd_id=self.new_cmd_id(),
        )
        self._exchange(
            MsgType.PROGRAM_UPLOAD_BEGIN,
            encode_payload(MsgType.PROGRAM_UPLOAD_BEGIN, begin),
            frozenset(),
            self._slow_timeout_s,
            begin.cmd_id,
        )
        offset = 0
        while offset < len(payload):
            block = payload[offset : offset + chunk_size]
            chunk = ProgramUploadChunk(offset=offset, data=block, cmd_id=self.new_cmd_id())
            self._exchange(
                MsgType.PROGRAM_UPLOAD_CHUNK,
                encode_payload(MsgType.PROGRAM_UPLOAD_CHUNK, chunk),
                frozenset(),
                self._slow_timeout_s,
                chunk.cmd_id,
            )
            offset += len(block)
            if offset and offset % (chunk_size * 2) == 0:
                self._keep_alive()  # subida larga: el firmware cierra sesión sin latidos
        return payload

    def set_servo_enable(self, enable: bool) -> Ack:
        """«Habilitar robot»: pone o quita el **par** de los servos (los mantiene rígidos o libres).

        Requiere calibración con los seis IDs: sin saber a qué servos, el firmware responde
        `NOT_CALIBRATED` en vez de adivinar. No mueve nada por sí solo (`D-86`).
        """
        self._require_connected()
        cmd_id = self.new_cmd_id()
        reply = self._exchange(
            MsgType.SET_SERVO_ENABLE,
            bytes([1 if enable else 0]) + cmd_id.to_bytes(4, "little"),
            frozenset(),
            self._response_timeout_s,
            cmd_id,
        )
        assert isinstance(reply, Ack)
        return reply

    def selftest(self):
        self._require_connected()
        return self._exchange(
            MsgType.PROTOCOL_SELFTEST,
            b"",
            frozenset({MsgType.PROTOCOL_SELFTEST_RESP}),
            self._slow_timeout_s,
        )

    def run(self) -> Ack:
        """Arranca el programa almacenado. Interlocks: sesión, calibración y programa válido."""
        self._require_motion_allowed()
        cmd_id = self.new_cmd_id()
        reply = self._exchange(
            MsgType.RUN, cmd_id.to_bytes(4, "little"), frozenset(), self._response_timeout_s, cmd_id
        )
        assert isinstance(reply, Ack)
        return reply

    def stop(self) -> Ack:
        self._require_connected()
        cmd_id = self.new_cmd_id()
        reply = self._exchange(
            MsgType.STOP, cmd_id.to_bytes(4, "little"), frozenset(), self._response_timeout_s, cmd_id
        )
        assert isinstance(reply, Ack)
        return reply

    def pause(self) -> Ack:
        """Pausa con *checkpoint* en RAM. Solo tiene sentido con sesión PC (`D-39`)."""
        self._require_connected()
        cmd_id = self.new_cmd_id()
        reply = self._exchange(
            MsgType.PAUSE, cmd_id.to_bytes(4, "little"), frozenset(), self._response_timeout_s, cmd_id
        )
        assert isinstance(reply, Ack)
        return reply

    def resume(self) -> Ack:
        """Reanuda desde el *checkpoint* válido guardado por PAUSE."""
        self._require_motion_allowed()
        cmd_id = self.new_cmd_id()
        reply = self._exchange(
            MsgType.RESUME, cmd_id.to_bytes(4, "little"), frozenset(), self._response_timeout_s, cmd_id
        )
        assert isinstance(reply, Ack)
        return reply

    # ---------------------------------------------------- E6: subida de programas
    def program_get_info(self) -> ProgramInfo:
        """Qué programa tiene el robot. ``valid = 0`` ⇒ no hay ninguno ejecutable."""
        self._require_connected()
        reply = self._exchange(
            MsgType.PROGRAM_GET_INFO, b"", frozenset({MsgType.PROGRAM_INFO}), self._response_timeout_s
        )
        assert isinstance(reply, ProgramInfo)
        return reply

    def program_upload(self, program: Program, chunk_size: int = MAX_CHUNK_BYTES) -> ProgramInfo:
        """Sube un programa completo y devuelve lo que el robot dice haber guardado (`E6`).

        El flujo es el del contrato: `BEGIN` (que valida tamaño y cabecera **antes** de gastar la
        subida) → bloques de ≤ ``chunk_size`` bytes → `COMMIT` (que verifica el CRC y hace el
        *staging* A/B). Después se **lee** `PROGRAM_INFO` para comprobar que el robot guardó el
        mismo `program_id`, longitud y CRC: una subida no se declara buena porque el `ACK` llegó,
        sino porque el robot confirma lo que tiene almacenado (`MEM-03`).

        Durante la subida se envían latidos: el firmware cierra la sesión si no recibe un
        `HEARTBEAT` dentro de su ventana, y un programa de 489 instrucciones son 92 bloques, que
        tardan mucho más que esa ventana. Sin esto, una subida larga se caería a mitad.
        """
        payload = program.instructions_payload()
        header = program.header()

        self._require_motion_allowed()
        if self._upload_staging(program, chunk_size) != payload:
            raise RobotError("la subida no envió el flujo de instrucciones esperado")
        self._keep_alive()
        commit = ProgramCommit(program_id=program.program_id, cmd_id=self.new_cmd_id())
        self._exchange(
            MsgType.PROGRAM_COMMIT,
            encode_payload(MsgType.PROGRAM_COMMIT, commit),
            frozenset(),
            self._slow_timeout_s,
            commit.cmd_id,
        )
        stored = self.program_get_info()
        if (
            stored.valid != 1
            or stored.program_id != program.program_id
            or stored.length != len(payload)
            or stored.crc32 != header.crc32
        ):
            raise ProtocolRejectedError(
                "el robot no confirma el programa subido: "
                f"guardado id={stored.program_id} len={stored.length} crc={stored.crc32:#010x}, "
                f"enviado id={program.program_id} len={len(payload)} crc={header.crc32:#010x}",
                error_code=ErrorCode.PROGRAM_INVALID,
            )
        return stored


