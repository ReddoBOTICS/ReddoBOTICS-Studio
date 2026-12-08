"""Implementación de referencia del protocolo serie ReddoBOTICS Studio.

Es la **fuente de verdad** del contrato PC<->firmware. El firmware C++ replica las mismas
constantes y reglas; los vectores de ``golden_vectors.json`` se validan contra este código.
Solo stdlib: no depende de Qt, pySerial ni red.

**Versión.** `PROTO_VERSION = 2`. El marco (SOF, CRC-16, CRC-32, `seq`, banderas) es el de v1 y
**no cambió**; lo que cambió es la carga útil de `CALIBRATION_DATA`/`CALIBRATION_WRITE`, que ahora
lleva también los **IDs de servo** por eje y la **escala** medida (`counts_per_rev`). El handshake
comprueba la versión en los dos sentidos, así que una PC v2 **no** habla con un firmware v1: hay que
volver a cargar el firmware (`D-77`).
"""

from __future__ import annotations

import struct
import zlib
from dataclasses import dataclass
from enum import IntEnum

SOF = b"\xA5\x5A"
PROTO_VERSION = 2
HEADER_SIZE = 9
CRC_SIZE = 2
MAX_PAYLOAD = 256
MAX_FRAME = HEADER_SIZE + MAX_PAYLOAD + CRC_SIZE

FLAG_ACK_REQ = 0x01
FLAG_RESPONSE = 0x02
FLAG_ERROR = 0x04
FLAG_EVENT = 0x08
FLAG_RESERVED_MASK = 0xF0


class MsgType(IntEnum):
    """Tipos de mensaje del protocolo (contrato congelado en E2; cargas de calibración en v2).

    Los números **no** cambian entre versiones: lo que cambia en v2 es el contenido de
    `CALIBRATION_DATA` y `CALIBRATION_WRITE`.
    """

    HELLO = 0x01
    HELLO_RESP = 0x02
    HEARTBEAT = 0x03
    HEARTBEAT_RESP = 0x04
    GET_INFO = 0x05
    INFO = 0x06
    GET_STATUS = 0x07
    STATUS = 0x08
    SET_OUTPUT = 0x09
    SET_LED = 0x0A
    SET_STEPPER_ENABLE = 0x0B
    STEPPER_MOVE_REL = 0x0C
    CALIBRATION_READ = 0x0D
    CALIBRATION_DATA = 0x0E
    CALIBRATION_WRITE = 0x0F
    EMERGENCY_EVENT = 0x10
    EMERGENCY_CLEAR = 0x11
    ACK = 0x12
    NACK = 0x13
    SERVO_SCAN = 0x14
    SERVO_SCAN_RESP = 0x15
    PROTOCOL_SELFTEST = 0x16
    PROTOCOL_SELFTEST_RESP = 0x17
    PROGRAM_UPLOAD_BEGIN = 0x18
    PROGRAM_UPLOAD_CHUNK = 0x19
    PROGRAM_COMMIT = 0x1A
    PROGRAM_GET_INFO = 0x1B
    PROGRAM_INFO = 0x1C
    RUN = 0x1D
    PAUSE = 0x1E
    RESUME = 0x1F
    STOP = 0x20
    EXECUTE_EVENT = 0x21
    #: v2 (`D-86`): habilita/deshabilita el **par** de los servos (rígidos o libres para moverlos a
    #: mano). Tipo nuevo: un firmware anterior lo rechaza con `UNKNOWN_COMMAND` y nada más se rompe.
    SET_SERVO_ENABLE = 0x22
    #: v2 (`D-88`): un paso de **jogging directo** (`joint u8, delta_counts i16, speed_dps u16,
    #: cmd_id u32`). No pasa por la EEPROM: es lo que hace continuo el jogging al mantener pulsado.
    JOG_STEP = 0x23
    #: v2 (`D-88`): ejecuta el programa **en staging** sin escribir la EEPROM (probar antes de guardar).
    PROGRAM_RUN_STAGED = 0x24


class ErrorCode(IntEnum):
    """Catálogo de errores de aplicación (``error_code u16``)."""

    OK = 0x0000
    EMERGENCY_ACTIVE = 0x0001
    NOT_CALIBRATED = 0x0002
    OUT_OF_LIMITS = 0x0003
    BAD_CRC = 0x0004
    BAD_LENGTH = 0x0005
    UNSUPPORTED_VERSION = 0x0006
    UNKNOWN_COMMAND = 0x0007
    NOT_IMPLEMENTED = 0x0008
    BUSY = 0x0009
    HARDWARE_FAULT = 0x000A
    EEPROM_ERROR = 0x000B
    INVALID_ARGUMENT = 0x000C
    NO_SESSION = 0x000D
    BAD_FLAGS = 0x000E
    PROGRAM_INVALID = 0x000F
    BAD_SOF = 0x0010


class ProtocolError(Exception):
    """Error de protocolo con código estable y detalle corto."""

    def __init__(self, code: ErrorCode, detail: str = "", seq: int | None = None) -> None:
        super().__init__(f"{code.name}: {detail}" if detail else code.name)
        self.code = code
        self.detail = detail
        self.seq = seq


@dataclass(frozen=True)
class Frame:
    """Una trama de protocolo ya validada."""

    msg_type: int
    seq: int
    payload: bytes = b""
    flags: int = 0
    version: int = PROTO_VERSION

    def __post_init__(self) -> None:
        if not 1 <= self.seq <= 0xFFFF:
            raise ProtocolError(ErrorCode.INVALID_ARGUMENT, "seq fuera de 1..65535")
        if self.flags & FLAG_RESERVED_MASK:
            raise ProtocolError(ErrorCode.BAD_FLAGS, "bits reservados no nulos")
        if len(self.payload) > MAX_PAYLOAD:
            raise ProtocolError(ErrorCode.BAD_LENGTH, "carga útil > 256 B")


def crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, sin reflexión, xorout 0."""

    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def encode_frame(msg_type: int, seq: int, payload: bytes = b"", flags: int = 0) -> bytes:
    """Serializa una trama. Lanza ``ProtocolError`` si los campos son inválidos."""

    if not 1 <= seq <= 0xFFFF:
        raise ProtocolError(ErrorCode.INVALID_ARGUMENT, "seq fuera de 1..65535")
    if not 0 <= msg_type <= 0xFF:
        raise ProtocolError(ErrorCode.INVALID_ARGUMENT, "msg_type fuera de u8")
    if flags & FLAG_RESERVED_MASK:
        raise ProtocolError(ErrorCode.BAD_FLAGS, "bits reservados no nulos")
    if len(payload) > MAX_PAYLOAD:
        raise ProtocolError(ErrorCode.BAD_LENGTH, "carga útil > 256 B")
    body = struct.pack("<BBBHH", PROTO_VERSION, msg_type, flags, seq, len(payload)) + bytes(payload)
    return SOF + body + struct.pack("<H", crc16_ccitt_false(body))


def decode_frame(data: bytes) -> Frame:
    """Valida y decodifica **exactamente** una trama completa."""

    if len(data) < HEADER_SIZE + CRC_SIZE:
        raise ProtocolError(ErrorCode.BAD_LENGTH, "trama corta")
    if data[0:2] != SOF:
        raise ProtocolError(ErrorCode.BAD_SOF, "SOF ausente")
    version, msg_type, flags, seq, payload_len = struct.unpack_from("<BBBHH", data, 2)
    if version != PROTO_VERSION:
        raise ProtocolError(ErrorCode.UNSUPPORTED_VERSION, f"versión {version}", seq)
    if flags & FLAG_RESERVED_MASK:
        raise ProtocolError(ErrorCode.BAD_FLAGS, "bits reservados no nulos", seq)
    if payload_len > MAX_PAYLOAD:
        raise ProtocolError(ErrorCode.BAD_LENGTH, f"carga útil {payload_len}", seq)
    total = HEADER_SIZE + payload_len + CRC_SIZE
    if len(data) != total:
        raise ProtocolError(ErrorCode.BAD_LENGTH, f"esperados {total}, recibidos {len(data)}", seq)
    expected = struct.unpack_from("<H", data, total - CRC_SIZE)[0]
    actual = crc16_ccitt_false(data[2 : total - CRC_SIZE])
    if expected != actual:
        raise ProtocolError(ErrorCode.BAD_CRC, "CRC16 no coincide", seq)
    return Frame(
        msg_type=msg_type,
        seq=seq,
        payload=data[HEADER_SIZE : HEADER_SIZE + payload_len],
        flags=flags,
    )


class FrameParser:
    """Parser incremental no bloqueante para el flujo serie."""

    def __init__(self) -> None:
        self._buffer = bytearray()
        self.errors: list[ProtocolError] = []

    @property
    def buffered(self) -> int:
        return len(self._buffer)

    def feed(self, chunk: bytes) -> list[Frame]:
        """Añade bytes y devuelve las tramas completas y válidas encontradas."""

        self._buffer.extend(chunk)
        frames: list[Frame] = []
        while True:
            index = self._buffer.find(SOF)
            if index < 0:
                # Conservar un posible 0xA5 inicial para la próxima llamada.
                if len(self._buffer) > 1:
                    del self._buffer[:-1]
                break
            if index > 0:
                del self._buffer[:index]
            if len(self._buffer) < HEADER_SIZE:
                break
            payload_len = struct.unpack_from("<H", self._buffer, 7)[0]
            if payload_len > MAX_PAYLOAD:
                self.errors.append(ProtocolError(ErrorCode.BAD_LENGTH, f"carga útil {payload_len}"))
                del self._buffer[:2]
                continue
            total = HEADER_SIZE + payload_len + CRC_SIZE
            if len(self._buffer) < total:
                break
            candidate = bytes(self._buffer[:total])
            try:
                frames.append(decode_frame(candidate))
            except ProtocolError as exc:
                self.errors.append(exc)
            del self._buffer[:total]
        return frames


def crc32_iso_hdlc(data: bytes) -> int:
    """CRC-32/ISO-HDLC (equivalente a ``zlib.crc32``)."""

    return zlib.crc32(data) & 0xFFFFFFFF
