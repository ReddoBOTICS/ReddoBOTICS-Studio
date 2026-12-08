"""Cargas útiles tipadas del protocolo v1.

Cada dataclass corresponde a un ``MSG_TYPE`` del contrato. ``encode_payload`` y
``decode_payload`` son el único punto de serialización: la GUI, las bibliotecas y el
*fake* de firmware deben usarlas para no duplicar ``struct`` por el código.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import Sequence

from .codec import ErrorCode, MsgType, ProtocolError, crc32_iso_hdlc

# Estructuras con formato explícito. Little-endian, sin alineación implícita.
_HELLO = struct.Struct("<BBBBI")
_HELLO_RESP = struct.Struct("<BBBBHIIBB")
_HEARTBEAT = struct.Struct("<I")
_HEARTBEAT_RESP = struct.Struct("<IIBB")
_ACK = struct.Struct("<HIB")
_NACK = struct.Struct("<HIHB")
_SET_OUTPUT = struct.Struct("<BBI")
_SET_LED = struct.Struct("<BBBBBI")
_STATUS = struct.Struct("<I8B6hH")
_INFO = struct.Struct("<16s16s10s16s6B")
_EMERGENCY_EVENT = struct.Struct("<BBBI")
_CAL_JOINT = struct.Struct("<hhhb")  # 7 B per joint, as defined by the protocol doc
_CAL_HEAD = struct.Struct("<BB")
# --- v2: la calibración lleva además los IDs de servo y la escala medida ---------------------
# El marco del protocolo no cambió; estas dos cargas sí (ver `D-77`):
#   CALIBRATION_DATA  (66 B): version u8, calibrated u8, 6×7 B de eje, servo_ids[6] u8,
#                             counts_per_rev[6] u16, crc32 u32
#   CALIBRATION_WRITE (65 B): calibrated u8, 6×7 B de eje, servo_ids[6] u8,
#                             counts_per_rev[6] u16, cmd_id u32
CAL_JOINT_COUNT = 6
_CAL_JOINT_BYTES = CAL_JOINT_COUNT * _CAL_JOINT.size          # 42
_CAL_IDS_BYTES = CAL_JOINT_COUNT                              # 6
_CAL_SCALE_BYTES = CAL_JOINT_COUNT * 2                        # 12
#: Escala "sin ratificar" en el cable: 0 counts por vuelta = nadie la ha medido (`CAL-04`).
CAL_SCALE_UNRATIFIED = 0
# --- E6: subida de programas (docs/architecture/communication_protocol.md §3) ---------------
# PROGRAM_UPLOAD_BEGIN: program_id, instruction_count, loop_count, payload_len, crc32, cmd_id
_UPLOAD_BEGIN = struct.Struct("<IHHIII")
# PROGRAM_UPLOAD_CHUNK: offset, length, cmd_id + los `length` bytes de datos
_UPLOAD_CHUNK_HEAD = struct.Struct("<HBI")
# PROGRAM_COMMIT: program_id, cmd_id
_PROGRAM_COMMIT = struct.Struct("<II")
# PROGRAM_INFO: valid, slot, program_id, length, crc32
_PROGRAM_INFO = struct.Struct("<BBIII")
# RUN / PAUSE / RESUME / STOP comparten carga útil: solo cmd_id
_SIMPLE_COMMAND = struct.Struct("<I")
# Tamaño máximo de datos por bloque. El payload de trama está limitado a 256 B (D-38) y la
# página de EEPROM es de 64 B, así que 128 B son dos páginas exactas y dejan margen de sobra.
MAX_CHUNK_BYTES = 128
#: Tamaño de `CALIBRATION_DATA` en v2: 2 + 42 + 6 + 12 + 4 = 66 B.
CALIBRATION_PAYLOAD_SIZE = (
    _CAL_HEAD.size + _CAL_JOINT_BYTES + _CAL_IDS_BYTES + _CAL_SCALE_BYTES + 4
)
#: Tamaño de `CALIBRATION_WRITE` en v2: 1 + 42 + 6 + 12 + 4 = 65 B.
CALIBRATION_WRITE_PAYLOAD_SIZE = 1 + _CAL_JOINT_BYTES + _CAL_IDS_BYTES + _CAL_SCALE_BYTES + 4


@dataclass(frozen=True)
class Hello:
    """Orden de campos = orden en el cable (proto_version primero)."""

    proto_version: int = 1
    client_major: int = 1
    client_minor: int = 0
    client_patch: int = 0
    reserved: int = 0


@dataclass(frozen=True)
class HelloResp:
    proto_version: int
    fw_major: int
    fw_minor: int
    fw_patch: int
    model_id: int
    capabilities: int
    session_id: int
    emergency_level: int
    calibrated: int


@dataclass(frozen=True)
class Heartbeat:
    session_id: int


@dataclass(frozen=True)
class HeartbeatResp:
    session_id: int
    uptime_ms: int
    emergency_level: int
    session_active: int


@dataclass(frozen=True)
class Ack:
    acked_seq: int
    cmd_id: int
    status: int = 0


@dataclass(frozen=True)
class Nack:
    acked_seq: int
    cmd_id: int
    error_code: int
    detail: int = 0


@dataclass(frozen=True)
class SetOutput:
    output_id: int
    value: int
    cmd_id: int


@dataclass(frozen=True)
class SetLed:
    ring: int
    effect: int
    r: int
    g: int
    b: int
    cmd_id: int


@dataclass(frozen=True)
class Status:
    uptime_ms: int
    state: int
    emergency_level: int
    emergency_latched: int
    calibrated: int
    session_active: int
    stepper_enabled: int
    io_inputs: int
    io_outputs: int
    joint_counts: tuple[int, ...]
    fault_flags: int

    def __post_init__(self) -> None:
        if len(self.joint_counts) != 6:
            raise ProtocolError(ErrorCode.INVALID_ARGUMENT, "joint_counts debe tener 6 elementos")


@dataclass(frozen=True)
class Info:
    model: str
    serial: str
    mfg_date: str
    mfg_place: str
    fw_major: int
    fw_minor: int
    fw_patch: int
    proto_version: int
    calibrated: int
    emergency_level: int




def _pack_ascii(value: str, size: int, field_name: str, exact: bool = False) -> bytes:
    """Pack an ASCII field.

    ``exact=False`` (default) reserves the last byte for a NUL terminator, which is
    what the variable-length strings (model, serial, place) need. ``exact=True``
    requires the value to fill the field precisely, which is what the 10-byte
    ``mfg_date`` field (``YYYY-MM-DD``) needs because the protocol doc fixes its
    width at exactly 10 bytes with no room for a terminator.
    """
    raw = value.encode("ascii", errors="replace")
    if exact:
        if len(raw) != size:
            raise ProtocolError(
                ErrorCode.INVALID_ARGUMENT,
                f"{field_name} debe medir exactamente {size} B, mide {len(raw)}",
            )
        return raw
    if len(raw) >= size:
        raise ProtocolError(ErrorCode.INVALID_ARGUMENT, f"{field_name} no cabe en {size} B")
    return raw.ljust(size, b"\x00")


def _unpack_ascii(raw: bytes) -> str:
    return raw.split(b"\x00", 1)[0].decode("ascii", errors="replace")


def _encode_calibration_data(obj: "CalibrationData") -> bytes:
    """`CALIBRATION_DATA` v2: cabecera + 6 ejes + IDs de servo + escala + CRC32 del bloque.

    El CRC32 cubre **todo** lo anterior (62 B) y lo recalcula el firmware al leerlo de su memoria;
    aquí se recalcula siempre, para que lo que viaja describa exactamente lo que se envía.
    """
    body = bytearray(_CAL_HEAD.pack(obj.version, obj.calibrated))
    for joint in obj.joints:
        body.extend(
            _CAL_JOINT.pack(joint.min_counts, joint.max_counts, joint.zero_offset, joint.sign)
        )
    body.extend(bytes(int(value) & 0xFF for value in calibration_servo_ids(obj)))
    for value in calibration_scale(obj):
        body.extend(struct.pack("<H", int(value) & 0xFFFF))
    body.extend(struct.pack("<I", crc32_iso_hdlc(bytes(body))))
    return bytes(body)


def encode_calibration_write(
    joints: Sequence["CalibrationJoint"],
    servo_ids: Sequence[int],
    counts_per_rev: Sequence[int],
    calibrated: bool,
    cmd_id: int,
) -> bytes:
    """Carga útil de `CALIBRATION_WRITE` v2 (65 B): ejes + IDs + escala + `cmd_id`."""
    if len(joints) != CAL_JOINT_COUNT:
        raise ProtocolError(
            ErrorCode.INVALID_ARGUMENT, f"calibración debe tener {CAL_JOINT_COUNT} ejes"
        )
    if len(servo_ids) != CAL_JOINT_COUNT or len(counts_per_rev) != CAL_JOINT_COUNT:
        raise ProtocolError(
            ErrorCode.INVALID_ARGUMENT, "servo_ids y counts_per_rev deben tener 6 valores"
        )
    body = bytearray([1 if calibrated else 0])
    for joint in joints:
        body.extend(
            _CAL_JOINT.pack(joint.min_counts, joint.max_counts, joint.zero_offset, joint.sign)
        )
    body.extend(bytes(int(value) & 0xFF for value in servo_ids))
    for value in counts_per_rev:
        body.extend(struct.pack("<H", int(value) & 0xFFFF))
    body.extend(struct.pack("<I", int(cmd_id) & 0xFFFFFFFF))
    return bytes(body)


def decode_calibration_write(payload: bytes) -> tuple[list["CalibrationJoint"], tuple[int, ...], tuple[int, ...], bool, int]:
    """Inversa de :func:`encode_calibration_write` (la usan el *fake* y las pruebas de conformidad)."""
    if len(payload) != CALIBRATION_WRITE_PAYLOAD_SIZE:
        raise ProtocolError(
            ErrorCode.BAD_LENGTH,
            f"CALIBRATION_WRITE debe medir {CALIBRATION_WRITE_PAYLOAD_SIZE} B, llegaron {len(payload)}",
        )
    calibrated = payload[0] == 1
    joints: list[CalibrationJoint] = []
    for index in range(CAL_JOINT_COUNT):
        base = 1 + index * _CAL_JOINT.size
        joints.append(CalibrationJoint(*_CAL_JOINT.unpack_from(payload, base)))
    ids_base = 1 + _CAL_JOINT_BYTES
    servo_ids = tuple(int(value) for value in payload[ids_base : ids_base + _CAL_IDS_BYTES])
    scale_base = ids_base + _CAL_IDS_BYTES
    counts_per_rev = tuple(
        struct.unpack_from("<H", payload, scale_base + index * 2)[0]
        for index in range(CAL_JOINT_COUNT)
    )
    cmd_id = struct.unpack_from("<I", payload, scale_base + _CAL_SCALE_BYTES)[0]
    return joints, servo_ids, counts_per_rev, calibrated, cmd_id


def _decode_servo_scan(payload: bytes) -> "ServoScanResp":
    """`SERVO_SCAN_RESP`: `count u8` + `count × {servo_id u8, model u16, position i16}`.

    Se decodifica tipado (y no como bytes) para que la interfaz pueda mostrar el ID, el modelo y la
    posición reales de cada servo sin volver a interpretar el formato por su cuenta.
    """
    if not payload:
        raise ProtocolError(ErrorCode.BAD_LENGTH, "SERVO_SCAN_RESP vacío")
    count = int(payload[0])
    expected = 1 + count * 5
    if len(payload) != expected:
        raise ProtocolError(
            ErrorCode.BAD_LENGTH,
            f"SERVO_SCAN_RESP debe medir {expected} B para {count} servo(s), llegaron {len(payload)}",
        )
    entries = tuple(
        ServoScanEntry(
            servo_id=int(payload[1 + index * 5]),
            model=struct.unpack_from("<H", payload, 2 + index * 5)[0],
            position=struct.unpack_from("<h", payload, 4 + index * 5)[0],
        )
        for index in range(count)
    )
    return ServoScanResp(count=count, entries=entries)


def encode_servo_scan(count: int, entries: Sequence["ServoScanEntry"]) -> bytes:
    """Arma la respuesta del barrido (la usan el *fake* y las pruebas de conformidad)."""
    if len(entries) != count or count > 8:
        raise ProtocolError(ErrorCode.INVALID_ARGUMENT, f"barrido incoherente: count={count}")
    body = bytearray([count])
    for entry in entries:
        body.append(int(entry.servo_id) & 0xFF)
        body.extend(struct.pack("<H", int(entry.model) & 0xFFFF))
        body.extend(struct.pack("<h", int(entry.position)))
    return bytes(body)


def _decode_calibration_data(payload: bytes) -> "CalibrationData":
    """`CALIBRATION_DATA` v2 con **verificación del CRC32** del bloque.

    El firmware calcula ese CRC sobre los 62 B anteriores; comprobarlo aquí convierte una lectura
    corrupta en un error explícito en vez de en una calibración silenciosamente distinta.
    """
    if len(payload) != CALIBRATION_PAYLOAD_SIZE:
        raise ProtocolError(
            ErrorCode.BAD_LENGTH,
            f"CALIBRATION_DATA debe medir {CALIBRATION_PAYLOAD_SIZE} B, llegaron {len(payload)}",
        )
    version, calibrated = _CAL_HEAD.unpack_from(payload, 0)
    joints = tuple(
        CalibrationJoint(*_CAL_JOINT.unpack_from(payload, _CAL_HEAD.size + _CAL_JOINT.size * index))
        for index in range(CAL_JOINT_COUNT)
    )
    ids_base = _CAL_HEAD.size + _CAL_JOINT_BYTES
    servo_ids = tuple(int(value) for value in payload[ids_base : ids_base + _CAL_IDS_BYTES])
    scale_base = ids_base + _CAL_IDS_BYTES
    counts_per_rev = tuple(
        struct.unpack_from("<H", payload, scale_base + index * 2)[0]
        for index in range(CAL_JOINT_COUNT)
    )
    crc_offset = scale_base + _CAL_SCALE_BYTES
    (block_crc32,) = struct.unpack_from("<I", payload, crc_offset)
    expected = crc32_iso_hdlc(payload[:crc_offset])
    if block_crc32 != expected:
        raise ProtocolError(
            ErrorCode.EEPROM_ERROR,
            f"CRC32 de calibración no cuadra: recibido {block_crc32:#010x}, calculado {expected:#010x}",
        )
    return CalibrationData(
        calibrated=calibrated,
        joints=joints,
        servo_ids=servo_ids,
        counts_per_rev=counts_per_rev,
        version=version,
        block_crc32=block_crc32,
    )


def encode_payload(msg_type: int, obj: object) -> bytes:
    """Serializa la carga útil tipada de ``msg_type``."""

    if msg_type == MsgType.HELLO and isinstance(obj, Hello):
        return _HELLO.pack(obj.proto_version, obj.client_major, obj.client_minor, obj.client_patch, obj.reserved)
    if msg_type == MsgType.HELLO_RESP and isinstance(obj, HelloResp):
        return _HELLO_RESP.pack(
            obj.proto_version, obj.fw_major, obj.fw_minor, obj.fw_patch,
            obj.model_id, obj.capabilities, obj.session_id,
            obj.emergency_level, obj.calibrated,
        )
    if msg_type == MsgType.HEARTBEAT and isinstance(obj, Heartbeat):
        return _HEARTBEAT.pack(obj.session_id)
    if msg_type == MsgType.HEARTBEAT_RESP and isinstance(obj, HeartbeatResp):
        return _HEARTBEAT_RESP.pack(obj.session_id, obj.uptime_ms, obj.emergency_level, obj.session_active)
    if msg_type == MsgType.ACK and isinstance(obj, Ack):
        return _ACK.pack(obj.acked_seq, obj.cmd_id, obj.status)
    if msg_type == MsgType.NACK and isinstance(obj, Nack):
        return _NACK.pack(obj.acked_seq, obj.cmd_id, obj.error_code, obj.detail)
    if msg_type == MsgType.SET_OUTPUT and isinstance(obj, SetOutput):
        return _SET_OUTPUT.pack(obj.output_id, obj.value, obj.cmd_id)
    if msg_type == MsgType.SET_LED and isinstance(obj, SetLed):
        return _SET_LED.pack(obj.ring, obj.effect, obj.r, obj.g, obj.b, obj.cmd_id)
    if msg_type == MsgType.STATUS and isinstance(obj, Status):
        counts = tuple(int(c) for c in obj.joint_counts)
        return _STATUS.pack(
            obj.uptime_ms, obj.state, obj.emergency_level, obj.emergency_latched,
            obj.calibrated, obj.session_active, obj.stepper_enabled,
            obj.io_inputs, obj.io_outputs, *counts, obj.fault_flags,
        )
    if msg_type == MsgType.INFO and isinstance(obj, Info):
        return _INFO.pack(
            _pack_ascii(obj.model, 16, "model"),
            _pack_ascii(obj.serial, 16, "serial"),
            _pack_ascii(obj.mfg_date, 10, "mfg_date", exact=True),
            _pack_ascii(obj.mfg_place, 16, "mfg_place"),
            obj.fw_major, obj.fw_minor, obj.fw_patch,
            obj.proto_version, obj.calibrated, obj.emergency_level,
        )
    if msg_type == MsgType.EMERGENCY_EVENT and isinstance(obj, EmergencyEvent):
        return _EMERGENCY_EVENT.pack(obj.level, obj.latched, obj.source, obj.uptime_ms)
    if msg_type == MsgType.CALIBRATION_DATA and isinstance(obj, CalibrationData):
        return _encode_calibration_data(obj)
    if msg_type == MsgType.SERVO_SCAN_RESP and isinstance(obj, ServoScanResp):
        # `SERVO_SCAN_RESP` también se **codifica** (no solo se decodifica): así el *fake* de firmware
        # y las pruebas de conformidad pueden construir la respuesta con el mismo camino que el robot,
        # y el contrato es simétrico (`D-80`).
        return encode_servo_scan(obj.count, obj.entries)
    if msg_type == MsgType.PROGRAM_UPLOAD_BEGIN and isinstance(obj, ProgramUploadBegin):
        return _UPLOAD_BEGIN.pack(
            obj.program_id,
            obj.instruction_count,
            obj.loop_count,
            obj.payload_len,
            obj.crc32,
            obj.cmd_id,
        )
    if msg_type == MsgType.PROGRAM_UPLOAD_CHUNK and isinstance(obj, ProgramUploadChunk):
        if len(obj.data) > MAX_CHUNK_BYTES:
            raise ProtocolError(
                ErrorCode.BAD_LENGTH,
                f"el bloque de programa admite {MAX_CHUNK_BYTES} B como máximo, "
                f"se intentaron {len(obj.data)}",
            )
        return (
            _UPLOAD_CHUNK_HEAD.pack(obj.offset, len(obj.data), obj.cmd_id) + bytes(obj.data)
        )
    if msg_type == MsgType.PROGRAM_COMMIT and isinstance(obj, ProgramCommit):
        return _PROGRAM_COMMIT.pack(obj.program_id, obj.cmd_id)
    if msg_type == MsgType.PROGRAM_INFO and isinstance(obj, ProgramInfo):
        return _PROGRAM_INFO.pack(obj.valid, obj.slot, obj.program_id, obj.length, obj.crc32)
    if msg_type in (
        MsgType.RUN,
        MsgType.PAUSE,
        MsgType.RESUME,
        MsgType.STOP,
    ) and isinstance(obj, SimpleCommand):
        return _SIMPLE_COMMAND.pack(obj.cmd_id)
    raise ProtocolError(ErrorCode.INVALID_ARGUMENT, f"carga útil no soportada para tipo {int(msg_type):#04x}")


def decode_payload(msg_type: int, payload: bytes) -> object:
    """Decodifica la carga útil tipada de ``msg_type``."""

    try:
        if msg_type == MsgType.HELLO:
            return Hello(*_HELLO.unpack(payload))
        if msg_type == MsgType.HELLO_RESP:
            return HelloResp(*_HELLO_RESP.unpack(payload))
        if msg_type == MsgType.HEARTBEAT:
            return Heartbeat(*_HEARTBEAT.unpack(payload))
        if msg_type == MsgType.HEARTBEAT_RESP:
            return HeartbeatResp(*_HEARTBEAT_RESP.unpack(payload))
        if msg_type == MsgType.ACK:
            return Ack(*_ACK.unpack(payload))
        if msg_type == MsgType.NACK:
            return Nack(*_NACK.unpack(payload))
        if msg_type == MsgType.SET_OUTPUT:
            return SetOutput(*_SET_OUTPUT.unpack(payload))
        if msg_type == MsgType.SET_LED:
            return SetLed(*_SET_LED.unpack(payload))
        if msg_type == MsgType.STATUS:
            values = _STATUS.unpack(payload)
            return Status(*values[:9], tuple(values[9:15]), values[15])
        if msg_type == MsgType.INFO:
            values = _INFO.unpack(payload)
            model, serial, date, place = (_unpack_ascii(v) for v in values[:4])
            return Info(model, serial, date, place, *values[4:])
        if msg_type == MsgType.EMERGENCY_EVENT:
            return EmergencyEvent(*_EMERGENCY_EVENT.unpack(payload))
        if msg_type == MsgType.SERVO_SCAN_RESP:
            return _decode_servo_scan(payload)
        if msg_type == MsgType.CALIBRATION_DATA:
            return _decode_calibration_data(payload)
        if msg_type == MsgType.PROGRAM_UPLOAD_BEGIN:
            return ProgramUploadBegin(*_UPLOAD_BEGIN.unpack(payload))
        if msg_type == MsgType.PROGRAM_UPLOAD_CHUNK:
            offset, length, cmd_id = _UPLOAD_CHUNK_HEAD.unpack_from(payload, 0)
            data = payload[_UPLOAD_CHUNK_HEAD.size :]
            if len(data) != length:
                raise ProtocolError(
                    ErrorCode.BAD_LENGTH,
                    f"el bloque declara {length} B y trae {len(data)}",
                )
            return ProgramUploadChunk(offset=offset, data=data, cmd_id=cmd_id)
        if msg_type == MsgType.PROGRAM_COMMIT:
            return ProgramCommit(*_PROGRAM_COMMIT.unpack(payload))
        if msg_type == MsgType.PROGRAM_INFO:
            return ProgramInfo(*_PROGRAM_INFO.unpack(payload))
        if msg_type in (MsgType.RUN, MsgType.PAUSE, MsgType.RESUME, MsgType.STOP):
            (cmd_id,) = _SIMPLE_COMMAND.unpack(payload)
            return SimpleCommand(cmd_id=cmd_id)
    except struct.error as exc:
        raise ProtocolError(ErrorCode.BAD_LENGTH, f"carga útil con tamaño incorrecto: {exc}") from exc
    return payload

@dataclass(frozen=True)
class EmergencyEvent:
    level: int
    latched: int
    source: int
    uptime_ms: int


@dataclass(frozen=True)
class CalibrationJoint:
    min_counts: int
    max_counts: int
    zero_offset: int
    sign: int


def calibration_servo_ids(data: "CalibrationData") -> tuple[int, ...]:
    """IDs de servo por eje, o ``(0,) * 6`` si el robot no los tiene provisionados."""
    ids = tuple(int(value) for value in data.servo_ids)
    return ids if len(ids) == CAL_JOINT_COUNT else (0,) * CAL_JOINT_COUNT


def calibration_scale(data: "CalibrationData") -> tuple[int, ...]:
    """``counts_per_rev`` por eje; ``0`` significa «escala sin ratificar» (`CAL-04`)."""
    scale = tuple(int(value) for value in data.counts_per_rev)
    return scale if len(scale) == CAL_JOINT_COUNT else (CAL_SCALE_UNRATIFIED,) * CAL_JOINT_COUNT


@dataclass(frozen=True)
class CalibrationData:
    """Bloque de calibración que devuelve el robot (`CALIBRATION_DATA`, 66 B en v2).

    ``servo_ids`` y ``counts_per_rev`` son **obligatorios** a propósito: sin ellos, un cliente
    antiguo podría enviar ceros sin enterarse de que está dejando al robot sin IDs de servo ni
    escala (`D-77`). ``counts_per_rev = 0`` significa «escala sin ratificar».
    """

    calibrated: int
    joints: tuple[CalibrationJoint, ...]
    servo_ids: tuple[int, ...]
    counts_per_rev: tuple[int, ...]
    version: int = 2
    block_crc32: int = 0

    def __post_init__(self) -> None:
        if len(self.joints) != CAL_JOINT_COUNT:
            raise ProtocolError(
                ErrorCode.INVALID_ARGUMENT, f"calibración debe tener {CAL_JOINT_COUNT} ejes"
            )
        if len(self.servo_ids) != CAL_JOINT_COUNT:
            raise ProtocolError(
                ErrorCode.INVALID_ARGUMENT, f"servo_ids debe tener {CAL_JOINT_COUNT} valores"
            )
        if len(self.counts_per_rev) != CAL_JOINT_COUNT:
            raise ProtocolError(
                ErrorCode.INVALID_ARGUMENT, f"counts_per_rev debe tener {CAL_JOINT_COUNT} valores"
            )


@dataclass(frozen=True)
class ServoScanEntry:
    """Un servo que respondió al barrido: su ID en el bus, su modelo y su posición ahora mismo."""

    servo_id: int
    model: int
    position: int


@dataclass(frozen=True)
class ServoScanResp:
    """Respuesta de `SERVO_SCAN`: **qué servos están transmitiendo** y dónde están.

    ``entries`` viene en el orden en que el firmware los encontró (IDs ascendentes). ``position``
    puede ser el centinela de «sin lectura» si el servo respondió al `ping` pero no a la lectura.
    """

    count: int
    entries: tuple[ServoScanEntry, ...]

    def ids(self) -> tuple[int, ...]:
        return tuple(entry.servo_id for entry in self.entries)


# --- E6: subida y ejecución de programas ---------------------------------------------------


@dataclass(frozen=True)
class ProgramUploadBegin:
    """Abre una subida: describe el programa completo **antes** de enviar bytes (MEM-03).

    El firmware comprueba aquí que el programa cabe en la ranura y que los números de la
    cabecera son coherentes; así un programa imposible se rechaza sin gastar la subida entera.
    """

    program_id: int
    instruction_count: int
    loop_count: int
    payload_len: int
    crc32: int
    cmd_id: int


@dataclass(frozen=True)
class ProgramUploadChunk:
    """Bloque de bytes del programa. ``offset`` es absoluto dentro del flujo de instrucciones."""

    offset: int
    data: bytes
    cmd_id: int


@dataclass(frozen=True)
class ProgramCommit:
    """Pide al firmware verificar el CRC del programa recibido y activarlo (staging A/B)."""

    program_id: int
    cmd_id: int


@dataclass(frozen=True)
class ProgramInfo:
    """Lo que el robot dice tener almacenado. ``valid = 0`` significa "sin programa válido"."""

    valid: int
    slot: int
    program_id: int
    length: int
    crc32: int


@dataclass(frozen=True)
class SimpleCommand:
    """``RUN``/``PAUSE``/``RESUME``/``STOP``: la carga útil es solo el ``cmd_id``."""

    cmd_id: int
