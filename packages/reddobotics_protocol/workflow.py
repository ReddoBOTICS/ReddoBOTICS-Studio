"""Workflow binary format for ReddoBOTICS Studio (firmware-side sequence container).

Source of truth: ``docs/architecture/workflow_format.md``. This module implements
that document literally; it does not extend it. Any change to the byte layout
requires a documentation change plus a ``format_version`` bump.

Layout
------
Program = 32-byte header + N x 24-byte instructions + payload area + CRC32.

Header (32 bytes, ``<4sHHIHHII8s``, little endian)::

    magic             4s   "RBWF"
    format_version    u16  1
    header_size       u16  32
    program_id        u32
    instruction_count u16  1..489
    loop_count        u16  0 = no repetition, 0xFFFF = infinite
    payload_len       u32
    crc32             u32  over instructions + payload area
    reserved          8s   zero filled

Instruction (24 bytes, ``<BBHI16s``)::

    opcode     u8
    flags      u8   0, or bit0 = EXPLICIT_INFINITE
    size       u16  24
    arg        u32  generic argument (ms / speed / loop counter)
    payload    16s  opcode specific, zero filled

Instruction count limits
------------------------
``workflow_format.md`` gives the header field as ``u16`` but fixes the active
program slot at 11776 bytes. With 32-byte header + 24-byte instructions and a
16-byte payload area the slot holds 489 instructions, so this module enforces
489 (the physical limit) and documents the discrepancy in the QA matrix instead
of silently accepting programs the firmware cannot store.

Units
-----
``arg`` for ``WAIT_MS`` / ``WAIT_INPUT`` is milliseconds, for ``STEPPER_MOVE_REL``
it is steps per second. ``MOVE_JOINTS_SYNC`` payload holds six raw servo counts
as signed 16-bit integers, matching the protocol's joint representation.
"""

from __future__ import annotations

import struct
import zlib
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Iterable, Sequence

HEADER_MAGIC = b"RBWF"
FORMAT_VERSION = 1
HEADER_SIZE = 32
INSTRUCTION_SIZE = 24
PAYLOAD_AREA_SIZE = 16
JOINT_COUNT = 6

#: Active program slot in EEPROM, taken from ``docs/architecture/eeprom_layout.md``.
PROGRAM_SLOT_SIZE = 11_776
MAX_INSTRUCTIONS = 489
MAX_LOOP_DEPTH = 4

COUNTS_MIN = 0
COUNTS_MAX = 4095

LOOP_INFINITE = 0xFFFF

#: Salidas digitales del contrato (`workflow_format.md` §3, instrucción `OUTPUT_SET`). Viven aquí
#: —y no en cada consumidor— porque son parte del formato: la GUI, el editor por bloques y las
#: pruebas tienen que hablar de la **misma** salida del gripper.
OUTPUT_OUT1 = 1
OUTPUT_OUT2 = 2
OUTPUT_GRIPPER = 3
OUTPUT_IDS = (OUTPUT_OUT1, OUTPUT_OUT2, OUTPUT_GRIPPER)


class WorkflowError(ValueError):
    """Raised when a program violates the frozen workflow contract."""


class Opcode(IntEnum):
    """Instruction opcodes from ``workflow_format.md`` §3."""

    MOVE_JOINTS_SYNC = 0x01
    WAIT_MS = 0x02
    OUTPUT_SET = 0x03
    WAIT_INPUT = 0x04
    STEPPER_MOVE_REL = 0x05
    LED_STATIC = 0x06
    LOOP_START = 0x07
    LOOP_END = 0x08
    END = 0x09


OPCODE_NAMES: dict[int, str] = {int(op): op.name for op in Opcode}

#: Instruction flags. The contract only requires an explicit marker so that a
#: zero in ``arg`` is never mistaken for "infinite" without the user asking.
INF_EXPLICIT = 0x01
KNOWN_FLAGS = INF_EXPLICIT

_INSTRUCTION = struct.Struct("<BBHI16s")
assert _INSTRUCTION.size == INSTRUCTION_SIZE

_JOINT_PAYLOAD = struct.Struct("<6h")
assert _JOINT_PAYLOAD.size <= PAYLOAD_AREA_SIZE


@dataclass(frozen=True)
class Instruction:
    """One 24-byte workflow instruction.

    ``arg`` and ``payload`` semantics are per opcode; use the ``make_*`` helpers
    instead of building instructions by hand so validation stays in one place.
    """

    opcode: Opcode
    arg: int = 0
    payload: bytes = b""
    flags: int = 0

    def __post_init__(self) -> None:
        if not isinstance(self.opcode, Opcode):
            raise WorkflowError(f"opcode must be an Opcode, got {type(self.opcode)!r}")
        if not 0 <= self.arg <= 0xFFFFFFFF:
            raise WorkflowError(f"arg out of u32 range: {self.arg}")
        if self.flags & ~KNOWN_FLAGS:
            raise WorkflowError(f"unknown instruction flags: 0x{self.flags:02X}")
        if len(self.payload) > PAYLOAD_AREA_SIZE:
            raise WorkflowError(
                f"payload is {len(self.payload)} bytes, limit is {PAYLOAD_AREA_SIZE}"
            )
        if self.opcode is Opcode.MOVE_JOINTS_SYNC and len(self.payload) < _JOINT_PAYLOAD.size:
            raise WorkflowError(
                "MOVE_JOINTS_SYNC payload must carry 12 bytes (6 x i16 raw counts)"
            )

    def encode(self) -> bytes:
        padded = self.payload.ljust(PAYLOAD_AREA_SIZE, b"\x00")
        return _INSTRUCTION.pack(
            int(self.opcode), self.flags, INSTRUCTION_SIZE, self.arg, padded
        )

    @classmethod
    def decode(cls, raw: bytes) -> "Instruction":
        if len(raw) != INSTRUCTION_SIZE:
            raise WorkflowError(
                f"instruction must be {INSTRUCTION_SIZE} bytes, got {len(raw)}"
            )
        opcode_raw, flags, size, arg, payload = _INSTRUCTION.unpack(raw)
        if size != INSTRUCTION_SIZE:
            raise WorkflowError(f"instruction size field is {size}, expected {INSTRUCTION_SIZE}")
        try:
            opcode = Opcode(opcode_raw)
        except ValueError as exc:
            raise WorkflowError(f"unknown opcode 0x{opcode_raw:02X}") from exc
        # Keep the full 16-byte payload so padding can be validated later; the
        # ``joints()`` helper reads only the first 12 bytes for MOVE_JOINTS_SYNC.
        return cls(opcode=opcode, arg=arg, payload=payload, flags=flags)

    def joints(self) -> tuple[int, ...]:
        """Return the six raw counts of a ``MOVE_JOINTS_SYNC`` instruction."""
        if self.opcode is not Opcode.MOVE_JOINTS_SYNC:
            raise WorkflowError(f"{self.opcode.name} carries no joint targets")
        return _JOINT_PAYLOAD.unpack_from(self.payload, 0)


def move_joints_sync(counts: Sequence[int], duration_ms: int) -> Instruction:
    """Coordinated six-axis move; ``duration_ms`` is the interpolation window."""
    values = tuple(int(c) for c in counts)
    if len(values) != JOINT_COUNT:
        raise WorkflowError(f"MOVE_JOINTS_SYNC needs {JOINT_COUNT} counts, got {len(values)}")
    for index, value in enumerate(values):
        if not COUNTS_MIN <= value <= COUNTS_MAX:
            raise WorkflowError(
                f"joint {index + 1} count {value} outside raw range "
                f"{COUNTS_MIN}..{COUNTS_MAX}"
            )
    if not 1 <= duration_ms <= 60_000:
        raise WorkflowError(f"duration_ms out of 1..60000, got {duration_ms}")
    return Instruction(Opcode.MOVE_JOINTS_SYNC, arg=int(duration_ms), payload=_JOINT_PAYLOAD.pack(*values))


def wait_ms(duration_ms: int) -> Instruction:
    if not 1 <= duration_ms <= 600_000:
        raise WorkflowError(f"wait_ms out of 1..600000, got {duration_ms}")
    return Instruction(Opcode.WAIT_MS, arg=int(duration_ms))


def output_set(output_id: int, level: int) -> Instruction:
    """OUT1=1, OUT2=2, GRIPPER_OUT=3 (see workflow_format.md §3)."""
    if output_id not in OUTPUT_IDS:
        raise WorkflowError(
            f"output_id must be 1 (OUT1), 2 (OUT2) or 3 (GRIPPER_OUT): {output_id}"
        )
    if level not in (0, 1):
        raise WorkflowError(f"level must be 0 or 1, got {level}")
    return Instruction(Opcode.OUTPUT_SET, arg=0, payload=bytes((output_id, level)))


def wait_input(
    input_id: int,
    expected_level: int,
    timeout_ms: int,
    explicit_infinite: bool = False,
) -> Instruction:
    """Wait for IN1=1, IN2=2 or GRIPPER_IN=3 to reach ``expected_level``.

    The contract requires a timeout. An unbounded wait is only representable when
    the caller passes ``explicit_infinite=True``; the validator will otherwise
    reject a zero timeout.
    """
    if input_id not in (1, 2, 3):
        raise WorkflowError(f"input_id must be 1 (IN1), 2 (IN2) or 3 (GRIPPER_IN): {input_id}")
    if expected_level not in (0, 1):
        raise WorkflowError(f"expected_level must be 0 or 1, got {expected_level}")
    if explicit_infinite:
        arg = 0
        flags = INF_EXPLICIT
    else:
        if not 1 <= timeout_ms <= 600_000:
            raise WorkflowError(f"timeout_ms out of 1..600000, got {timeout_ms}")
        arg = int(timeout_ms)
        flags = 0
    return Instruction(
        Opcode.WAIT_INPUT,
        arg=arg,
        payload=bytes((input_id, expected_level)),
        flags=flags,
    )


def stepper_move_rel(steps: int, speed_steps_s: int) -> Instruction:
    """Relative stepper move. ``speed_steps_s`` must be positive (direction is in ``steps``)."""
    if not -2_147_483_648 <= steps <= 2_147_483_647:
        raise WorkflowError(f"steps out of i32 range: {steps}")
    if steps == 0:
        raise WorkflowError("steps must be non-zero")
    if not 1 <= speed_steps_s <= 20_000:
        raise WorkflowError(f"speed_steps_s out of 1..20000, got {speed_steps_s}")
    return Instruction(
        Opcode.STEPPER_MOVE_REL,
        arg=int(speed_steps_s),
        payload=struct.pack("<i", int(steps)),
    )


def led_static(ring: int, effect: int, red: int, green: int, blue: int) -> Instruction:
    """Static RGB request. Brightness stays fixed at 50 % in firmware."""
    if ring not in (0, 1, 2):
        raise WorkflowError(f"ring must be 0 (lower), 1 (upper) or 2 (both): {ring}")
    if effect != 0:
        raise WorkflowError(f"only static effect 0 is allowed in v1: {effect}")
    for name, value in (("red", red), ("green", green), ("blue", blue)):
        if not 0 <= value <= 255:
            raise WorkflowError(f"{name} out of u8 range: {value}")
    return Instruction(
        Opcode.LED_STATIC,
        arg=0,
        payload=bytes((ring, effect, red, green, blue)),
    )


def loop_start(count: int, explicit_infinite: bool = False) -> Instruction:
    """Begin a bounded loop.

    ``count`` 1..65534 repeats that many times. ``0`` or ``0xFFFF`` mean infinite
    and require ``explicit_infinite=True`` so an accidental zero cannot create an
    endless program.
    """
    if count == 0 or count == LOOP_INFINITE:
        if not explicit_infinite:
            raise WorkflowError(
                "infinite loop requested without explicit_infinite=True"
            )
        flags = INF_EXPLICIT
        arg = LOOP_INFINITE
    else:
        if not 1 <= count < LOOP_INFINITE:
            raise WorkflowError(f"loop count out of range: {count}")
        flags = 0
        arg = int(count)
    return Instruction(Opcode.LOOP_START, arg=arg, flags=flags)


def loop_end() -> Instruction:
    return Instruction(Opcode.LOOP_END)


def end() -> Instruction:
    return Instruction(Opcode.END)


@dataclass(frozen=True)
class ProgramHeader:
    """Decoded 32-byte program header (does not validate the instruction stream)."""

    magic: bytes
    format_version: int
    header_size: int
    program_id: int
    instruction_count: int
    loop_count: int
    payload_len: int
    crc32: int
    reserved: bytes

    @property
    def magic_ok(self) -> bool:
        return self.magic == HEADER_MAGIC


_HEADER = struct.Struct("<4sHHIHHII8s")
assert _HEADER.size == HEADER_SIZE


@dataclass(frozen=True)
class Program:
    """A complete workflow program as stored in one EEPROM slot."""

    program_id: int
    instructions: tuple[Instruction, ...]
    loop_count: int = 0
    format_version: int = FORMAT_VERSION
    header_size: int = HEADER_SIZE

    def __post_init__(self) -> None:
        if not 1 <= self.program_id <= 0xFFFFFFFF:
            raise WorkflowError(f"program_id must be 1..2^32-1, got {self.program_id}")
        if not 1 <= len(self.instructions) <= MAX_INSTRUCTIONS:
            raise WorkflowError(
                f"instruction_count must be 1..{MAX_INSTRUCTIONS}, got {len(self.instructions)}"
            )

    def instructions_payload(self) -> bytes:
        """Flujo de instrucciones (sin cabecera). Es lo que cubre el CRC32 del programa."""
        return b"".join(instruction.encode() for instruction in self.instructions)

    def header(self) -> ProgramHeader:
        """Cabecera calculada del programa, sin serializar. Fuente única del CRC y las longitudes.

        La subida (`PROGRAM_UPLOAD_BEGIN`) necesita exactamente estos números antes de enviar
        bytes, así que se calculan aquí y no en el cliente: si el contrato cambia, cambia en un
        solo sitio.
        """
        payload = self.instructions_payload()
        return ProgramHeader(
            magic=HEADER_MAGIC,
            format_version=self.format_version,
            header_size=self.header_size,
            program_id=self.program_id,
            instruction_count=len(self.instructions),
            loop_count=self.loop_count,
            payload_len=len(payload),
            crc32=zlib.crc32(payload) & 0xFFFFFFFF,
            reserved=b"\x00" * 8,
        )
        if not 0 <= self.loop_count <= 0xFFFF:
            raise WorkflowError(f"loop_count out of u16 range: {self.loop_count}")

    def encode(self) -> bytes:
        return encode_program(self)

    @classmethod
    def decode(cls, data: bytes) -> "Program":
        return decode_program(data)


def decode_header(data: bytes) -> ProgramHeader:
    """Read the header only; useful to inspect a slot before trusting its body."""
    if len(data) < HEADER_SIZE:
        raise WorkflowError(
            f"program shorter than header: {len(data)} < {HEADER_SIZE} bytes"
        )
    return ProgramHeader(*_HEADER.unpack_from(data, 0))


def encode_program(program: Program) -> bytes:
    """Serialize a program after validating it. Never emits an invalid image."""
    validate_program(program)
    payload = b"".join(instruction.encode() for instruction in program.instructions)
    header = _HEADER.pack(
        HEADER_MAGIC,
        program.format_version,
        program.header_size,
        program.program_id,
        len(program.instructions),
        program.loop_count,
        len(payload),
        zlib.crc32(payload) & 0xFFFFFFFF,
        b"\x00" * 8,
    )
    return header + payload


def _fail(index: int, message: str) -> WorkflowError:
    return WorkflowError(f"instruction #{index}: {message}")


def _check_padding(index: int, instruction: Instruction, used: int) -> None:
    """Unused payload bytes must be zero so images are byte-identical on rewrite."""
    if any(instruction.payload[used:]):
        raise _fail(index, f"{instruction.opcode.name} has non-zero padding after {used} bytes")


def _validate_instruction(index: int, instruction: Instruction) -> None:
    """Validate one instruction against ``workflow_format.md`` §3 operand ranges."""
    opcode = instruction.opcode
    if instruction.flags & ~KNOWN_FLAGS:
        raise _fail(index, f"unknown flags 0x{instruction.flags:02X}")

    if opcode is Opcode.MOVE_JOINTS_SYNC:
        if not 1 <= instruction.arg <= 60_000:
            raise _fail(index, f"duration_ms out of 1..60000: {instruction.arg}")
        if len(instruction.payload) < _JOINT_PAYLOAD.size:
            raise _fail(index, "payload shorter than 12 bytes")
        for joint, counts in enumerate(_JOINT_PAYLOAD.unpack_from(instruction.payload, 0)):
            if not COUNTS_MIN <= counts <= COUNTS_MAX:
                raise _fail(index, f"J{joint + 1} counts out of 0..4095: {counts}")
        _check_padding(index, instruction, _JOINT_PAYLOAD.size)
        return

    if opcode is Opcode.WAIT_MS:
        if not 1 <= instruction.arg <= 600_000:
            raise _fail(index, f"wait_ms out of 1..600000: {instruction.arg}")
        _check_padding(index, instruction, 0)
        return

    if opcode is Opcode.OUTPUT_SET:
        if instruction.flags:
            raise _fail(index, "OUTPUT_SET does not accept flags")
        if len(instruction.payload) < 2:
            raise _fail(index, "payload shorter than 2 bytes")
        output_id, value = instruction.payload[0], instruction.payload[1]
        if output_id not in (1, 2, 3):
            raise _fail(index, f"output_id must be 1..3: {output_id}")
        if value not in (0, 1):
            raise _fail(index, f"value must be 0 or 1: {value}")
        _check_padding(index, instruction, 2)
        return

    if opcode is Opcode.WAIT_INPUT:
        if len(instruction.payload) < 2:
            raise _fail(index, "payload shorter than 2 bytes")
        input_id, expected_level = instruction.payload[0], instruction.payload[1]
        if input_id not in (1, 2, 3):
            raise _fail(index, f"input_id must be 1..3: {input_id}")
        if expected_level not in (0, 1):
            raise _fail(index, f"expected_level must be 0 or 1: {expected_level}")
        if instruction.flags & INF_EXPLICIT:
            if instruction.arg not in (0, LOOP_INFINITE):
                raise _fail(index, "explicit infinite wait needs arg 0 or 0xFFFF")
        elif not 1 <= instruction.arg <= 600_000:
            raise _fail(index, f"timeout_ms out of 1..600000: {instruction.arg}")
        _check_padding(index, instruction, 2)
        return

    if opcode is Opcode.STEPPER_MOVE_REL:
        if len(instruction.payload) < 4:
            raise _fail(index, "payload shorter than 4 bytes")
        steps = struct.unpack_from("<i", instruction.payload, 0)[0]
        if steps == 0:
            raise _fail(index, "steps must be non-zero")
        if not 1 <= instruction.arg <= 20_000:
            raise _fail(index, f"speed_steps_s out of 1..20000: {instruction.arg}")
        _check_padding(index, instruction, 4)
        return

    if opcode is Opcode.LED_STATIC:
        if instruction.arg != 0:
            raise _fail(index, "LED_STATIC arg must be 0")
        if len(instruction.payload) < 5:
            raise _fail(index, "payload shorter than 5 bytes")
        ring, effect = instruction.payload[0], instruction.payload[1]
        if ring not in (0, 1, 2):
            raise _fail(index, f"ring must be 0..2: {ring}")
        if effect != 0:
            raise _fail(index, f"only static effect 0 is allowed in v1: {effect}")
        _check_padding(index, instruction, 5)
        return

    if opcode is Opcode.LOOP_START:
        if instruction.flags & INF_EXPLICIT:
            if instruction.arg not in (0, LOOP_INFINITE):
                raise _fail(index, "explicit infinite loop needs arg 0 or 0xFFFF")
        elif not 1 <= instruction.arg <= 0xFFFF:
            raise _fail(index, f"loop count out of 1..65535: {instruction.arg}")
        _check_padding(index, instruction, 0)
        return

    if opcode in (Opcode.LOOP_END, Opcode.END):
        if instruction.arg != 0 or instruction.flags:
            raise _fail(index, f"{opcode.name} takes no argument or flags")
        _check_padding(index, instruction, 0)
        return

    raise _fail(index, f"opcode {opcode.name} not validated")  # pragma: no cover


def validate_program(program: Program) -> None:
    """Full structural and operand validation before encoding or executing."""
    instructions = program.instructions
    for index, instruction in enumerate(instructions):
        _validate_instruction(index, instruction)

    depth = 0
    for index, instruction in enumerate(instructions):
        if instruction.opcode is Opcode.LOOP_START:
            depth += 1
            if depth > MAX_LOOP_DEPTH:
                raise _fail(index, f"loop nesting deeper than {MAX_LOOP_DEPTH}")
        elif instruction.opcode is Opcode.LOOP_END:
            depth -= 1
            if depth < 0:
                raise _fail(index, "LOOP_END without matching LOOP_START")
    if depth != 0:
        raise WorkflowError(f"unbalanced loops: {depth} LOOP_START without LOOP_END")

    end_positions = [
        index
        for index, instruction in enumerate(instructions)
        if instruction.opcode is Opcode.END
    ]
    if len(end_positions) != 1:
        raise WorkflowError(
            f"program must contain exactly one END, found {len(end_positions)}"
        )
    if end_positions[0] != len(instructions) - 1:
        raise WorkflowError(
            f"END must be the last instruction, found at #{end_positions[0]}"
        )

    total = HEADER_SIZE + INSTRUCTION_SIZE * len(instructions)
    if total > PROGRAM_SLOT_SIZE:
        raise WorkflowError(
            f"program needs {total} bytes but slot holds {PROGRAM_SLOT_SIZE}"
        )


def decode_program(data: bytes) -> Program:
    """Parse and validate a stored image. Raises ``WorkflowError`` on any defect."""
    header = decode_header(data)
    if not header.magic_ok:
        raise WorkflowError(f"bad magic {header.magic!r}, expected {HEADER_MAGIC!r}")
    if header.format_version != FORMAT_VERSION:
        raise WorkflowError(
            f"unsupported format_version {header.format_version}, expected {FORMAT_VERSION}"
        )
    if header.header_size != HEADER_SIZE:
        raise WorkflowError(f"unexpected header_size {header.header_size}")
    if not 1 <= header.instruction_count <= MAX_INSTRUCTIONS:
        raise WorkflowError(f"instruction_count out of range: {header.instruction_count}")
    # workflow_format.md §1.1: payload_len counts instruction bytes only, so
    # payload_len == instruction_count * 24 and total size adds the 32-byte header.
    expected_payload = INSTRUCTION_SIZE * header.instruction_count
    if header.payload_len != expected_payload:
        raise WorkflowError(
            f"payload_len {header.payload_len} != {expected_payload} "
            "implied by instruction_count"
        )
    total = HEADER_SIZE + header.payload_len
    if len(data) < total:
        raise WorkflowError(f"truncated program: {len(data)} < {total} bytes")

    body = data[HEADER_SIZE:total]
    if zlib.crc32(body) & 0xFFFFFFFF != header.crc32:
        raise WorkflowError("CRC32 mismatch: program image is corrupt")

    instructions = tuple(
        Instruction.decode(body[offset : offset + INSTRUCTION_SIZE])
        for offset in range(0, len(body), INSTRUCTION_SIZE)
    )
    program = Program(
        program_id=header.program_id,
        instructions=instructions,
        loop_count=header.loop_count,
        format_version=header.format_version,
        header_size=header.header_size,
    )
    validate_program(program)
    return program
