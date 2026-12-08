"""Typed errors shared by the transport and the future public API.

Each error carries the stable ``error_code`` from the protocol catalogue so the system
log, the GUI and the Python/C++ libraries all speak about the same failure. Never
swallow a firmware rejection: a NACK always becomes one of these exceptions.
"""

from __future__ import annotations

from reddobotics_protocol.codec import ErrorCode

__all__ = [
    "RobotError",
    "TransportError",
    "TimeoutError_",
    "HandshakeError",
    "BusyError",
    "NoSessionError",
    "EmergencyActiveError",
    "NotCalibratedError",
    "OutOfLimitsError",
    "InvalidArgumentError",
    "HardwareFaultError",
    "EepromError",
    "ProgramInvalidError",
    "NotImplementedError_",
    "UnknownCommandError",
    "ProtocolRejectedError",
    "error_for_code",
]


class RobotError(Exception):
    """Base class for every error raised by the transport/API."""

    def __init__(self, message: str, error_code: int | None = None, detail: int = 0) -> None:
        super().__init__(message)
        self.error_code = error_code
        self.detail = detail


class TransportError(RobotError):
    """The link is not usable: port closed, write failed, unexpected silence."""


class TimeoutError_(RobotError):
    """The firmware did not answer inside the configured timeout."""


class HandshakeError(RobotError):
    """HELLO was rejected or the response could not be trusted."""


class ProtocolRejectedError(RobotError):
    """The firmware answered NACK with a code that has no dedicated class."""


class BusyError(ProtocolRejectedError):
    """Another session already holds the robot."""


class NoSessionError(ProtocolRejectedError):
    """The command needs a session and there is none."""


class EmergencyActiveError(ProtocolRejectedError):
    """The command was refused because the emergency input is active/latched."""


class NotCalibratedError(ProtocolRejectedError):
    """The command needs a valid calibration and the robot has none."""


class OutOfLimitsError(ProtocolRejectedError):
    """The target is outside the physical or calibrated limits."""


class InvalidArgumentError(ProtocolRejectedError):
    """The firmware rejected an argument as out of contract."""


class HardwareFaultError(ProtocolRejectedError):
    """Driver/bus/polarity fault (for example HW-05 still unmeasured)."""


class EepromError(ProtocolRejectedError):
    """Read/write/CRC failure on the AT24C256."""


class ProgramInvalidError(ProtocolRejectedError):
    """The stored program is corrupt or not executable."""


class NotImplementedError_(ProtocolRejectedError):
    """Valid command that this firmware stage does not implement yet."""


class UnknownCommandError(ProtocolRejectedError):
    """The firmware does not know that message type."""


_CODE_TO_EXCEPTION: dict[int, type[ProtocolRejectedError]] = {
    int(ErrorCode.EMERGENCY_ACTIVE): EmergencyActiveError,
    int(ErrorCode.NOT_CALIBRATED): NotCalibratedError,
    int(ErrorCode.OUT_OF_LIMITS): OutOfLimitsError,
    int(ErrorCode.BUSY): BusyError,
    int(ErrorCode.HARDWARE_FAULT): HardwareFaultError,
    int(ErrorCode.EEPROM_ERROR): EepromError,
    int(ErrorCode.NO_SESSION): NoSessionError,
    int(ErrorCode.INVALID_ARGUMENT): InvalidArgumentError,
    int(ErrorCode.PROGRAM_INVALID): ProgramInvalidError,
    int(ErrorCode.NOT_IMPLEMENTED): NotImplementedError_,
    int(ErrorCode.UNKNOWN_COMMAND): UnknownCommandError,
}


def error_for_code(error_code: int, message: str = "", detail: int = 0) -> ProtocolRejectedError:
    """Build the typed exception for a firmware NACK ``error_code``.

    ``NOT_CALIBRATED``, ``EMERGENCY_ACTIVE``, ``OUT_OF_LIMITS``, ``TRANSPORT_LOST`` and
    ``PROGRAM_INVALID`` are the classes the public API promises; anything else falls back
    to ``ProtocolRejectedError`` while keeping the numeric code.
    """
    cls = _CODE_TO_EXCEPTION.get(int(error_code), ProtocolRejectedError)
    name = ErrorCode(int(error_code)).name if int(error_code) in set(ErrorCode) else str(error_code)
    return cls(message or f"firmware refused the command ({name})", error_code=error_code, detail=detail)
