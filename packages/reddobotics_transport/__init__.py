"""PC side of the HRV2 link: transport, typed errors and a session.

This package is deliberately independent from Qt so it can be used by the GUI, by the
``reddobotics`` developer library and by the test suite. It talks **only** through the
shared protocol contract in ``reddobotics_protocol``.
"""

from .errors import (
    BusyError,
    EepromError,
    EmergencyActiveError,
    HandshakeError,
    HardwareFaultError,
    InvalidArgumentError,
    NoSessionError,
    NotCalibratedError,
    NotImplementedError_,
    OutOfLimitsError,
    ProgramInvalidError,
    ProtocolRejectedError,
    RobotError,
    TimeoutError_,
    TransportError,
    UnknownCommandError,
    error_for_code,
)
from .executor import (
    MotionExecutor,
    calibration_from_protocol,
    calibration_scale,
    calibration_servo_ids,
    calibration_to_protocol,
)
from .ports import SerialPortInfo, list_serial_ports
from .session import RobotSession, SessionEvent, SessionState, TransportLostError
from .transport import (
    LoopbackTransport,
    SANDBOX_ENV,
    SerialTransport,
    Transport,
    serial_access_locked,
)

# Names promised by the public API contract (docs/architecture/ARCHITECTURE_PROPOSAL.md A7).
NotCalibrated = NotCalibratedError
EmergencyActive = EmergencyActiveError
OutOfLimits = OutOfLimitsError
ProgramInvalid = ProgramInvalidError

__all__ = [
    "BusyError",
    "EepromError",
    "EmergencyActive",
    "EmergencyActiveError",
    "HandshakeError",
    "HardwareFaultError",
    "InvalidArgumentError",
    "LoopbackTransport",
    "MotionExecutor",
    "NoSessionError",
    "NotCalibrated",
    "NotCalibratedError",
    "NotImplementedError_",
    "OutOfLimits",
    "OutOfLimitsError",
    "ProgramInvalid",
    "ProgramInvalidError",
    "ProtocolRejectedError",
    "RobotError",
    "RobotSession",
    "SerialTransport",
    "SerialPortInfo",
    "SessionEvent",
    "SessionState",
    "TimeoutError_",
    "Transport",
    "TransportError",
    "TransportLostError",
    "UnknownCommandError",
    "serial_access_locked",
    "calibration_from_protocol",
    "calibration_scale",
    "calibration_servo_ids",
    "calibration_to_protocol",
    "error_for_code",
    "list_serial_ports",
]
