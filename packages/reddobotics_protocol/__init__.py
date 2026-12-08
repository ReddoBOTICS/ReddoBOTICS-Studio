"""Contrato compartido del protocolo ReddoBOTICS Studio v1.

Uso previsto por la GUI y por el *fake* de firmware (E3)::

    from reddobotics_protocol import MsgType, encode_frame, encode_payload, Hello

    frame = encode_frame(MsgType.HELLO, seq=1, payload=encode_payload(MsgType.HELLO, Hello()))
"""

from .codec import (
    CRC_SIZE,
    FLAG_ACK_REQ,
    FLAG_ERROR,
    FLAG_EVENT,
    FLAG_RESERVED_MASK,
    FLAG_RESPONSE,
    HEADER_SIZE,
    MAX_FRAME,
    MAX_PAYLOAD,
    PROTO_VERSION,
    SOF,
    ErrorCode,
    Frame,
    FrameParser,
    MsgType,
    ProtocolError,
    crc16_ccitt_false,
    crc32_iso_hdlc,
    decode_frame,
    encode_frame,
)
from .messages import (
    CALIBRATION_PAYLOAD_SIZE,
    CALIBRATION_WRITE_PAYLOAD_SIZE,
    CAL_JOINT_COUNT,
    CAL_SCALE_UNRATIFIED,
    MAX_CHUNK_BYTES,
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
    ServoScanEntry,
    ServoScanResp,
    SetLed,
    SetOutput,
    SimpleCommand,
    Status,
    calibration_scale,
    calibration_servo_ids,
    decode_calibration_write,
    decode_payload,
    encode_calibration_write,
    encode_payload,
    encode_servo_scan,
)

__all__ = [
    "CALIBRATION_PAYLOAD_SIZE", "CALIBRATION_WRITE_PAYLOAD_SIZE", "CAL_JOINT_COUNT",
    "CAL_SCALE_UNRATIFIED",
    "CRC_SIZE", "FLAG_ACK_REQ", "FLAG_ERROR", "FLAG_EVENT", "FLAG_RESERVED_MASK",
    "FLAG_RESPONSE", "HEADER_SIZE", "MAX_CHUNK_BYTES", "MAX_FRAME", "MAX_PAYLOAD",
    "PROTO_VERSION", "SOF",
    "Ack", "CalibrationData", "CalibrationJoint", "EmergencyEvent", "ErrorCode", "Frame",
    "FrameParser", "Heartbeat", "HeartbeatResp", "Hello", "HelloResp", "Info", "MsgType",
    "Nack", "ProgramCommit", "ProgramInfo", "ProgramUploadBegin", "ProgramUploadChunk",
    "ProtocolError", "ServoScanEntry", "ServoScanResp", "SetLed", "SetOutput", "SimpleCommand",
    "Status", "calibration_scale",
    "calibration_servo_ids", "crc16_ccitt_false",
    "crc32_iso_hdlc", "decode_calibration_write", "decode_frame", "decode_payload",
    "encode_calibration_write", "encode_frame", "encode_payload", "encode_servo_scan",
]
