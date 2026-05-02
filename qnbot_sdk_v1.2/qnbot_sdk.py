#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Qnbot Python SDK.

Revision: V1.2
Date: 20260306
Author: Hangzhou Qineng Robot Co., Ltd

Quick start:
- Install dependency: pip install pyserial
- Use as a library:
  - from qnbot_sdk import QnbotClient
  - with QnbotClient(port="/dev/tty.usbmodemXXXX") as client: ...
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple, Union
import queue
import struct
import threading
import time

try:
    import serial  # type: ignore
except Exception:  # pragma: no cover - not required for parsing only
    serial = None

# Protocol constants
# -----------------------------

# Legacy byte stream: 0xAA ... 0x55, XOR checksum
LEGACY_SOF = 0xAA
LEGACY_EOF = 0x55
LEGACY_PAYLOAD_LEN_BASE = 48
LEGACY_PAYLOAD_LEN_TORSO_IMU_QUAT = 88
LEGACY_PAYLOAD_LEN_TORSO_EXTRA_IMU_QUAT = 128
LEGACY_PAYLOAD_LENGTHS = (
    LEGACY_PAYLOAD_LEN_BASE,
    LEGACY_PAYLOAD_LEN_TORSO_IMU_QUAT,
    LEGACY_PAYLOAD_LEN_TORSO_EXTRA_IMU_QUAT,
)
LEGACY_FRAME_LENGTHS = tuple(length + 3 for length in LEGACY_PAYLOAD_LENGTHS)  # header + payload + checksum + tail

# QnTP protocol
QNTP_SOF = 0xA5
QNTP_VERSION = 0x01
QNTP_HEADER_SIZE = 8  # SOF + Version + MsgType + MsgClass + MsgId + Seq + Len(2)
QNTP_CRC_SIZE = 2
QNTP_MAX_PAYLOAD = 4096

# QnTP message types
QNTP_MSG_REQUEST = 0x01
QNTP_MSG_RESPONSE = 0x02
QNTP_MSG_NOTIFY = 0x03

# MsgClass (functional domain)
MSGCLASS_SYSTEM = 0x01
MSGCLASS_DEVICE_PROFILE = 0x02
MSGCLASS_TELEMETRY = 0x10
MSGCLASS_ENCODER = 0x81
MSGCLASS_IMU = 0x83
MSGCLASS_WIRELESS = 0x84

# MsgId
MSGID_SYSTEM_GET_VERSION = 0x01
MSGID_SYSTEM_GET_CAPS = 0x02
MSGID_SYSTEM_STATUS = 0x03
MSGID_SYSTEM_ENTER_DFU = 0x80
BATTERY_PERCENT_CHARGING = 0xFF


MSGID_ENCODER_GET_INFO = 0x01
MSGID_ENCODER_GET_INFO_LIST = 0x02
MSGID_ENCODER_GET_ZERO = 0x10
MSGID_ENCODER_SET_ZERO_HERE = 0x20
MSGID_ENCODER_SET_ZERO_VALUE = 0x21

MSGID_IMU_GET_INFO = 0x01
MSGID_IMU_GET_INFO_LIST = 0x02
MSGID_IMU_MAG_CALIBRATE = 0x10
MSGID_IMU_SET_OUTPUT_ENABLE = 0x20
MSGID_IMU_GET_OUTPUT_ENABLE = 0x21

MSGID_WIRELESS_GET_STATUS_INFO = 0x03
MSGID_WIRELESS_PAIR_START = 0x10
MSGID_WIRELESS_PAIR_CANCEL = 0x11
MSGID_WIRELESS_RESET = 0x12
MSGID_WIRELESS_ENTER_CONFIG = 0x13
MSGID_WIRELESS_EXIT_CONFIG = 0x14
MSGID_WIRELESS_SET_STREAM_CONFIG = 0x20
MSGID_WIRELESS_SET_PUSH_FREQ = 0x21
MSGID_WIRELESS_SET_PAIR_RESULT_INFO = 0x22

# Common status codes
STATUS_OK = 0x00
STATUS_BAD_PARAM = 0x01
STATUS_BUSY = 0x02
STATUS_NOT_READY = 0x03
STATUS_UNSUPPORTED = 0x04

# Wireless constants
WIRELESS_DEVICE_NAME_LEN = 32
WIRELESS_PAIR_RESULT_NONE = 0
WIRELESS_PAIR_RESULT_RUNNING = 1
WIRELESS_PAIR_RESULT_OK = 2
WIRELESS_PAIR_RESULT_TIMEOUT = 3
WIRELESS_PAIR_RESULT_CANCELED = 4
WIRELESS_PAIR_RESULT_ERROR = 5

WIRELESS_PAIR_STEP_IDLE = 0
WIRELESS_PAIR_STEP_PREPARE = 1
WIRELESS_PAIR_STEP_SET_NAME = 2
WIRELESS_PAIR_STEP_SET_ROLE = 3
WIRELESS_PAIR_STEP_REPREPARE = 4
WIRELESS_PAIR_STEP_SEND_CMD = 5
WIRELESS_PAIR_STEP_WAIT_PEER = 6
WIRELESS_PAIR_STEP_FINISHING = 7

WIRELESS_ROLE_MASTER = 0
WIRELESS_ROLE_SLAVE = 1
WIRELESS_ROLE_DIRECT_PAIR = 2

# Encoder unit conversion
ENCODER_TO_RADIAN_RATIO = 2.0 * 3.141592653589793 / 16384.0


# -----------------------------
# CRC16-CCITT (0x1021, init 0xFFFF)
# -----------------------------

_CRC16_TABLE: List[int] = []

def _init_crc16_table() -> None:
    """
    Initialize CRC16 lookup table (call once at module level).
    :return: None
    """
    poly = 0x1021
    for i in range(256):
        crc = i << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ poly) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
        _CRC16_TABLE.append(crc)

_init_crc16_table()


def crc16_ccitt(data: bytes) -> int:
    """
    Compute CRC16-CCITT checksum.
    :param data: byte sequence to compute
    :return: CRC16 checksum (0-65535)
    """
    crc = 0xFFFF
    for b in data:
        crc = ((crc << 8) ^ _CRC16_TABLE[((crc >> 8) ^ b) & 0xFF]) & 0xFFFF
    return crc


# -----------------------------
# Data structures
# -----------------------------

@dataclass
class TelemetrySnapshot:
    """
    Telemetry snapshot data (legacy).
    """
    protocol: str  # "legacy"
    timestamp: float
    joystick_left: List[int] = field(default_factory=lambda: [0, 0, 0, 0])
    joystick_right: List[int] = field(default_factory=lambda: [0, 0, 0, 0])
    arm_joint_left: List[int] = field(default_factory=lambda: [0] * 8)
    arm_joint_right: List[int] = field(default_factory=lambda: [0] * 8)
    arm_joint_left_rad: List[float] = field(default_factory=lambda: [0.0] * 8)
    arm_joint_right_rad: List[float] = field(default_factory=lambda: [0.0] * 8)
    torso_acc: List[float] = field(default_factory=lambda: [0.0] * 3)
    torso_gyro: List[float] = field(default_factory=lambda: [0.0] * 3)
    torso_quat: List[float] = field(default_factory=lambda: [0.0] * 4)
    extra_acc: List[float] = field(default_factory=lambda: [0.0] * 3)
    extra_gyro: List[float] = field(default_factory=lambda: [0.0] * 3)
    extra_quat: List[float] = field(default_factory=lambda: [0.0] * 4)
    format_version: int = 1


@dataclass
class QnTPFrame:
    """
    Parsed QnTP frame.
    """
    version: int
    msg_type: int
    msg_class: int
    msg_id: int
    seq: int
    payload: bytes
    raw: bytes


@dataclass
class SystemVersionInfo:
    """
    System.GetVersion response info.
    """
    status_code: int
    proto_major: int
    proto_minor: int
    device_type: int
    platform: int
    revision: int
    feature: int
    build: int
    battery_mv: int = 0
    battery_percent: int = 0
    wireless_link_state: int = 0
    serial: bytes = b""
    device_name: str = ""


@dataclass
class SystemCapabilities:
    """
    System.GetCapabilities response info.
    """
    status_code: int
    supported_class: bytes  # 32-byte bitmap


@dataclass
class SystemStatusInfo:
    """
    System.Status response info.
    """
    status_code: int
    battery_mv: int
    battery_percent: int
    wireless_link_state: int
    serial: bytes = b""
    device_name: str = ""


@dataclass
class EncoderInfo:
    """
    Encoder.GetInfo response info.
    """
    status_code: int
    channel_index: int
    encoder_id: int
    hw_version: int
    fw_version: int
    serial: bytes


@dataclass
class EncoderInfoEntry:
    """
    Encoder info list entry.
    """
    channel_index: int
    encoder_id: int
    hw_version: int
    fw_version: int
    serial: bytes


@dataclass
class EncoderInfoList:
    """
    Encoder.GetInfoList response info.
    """
    status_code: int
    entries: List[EncoderInfoEntry]


@dataclass
class EncoderZeroValue:
    """
    Encoder.GetZeroValue response info.
    """
    status_code: int
    channel_index: int
    zero_value: int


@dataclass
class EncoderSetZeroHereResult:
    """
    Encoder.SetZeroHere response info.
    """
    status_code: int
    channel_index: int
    zero_offset: int
    angle_raw: Optional[int] = None


@dataclass
class EncoderSetZeroValueResult:
    """
    Encoder.SetZeroValue response info.
    """
    status_code: int
    channel_index: int


@dataclass
class ImuInfo:
    """
    Imu.GetInfo response info.
    """
    status_code: int
    imu_index: int
    version: int


@dataclass
class ImuInfoEntry:
    """
    IMU info list entry.
    """
    imu_index: int
    version: int


@dataclass
class ImuInfoList:
    """
    Imu.GetInfoList response info.
    """
    status_code: int
    entries: List[ImuInfoEntry]


@dataclass
class ImuMagCalibrateResult:
    """
    Imu.MagCalibrate response info.
    """
    status_code: int
    action_echo: int
    imu_index: int
    state: int
    error_code: int


@dataclass
class ImuOutputEnableResult:
    """
    Imu.SetOutputEnable / Imu.GetOutputEnable response info.
    """
    status_code: int
    enable: int
    persisted: int
    capability_mask: int
    error_code: int
    reserved: int = 0


@dataclass
class WirelessStatusInfo:
    """
    Wireless.GetStatusInfo response info.
    """
    status_code: int
    pairing_busy: int
    pair_step: int
    pair_result: int
    in_config_mode: int
    link_state: int
    passthrough_enabled: int
    push_freq_option: int
    local_device_name: str = ""
    paired_device_name: str = ""


@dataclass
class WirelessCommandResult:
    """
    Generic response for Wireless action/set commands.
    """
    status_code: int


@dataclass
class WirelessPairWaitResult:
    """
    Wireless pairing wait result.
    """
    accepted_status: int
    final_status: WirelessStatusInfo
    elapsed_s: float


# -----------------------------
# Parsing tools
# -----------------------------


def _parse_telemetry_payload(payload: bytes, protocol: str) -> TelemetrySnapshot:
    """
    Parse telemetry payload into TelemetrySnapshot.
    :param payload: telemetry payload bytes
    :param protocol: protocol type ("legacy")
    :return: parsed telemetry snapshot
    """
    length = len(payload)
    if length not in LEGACY_PAYLOAD_LENGTHS:
        raise ValueError(f"unsupported payload length: {length}")

    snap = TelemetrySnapshot(protocol=protocol, timestamp=time.time())

    offset = 0
    snap.joystick_left = list(struct.unpack_from('<4h', payload, offset))
    offset += 8
    snap.joystick_right = list(struct.unpack_from('<4h', payload, offset))
    offset += 8
    snap.arm_joint_left = list(struct.unpack_from('<8h', payload, offset))
    offset += 16
    snap.arm_joint_right = list(struct.unpack_from('<8h', payload, offset))
    offset += 16

    snap.arm_joint_left_rad = [v * ENCODER_TO_RADIAN_RATIO for v in snap.arm_joint_left]
    snap.arm_joint_right_rad = [v * ENCODER_TO_RADIAN_RATIO for v in snap.arm_joint_right]

    if length == LEGACY_PAYLOAD_LEN_BASE:
        snap.format_version = 1
        return snap

    # Torso IMU (acceleration, angular velocity, quaternion)
    snap.format_version = 2
    snap.torso_acc = list(struct.unpack_from('<3f', payload, offset))
    offset += 12
    snap.torso_gyro = list(struct.unpack_from('<3f', payload, offset))
    offset += 12
    snap.torso_quat = list(struct.unpack_from('<4f', payload, offset))
    offset += 16

    if length == LEGACY_PAYLOAD_LEN_TORSO_IMU_QUAT:
        return snap

    # Extra IMU
    snap.format_version = 3
    snap.extra_acc = list(struct.unpack_from('<3f', payload, offset))
    offset += 12
    snap.extra_gyro = list(struct.unpack_from('<3f', payload, offset))
    offset += 12
    snap.extra_quat = list(struct.unpack_from('<4f', payload, offset))
    return snap


# -----------------------------
# Byte stream parser (legacy + QnTP)
# -----------------------------


class QnbotStreamParser:
    """Parse mixed byte stream that may contain both legacy and QnTP frames."""

    def __init__(
        self,
        max_qntp_payload: int = QNTP_MAX_PAYLOAD,
        protocol_mode: str = "auto",
    ):
        """
        Initialize parser.
        :param max_qntp_payload: max allowed QnTP payload length
        :param protocol_mode: parsing mode ("auto"|"legacy"|"qntp")
        """
        self.buffer = bytearray()
        self.max_qntp_payload = max_qntp_payload
        self.protocol_mode = protocol_mode
        if self.protocol_mode == "legacy":
            # Still allow parsing QnTP response frames in legacy mode to avoid request timeout
            self.protocol_mode = "auto"
        if self.protocol_mode not in ("auto", "qntp"):
            raise ValueError("protocol_mode only supports: auto | legacy | qntp")
        self.legacy_frame_lengths = sorted(LEGACY_FRAME_LENGTHS, reverse=True)
        self._legacy_preferred_len: Optional[int] = None
        self._legacy_preferred_failures = 0
        self._legacy_switch_threshold = 3
        self._stats = {
            "bytes_in": 0,
            "dropped_bytes": 0,
            "qntp_ok": 0,
            "legacy_ok": 0,
            "qntp_bad_version": 0,
            "qntp_len_invalid": 0,
            "qntp_crc_fail": 0,
            "legacy_checksum_fail": 0,
            "legacy_bad_tail": 0,
            "legacy_len_switch": 0,
            "resyncs": 0,
            "unknown_sof": 0,
        }

    def feed(self, data: bytes) -> List[Union[TelemetrySnapshot, QnTPFrame]]:
        """
        Feed byte stream and parse into frames.
        :param data: raw byte stream
        :return: list of parsed frames (telemetry or QnTP)
        """
        if data:
            self._stats["bytes_in"] += len(data)
            self.buffer.extend(data)
        frames: List[Union[TelemetrySnapshot, QnTPFrame]] = []
        while True:
            item = self._try_parse_one()
            if item is None:
                break
            frames.append(item)
        return frames

    def get_stats(self) -> Dict[str, int]:
        """
        Get parser statistics.
        :return: stats dictionary
        """
        return dict(self._stats)

    def _try_parse_one(self) -> Optional[Union[TelemetrySnapshot, QnTPFrame]]:
        """
        Try to parse one frame from the buffer.
        :return: parsed frame, or None (insufficient data)
        """
        def _try_qntp_at(index: int) -> Tuple[str, Optional[QnTPFrame], int]:
            """Return (status, frame, total_len). Status: valid/invalid/need_more"""
            if len(self.buffer) < index + QNTP_HEADER_SIZE:
                return "need_more", None, 0
            version = self.buffer[index + 1]
            if version != QNTP_VERSION:
                self._stats["qntp_bad_version"] += 1
                return "invalid", None, 0
            payload_len = struct.unpack_from('<H', self.buffer, index + 6)[0]
            if payload_len > self.max_qntp_payload:
                self._stats["qntp_len_invalid"] += 1
                return "invalid", None, 0
            total_len = QNTP_HEADER_SIZE + payload_len + QNTP_CRC_SIZE
            if len(self.buffer) < index + total_len:
                return "need_more", None, 0
            frame_bytes = bytes(self.buffer[index:index + total_len])
            crc_expected = struct.unpack_from('<H', frame_bytes, total_len - 2)[0]
            crc_calc = crc16_ccitt(frame_bytes[1:total_len - 2])
            if crc_calc != crc_expected:
                self._stats["qntp_crc_fail"] += 1
                return "invalid", None, 0
            msg_type = frame_bytes[2]
            msg_class = frame_bytes[3]
            msg_id = frame_bytes[4]
            seq = frame_bytes[5]
            payload = frame_bytes[8:8 + payload_len]
            frame = QnTPFrame(
                version=version,
                msg_type=msg_type,
                msg_class=msg_class,
                msg_id=msg_id,
                seq=seq,
                payload=payload,
                raw=frame_bytes,
            )
            return "valid", frame, total_len

        def _try_legacy_at(index: int) -> Tuple[str, Optional[TelemetrySnapshot], int]:
            """Return (status, frame, total_len). Status: valid/invalid/need_more"""
            min_len = min(self.legacy_frame_lengths)
            if len(self.buffer) < index + min_len:
                return "need_more", None, 0
            def _try_legacy_len(frame_len: int) -> Tuple[str, Optional[TelemetrySnapshot]]:
                if len(self.buffer) < index + frame_len:
                    return "need_more", None
                candidate = self.buffer[index:index + frame_len]
                if candidate[-1] != LEGACY_EOF:
                    self._stats["legacy_bad_tail"] += 1
                    return "invalid", None
                checksum = 0
                for b in candidate[1:-2]:
                    checksum ^= b
                if checksum != candidate[-2]:
                    self._stats["legacy_checksum_fail"] += 1
                    return "invalid", None
                payload = bytes(candidate[1:-2])
                try:
                    snap = _parse_telemetry_payload(payload, protocol="legacy")
                except Exception:
                    return "invalid", None
                return "valid", snap

            preferred_len = self._legacy_preferred_len
            if preferred_len is not None:
                pref_frame_len = preferred_len + 3
                status, snap = _try_legacy_len(pref_frame_len)
                if status == "need_more":
                    return "need_more", None, 0
                if status == "valid":
                    self._legacy_preferred_failures = 0
                    return "valid", snap, pref_frame_len
                self._legacy_preferred_failures += 1
                if self._legacy_preferred_failures < self._legacy_switch_threshold:
                    return "invalid", None, 0

            for frame_len in self.legacy_frame_lengths:
                if preferred_len is not None and frame_len == preferred_len + 3:
                    continue
                status, snap = _try_legacy_len(frame_len)
                if status == "need_more":
                    continue
                if status == "valid":
                    if preferred_len is None or preferred_len + 3 != frame_len:
                        self._stats["legacy_len_switch"] += 1
                    self._legacy_preferred_len = frame_len - 3
                    self._legacy_preferred_failures = 0
                    return "valid", snap, frame_len

            return "invalid", None, 0

        def _drop_to_next_sof(sof_bytes: bytes) -> None:
            idx = self.buffer.find(sof_bytes, 1)
            if idx == -1:
                self._stats["dropped_bytes"] += len(self.buffer)
                self.buffer.clear()
                return
            self._stats["dropped_bytes"] += idx
            del self.buffer[:idx]

        def _drop_to_next_any_sof() -> None:
            idx_a5 = self.buffer.find(bytes([QNTP_SOF]), 1)
            idx_aa = self.buffer.find(bytes([LEGACY_SOF]), 1)
            candidates = [i for i in (idx_a5, idx_aa) if i != -1]
            if not candidates:
                self._stats["dropped_bytes"] += len(self.buffer)
                self.buffer.clear()
                return
            idx = min(candidates)
            self._stats["dropped_bytes"] += idx
            del self.buffer[:idx]

        while True:
            if not self.buffer:
                return None

            first = self.buffer[0]

            if self.protocol_mode == "qntp":
                if first != QNTP_SOF:
                    self._stats["unknown_sof"] += 1
                    _drop_to_next_sof(bytes([QNTP_SOF]))
                    continue
                status, frame, total_len = _try_qntp_at(0)
                if status == "need_more":
                    return None
                if status == "valid":
                    del self.buffer[:total_len]
                    self._stats["qntp_ok"] += 1
                    return frame
                self._stats["resyncs"] += 1
                _drop_to_next_sof(bytes([QNTP_SOF]))
                continue

            if self.protocol_mode == "legacy":
                if first != LEGACY_SOF:
                    self._stats["unknown_sof"] += 1
                    _drop_to_next_sof(bytes([LEGACY_SOF]))
                    continue
                status, frame, total_len = _try_legacy_at(0)
                if status == "need_more":
                    return None
                if status == "valid":
                    del self.buffer[:total_len]
                    self._stats["legacy_ok"] += 1
                    return frame
                self._stats["resyncs"] += 1
                _drop_to_next_sof(bytes([LEGACY_SOF]))
                continue

            # auto
            if first == QNTP_SOF:
                status, frame, total_len = _try_qntp_at(0)
                if status == "need_more":
                    return None
                if status == "valid":
                    del self.buffer[:total_len]
                    self._stats["qntp_ok"] += 1
                    return frame
                self._stats["resyncs"] += 1
                _drop_to_next_any_sof()
                continue
            if first == LEGACY_SOF:
                status, frame, total_len = _try_legacy_at(0)
                if status == "need_more":
                    return None
                if status == "valid":
                    del self.buffer[:total_len]
                    self._stats["legacy_ok"] += 1
                    return frame
                self._stats["resyncs"] += 1
                _drop_to_next_any_sof()
                continue

            self._stats["unknown_sof"] += 1
            _drop_to_next_any_sof()
            continue


# -----------------------------
# QnTP framing and decoding
# -----------------------------


def build_qntp_frame(
    msg_type: int,
    msg_class: int,
    msg_id: int,
    seq: int,
    payload: bytes = b"",
    version: int = QNTP_VERSION,
) -> bytes:
    """
    Build a QnTP frame.
    :param msg_type: message type (Request/Response/Notify)
    :param msg_class: functional domain
    :param msg_id: message ID
    :param seq: sequence number
    :param payload: payload
    :param version: protocol version
    :return: complete frame bytes
    """
    length = len(payload)
    header = bytes([
        QNTP_SOF,
        version,
        msg_type,
        msg_class,
        msg_id,
        seq,
    ]) + struct.pack('<H', length)
    crc = crc16_ccitt(header[1:] + payload)
    return header + payload + struct.pack('<H', crc)


def _decode_c_string(raw: bytes) -> str:
    """
    Decode a NUL-terminated fixed-length ASCII string field.
    :param raw: raw bytes
    :return: decoded string
    """
    zero_pos = raw.find(b"\x00")
    if zero_pos >= 0:
        raw = raw[:zero_pos]
    return raw.decode("ascii", errors="ignore")


def _encode_fixed_ascii_string(value: Union[str, bytes], field_len: int) -> bytes:
    """
    Encode string into a fixed-length ASCII field, truncating if too long, padding with nulls if too short.
    :param value: string or bytes
    :param field_len: field length
    :return: fixed-length byte string
    """
    if isinstance(value, bytes):
        raw = value
    else:
        raw = value.encode("ascii", errors="ignore")
    return raw[:field_len].ljust(field_len, b"\x00")


def decode_system_version(payload: bytes) -> SystemVersionInfo:
    """
    Parse System.GetVersion response.
    :param payload: response payload
    :return: system version info
    """
    if len(payload) < 9:
        raise ValueError("System.GetVersion response too short")
    status, proto_major, proto_minor, device_type, platform, revision, feature, build = struct.unpack_from(
        '<BBBHBBBB', payload, 0
    )
    battery_mv = 0
    battery_percent = 0
    wireless_link_state = 0
    serial = b""
    device_name = ""

    if len(payload) >= 12:
        battery_mv = struct.unpack_from('<H', payload, 9)[0]
        battery_percent = payload[11]

    if len(payload) >= 13:
        wireless_link_state = payload[12]

    if len(payload) >= 25:
        serial = payload[13:25]
        if len(payload) > 25:
            device_name = _decode_c_string(payload[25:])

    return SystemVersionInfo(
        status_code=status,
        proto_major=proto_major,
        proto_minor=proto_minor,
        device_type=device_type,
        platform=platform,
        revision=revision,
        feature=feature,
        build=build,
        battery_mv=battery_mv,
        battery_percent=battery_percent,
        wireless_link_state=wireless_link_state,
        serial=serial,
        device_name=device_name,
    )


def decode_system_caps(payload: bytes) -> SystemCapabilities:
    """
    Parse System.GetCapabilities response.
    :param payload: response payload
    :return: system capabilities info
    """
    if len(payload) < 41:
        raise ValueError("System.GetCapabilities response too short")
    status = payload[0]
    supported = payload[1:33]
    return SystemCapabilities(status_code=status, supported_class=supported)


def decode_system_status(payload: bytes) -> SystemStatusInfo:
    """
    Parse System.Status response.
    :param payload: response payload
    :return: system status info
    """
    fixed_len = 49
    if len(payload) < fixed_len:
        if len(payload) >= 1 and payload[0] != STATUS_OK:
            return SystemStatusInfo(
                status_code=payload[0],
                battery_mv=0,
                battery_percent=0,
                wireless_link_state=0,
                serial=b"",
                device_name="",
            )
        raise ValueError("System.Status response too short")

    status = payload[0]
    battery_mv = struct.unpack_from('<H', payload, 1)[0]
    battery_percent = payload[3]
    wireless_link_state = payload[4]
    serial = payload[5:17]
    device_name = _decode_c_string(payload[17:49])
    return SystemStatusInfo(
        status_code=status,
        battery_mv=battery_mv,
        battery_percent=battery_percent,
        wireless_link_state=wireless_link_state,
        serial=serial,
        device_name=device_name,
    )


def decode_encoder_info(payload: bytes) -> EncoderInfo:
    """
    Parse Encoder.GetInfo response.
    :param payload: response payload
    :return: encoder info
    """
    if len(payload) < 20:
        if len(payload) >= 1 and payload[0] != 0x00:
            return EncoderInfo(
                status_code=payload[0],
                channel_index=0,
                encoder_id=0,
                hw_version=0,
                fw_version=0,
                serial=b"",
            )
        raise ValueError("Encoder.GetInfo response too short")
    status = payload[0]
    channel_index = payload[1]
    encoder_id = payload[2]
    hw_version = struct.unpack_from('<H', payload, 4)[0]
    fw_version = struct.unpack_from('<H', payload, 6)[0]
    serial = payload[8:20]
    return EncoderInfo(
        status_code=status,
        channel_index=channel_index,
        encoder_id=encoder_id,
        hw_version=hw_version,
        fw_version=fw_version,
        serial=serial,
    )


def decode_encoder_info_list(payload: bytes) -> EncoderInfoList:
    """
    Parse Encoder.GetInfoList response.
    :param payload: response payload
    :return: encoder info list
    """
    if len(payload) < 4:
        if len(payload) >= 1 and payload[0] != 0x00:
            return EncoderInfoList(status_code=payload[0], entries=[])
        raise ValueError("Encoder.GetInfoList response too short")
    status = payload[0]
    count = payload[1]
    entries: List[EncoderInfoEntry] = []
    offset = 4
    for _ in range(count):
        if len(payload) < offset + 18:
            break
        channel_index = payload[offset]
        encoder_id = payload[offset + 1]
        hw_version = struct.unpack_from('<H', payload, offset + 2)[0]
        fw_version = struct.unpack_from('<H', payload, offset + 4)[0]
        serial = payload[offset + 6: offset + 18]
        entries.append(EncoderInfoEntry(
            channel_index=channel_index,
            encoder_id=encoder_id,
            hw_version=hw_version,
            fw_version=fw_version,
            serial=serial,
        ))
        offset += 18
    return EncoderInfoList(status_code=status, entries=entries)


def decode_encoder_zero_value(payload: bytes) -> EncoderZeroValue:
    """
    Parse Encoder.GetZeroValue response.
    :param payload: response payload
    :return: encoder zero value info
    """
    if len(payload) < 4:
        if len(payload) >= 1 and payload[0] != 0x00:
            return EncoderZeroValue(status_code=payload[0], channel_index=0, zero_value=0)
        raise ValueError("Encoder.GetZeroValue response too short")
    status = payload[0]
    channel_index = payload[1]
    zero_value = struct.unpack_from('<H', payload, 2)[0]
    return EncoderZeroValue(status_code=status, channel_index=channel_index, zero_value=zero_value)


def decode_encoder_set_zero_here(payload: bytes) -> EncoderSetZeroHereResult:
    """
    Parse Encoder.SetZeroHere response.
    :param payload: response payload
    :return: zero set result
    """
    if len(payload) < 4:
        if len(payload) >= 1 and payload[0] != 0x00:
            return EncoderSetZeroHereResult(
                status_code=payload[0],
                channel_index=0,
                zero_offset=0,
                angle_raw=None,
            )
        raise ValueError("Encoder.SetZeroHere response too short")
    status = payload[0]
    channel_index = payload[1]
    zero_offset = struct.unpack_from('<H', payload, 2)[0]
    # Compatible with two firmware return formats:
    # - Current mainline: 4 bytes (status, ch, zero_offset)
    # - Legacy: 6 bytes (extra angle_raw)
    angle_raw = struct.unpack_from('<H', payload, 4)[0] if len(payload) >= 6 else None
    return EncoderSetZeroHereResult(
        status_code=status,
        channel_index=channel_index,
        zero_offset=zero_offset,
        angle_raw=angle_raw,
    )


def decode_encoder_set_zero_value(payload: bytes) -> EncoderSetZeroValueResult:
    """
    Parse Encoder.SetZeroValue response.
    :param payload: response payload
    :return: zero value set result
    """
    if len(payload) < 4:
        if len(payload) >= 1 and payload[0] != 0x00:
            return EncoderSetZeroValueResult(status_code=payload[0], channel_index=0)
        raise ValueError("Encoder.SetZeroValue response too short")
    status = payload[0]
    channel_index = payload[1]
    return EncoderSetZeroValueResult(status_code=status, channel_index=channel_index)


def decode_imu_info(payload: bytes) -> ImuInfo:
    """
    Parse Imu.GetInfo response.
    :param payload: response payload
    :return: IMU info
    """
    if len(payload) < 6:
        if len(payload) >= 1 and payload[0] != 0x00:
            return ImuInfo(status_code=payload[0], imu_index=0, version=0)
        raise ValueError("Imu.GetInfo response too short")
    status = payload[0]
    imu_index = payload[1]
    version = struct.unpack_from('<I', payload, 2)[0]
    return ImuInfo(status_code=status, imu_index=imu_index, version=version)


def decode_imu_info_list(payload: bytes) -> ImuInfoList:
    """
    Parse Imu.GetInfoList response.
    :param payload: response payload
    :return: IMU list
    """
    if len(payload) < 4:
        if len(payload) >= 1 and payload[0] != 0x00:
            return ImuInfoList(status_code=payload[0], entries=[])
        raise ValueError("Imu.GetInfoList response too short")
    status = payload[0]
    count = payload[1]
    entries: List[ImuInfoEntry] = []
    offset = 4
    for _ in range(count):
        if len(payload) < offset + 5:
            break
        imu_index = payload[offset]
        version = struct.unpack_from('<I', payload, offset + 1)[0]
        entries.append(ImuInfoEntry(imu_index=imu_index, version=version))
        offset += 5
    return ImuInfoList(status_code=status, entries=entries)


def decode_imu_mag_calibrate(payload: bytes) -> ImuMagCalibrateResult:
    """
    Parse Imu.MagCalibrate response.
    :param payload: response payload
    :return: magnetometer calibration result
    """
    if len(payload) < 6:
        if len(payload) >= 1 and payload[0] != 0x00:
            return ImuMagCalibrateResult(
                status_code=payload[0],
                action_echo=0,
                imu_index=0,
                state=0,
                error_code=0,
            )
        raise ValueError("Imu.MagCalibrate response too short")
    status = payload[0]
    action_echo = payload[1]
    imu_index = payload[2]
    state = payload[3]
    error_code = struct.unpack_from('<H', payload, 4)[0]
    return ImuMagCalibrateResult(
        status_code=status,
        action_echo=action_echo,
        imu_index=imu_index,
        state=state,
        error_code=error_code,
    )


def decode_imu_output_enable(payload: bytes) -> ImuOutputEnableResult:
    """
    Parse Imu.SetOutputEnable / Imu.GetOutputEnable response.
    :param payload: response payload
    :return: IMU output enable result
    """
    if len(payload) < 6:
        if len(payload) >= 1 and payload[0] != 0x00:
            return ImuOutputEnableResult(
                status_code=payload[0],
                enable=0,
                persisted=0,
                capability_mask=0,
                error_code=0,
            )
        raise ValueError("Imu.OutputEnable response too short")
    status, enable, persisted, capability_mask, error_code, reserved = struct.unpack_from('<6B', payload, 0)
    return ImuOutputEnableResult(
        status_code=status,
        enable=enable,
        persisted=persisted,
        capability_mask=capability_mask,
        error_code=error_code,
        reserved=reserved,
    )


def decode_wireless_status_info(payload: bytes) -> WirelessStatusInfo:
    """
    Parse Wireless.GetStatusInfo response.
    :param payload: response payload
    :return: Wireless status info
    """
    fixed_len = 12
    if len(payload) < fixed_len:
        if len(payload) >= 1 and payload[0] != STATUS_OK:
            return WirelessStatusInfo(
                status_code=payload[0],
                pairing_busy=0,
                pair_step=0,
                pair_result=0,
                in_config_mode=0,
                link_state=0,
                passthrough_enabled=0,
                push_freq_option=0,
            )
        raise ValueError("Wireless.GetStatusInfo response too short")

    (
        status,
        pairing_busy,
        pair_step,
        pair_result,
        in_config_mode,
        link_state,
        passthrough_enabled,
        push_freq_option,
    ) = struct.unpack_from('<8B', payload, 0)

    remaining = payload[fixed_len:]
    if remaining and (len(remaining) % 2 != 0):
        raise ValueError("Wireless.GetStatusInfo invalid name field length")

    name_field_len = len(remaining) // 2
    local_name = ""
    paired_name = ""
    if name_field_len > 0:
        local_name = _decode_c_string(remaining[:name_field_len])
        paired_name = _decode_c_string(remaining[name_field_len:name_field_len * 2])

    return WirelessStatusInfo(
        status_code=status,
        pairing_busy=pairing_busy,
        pair_step=pair_step,
        pair_result=pair_result,
        in_config_mode=in_config_mode,
        link_state=link_state,
        passthrough_enabled=passthrough_enabled,
        push_freq_option=push_freq_option,
        local_device_name=local_name,
        paired_device_name=paired_name,
    )


def decode_wireless_command_result(payload: bytes, command_name: str = "Wireless") -> WirelessCommandResult:
    """
    Parse Wireless action/set command response.
    :param payload: response payload
    :param command_name: command name, used for error messages
    :return: generic status response
    """
    if len(payload) < 1:
        raise ValueError(f"{command_name} response too short")
    return WirelessCommandResult(status_code=payload[0])




# -----------------------------
# Serial client API
# -----------------------------


class QnTPTimeoutError(RuntimeError):
    """QnTP request timeout error."""
    pass


class _PendingRequest:
    def __init__(self, msg_class: int, msg_id: int):
        """
        Pending request placeholder.
        :param msg_class: functional domain
        :param msg_id: message ID
        """
        self.event = threading.Event()
        self.response: Optional[QnTPFrame] = None
        self.msg_class = msg_class
        self.msg_id = msg_id


class QnbotClient:
    """Qnbot serial high-level SDK."""

    def __init__(
        self,
        port: str,
        baudrate: int = 2_000_000,
        read_chunk_size: int = 256,
        read_timeout: float = 0.02,
        protocol_mode: str = "auto",
        max_qntp_payload: int = QNTP_MAX_PAYLOAD,
        dispatch_queue_size: int = 2048,
        on_error: Optional[Callable[[Exception], None]] = None,
    ):
        """
        Initialize client.
        :param port: serial port path
        :param baudrate: baud rate
        :param read_chunk_size: bytes per read
        :param read_timeout: read timeout (seconds)
        :param protocol_mode: parsing mode ("auto"|"legacy"|"qntp")
        :param max_qntp_payload: max allowed QnTP payload length
        :param dispatch_queue_size: callback dispatch queue capacity (prevents blocking)
        :param on_error: serial open failure callback
        """
        if serial is None:
            raise RuntimeError("pyserial required. Run `pip install pyserial` to install.")
        self.port = port
        self.baudrate = baudrate
        self.read_chunk_size = read_chunk_size
        self.read_timeout = read_timeout
        self._on_error = on_error

        self._serial = None
        self._parser = QnbotStreamParser(
            max_qntp_payload=max_qntp_payload,
            protocol_mode=protocol_mode,
        )
        self._running = False
        self._rx_thread: Optional[threading.Thread] = None
        self._dispatch_thread: Optional[threading.Thread] = None
        self._dispatch_queue: "queue.Queue[Tuple[str, Union[TelemetrySnapshot, QnTPFrame]]]" = (
            queue.Queue(maxsize=dispatch_queue_size)
        )
        self._dispatch_dropped = 0

        self._write_lock = threading.Lock()
        self._pending_lock = threading.Lock()
        self._pending: Dict[int, _PendingRequest] = {}
        self._seq = 0
        self._late_lock = threading.Lock()
        self._late_responses: List[Tuple[float, QnTPFrame]] = []
        self._bytes_read = 0

        self._latest_telemetry: Optional[TelemetrySnapshot] = None
        self._telemetry_callbacks: List[Callable[[TelemetrySnapshot], None]] = []
        self._qntp_callbacks: List[Callable[[QnTPFrame], None]] = []
        self._notify_callbacks: List[Callable[[QnTPFrame], None]] = []

    # ---- Lifecycle ----

    def start(self) -> bool:
        """
        Open serial port and start receive thread.
        :return: True if started successfully
        """
        if self._running:
            return True
        try:
            self._serial = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=self.read_timeout,
            )
        except Exception as e:
            if self._on_error:
                try:
                    self._on_error(e)
                except Exception:
                    pass
            raise
        self._running = True
        self._dispatch_thread = threading.Thread(target=self._dispatch_loop, daemon=True)
        self._dispatch_thread.start()
        self._rx_thread = threading.Thread(target=self._read_loop, daemon=True)
        self._rx_thread.start()
        return True

    def stop(self) -> None:
        """
        Stop receive thread and close serial port.
        :return: None
        """
        self._running = False
        if self._rx_thread:
            self._rx_thread.join(timeout=1.0)
        if self._dispatch_thread:
            self._dispatch_thread.join(timeout=1.0)
        if self._serial:
            try:
                self._serial.close()
            except Exception:
                pass
        self._serial = None

    def __enter__(self) -> "QnbotClient":
        """
        Context manager enter.
        :return: self
        """
        self.start()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        """
        Context manager exit.
        :param exc_type: exception type
        :param exc: exception value
        :param tb: traceback
        :return: None
        """
        self.stop()

    # ---- Callbacks ----

    def register_telemetry_callback(self, cb: Callable[[TelemetrySnapshot], None]) -> None:
        """
        Register telemetry callback.
        :param cb: callback function
        :return: None
        """
        self._telemetry_callbacks.append(cb)

    def unregister_telemetry_callback(self, cb: Callable[[TelemetrySnapshot], None]) -> None:
        """
        Unregister telemetry callback.
        :param cb: callback function
        :return: None
        """
        if cb in self._telemetry_callbacks:
            self._telemetry_callbacks.remove(cb)

    # Legacy alias (for migration)
    def register_callback(self, cb: Callable[[TelemetrySnapshot], None]) -> None:
        """
        Legacy interface alias: register telemetry callback.
        :param cb: callback function
        :return: None
        """
        self.register_telemetry_callback(cb)

    def unregister_callback(self, cb: Callable[[TelemetrySnapshot], None]) -> None:
        """
        Legacy interface alias: unregister telemetry callback.
        :param cb: callback function
        :return: None
        """
        self.unregister_telemetry_callback(cb)

    def register_qntp_callback(self, cb: Callable[[QnTPFrame], None]) -> None:
        """
        Register QnTP raw frame callback.
        :param cb: callback function
        :return: None
        """
        self._qntp_callbacks.append(cb)

    def unregister_qntp_callback(self, cb: Callable[[QnTPFrame], None]) -> None:
        """
        Unregister QnTP raw frame callback.
        :param cb: callback function
        :return: None
        """
        if cb in self._qntp_callbacks:
            self._qntp_callbacks.remove(cb)

    def register_notify_callback(self, cb: Callable[[QnTPFrame], None]) -> None:
        """
        Register notify callback (raw QnTP Notify frames).
        :param cb: callback function
        :return: None
        """
        self._notify_callbacks.append(cb)

    def unregister_notify_callback(self, cb: Callable[[QnTPFrame], None]) -> None:
        """
        Unregister notify callback.
        :param cb: callback function
        :return: None
        """
        if cb in self._notify_callbacks:
            self._notify_callbacks.remove(cb)

    # ---- Data interface ----

    def get_latest_telemetry(self) -> Optional[TelemetrySnapshot]:
        """
        Get latest telemetry data.
        :return: telemetry snapshot or None
        """
        return self._latest_telemetry

    def get_latest_data(self) -> Optional[TelemetrySnapshot]:
        """
        Legacy interface alias: get latest telemetry data.
        :return: telemetry snapshot or None
        """
        return self._latest_telemetry

    def get_stats(self) -> Dict[str, Dict[str, int]]:
        """
        Get statistics (byte stream and parser stats).
        :return: stats dictionary
        """
        return {
            "bytes_read": {"total": self._bytes_read},
            "parser": self._parser.get_stats(),
            "dispatch": {
                "dropped": self._dispatch_dropped,
                "queue": self._dispatch_queue.qsize(),
            },
        }

    # ---- QnTP high-level requests ----

    def get_system_version(self, timeout: float = 2.0) -> SystemVersionInfo:
        """
        Get system version info.
        :param timeout: timeout (seconds)
        :return: system version info
        """
        frame = self._request(MSGCLASS_SYSTEM, MSGID_SYSTEM_GET_VERSION, b"", timeout)
        return decode_system_version(frame.payload)

    def get_system_capabilities(self, timeout: float = 2.0) -> SystemCapabilities:
        """
        Get system capabilities bitmap.
        :param timeout: timeout (seconds)
        :return: system capabilities info
        """
        frame = self._request(MSGCLASS_SYSTEM, MSGID_SYSTEM_GET_CAPS, b"", timeout)
        return decode_system_caps(frame.payload)

    def get_system_status(self, timeout: float = 2.0) -> SystemStatusInfo:
        """
        Get system status info (battery/wireless/SN/device name).
        :param timeout: timeout (seconds)
        :return: system status info
        """
        frame = self._request(MSGCLASS_SYSTEM, MSGID_SYSTEM_STATUS, b"", timeout)
        return decode_system_status(frame.payload)

    def enter_system_dfu(self, timeout: float = 2.0) -> int:
        """
        Request device to enter system DFU (Bootloader) mode.
        :param timeout: timeout (seconds)
        :return: status_code (0 means OK)
        """
        frame = self._request(MSGCLASS_SYSTEM, MSGID_SYSTEM_ENTER_DFU, b"", timeout)
        if len(frame.payload) < 1:
            raise ValueError("System.EnterDfu response too short")
        return frame.payload[0]

    def get_encoder_info(self, channel_index: int, timeout: float = 2.0) -> EncoderInfo:
        """
        Get single encoder info.
        :param channel_index: encoder channel index
        :param timeout: timeout (seconds)
        :return: encoder info
        """
        payload = bytes([channel_index & 0xFF, 0])
        frame = self._request(MSGCLASS_ENCODER, MSGID_ENCODER_GET_INFO, payload, timeout)
        return decode_encoder_info(frame.payload)

    def get_encoder_info_list(self, timeout: float = 2.0) -> EncoderInfoList:
        """
        Get encoder list.
        :param timeout: timeout (seconds)
        :return: encoder info list
        """
        payload = bytes([0, 0])
        frame = self._request(MSGCLASS_ENCODER, MSGID_ENCODER_GET_INFO_LIST, payload, timeout)
        return decode_encoder_info_list(frame.payload)

    def get_encoder_zero_value(self, channel_index: int, timeout: float = 2.0) -> EncoderZeroValue:
        """
        Get encoder zero value.
        :param channel_index: encoder channel index
        :param timeout: timeout (seconds)
        :return: zero value info
        """
        payload = bytes([channel_index & 0xFF])
        frame = self._request(MSGCLASS_ENCODER, MSGID_ENCODER_GET_ZERO, payload, timeout)
        return decode_encoder_zero_value(frame.payload)

    def set_encoder_zero_here(self, channel_index: int, timeout: float = 2.0) -> EncoderSetZeroHereResult:
        """
        Set current position as encoder zero.
        :param channel_index: encoder channel index
        :param timeout: timeout (seconds)
        :return: zero set result
        """
        payload = bytes([channel_index & 0xFF, 0])
        frame = self._request(MSGCLASS_ENCODER, MSGID_ENCODER_SET_ZERO_HERE, payload, timeout)
        return decode_encoder_set_zero_here(frame.payload)

    def set_encoder_zero_value(self, channel_index: int, zero_value: int, timeout: float = 2.0) -> EncoderSetZeroValueResult:
        """
        Set encoder zero value.
        :param channel_index: encoder channel index
        :param zero_value: zero value
        :param timeout: timeout (seconds)
        :return: zero set result
        """
        # Current firmware parses zero_value as big-endian (payload[2]<<8 | payload[3]).
        payload = bytes([channel_index & 0xFF, 0]) + struct.pack('>H', zero_value & 0xFFFF)
        frame = self._request(MSGCLASS_ENCODER, MSGID_ENCODER_SET_ZERO_VALUE, payload, timeout)
        return decode_encoder_set_zero_value(frame.payload)

    def get_imu_info(self, imu_index: int, timeout: float = 2.0) -> ImuInfo:
        """
        Get single IMU info.
        :param imu_index: IMU index
        :param timeout: timeout (seconds)
        :return: IMU info
        """
        payload = bytes([imu_index & 0xFF, 0])
        frame = self._request(MSGCLASS_IMU, MSGID_IMU_GET_INFO, payload, timeout)
        return decode_imu_info(frame.payload)

    def get_imu_info_list(self, timeout: float = 2.0) -> ImuInfoList:
        """
        Get IMU list.
        :param timeout: timeout (seconds)
        :return: IMU list
        """
        payload = bytes([0, 0])
        frame = self._request(MSGCLASS_IMU, MSGID_IMU_GET_INFO_LIST, payload, timeout)
        return decode_imu_info_list(frame.payload)

    def imu_mag_calibrate(self, imu_index: int, action: int, timeout: float = 2.0) -> ImuMagCalibrateResult:
        """
        IMU magnetometer calibration control.
        :param imu_index: IMU index
        :param action: 0x01=start, 0x02=finish
        :param timeout: timeout (seconds)
        :return: calibration result
        """
        payload = bytes([action & 0xFF, imu_index & 0xFF, 0, 0])
        frame = self._request(MSGCLASS_IMU, MSGID_IMU_MAG_CALIBRATE, payload, timeout)
        return decode_imu_mag_calibrate(frame.payload)

    def set_imu_output_enable(
        self,
        enable: Union[int, bool],
        persist: Union[int, bool] = True,
        timeout: float = 2.0,
    ) -> ImuOutputEnableResult:
        """
        Set global IMU runtime output master switch.
        :param enable: enable output (0/1 or bool)
        :param persist: persist to Flash (default True)
        :param timeout: timeout (seconds)
        :return: output enable result
        """
        payload = bytes([1 if bool(enable) else 0, 1 if bool(persist) else 0, 0, 0])
        frame = self._request(MSGCLASS_IMU, MSGID_IMU_SET_OUTPUT_ENABLE, payload, timeout)
        return decode_imu_output_enable(frame.payload)

    def get_imu_output_enable(self, timeout: float = 2.0) -> ImuOutputEnableResult:
        """
        Get global IMU runtime output master switch.
        :param timeout: timeout (seconds)
        :return: output enable result
        """
        frame = self._request(MSGCLASS_IMU, MSGID_IMU_GET_OUTPUT_ENABLE, b"", timeout)
        return decode_imu_output_enable(frame.payload)

    def get_wireless_status_info(self, timeout: float = 2.0) -> WirelessStatusInfo:
        """
        Get Wireless link/pairing status.
        :param timeout: timeout (seconds)
        :return: Wireless status info
        """
        frame = self._request(MSGCLASS_WIRELESS, MSGID_WIRELESS_GET_STATUS_INFO, b"", timeout)
        return decode_wireless_status_info(frame.payload)

    def wireless_pair_start(
        self,
        timeout: float = 2.0,
        role_mode: Optional[int] = None,
    ) -> WirelessCommandResult:
        """
        Start Wireless pairing process.
        :param timeout: timeout (seconds)
        :param role_mode: pairing role mode (0=master, 1=slave, 2=direct pair). None sends empty payload, using firmware default.
        :return: command result
        """
        if role_mode is None:
            payload = b""
        else:
            mode = int(role_mode)
            if mode not in (WIRELESS_ROLE_MASTER, WIRELESS_ROLE_SLAVE, WIRELESS_ROLE_DIRECT_PAIR):
                raise ValueError("role_mode only supports 0(master)/1(slave)/2(direct pair)")
            payload = bytes([mode & 0xFF, 0, 0, 0])
        frame = self._request(MSGCLASS_WIRELESS, MSGID_WIRELESS_PAIR_START, payload, timeout)
        return decode_wireless_command_result(frame.payload, "Wireless.PairStart")

    def wireless_pair_cancel(self, timeout: float = 2.0) -> WirelessCommandResult:
        """
        Cancel Wireless pairing process.
        :param timeout: timeout (seconds)
        :return: command result
        """
        frame = self._request(MSGCLASS_WIRELESS, MSGID_WIRELESS_PAIR_CANCEL, b"", timeout)
        return decode_wireless_command_result(frame.payload, "Wireless.PairCancel")

    def wireless_reset(self, timeout: float = 2.0) -> WirelessCommandResult:
        """
        Reset Wireless module.
        :param timeout: timeout (seconds)
        :return: command result
        """
        frame = self._request(MSGCLASS_WIRELESS, MSGID_WIRELESS_RESET, b"", timeout)
        return decode_wireless_command_result(frame.payload, "Wireless.Reset")

    def wireless_enter_config(self, timeout: float = 2.0) -> WirelessCommandResult:
        """
        Enter Wireless config mode.
        :param timeout: timeout (seconds)
        :return: command result
        """
        frame = self._request(MSGCLASS_WIRELESS, MSGID_WIRELESS_ENTER_CONFIG, b"", timeout)
        return decode_wireless_command_result(frame.payload, "Wireless.EnterConfig")

    def wireless_exit_config(self, timeout: float = 2.0) -> WirelessCommandResult:
        """
        Exit Wireless config mode.
        :param timeout: timeout (seconds)
        :return: command result
        """
        frame = self._request(MSGCLASS_WIRELESS, MSGID_WIRELESS_EXIT_CONFIG, b"", timeout)
        return decode_wireless_command_result(frame.payload, "Wireless.ExitConfig")

    def wireless_set_stream_config(self, passthrough_enabled: Union[int, bool], timeout: float = 2.0) -> WirelessCommandResult:
        """
        Set Wireless passthrough switch.
        :param passthrough_enabled: 0/1 or False/True
        :param timeout: timeout (seconds)
        :return: set result
        """
        value = int(passthrough_enabled)
        if value not in (0, 1):
            raise ValueError("passthrough_enabled only supports 0 or 1")
        payload = bytes([value, 0, 0, 0])
        frame = self._request(MSGCLASS_WIRELESS, MSGID_WIRELESS_SET_STREAM_CONFIG, payload, timeout)
        return decode_wireless_command_result(frame.payload, "Wireless.SetStreamConfig")

    def wireless_set_push_freq(self, push_freq_option: int, timeout: float = 2.0) -> WirelessCommandResult:
        """
        Set Wireless push frequency option.
        Current firmware supports 2/4, corresponding to ~2/4ms.
        :param push_freq_option: push option
        :param timeout: timeout (seconds)
        :return: set result
        """
        option = int(push_freq_option)
        if option not in (2, 4):
            raise ValueError("push_freq_option only supports 2 or 4 (~2/4ms)")
        payload = bytes([option & 0xFF])
        frame = self._request(MSGCLASS_WIRELESS, MSGID_WIRELESS_SET_PUSH_FREQ, payload, timeout)
        return decode_wireless_command_result(frame.payload, "Wireless.SetPushFreq")

    def wireless_set_pair_result_info(
        self,
        pair_result: int,
        paired_device_name: Union[str, bytes],
        timeout: float = 2.0,
    ) -> WirelessCommandResult:
        """
        Write Wireless pairing result and peer device name.
        :param pair_result: pairing result (0~5)
        :param paired_device_name: peer device name
        :param timeout: timeout (seconds)
        :return: set result
        """
        if not 0 <= int(pair_result) <= WIRELESS_PAIR_RESULT_ERROR:
            raise ValueError("pair_result only supports 0~5")
        payload = (
            bytes([pair_result & 0xFF, 0, 0, 0]) +
            _encode_fixed_ascii_string(paired_device_name, WIRELESS_DEVICE_NAME_LEN)
        )
        frame = self._request(MSGCLASS_WIRELESS, MSGID_WIRELESS_SET_PAIR_RESULT_INFO, payload, timeout)
        return decode_wireless_command_result(frame.payload, "Wireless.SetPairResultInfo")

    def wait_wireless_pair_result(
        self,
        timeout: float = 35.0,
        poll_interval: float = 0.3,
        request_timeout: float = 2.0,
    ) -> WirelessStatusInfo:
        """
        Poll Wireless status until pairing reaches a final state.
        :param timeout: total wait timeout (seconds)
        :param poll_interval: poll interval (seconds)
        :param request_timeout: single QnTP request timeout (seconds)
        :return: final status
        """
        if timeout <= 0:
            raise ValueError("timeout must be > 0")
        if poll_interval <= 0:
            raise ValueError("poll_interval must be > 0")
        if request_timeout <= 0:
            raise ValueError("request_timeout must be > 0")

        deadline = time.time() + timeout
        last_status: Optional[WirelessStatusInfo] = None

        while time.time() < deadline:
            last_status = self.get_wireless_status_info(timeout=request_timeout)
            if (
                last_status.pairing_busy == 0 and
                last_status.pair_result in (
                    WIRELESS_PAIR_RESULT_OK,
                    WIRELESS_PAIR_RESULT_TIMEOUT,
                    WIRELESS_PAIR_RESULT_CANCELED,
                    WIRELESS_PAIR_RESULT_ERROR,
                )
            ):
                return last_status
            time.sleep(poll_interval)

        if last_status is not None:
            raise QnTPTimeoutError(
                "Wireless pairing wait timeout "
                f"(busy={last_status.pairing_busy}, step={last_status.pair_step}, result={last_status.pair_result})"
            )
        raise QnTPTimeoutError("Wireless pairing wait timeout")

    def wireless_pair_start_and_wait(
        self,
        role_mode: Optional[int] = None,
        timeout: float = 35.0,
        poll_interval: float = 0.3,
        request_timeout: float = 2.0,
    ) -> WirelessPairWaitResult:
        """
        Start Wireless pairing and wait for final state.
        :param role_mode: pairing role mode (0=master, 1=slave, 2=direct pair)
        :param timeout: total wait timeout (seconds)
        :param poll_interval: status poll interval (seconds)
        :param request_timeout: single QnTP request timeout (seconds)
        :return: pairing wait result
        """
        start_time = time.time()
        accepted = self.wireless_pair_start(timeout=request_timeout, role_mode=role_mode)
        final_status = self.wait_wireless_pair_result(
            timeout=timeout,
            poll_interval=poll_interval,
            request_timeout=request_timeout,
        )
        elapsed_s = time.time() - start_time
        return WirelessPairWaitResult(
            accepted_status=accepted.status_code,
            final_status=final_status,
            elapsed_s=elapsed_s,
        )

    # ---- Internal implementation ----

    def _next_seq(self) -> int:
        """
        Generate next sequence number.
        :return: 0-255 sequence number
        """
        with self._pending_lock:
            seq = self._seq
            self._seq = (self._seq + 1) & 0xFF
            return seq

    def _pop_late_response(self, msg_class: int, msg_id: int, within: float) -> Optional[QnTPFrame]:
        """
        Extract matching response from late cache.
        :param msg_class: functional domain
        :param msg_id: message ID
        :param within: allowed time window (seconds)
        :return: matching response or None
        """
        """Extract matching response from late cache (CLI experience optimization)."""
        with self._late_lock:
            now = time.time()
            # Clean expired entries first
            self._late_responses = [
                (t, f) for (t, f) in self._late_responses if now - t <= within
            ]
            for i, (t, f) in enumerate(self._late_responses):
                if f.msg_class == msg_class and f.msg_id == msg_id:
                    self._late_responses.pop(i)
                    return f
        return None

    def _request(self, msg_class: int, msg_id: int, payload: bytes, timeout: float) -> QnTPFrame:
        """
        Send request and wait for response.
        :param msg_class: functional domain
        :param msg_id: message ID
        :param payload: request payload
        :param timeout: timeout (seconds)
        :return: response frame
        """
        if not self._serial:
            raise RuntimeError("serial port not started")
        seq = self._next_seq()
        pending = _PendingRequest(msg_class, msg_id)
        with self._pending_lock:
            self._pending[seq] = pending
        frame = build_qntp_frame(QNTP_MSG_REQUEST, msg_class, msg_id, seq, payload)
        with self._write_lock:
            self._serial.write(frame)
        if not pending.event.wait(timeout):
            with self._pending_lock:
                self._pending.pop(seq, None)
             # Allow late responses within a short window to be reused
            late = self._pop_late_response(msg_class, msg_id, within=0.8)
            if late is not None:
                return late
            raise QnTPTimeoutError(f"Response timeout (class=0x{msg_class:02X}, id=0x{msg_id:02X})")
        if pending.response is None:
            raise QnTPTimeoutError("Response lost")
        return pending.response

    def _enqueue_event(self, kind: str, payload: Union[TelemetrySnapshot, QnTPFrame]) -> None:
        try:
            self._dispatch_queue.put_nowait((kind, payload))
        except queue.Full:
            self._dispatch_dropped += 1

    def _dispatch_loop(self) -> None:
        """
        Callback dispatch loop, prevents callbacks from blocking receive thread.
        """
        while self._running or not self._dispatch_queue.empty():
            try:
                kind, payload = self._dispatch_queue.get(timeout=0.1)
            except queue.Empty:
                continue
            if kind == "telemetry":
                for cb in list(self._telemetry_callbacks):
                    try:
                        cb(payload)  # type: ignore[arg-type]
                    except Exception:
                        pass
            elif kind == "qntp":
                for cb in list(self._qntp_callbacks):
                    try:
                        cb(payload)  # type: ignore[arg-type]
                    except Exception:
                        pass
            elif kind == "notify":
                for cb in list(self._notify_callbacks):
                    try:
                        cb(payload)  # type: ignore[arg-type]
                    except Exception:
                        pass

    def _read_loop(self) -> None:
        """
        Serial receive thread main loop.
        :return: None
        """
        while self._running and self._serial:
            try:
                # On macOS, in_waiting may be stuck at 0, use short blocking read as fallback
                to_read = None
                if hasattr(self._serial, "in_waiting"):
                    try:
                        waiting = int(self._serial.in_waiting)
                    except Exception:
                        waiting = 0
                    if waiting > 0:
                        to_read = min(waiting, self.read_chunk_size)
                    else:
                        # Read fixed chunk to avoid low throughput with 1-byte reads
                        to_read = self.read_chunk_size
                if to_read is None:
                    to_read = self.read_chunk_size
                chunk = self._serial.read(to_read)
                if not chunk:
                    continue
                self._bytes_read += len(chunk)
                items = self._parser.feed(chunk)
                for item in items:
                    if isinstance(item, TelemetrySnapshot):
                        self._latest_telemetry = item
                        self._enqueue_event("telemetry", item)
                        continue

                    # QnTP frame
                    frame = item
                    self._enqueue_event("qntp", frame)

                    if frame.msg_type == QNTP_MSG_RESPONSE:
                        with self._pending_lock:
                            pending = self._pending.pop(frame.seq, None)
                            # Firmware compat: if Seq doesn't match but only one pending request of same class/id, try matching
                            if pending is None:
                                candidates = [
                                    (k, v) for k, v in self._pending.items()
                                    if isinstance(v, _PendingRequest)
                                    and v.msg_class == frame.msg_class
                                    and v.msg_id == frame.msg_id
                                ]
                                if len(candidates) == 1:
                                    alt_seq, alt_pending = candidates[0]
                                    pending = self._pending.pop(alt_seq, None)
                        if pending:
                            pending.response = frame
                            pending.event.set()
                        else:
                            # Probably timed out but response arrived late, put in short-lived cache
                            with self._late_lock:
                                now = time.time()
                                self._late_responses.append((now, frame))
                                # Clean expired cache entries
                                self._late_responses = [
                                    (t, f) for (t, f) in self._late_responses if now - t <= 1.0
                                ]
                        continue

                    if frame.msg_type == QNTP_MSG_NOTIFY:
                        self._enqueue_event("notify", frame)

            except Exception:
                # Prevent hard crash in background thread
                time.sleep(0.01)


# -----------------------------
