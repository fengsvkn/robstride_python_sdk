from __future__ import annotations
from dataclasses import dataclass
import struct
from typing import Dict, Optional

CAN_EFF_MASK = 0x1FFFFFFF


@dataclass(frozen=True)
class ParsedCanId:
    can_id: int
    communication_type: int  # (id>>24)&0xFF
    mid: int  # (id>>8)&0xFF   （接收侧：这里通常是 motor_id）
    eid: int  # id&0xFF        （接收侧：这里通常是 master_id）
    extra_data: int  # (id>>8)&0xFFFF
    error_code: int  # (id>>16)&0x3F
    pattern: int  # (id>>22)&0x03


def parse_can_id(arbitration_id: int) -> ParsedCanId:
    cid = arbitration_id & CAN_EFF_MASK
    ctype = (cid >> 24) & 0xFF
    mid = (cid >> 8) & 0xFF
    eid = cid & 0xFF
    extra_data = (cid >> 8) & 0xFFFF
    error_code = (cid >> 16) & 0x3F
    pattern = (cid >> 22) & 0x03
    return ParsedCanId(cid, ctype, mid, eid, extra_data, error_code, pattern)


def build_id_common(communication_type: int, master_id: int, motor_id: int) -> int:
    """(type<<24)|(master<<8)|motor"""
    return (
        ((communication_type & 0xFF) << 24)
        | ((master_id & 0xFF) << 8)
        | (motor_id & 0xFF)
    )


def build_id_motion_control(
    communication_type: int, torque_u16: int, motor_id: int
) -> int:
    """(type<<24)|(torque_u16<<8)|motor"""
    return (
        ((communication_type & 0xFF) << 24)
        | ((torque_u16 & 0xFFFF) << 8)
        | (motor_id & 0xFF)
    )


def clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else hi if x > hi else x


def float_to_uint(x: float, x_min: float, x_max: float, bits: int) -> int:
    x = clamp(x, x_min, x_max)
    span = x_max - x_min
    offset = x - x_min
    return int((offset * ((1 << bits) - 1)) / span)


def u16_to_signed_range(u16: int, rng: float) -> float:
    return ((float(u16) / 32767.0) - 1.0) * rng


def pack_index_le(index: int) -> bytes:
    return struct.pack("<H", index & 0xFFFF)


def unpack_index_le(data: bytes) -> int:
    return struct.unpack("<H", data[0:2])[0]


def pack_float_le(x: float) -> bytes:
    return struct.pack("<f", float(x))


def unpack_float_le_from_4_7(data8: bytes) -> float:
    return struct.unpack("<f", data8[4:8])[0]
