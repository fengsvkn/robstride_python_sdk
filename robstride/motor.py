from __future__ import annotations
from dataclasses import dataclass
from enum import IntEnum
from typing import Dict, Optional, Tuple
import math
import time
import can

from .protocol import (
    parse_can_id,
    build_id_common,
    build_id_motion_control,
    float_to_uint,
    pack_index_le,
    unpack_index_le,
    pack_float_le,
    unpack_float_le_from_4_7,
    u16_to_signed_range,
)

COMM_MOTION_CONTROL = 0x01
COMM_MOTOR_REQUEST = 0x02
COMM_MOTOR_ENABLE = 0x03
COMM_MOTOR_STOP = 0x04
COMM_SET_POS_ZERO = 0x06
COMM_CAN_ID = 0x07
COMM_GET_PARAM = 0x11  # 17
COMM_SET_PARAM = 0x12


class ActuatorType(IntEnum):
    ROBSTRIDE_00 = 0
    ROBSTRIDE_01 = 1
    ROBSTRIDE_02 = 2
    ROBSTRIDE_03 = 3
    ROBSTRIDE_04 = 4
    ROBSTRIDE_05 = 5
    ROBSTRIDE_06 = 6


@dataclass(frozen=True)
class ActuatorOperation:
    position: float
    velocity: float
    torque: float
    kp: float
    kd: float


ACTUATOR_OPERATION_MAPPING: Dict[ActuatorType, ActuatorOperation] = {
    ActuatorType.ROBSTRIDE_00: ActuatorOperation(4 * math.pi, 50, 17, 500.0, 5.0),
    ActuatorType.ROBSTRIDE_01: ActuatorOperation(4 * math.pi, 44, 17, 500.0, 5.0),
    ActuatorType.ROBSTRIDE_02: ActuatorOperation(4 * math.pi, 44, 17, 500.0, 5.0),
    ActuatorType.ROBSTRIDE_03: ActuatorOperation(4 * math.pi, 50, 60, 5000.0, 100.0),
    ActuatorType.ROBSTRIDE_04: ActuatorOperation(4 * math.pi, 15, 120, 5000.0, 100.0),
    ActuatorType.ROBSTRIDE_05: ActuatorOperation(4 * math.pi, 33, 17, 500.0, 5.0),
    ActuatorType.ROBSTRIDE_06: ActuatorOperation(4 * math.pi, 20, 60, 5000.0, 100.0),
}

INDEX_LIST = [
    0x7005,
    0x7006,
    0x700A,
    0x700B,
    0x7010,
    0x7011,
    0x7014,
    0x7016,
    0x7017,
    0x7018,
    0x7019,
    0x701A,
    0x701B,
    0x701C,
    0x701D,
]


class RobStrideMotor:
    """
    - 接收过滤：Bit8~Bit15 == motor_id（扩展帧）
    - 普通命令 ID： (type<<24)|(master<<8)|motor
    - 运控命令 ID： (type<<24)|(torque_u16<<8)|motor
    - 运控 payload：pos/vel/kp/kd 均为 u16 大端
    """

    def __init__(
        self,
        can_interface: str,
        master_id: int,
        motor_id: int,
        actuator_type: ActuatorType,
    ):
        self.iface = can_interface
        self.master_id = master_id & 0xFF
        self.motor_id = motor_id & 0xFF
        self.actuator_type = ActuatorType(actuator_type)
        self.op = ACTUATOR_OPERATION_MAPPING[self.actuator_type]

        can_filters = [
            {"can_id": (self.motor_id << 8), "can_mask": (0xFF << 8), "extended": True}
        ]

        self.bus = can.Bus(
            interface="socketcan", channel=self.iface, can_filters=can_filters
        )

        self.position = 0.0
        self.velocity = 0.0
        self.torque = 0.0
        self.temperature = 0.0

        self.run_mode: Optional[int] = None
        self.pattern: int = 0
        self.error_code: int = 0

        self.params: Dict[int, float] = {}

    def receive(self, timeout: float = 0.0):
        msg = self.bus.recv(timeout=timeout if timeout > 0 else None)
        if msg is None:
            return None
        if not msg.is_extended_id:
            raise RuntimeError("Frame is not extended ID")

        parsed = parse_can_id(msg.arbitration_id)
        self.pattern = parsed.pattern
        self.error_code = parsed.error_code
        data = bytes(msg.data)
        return parsed, data

    def enable_motor(self):
        arb_id = build_id_common(COMM_MOTOR_ENABLE, self.master_id, self.motor_id)
        self.bus.send(
            can.Message(arbitration_id=arb_id, is_extended_id=True, data=bytes(8))
        )
        self.receive_status_frame()
        return self.position, self.velocity, self.torque, self.temperature

    def disenable_motor(self, clear_error: int = 0):
        arb_id = build_id_common(COMM_MOTOR_STOP, self.master_id, self.motor_id)
        payload = bytearray(8)
        payload[0] = clear_error & 0xFF
        self.bus.send(
            can.Message(arbitration_id=arb_id, is_extended_id=True, data=bytes(payload))
        )
        self.receive_status_frame()

    def set_param(self, index: int, value, mode: str):
        """
        mode:
          'p' = 写 float（Value_mode == 'p'）
          'j' = 写 uint8（Value_mode == 'j'，用于 run_mode）
        """
        arb_id = build_id_common(COMM_SET_PARAM, self.master_id, self.motor_id)
        payload = bytearray(8)
        payload[0:2] = pack_index_le(index)
        payload[2] = 0
        payload[3] = 0

        if mode == "p":
            payload[4:8] = pack_float_le(float(value))
        elif mode == "j":
            payload[4] = int(value) & 0xFF
            payload[5] = payload[6] = payload[7] = 0
        else:
            raise ValueError("mode must be 'p' or 'j'")

        self.bus.send(
            can.Message(arbitration_id=arb_id, is_extended_id=True, data=bytes(payload))
        )
        self.receive_status_frame()

    def get_param(self, index: int):
        arb_id = build_id_common(COMM_GET_PARAM, self.master_id, self.motor_id)
        payload = bytearray(8)
        payload[0:2] = pack_index_le(index)
        self.bus.send(
            can.Message(arbitration_id=arb_id, is_extended_id=True, data=bytes(payload))
        )
        self.receive_status_frame()
        return self.params.get(index)

    def send_motion_command(
        self,
        torque: float,
        position_rad: float,
        velocity_rad_s: float,
        kp: float,
        kd: float,
    ):
        """
        - arbitration_id 的 bits8~23 放 torque_u16
        - data: pos/vel/kp/kd 各 16bit 大端
        """
        if (self.run_mode is not None) and (self.run_mode != 0) and (self.pattern == 2):
            self.disenable_motor(0)
            time.sleep(0.001)
            self.set_param(0x7005, 0, "j")  # move_control_mode=0
            time.sleep(0.001)
            self.get_param(0x7005)
            time.sleep(0.001)

        tq_u16 = float_to_uint(torque, -self.op.torque, self.op.torque, 16)
        arb_id = build_id_motion_control(COMM_MOTION_CONTROL, tq_u16, self.motor_id)

        pos_u16 = float_to_uint(position_rad, -self.op.position, self.op.position, 16)
        vel_u16 = float_to_uint(velocity_rad_s, -self.op.velocity, self.op.velocity, 16)
        kp_u16 = float_to_uint(kp, 0.0, self.op.kp, 16)
        kd_u16 = float_to_uint(kd, 0.0, self.op.kd, 16)

        payload = bytearray(8)
        payload[0] = (pos_u16 >> 8) & 0xFF
        payload[1] = pos_u16 & 0xFF
        payload[2] = (vel_u16 >> 8) & 0xFF
        payload[3] = vel_u16 & 0xFF
        payload[4] = (kp_u16 >> 8) & 0xFF
        payload[5] = kp_u16 & 0xFF
        payload[6] = (kd_u16 >> 8) & 0xFF
        payload[7] = kd_u16 & 0xFF

        self.bus.send(
            can.Message(arbitration_id=arb_id, is_extended_id=True, data=bytes(payload))
        )
        self.receive_status_frame()
        return self.position, self.velocity, self.torque, self.temperature

    def send_velocity_mode_command(self, velocity_rad_s: float, acc: float = 0.0):
        """
        对齐你 C++ 的速度模式流程（核心就是写 0x700A=spd_ref）
        这里保留关键步骤，你的 0x7018/0x7026 可按需要补齐。
        """
        # 速度模式 run_mode=2
        if (self.run_mode is None) or (self.run_mode != 2 and self.pattern == 2):
            self.disenable_motor(0)
            time.sleep(0.001)
            self.set_param(0x7005, 2, "j")  # Speed_control_mode=2
            time.sleep(0.001)
            self.get_param(0x7005)
            time.sleep(0.001)
            self.enable_motor()
            # 你 C++：0x7018=27.0, 0x7026=acc
            self.set_param(0x7018, 27.0, "p")
            time.sleep(0.001)
            self.set_param(0x7026, float(acc), "p")
            time.sleep(0.001)

        self.set_param(0x700A, float(velocity_rad_s), "p")
        return self.position, self.velocity, self.torque, self.temperature

    def close(self):
        try:
            self.bus.shutdown()
        except Exception:
            pass

    def __del__(self):
        self.close()

    def receive_status_frame(self, timeout: float = 0.2):
        ret = self.receive(timeout=timeout)
        if ret is None:
            return False
        parsed, data = ret
        if len(data) < 8:
            return False

        if parsed.communication_type == COMM_MOTOR_REQUEST:
            pos_u16 = (data[0] << 8) | data[1]
            vel_u16 = (data[2] << 8) | data[3]
            tq_u16 = (data[4] << 8) | data[5]
            tmp_u16 = (data[6] << 8) | data[7]

            self.position = u16_to_signed_range(pos_u16, self.op.position)
            self.velocity = u16_to_signed_range(vel_u16, self.op.velocity)
            self.torque = u16_to_signed_range(tq_u16, self.op.torque)
            self.temperature = float(tmp_u16) * 0.1
            return True

        if parsed.communication_type == COMM_GET_PARAM:
            index = unpack_index_le(data[0:2])
            if index == 0x7005:
                self.run_mode = int(data[4])
                self.params[index] = float(self.run_mode)
            else:
                self.params[index] = float(unpack_float_le_from_4_7(data))
            return True

        return False
