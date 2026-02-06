# 概述

本包用于在 Linux 下通过 SocketCAN 控制 RobStride 电机，支持：

- 电机 使能/去使能
- 参数读写（Get/Set Single Parameter，0x11/0x12）
- 运行模式切换（run_mode，index 0x7005）
- 运控模式（MotionControl，0x01：ID 中携带 torque_u16，data 中携带 pos/vel/kp/kd）
- 速度模式（写 0x700A spd_ref）
- 位置 PP 模式（写 0x7025 speed、0x7026 acc、0x7016 angle）
- 两种读数方式：
  - PVTT 状态帧（0x02 MotorRequest：position/velocity/torque/temp）
  - 主动拉取参数（例如 0x7019 mechPos、0x701B mechVel 等）

*重要说明：位置 PP 模式下很多固件不会周期上报 PVTT（0x02），此时建议用“主动拉取参数（0x11）”读取位置/速度（本手册有示例）。*

# 通信协议

## 2.1 扩展帧 CAN ID 结构（29-bit）

抓包示例：

- 发 enable：0300FD02
- 电机回 PVTT：028002FD
- 发运控：01822102

在包中统一解析为：

- communication_type = (id >> 24) & 0xFF
- mid = (id >> 8) & 0xFF
- eid = id & 0xFF
- extra_data = (id >> 8) & 0xFFFF

约定（从你的抓包确认）：

- 回包（0x02/0x11）：mid == motor_id，eid == master_id
- 普通命令（0x03/0x04/0x11/0x12）：(type<<24) | (master_id<<8) | motor_id
- 运控命令（0x01）：(type<<24) | (torque_u16<<8) | motor_id

## 2.2 PVTT 回包（0x02）

data[0..7]：

- pos_u16 = data[0]<<8 | data[1]
- vel_u16 = data[2]<<8 | data[3]
- tor_u16 = data[4]<<8 | data[5]
- tmp_u16 = data[6]<<8 | data[7]
- 温度：tmp = tmp_u16 * 0.1 ℃
- pos/vel/tor 映射：((u16/32767)-1) * range（range 来自 actuator_type 的映射）

## 2.3 参数回包（0x11）

- index 在 data[0..1]（小端）
- float 值在 data[4..7]（小端 float）
- 0x7005 run_mode 为 uint8（在 data[4]）

# 环境配置

## 3.1 系统要求

- Ubuntu / Debian / 其他 Linux
- Kernel 支持 SocketCAN（一般默认支持）
- python ≥ 3.8（建议 3.10+）
- 具备 can0 设备（USB-CAN、PCIe CAN、板载 CAN 等）

## 3.2 安装系统工具

```
sudo apt-get update
sudo apt-get install -y can-utils
```



## 3.3 配置 SocketCAN（以 can0 为例）

```
sudo ip link set can0 down
sudo ip link set can0 up type can bitrate 1000000
ip -details link show can0
```

验证抓包：

```
sudo candump -tz can0
```

## 3.4 常见物理层检查

- CAN_H/CAN_L 不要接反
- 总线两端 120Ω 终端电阻（整条线测得约 60Ω）
- 电机上电且处于 CAN 工作模式
- 如果 candump -e can0 出现大量 error frame，多半是波特率/接线问题

# 安装本包（venv）

## 4.1 创建虚拟环境并安装依赖

```
cd ~/robstride
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -U pip
python -m pip install -U "typing_extensions>=4.7"
python -m pip install -U python-can
```

## 4.2 安装 robstride 包

在项目根目录（包含 pyproject.toml 的目录）：

```
pip install -e .
```

*若 editable 安装报错（PEP660），确保你的 pyproject.toml 使用支持 editable 的 setuptools 版本，或者升级 pip/setuptools：*

```
python -m pip install -U pip setuptools wheel
pip install -e .
```



## 4.3 快速导入测试

```
python -c "from robstride import RobStrideMotor, ActuatorType; print('import ok')"
```



# RobStride包核心 API



- master_id = 0xFD
- 电机 ID：0x02 / 0x03 / 0x04

## 5.1 创建对象

```
from robstride import RobStrideMotor, ActuatorType
m = RobStrideMotor("can0", master_id=0xFD, motor_id=0x03, actuator_type=ActuatorType.ROBSTRIDE_03)
```

## 5.2 关闭资源（finally 里调用）

```
m.close()
```

## 5.3 使能 / 去使能

```
m.enable_motor()
m.disenable_motor(clear_error=0)  # clear_error=1 视固件是否支持清故障
```

## 5.4 写参数 / 读参数

- 写 float：mode='p'
- 写 uint8：mode='j'（典型用于 run_mode）

```
m.set_param(0x7005, 1, "j")       # run_mode=1 (PP)
mode = m.get_param(0x7005)
pos = m.get_param(0x7019)         # mechPos
vel = m.get_param(0x701B)         # mechVel
```

## 5.5 接收并解析一帧（高级调试）



```
ret = m.receive(timeout=0.5)
if ret:
  parsed, data = retprint(parsed, list(data))
```



# 电机控制使用指南

## 6.1 运控模式（MotionControl, 0x01）：让电机持续转并读数（推荐用 PVTT）

适用：实时控制、速度/力矩闭环，电机会较容易回 0x02 PVTT。

demo_motion_spin.py：

```
# -*- coding: utf-8 -*-

import time
from robstride import RobStrideMotor, ActuatorType

def main():
    m = RobStrideMotor("can0", master_id=0xFD, motor_id=0x03, actuator_type=ActuatorType.ROBSTRIDE_03)
    hz = 100
    dt = 1.0 / hz
    v_des = 2.0      # rad/s
    kp = 0.0
    kd = 5.0
    torque_ff = 0.5  # Nm

    try:
        m.set_param(0x7005, 0, "j")  # 运控模式
        m.get_param(0x7005)
        m.enable_motor()
        t = time.time()
        n = 0
        while True:
            m.send_motion_command(
                torque=torque_ff,
                position_rad=0.0,
                velocity_rad_s=v_des,
                kp=kp,
                kd=kd,
            )

if n % 10 == 0:print(f"pos={m.position:+.4f}, vel={m.velocity:+.4f}, torque={m.torque:+.4f}, temp={m.temperature:.1f}C")
            n += 1
            t += dt
            sleep = t - time.time()if sleep > 0:
                time.sleep(sleep)else:
                t = time.time()
except KeyboardInterrupt:pass
    finally:try:
            m.disenable_motor(0)except Exception:pass
        m.close()

if name == "main":
    main()
```



---
## 6.2 位置 PP 模式（run_mode=1）：走到目标角度并“主动拉取 mechPos/mechVel”

适用：位置到点、点到点运动。不依赖 PVTT 回包（更稳）。
demo_pos_pp.py：

```
# -*- coding: utf-8 -*-

import time
from robstride import RobStrideMotor, ActuatorType
POS_PP_MODE = 1
IDX_MECH_POS = 0x7019
IDX_MECH_VEL = 0x701B

def main():
    m = RobStrideMotor("can0", master_id=0xFD, motor_id=0x03, actuator_type=ActuatorType.ROBSTRIDE_03)
    speed = 2.0
    acc = 5.0
    target_angle = 1.57

    try:
        m.disenable_motor(0)
        time.sleep(0.05)
        m.set_param(0x7005, POS_PP_MODE, "j")
        m.get_param(0x7005)
        m.enable_motor()
        m.set_param(0x7025, speed, "p")
        m.set_param(0x7026, acc, "p")
        m.set_param(0x7016, target_angle, "p")

print("PP cmd sent, polling mechPos/mechVel... Ctrl+C to stop")while True:
            pos = m.get_param(IDX_MECH_POS)
            vel = m.get_param(IDX_MECH_VEL)print(f"mechPos={pos:+.4f} rad, mechVel={vel:+.4f} rad/s, mode={m.run_mode}")
            time.sleep(0.05)
except KeyboardInterrupt:pass
    finally:try:
            m.disenable_motor(0)except Exception:pass
        m.close()

if name == "main":
    main()
```

## 6.3 速度模式（run_mode=2）：写 spd_ref（0x700A）

适用：非运控的“电机内部速度控制”。

```
m.disenable_motor(0)
m.set_param(0x7005, 2, "j")   # speed mode
m.get_param(0x7005)
m.enable_motor()
m.set_param(0x7018, 27.0, "p")  # limit_cur（按你 C++）
m.set_param(0x7026, 5.0, "p")   # acc（按你 C++）
m.set_param(0x700A, 3.0, "p")   # spd_ref rad/s
```

读数建议仍用：

- 0x7019 mechPos
- 0x701B mechVel

---
## 6.4 电流模式（run_mode=3）：写 iq/id

适用：高级场景，需要确认固件 index。

```
m.disenable_motor(0)
m.set_param(0x7005, 3, "j")
m.get_param(0x7005)
m.enable_motor()
m.set_param(0x7006, 1.0, "p")  # iq_ref
m.set_param(0x7007, 0.0, "p")  # id_ref
```



---
## 6.5 批量去使能（02~04）

如果你希望“一次性让 0x02~0x04 全部失能”，推荐直接发 Stop 帧（不等回包）：

```
import can
COMM_MOTOR_STOP = 0x04
def build_id_stop(master_id, motor_id):return (COMM_MOTOR_STOP << 24) | ((master_id & 0xFF) << 8) | (motor_id & 0xFF)
bus = can.Bus(interface="socketcan", channel="can0", receive_own_messages=False)
for mid in [0x02, 0x03, 0x04]:
    arb = build_id_stop(0xFD, mid)
    data = bytes([0,0,0,0,0,0,0,0])
    bus.send(can.Message(arbitration_id=arb, is_extended_id=True, data=data))print(f"disable sent to 0x{mid:02X}")
bus.shutdown()
```



---
# 常用参数索引表

写入/读取：

- 0x7005 run_mode（uint8）
- 0x700A spd_ref（float，速度模式指令）
- 0x7016 loc_ref / angle（float，位置模式目标角）
- 0x7025 speed（float，PP模式速度）
- 0x7026 acc（float，PP模式加速度）
- 0x7018 limit_cur（float，速度/位置模式限流）

只读：

- 0x7019 mechPos（float，rad）
- 0x701B mechVel（float，rad/s）
- 0x701A iqf（float，A）
- 0x701C VBUS（float，V）

---
# 最小工作流

A. 想稳定读数：

```
enable -> get_param(0x7019/0x701B)（不依赖 PVTT）
```

B. 想实时控制：

```
set run_mode=0 -> enable -> send_motion_command 循环 -> 读 PVTT 或 mechPos
```

C. 想点到点位置：

```
set run_mode=1 -> enable -> set 0x7025/0x7026/0x7016 -> 循环 get 0x7019
```

