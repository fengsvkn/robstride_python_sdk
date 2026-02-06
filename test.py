# -*- coding: utf-8 -*-
import time
from robstride import RobStrideMotor, ActuatorType

POS_PP_MODE = 1


IDX_MECH_POS = 0x7019
IDX_MECH_VEL = 0x701B
IDX_IQF = 0x701A
IDX_VBUS = 0x701C


def main():
    iface = "can0"
    master_id = 0xFD
    motor_id = 0x02
    actuator_type = ActuatorType.ROBSTRIDE_03

    speed = 2.0
    acc = 5.0
    target_angle = 1.57

    m = RobStrideMotor(
        iface, master_id=master_id, motor_id=motor_id, actuator_type=actuator_type
    )

    try:
        m.disenable_motor(clear_error=0)
        time.sleep(0.05)

        m.set_param(0x7005, POS_PP_MODE, "j")
        time.sleep(0.05)
        m.get_param(0x7005)
        time.sleep(0.05)

        m.enable_motor()
        time.sleep(0.05)

        m.set_param(0x7025, float(speed), "p")
        time.sleep(0.01)
        m.set_param(0x7026, float(acc), "p")
        time.sleep(0.01)
        m.set_param(0x7016, float(target_angle), "p")
        time.sleep(0.01)

        print("PP position command sent. Polling mechPos/mechVel... Ctrl+C to stop.")

        while True:
            pos = m.get_param(IDX_MECH_POS)  # float rad
            vel = m.get_param(IDX_MECH_VEL)  # float rad/s

            vbus = m.get_param(IDX_VBUS)

            print(
                f"mechPos={pos:+.4f} rad, mechVel={vel:+.4f} rad/s, VBUS={vbus:.2f} V, mode={m.run_mode}"
            )
            time.sleep(0.05)

    except KeyboardInterrupt:
        print("\nStopping...")

    finally:
        try:
            m.disenable_motor(clear_error=0)
        except Exception:
            pass
        m.close()


if __name__ == "__main__":
    main()
