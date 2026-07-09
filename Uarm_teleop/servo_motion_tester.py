#!/usr/bin/env python3
import re
import time
import serial

SERIAL_PORT = "/dev/ttyUSB0"
BAUDRATE = 115200
SERVO_IDS = list(range(7))  # 根据你的硬件可改成 [0,1,2]


def send_command(ser: serial.Serial, cmd: str, wait: float = 0.01) -> str:
    ser.write(cmd.encode("ascii"))
    time.sleep(wait)
    return ser.read_all().decode("ascii", errors="ignore")


def pwm_to_angle(response_str: str, pwm_min: int = 500, pwm_max: int = 2500, angle_range: float = 270.0):
    """从回包中提取 PWM 并转换为角度（度）"""
    match = re.search(r"P(\d{4})", response_str)
    if not match:
        return None
    pwm_val = int(match.group(1))
    return (pwm_val - pwm_min) / (pwm_max - pwm_min) * angle_range


def read_servo_angle(ser: serial.Serial, sid: int):
    response = send_command(ser, f"#{sid:03d}PRAD!")
    return pwm_to_angle(response.strip())


def main():
    print("=== 舵机对应关系测试工具 ===")
    print(f"串口: {SERIAL_PORT}, 波特率: {BAUDRATE}")
    print("先不要动舵机，程序将采集初始角度作为基准。")

    with serial.Serial(SERIAL_PORT, BAUDRATE, timeout=0.05) as ser:
        send_command(ser, "#000PVER!")

        # 可选：释放扭力，便于手动拨动
        for sid in SERVO_IDS:
            ack = send_command(ser, f"#{sid:03d}PULK!")
            if ack.strip():
                print(f"释放扭力 舵机{sid}: {ack.strip()}")

        baseline = {}
        current = {}

        for sid in SERVO_IDS:
            a = read_servo_angle(ser, sid)
            baseline[sid] = a
            current[sid] = a

        print("初始角度(度):")
        print(", ".join([f"{sid}:{baseline[sid]:.2f}" if baseline[sid] is not None else f"{sid}:None" for sid in SERVO_IDS]))
        print("\n现在请手动拨动某个舵机，观察哪个ID变化最大。Ctrl+C 退出。\n")

        # 触发参数：
        # 1) 单帧变化超过 move_step_threshold 认为“动了一下”
        # 2) 打印一次后进入锁定，直到连续静止若干帧才解锁
        move_step_threshold = 1.2
        quiet_step_threshold = 0.4
        rearm_quiet_frames = 5

        armed = True
        quiet_frames = 0
        prev_angles = current.copy()

        while True:
            max_sid = None
            max_step = 0.0
            max_angle = None

            for sid in SERVO_IDS:
                a = read_servo_angle(ser, sid)
                if a is None or baseline[sid] is None:
                    continue
                current[sid] = a
                if prev_angles[sid] is None:
                    prev_angles[sid] = a
                    continue

                step = a - prev_angles[sid]
                prev_angles[sid] = a

                if abs(step) > abs(max_step):
                    max_step = step
                    max_sid = sid
                    max_angle = a

            if max_sid is not None:
                if abs(max_step) >= move_step_threshold and armed:
                    total_delta = max_angle - baseline[max_sid]
                    print(
                        f"--> 动作检测: 舵机ID={max_sid}, 单帧变化={max_step:+.1f}°, "
                        f"当前角度={max_angle:.1f}°, 相对初始={total_delta:+.1f}°"
                    )
                    armed = False
                    quiet_frames = 0
                elif abs(max_step) < quiet_step_threshold:
                    quiet_frames += 1
                    if quiet_frames >= rearm_quiet_frames:
                        armed = True
                else:
                    quiet_frames = 0

            time.sleep(0.08)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n已退出测试。")
