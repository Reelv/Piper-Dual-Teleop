#!/usr/bin/env python3
import re
import time
import serial


JOINT_IDS = list(range(7))
MODE = "all"  # "all" 或 "single"
SINGLE_JOINT_ID = 3
SERIAL_PORT = "/dev/ttyUSB0"
BAUDRATE = 115200


def send_command(ser: serial.Serial, cmd: str, wait_s: float = 0.01) -> str:
    ser.write(cmd.encode("ascii"))
    time.sleep(wait_s)
    return ser.read_all().decode("ascii", errors="ignore")


def pwm_to_angle(response_str: str, pwm_min: int = 500, pwm_max: int = 2500, angle_range: float = 270.0):
    # 兼容粘包，取最后一个 Pxxxx
    matches = re.findall(r"P(\d{4})", response_str)
    if not matches:
        return None
    pwm_val = int(matches[-1])
    return (pwm_val - pwm_min) / (pwm_max - pwm_min) * angle_range


def read_servo_angle(ser: serial.Serial, joint_id: int, retry: int = 5):
    cmd = f"#{joint_id:03d}PRAD!"
    for _ in range(retry):
        resp = send_command(ser, cmd)
        angle = pwm_to_angle(resp.strip())
        if angle is not None:
            return angle
    return None


def main():
    if MODE not in {"all", "single"}:
        raise ValueError('MODE 必须是 "all" 或 "single"')

    if MODE == "single":
        target_ids = [SINGLE_JOINT_ID]
    else:
        target_ids = JOINT_IDS

    for joint_id in target_ids:
        if joint_id < 0 or joint_id > 999:
            raise ValueError("目标ID中存在非法值（必须在 0~999）")

    with serial.Serial(SERIAL_PORT, BAUDRATE, timeout=0.05) as ser:
        # 可选握手
        send_command(ser, "#000PVER!")
        for joint_id in target_ids:
            angle = read_servo_angle(ser, joint_id)
            if angle is None:
                print(f"舵机{joint_id}: 读取失败（未返回有效角度）")
                continue

            remaining_pos = 270.0 - angle
            remaining_neg = angle

            print(
                f"舵机{joint_id} | 初始绝对角度: {angle:.1f}° | 剩余正向行程: {remaining_pos:.1f}° | 剩余负向行程: {remaining_neg:.1f}°"
            )


if __name__ == "__main__":
    main()
