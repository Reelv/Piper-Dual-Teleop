"""
单个舵机硬件零位写入工具
用法: python servo_set_zero_single.py --joint 1 --port /dev/ttyUSB0
"""

import serial
import time
import re
import argparse


class SingleServoZeroWriter:
    def __init__(self, port: str = '/dev/ttyUSB0', baudrate: int = 115200):
        print(f"[INFO] 连接串口 {port}...")
        self.ser = serial.Serial(port, baudrate, timeout=0.01)
        time.sleep(0.5)
        print("[INFO] 连接成功")

    def send_command(self, cmd: str) -> str:
        try:
            self.ser.reset_input_buffer()
        except Exception:
            pass
        self.ser.write(cmd.encode('ascii'))
        time.sleep(0.004)
        chunks = []
        t0 = time.monotonic()
        while time.monotonic() - t0 < 0.02:
            n = self.ser.in_waiting
            if n > 0:
                chunks.append(self.ser.read(n))
            time.sleep(0.001)
        if not chunks:
            return ""
        return b"".join(chunks).decode('ascii', errors='ignore')

    def pwm_to_angle(self, response_str: str) -> float | None:
        matches = re.findall(r'P(\d{4})', response_str)
        if not matches:
            return None
        pwm = int(matches[-1])
        return round((pwm - 500) / (2500 - 500) * 270.0, 2)

    def angle_to_pwm(self, angle_deg: float) -> int:
        return max(500, min(2500, int(500 + (angle_deg / 270.0) * 2000)))

    def read_angle(self, joint: int) -> float | None:
        self.send_command("#000PCSK!")
        self.send_command(f'#{joint:03d}PULK!')
        resp = self.send_command(f'#{joint:03d}PRAD!')
        return self.pwm_to_angle(resp.strip())

    def move_to(self, joint: int, angle_deg: float, duration_ms: int = 2000):
        pwm = self.angle_to_pwm(angle_deg)
        self.send_command(f'#{joint:03d}P{pwm:04d}T{duration_ms:04d}!')
        print(f"[INFO] 关节{joint} → {angle_deg:.1f}° (PWM={pwm})，等待 {duration_ms/1000:.1f}s...")
        time.sleep(duration_ms / 1000.0 + 0.5)

    def write_zero(self, joint: int) -> bool:
        """将当前位置写入为硬件零位"""
        resp = self.send_command(f'#{joint:03d}PCSK!')
        time.sleep(0.2)
        after = self.read_angle(joint)
        if after is not None and abs(after - 135.0) < 5.0:
            print(f"[✅] 关节{joint} 零位写入成功，当前读回: {after}°")
            return True
        else:
            print(f"[❌] 关节{joint} 写入可能失败，读回: {after}°")
            return False

    def run(self, joint: int):
        print("\n" + "=" * 45)
        print(f"  操作对象：关节 {joint}")
        print("=" * 45)

        # 读取当前角度
        angle = self.read_angle(joint)
        print(f"\n当前角度: {angle}°")
        if angle is not None:
            print(f"正向余量: {270 - angle:.1f}°  负向余量: {angle:.1f}°")

        while True:
            print("\n─" * 35)
            print("  1. 再次读取当前角度")
            print("  2. 移动到指定角度")
            print("  3. 移动到中位 135°")
            print("  4. ⚠️  写入当前位置为硬件零位")
            print("  0. 退出")
            print("─" * 35)

            choice = input("请选择: ").strip()

            if choice == '1':
                angle = self.read_angle(joint)
                print(f"当前角度: {angle}°")
                if angle is not None:
                    print(f"正向余量: {270 - angle:.1f}°  负向余量: {angle:.1f}°")

            elif choice == '2':
                try:
                    a = float(input("目标角度（0~270°）: "))
                    t = int(input("运动时长（毫秒）: "))
                    if 0 <= a <= 270:
                        self.move_to(joint, a, t)
                        angle = self.read_angle(joint)
                        print(f"到达角度: {angle}°")
                    else:
                        print("[ERR] 角度超出范围")
                except ValueError:
                    print("[ERR] 请输入数字")

            elif choice == '3':
                confirm = input("关节将运动到 135°，确认？(y/n): ")
                if confirm.lower() == 'y':
                    self.move_to(joint, 135.0, 2000)
                    angle = self.read_angle(joint)
                    print(f"到达角度: {angle}°")

            elif choice == '4':
                angle = self.read_angle(joint)
                print(f"\n⚠️  当前角度: {angle}°")
                print("   写入后此位置将对应 PWM=1500（中点）")
                print("   操作不可撤销！")
                confirm = input("   确认写入？(输入 YES): ")
                if confirm == 'YES':
                    self.write_zero(joint)
                else:
                    print("[INFO] 已取消")

            elif choice == '0':
                break
            else:
                print("[ERR] 无效选项")

    def close(self):
        self.ser.close()
        print("[INFO] 串口已关闭")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description='单舵机零位写入工具')
    parser.add_argument('--joint', type=int, required=True, help='关节编号（0~6）')
    parser.add_argument('--port',  type=str, default='/dev/ttyUSB0')
    parser.add_argument('--baud',  type=int, default=115200)
    args = parser.parse_args()

    writer = SingleServoZeroWriter(port=args.port, baudrate=args.baud)
    try:
        writer.run(args.joint)
    finally:
        writer.close()