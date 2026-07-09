#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Piper 跟随控制（模仿 ARX 版本结构）
- 主臂：通过串口读取 7 路舵机
- 从臂：通过 piper_sdk 控制 Piper 6 关节 + 夹爪
"""

import os
import sys
import threading
import time
import re
import serial
import numpy as np
import importlib

DRY_RUN = False  # True: 只打印映射后的指令，不下发到从臂


# ====== Piper SDK 路径配置（若环境已 pip install piper_sdk 则无需此段） ======
SDK_ROOT_CANDIDATES = [
    os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "piper_sdk")),
]
for p in SDK_ROOT_CANDIDATES:
    if os.path.isdir(p) and p not in sys.path:
        sys.path.append(p)

try:
    _piper_sdk = importlib.import_module("piper_sdk")
    C_PiperInterface_V2 = _piper_sdk.C_PiperInterface_V2
except Exception as e:
    raise ImportError(
        "无法导入 piper_sdk。请先进入 conda 环境 piper，并确保 `pip install piper_sdk` 或 SDK 路径可用。"
    ) from e


# ====== 主臂串口读取类 ======
#/dev/ttyUSB0" 是右臂 /dev/ttyUSB1是左臂
class ServoReader:
    def __init__(self, port="/dev/ttyUSB0", baudrate=115200):
        self.SERIAL_PORT = port
        self.BAUDRATE = baudrate
        self.ser = serial.Serial(self.SERIAL_PORT, self.BAUDRATE, timeout=0.1)
        print(f"[ServoReader] 串口 {self.SERIAL_PORT} 已打开")

        self.zero_angles = [0.0] * 7
        self.current_angles = [0.0] * 7  # 单位：度（相对零位）
        self.lock = threading.Lock()

        self._init_servos()

    def send_command(self, cmd):
        self.ser.write(cmd.encode("ascii"))
        time.sleep(0.008)
        return self.ser.read_all().decode("ascii", errors="ignore")

    def pwm_to_angle(self, response_str, pwm_min=500, pwm_max=2500, angle_range=270):
        match = re.search(r"P(\d{4})", response_str)
        if not match:
            return None
        pwm_val = int(match.group(1))
        return (pwm_val - pwm_min) / (pwm_max - pwm_min) * angle_range

    def _init_servos(self):
        self.send_command("#000PVER!")
        for i in range(7):
            self.send_command("#000PCSK!")
            self.send_command(f"#{i:03d}PULK!")
            response = self.send_command(f"#{i:03d}PRAD!")
            angle = self.pwm_to_angle(response.strip())
            self.zero_angles[i] = angle if angle is not None else 0.0
        print("[ServoReader] 舵机初始角度校准完成")

    def read_loop(self, hz=100):
        dt = 1.0 / hz
        while True:
            new_angles = [0.0] * 7
            for i in range(7):
                response = self.send_command(f"#{i:03d}PRAD!")
                angle = self.pwm_to_angle(response.strip())
                if angle is not None:
                    new_angles[i] = angle - self.zero_angles[i]
            with self.lock:
                self.current_angles = new_angles
            time.sleep(dt)

    def get_angles(self):
        with self.lock:
            return list(self.current_angles)


# ====== Piper 从臂控制类 ======
class PiperTeleop:
    def __init__(self, can_name="can0", dry_run: bool = False):
        self.can_name = can_name
        self.dry_run = dry_run
        self.piper = None
        if not self.dry_run:
            self.piper = C_PiperInterface_V2(self.can_name)
            self.piper.ConnectPort()

            print("[PiperTeleop] 等待使能...")
            while not self.piper.EnablePiper():
                time.sleep(0.01)

            # 关节控制模式（参考 SDK demo）
            self.piper.ModeCtrl(0x01, 0x01, 30, 0x00)
            self.piper.GripperCtrl(0, 1000, 0x01, 0)
        else:
            print("[PiperTeleop] DRY_RUN 模式：仅打印控制量，不发送任何 Joint/Gripper 指令")

        # 6关节映射参数（servo0-5 -> joint0-5）
        self.dof = 6
        self.scale = [1.0] * self.dof
        self.offset_rad = [0.0] * self.dof

        # 夹爪通道映射（第7路舵机）
        self.gripper_index = 6
        self.gripper_open_deg = 0.0
        self.gripper_close_deg = -60.0
        self.gripper_invert = True
        self.gripper_gain = 2.0  # 放大开合幅度（与 teleop_sim 一致）
        self.gripper_max_m = 0.08  # SDK demo 常用 0.08m

        # 速度限制
        self.ctrl_dt = 0.01
        self.max_joint_vel = np.array([1.2, 1.2, 1.2, 2.0, 2.0, 2.0], dtype=np.float64)  # rad/s
        self.max_gripper_vel = 0.10  # m/s

        self._inited_cmd = False
        self._last_cmd_pos = np.zeros(self.dof, dtype=np.float64)
        self._last_cmd_grip = 0.0

        # SDK 关节弧度 -> 控制整型因子（demo: 57295.7795）
        self._rad_to_int = 57295.7795
        self._print_count = 0

    def _deg_to_rad_mapped(self, master_angles_deg):
        joints_rad = np.zeros(self.dof, dtype=np.float64)
        for j in range(self.dof):
            joints_rad[j] = np.deg2rad(master_angles_deg[j]) * self.scale[j] + self.offset_rad[j]

        # 与仿真一致：交换并反向部分关节（按实机可继续微调）
        joints_rad[3], joints_rad[4] = joints_rad[4], -joints_rad[3]
        return joints_rad

    def _map_gripper(self, master_angles_deg):
        grip_deg = master_angles_deg[self.gripper_index]

        # 参考 teleop_sim 的 piper 夹爪映射
        ratio = (grip_deg - self.gripper_close_deg) / max(
            1e-6, self.gripper_open_deg - self.gripper_close_deg
        )
        ratio = float(np.clip(ratio, 0.0, 1.0))
        if self.gripper_invert:
            ratio = 1.0 - ratio
        ratio = float(np.clip(ratio * self.gripper_gain, 0.0, 1.0))
        return ratio * self.gripper_max_m

    def send_cmd(self, master_angles_deg):
        desired_pos = self._deg_to_rad_mapped(master_angles_deg)
        desired_grip = self._map_gripper(master_angles_deg)

        if not self._inited_cmd:
            self._last_cmd_pos[:] = desired_pos
            self._last_cmd_grip = desired_grip
            self._inited_cmd = True

        dt = self.ctrl_dt

        # 关节限速
        max_step = self.max_joint_vel * dt
        delta = desired_pos - self._last_cmd_pos
        delta = np.clip(delta, -max_step, max_step)
        cmd_pos = self._last_cmd_pos + delta

        # 夹爪限速
        grip_step = self.max_gripper_vel * dt
        grip_delta = desired_grip - self._last_cmd_grip
        grip_cmd = self._last_cmd_grip + float(np.clip(grip_delta, -grip_step, grip_step))

        # 下发关节（SDK int）
        j = [int(round(v * self._rad_to_int)) for v in cmd_pos]

        # 下发夹爪（单位：微米，SDK demo 使用 abs）
        grip_um = int(round(abs(grip_cmd) * 1_000_000))

        if self.dry_run:
            self._print_count += 1
            if self._print_count % 10 == 0:
                print(f"[DRY_RUN] JointCtrl={j} | GripperCtrl={grip_um}")
        else:
            self.piper.JointCtrl(j[0], j[1], j[2], j[3], j[4], j[5])
            self.piper.GripperCtrl(grip_um, 1000, 0x01, 0)

        self._last_cmd_pos[:] = cmd_pos
        self._last_cmd_grip = grip_cmd


if __name__ == "__main__":

    try:
        from arm_filters import EMAFilter, AccelLimiter, DeadbandFilter, FilterChain,KalmanFilter
        chain = FilterChain([
            # DeadbandFilter(dof=7, threshold_deg=0.2),
            EMAFilter(dof=7, alpha=0.12),
            KalmanFilter(dof=7, Q=0.1, R=5.0),
            # AccelLimiter(dof=7, max_acc_deg_s2=150, max_vel_deg_s=90, dt=0.01),
        ])

        servo_reader = ServoReader(port="/dev/ttyUSB0", baudrate=115200)
        teleop = PiperTeleop(can_name="can_right", dry_run=DRY_RUN)

        t_reader = threading.Thread(target=servo_reader.read_loop, kwargs={"hz": 100}, daemon=True)
        t_reader.start()

        print("[Main] Piper 遥操作开始，按 Ctrl+C 退出。")
        while True:
            # master_angles = servo_reader.get_angles()
            # teleop.send_cmd(master_angles)

            filtered_angles = chain.update(servo_reader.get_angles())
            teleop.send_cmd(filtered_angles)

            time.sleep(teleop.ctrl_dt)

    except KeyboardInterrupt:
        print("\n[Main] 中断，结束程序。")
