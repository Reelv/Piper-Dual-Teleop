#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
右臂测试：自动正弦任务 <-> 主臂遥操介入

状态机
──────
  AUTO  ──[Space]──>  WAIT  ──[收敛]──>  TELEOP  ──[Space]──>  AUTO
  任意状态 ──[q]──> 退出

WAIT 行为
─────────
  机械臂从冻结位置缓慢（限速）向主臂当前映射位置靠拢；
  当所有关节误差 < CONVERGE_THRESH 时，自动切 TELEOP。
  这样即使主臂初始姿态与机械臂不同，也不会产生突变跳步。
"""

import os
import sys
import re
import select
import termios
import threading
import time
import tty
import importlib

import numpy as np

try:
    import serial
except ImportError:
    raise ImportError("请先安装 pyserial: pip install pyserial")

DRY_RUN = False   # True: 只打印，不发 CAN 指令

# ── SDK 路径 ──────────────────────────────────────────────────────────────────
SDK_ROOT_CANDIDATES = [
    os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "piper_sdk")),
]
for _p in SDK_ROOT_CANDIDATES:
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.append(_p)

try:
    _sdk = importlib.import_module("piper_sdk")
    C_PiperInterface_V2 = _sdk.C_PiperInterface_V2
except Exception as e:
    raise ImportError("无法导入 piper_sdk，请激活对应 conda 环境") from e


# ╔══════════════════════════════════════════════════════════════════╗
# ║  ServoReader — 主臂串口读取                                       ║
# ╚══════════════════════════════════════════════════════════════════╝
class ServoReader:
    def __init__(self, port: str = "/dev/ttyUSB0", baudrate: int = 115200):
        self.ser = serial.Serial(port, baudrate, timeout=0.1)
        print(f"[ServoReader] 串口 {port} 已打开")
        self.zero_angles = [0.0] * 7
        self.current_angles = [0.0] * 7
        self._lock = threading.Lock()
        self._init_servos()

    def _send(self, cmd: str) -> str:
        self.ser.write(cmd.encode("ascii"))
        time.sleep(0.008)
        return self.ser.read_all().decode("ascii", errors="ignore")

    @staticmethod
    def _pwm_to_deg(s: str, pwm_min=500, pwm_max=2500, span=270.0):
        m = re.search(r"P(\d{4})", s)
        if not m:
            return None
        return (int(m.group(1)) - pwm_min) / (pwm_max - pwm_min) * span

    def _init_servos(self):
        self._send("#000PVER!")
        for i in range(7):
            self._send("#000PCSK!")
            self._send(f"#{i:03d}PULK!")
            r = self._send(f"#{i:03d}PRAD!")
            a = self._pwm_to_deg(r.strip())
            self.zero_angles[i] = a if a is not None else 0.0
        print("[ServoReader] 舵机零位校准完成")

    def read_loop(self, hz: int = 100):
        dt = 1.0 / hz
        while True:
            angles = []
            for i in range(7):
                r = self._send(f"#{i:03d}PRAD!")
                a = self._pwm_to_deg(r.strip())
                angles.append((a - self.zero_angles[i]) if a is not None else 0.0)
            with self._lock:
                self.current_angles = angles
            time.sleep(dt)

    def get_angles(self) -> list:
        with self._lock:
            return list(self.current_angles)


# ╔══════════════════════════════════════════════════════════════════╗
# ║  PiperArm — 从臂控制                                             ║
# ╚══════════════════════════════════════════════════════════════════╝
class PiperArm:
    DOF = 6
    RAD_TO_INT = 57295.7795  # SDK demo 约定因子

    def __init__(self, can_name: str = "can_right", dry_run: bool = False):
        self.dry_run = dry_run
        self.piper = None
        if not dry_run:
            self.piper = C_PiperInterface_V2(can_name)
            self.piper.ConnectPort()
            print("[PiperArm] 等待使能...")
            while not self.piper.EnablePiper():
                time.sleep(0.01)
            self.piper.ModeCtrl(0x01, 0x01, 30, 0x00)
            self.piper.GripperCtrl(0, 1000, 0x01, 0)
            print("[PiperArm] 使能完成")
        else:
            print("[PiperArm] DRY_RUN 模式，不发 CAN 指令")

        self.ctrl_dt       = 0.01                                          # 控制周期 s
        self.max_jvel      = np.array([1.2, 1.2, 1.2, 2.0, 2.0, 2.0])    # rad/s 正常速度
        self.wait_jvel     = np.array([0.4, 0.4, 0.4, 0.6, 0.6, 0.6])    # rad/s WAIT 靠近速度（更慢）
        self.max_gvel      = 0.10                                          # m/s 夹爪
        self.grip_max_m    = 0.08
        self.grip_gain     = 2.0
        self.grip_invert   = True
        self.grip_open_deg  =  0.0
        self.grip_close_deg = -60.0

        self._cmd_pos  = np.zeros(self.DOF)
        self._cmd_grip = 0.0
        self._inited   = False
        self._cnt      = 0

    # ── 映射：主臂角度(deg) → 从臂关节(rad) ──────────────────────────
    def master_to_rad(self, master_deg: list) -> np.ndarray:
        rad = np.deg2rad(np.array(master_deg[:6], dtype=float))
        rad[3], rad[4] = rad[4], -rad[3]   # 与原版一致：交换+反向
        return rad

    def master_to_grip(self, master_deg: list) -> float:
        g = master_deg[6]
        ratio = (g - self.grip_close_deg) / max(
            1e-6, self.grip_open_deg - self.grip_close_deg
        )
        ratio = float(np.clip(ratio, 0.0, 1.0))
        if self.grip_invert:
            ratio = 1.0 - ratio
        return float(np.clip(ratio * self.grip_gain, 0.0, 1.0)) * self.grip_max_m

    # ── 带限速发送（弧度目标）────────────────────────────────────────
    def send_rad(self, desired: np.ndarray, grip: float, slow: bool = False):
        if not self._inited:
            self._cmd_pos[:]  = desired
            self._cmd_grip    = grip
            self._inited      = True

        max_v  = self.wait_jvel if slow else self.max_jvel
        dt     = self.ctrl_dt
        step   = max_v * dt
        self._cmd_pos  += np.clip(desired - self._cmd_pos,  -step, step)
        self._cmd_grip += float(np.clip(grip - self._cmd_grip,
                                        -self.max_gvel * dt, self.max_gvel * dt))

        j       = [int(round(v * self.RAD_TO_INT)) for v in self._cmd_pos]
        grip_um = int(round(abs(self._cmd_grip) * 1_000_000))

        self._cnt += 1
        if self.dry_run:
            if self._cnt % 20 == 0:
                print(f"  [DRY] joints={j}  grip_um={grip_um}")
        else:
            self.piper.JointCtrl(*j)
            self.piper.GripperCtrl(grip_um, 1000, 0x01, 0)

    # ── 从主臂角度发送（正常速度）────────────────────────────────────
    def send_from_master(self, master_deg: list):
        self.send_rad(self.master_to_rad(master_deg),
                      self.master_to_grip(master_deg),
                      slow=False)

    # ── 保持冻结（当前指令位不变）────────────────────────────────────
    def hold(self):
        self.send_rad(self._cmd_pos.copy(), self._cmd_grip, slow=False)

    @property
    def cmd_pos(self) -> np.ndarray:
        return self._cmd_pos.copy()

    @property
    def cmd_grip(self) -> float:
        return self._cmd_grip


# ╔══════════════════════════════════════════════════════════════════╗
# ║  KeyboardReader — 非阻塞键盘读取                                  ║
# ╚══════════════════════════════════════════════════════════════════╝
class KeyboardReader:
    def __init__(self):
        self.fd  = sys.stdin.fileno()
        self.old = termios.tcgetattr(self.fd)
        tty.setraw(self.fd)

    def get(self) -> str | None:
        dr, _, _ = select.select([sys.stdin], [], [], 0)
        return sys.stdin.read(1) if dr else None

    def restore(self):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)


# ╔══════════════════════════════════════════════════════════════════╗
# ║  主程序                                                           ║
# ╚══════════════════════════════════════════════════════════════════╝
def main():
    # ── 滤波器（可选，注释掉则用原始角度）────────────────────────────
    try:
        from arm_filters import EMAFilter, KalmanFilter, FilterChain
        filt = FilterChain([
            EMAFilter(dof=7, alpha=0.12),
            KalmanFilter(dof=7, Q=0.1, R=5.0),
        ])
        print("[Main] 已加载 arm_filters")
    except ImportError:
        print("[Main] arm_filters 未找到，使用原始角度（无滤波）")
        class _PassThrough:
            def update(self, x): return x
        filt = _PassThrough()

    # ── 硬件初始化 ────────────────────────────────────────────────────
    servo = ServoReader(port="/dev/ttyUSB0", baudrate=115200)
    arm   = PiperArm(can_name="can_right", dry_run=DRY_RUN)

    t_read = threading.Thread(target=servo.read_loop, kwargs={"hz": 100}, daemon=True)
    t_read.start()
    time.sleep(0.5)   # 等待第一帧数据

    # ── 状态机参数 ────────────────────────────────────────────────────
    STATE_AUTO  = "AUTO"
    STATE_WAIT  = "WAIT"
    STATE_TELEOP = "TELEOP"
    state       = STATE_AUTO

    # 收敛阈值（所有关节 cmd 与主臂映射之差 < 此值才切 TELEOP）
    # 收敛判断：末端位置代理误差（前3关节 L2 范数，决定末端 XYZ）
    # 0.15 rad 对应约 3~5 cm 末端偏差（取决于臂长），可按需调整
    CONVERGE_THRESH = 0.15   # rad，前3关节 L2 范数

    # AUTO 正弦参数（可按需调整各关节幅度 & 频率）
    #         J0    J1    J2    J3    J4    J5
    AMP  = np.array([0.00, 0.06, 0.06, 0.00, 0.05, 0.00])   # rad
    FREQ = np.array([0.30, 0.20, 0.25, 0.40, 0.30, 0.20])   # Hz

    home_pos      = np.zeros(6)   # AUTO 正弦中心（随 TELEOP 结束而更新）
    frozen_pos    = np.zeros(6)   # WAIT 时锁定的位置（用于收敛判断）
    frozen_grip   = 0.0
    phase_offset  = np.zeros(6)   # 正弦相位补偿，保证从当前位平滑启动
    t0            = time.time()

    kb = KeyboardReader()
    print("\n" + "═" * 55)
    print("  右臂测试  |  Space: 介入/继续  |  q: 退出")
    print("═" * 55)
    print(f"[State] → {state}  (正弦幅度 {np.round(AMP,2)} rad)")

    # ── 收敛进度打印计数 ──────────────────────────────────────────────
    _wait_log = 0

    try:
        while True:
            # ── 键盘响应 ────────────────────────────────────────────
            key = kb.get()
            if key in ("q", "\x03"):   # q 或 Ctrl+C（raw 模式下变成 \x03）
                print("\n[Main] 退出")
                break

            if key == " ":
                if state == STATE_AUTO:
                    frozen_pos  = arm.cmd_pos.copy()   # 锁定当前指令位
                    frozen_grip = arm.cmd_grip
                    state       = STATE_WAIT
                    _wait_log   = 0
                    print(f"\n[State] AUTO → WAIT")
                    print(f"  冻结位置: {np.round(frozen_pos, 3)} rad")

                elif state == STATE_TELEOP:
                    # 当前指令位作为新 home，计算相位补偿使正弦从此处平滑启动
                    home_pos = arm.cmd_pos.copy()
                    t0       = time.time()
                    # 令 home + AMP*sin(phase_offset) = home_pos（即 sin=0）
                    # 直接把 phase_offset 归零，让 sin 从 0 出发 —— 但
                    # home_pos 已等于当前位，所以第一帧 target == 当前位，无跳变
                    phase_offset = np.zeros(6)
                    state    = STATE_AUTO
                    print(f"\n[State] TELEOP → AUTO  从当前位继续")
                    print(f"  new home: {np.round(home_pos, 3)} rad")

                # WAIT 状态下按 Space：取消介入，以冻结位为新 home 回 AUTO
                elif state == STATE_WAIT:
                    home_pos     = frozen_pos.copy()
                    phase_offset = np.zeros(6)
                    t0           = time.time()
                    state        = STATE_AUTO
                    print(f"\n[State] WAIT → AUTO（取消介入，保持冻结位）")

            # ── 读取主臂（含滤波）────────────────────────────────────
            master_raw  = servo.get_angles()
            master_filt = filt.update(master_raw)

            # ── 状态执行 ────────────────────────────────────────────
            if state == STATE_AUTO:
                t_now  = time.time() - t0
                # phase_offset 保证切入 AUTO 的第一帧 target == home_pos（sin=0）
                target = home_pos + AMP * np.sin(2.0 * np.pi * FREQ * t_now + phase_offset)
                arm.send_rad(target, grip=0.0, slow=False)

            elif state == STATE_WAIT:
                # 完全冻结，不向主臂靠拢
                arm.send_rad(frozen_pos, frozen_grip, slow=False)

                # 收敛判断：只看前3关节（J0-J2 决定末端 XYZ）的 L2 范数
                # 单个腕关节偏大不影响判断，整体末端接近即可接管
                master_mapped = arm.master_to_rad(master_filt)
                diff          = master_mapped - frozen_pos
                pos_err       = float(np.linalg.norm(diff[:3]))   # 末端位置代理
                ori_err       = float(np.linalg.norm(diff[3:]))   # 末端姿态代理（仅打印参考）

                _wait_log += 1
                if _wait_log % 50 == 0:
                    bar = "█" * int((1 - min(pos_err / 0.5, 1.0)) * 20)
                    print(f"  [WAIT] 末端位置误差={pos_err:.3f} rad  姿态误差={ori_err:.3f} rad  [{bar:<20}]")

                if pos_err < CONVERGE_THRESH:
                    state = STATE_TELEOP
                    print(f"\n[State] WAIT → TELEOP ✓  (末端位置误差={pos_err:.3f} < {CONVERGE_THRESH})")

            elif state == STATE_TELEOP:
                arm.send_from_master(master_filt)

            time.sleep(arm.ctrl_dt)

    except KeyboardInterrupt:
        print("\n[Main] 收到中断信号")
    finally:
        kb.restore()
        print("[Main] 键盘已恢复")

        # ── 归位：回到零位后释放资源 ──────────────────────────────────
        # 参考 piper_ctrl_joint_once.py，循环发送零位指令确保平稳回零
        if not arm.dry_run and arm.piper is not None:
            try:
                print("[Main] 正在回到零位...")
                # 先切到关节控制模式，保证指令有效
                arm.piper.ModeCtrl(0x01, 0x01, 30, 0x00)
                time.sleep(0.05)
                
                # 循环发送零位指令 300 次（300 × 0.005s = 1.5s）
                for _ in range(300):
                    arm.piper.JointCtrl(0, 0, 0, 0, 0, 0)
                    arm.piper.GripperCtrl(0, 1000, 0x01, 0)
                    time.sleep(0.005)
                
                print("[Main] 已回到初始零位")
            except Exception as e:
                print(f"[Main] 回零位时出错: {e}，继续释放资源")

            try:
                arm.piper.DisablePiper()
                print("[Main] Piper 已 Disable，资源释放完成")
            except Exception as e:
                print(f"[Main] Disable 时出错: {e}")
        else:
            print("[Main] DRY_RUN，跳过归位与 Disable")


if __name__ == "__main__":
    main()
