#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
双臂遥操作 —— 多进程版本（安全约束）
  左主臂 (/dev/ttyUSB1)  →  左从臂 (can_left)
  右主臂 (/dev/ttyUSB0)  →  右从臂 (can_right)

每条臂独立运行在一个子进程中，互不干扰。
主进程只负责启动、监控、以及 Ctrl+C 优雅退出。
"""

import os
import sys
import re
import time
import threading
import signal
import importlib
import multiprocessing as mp

import serial
import numpy as np

# ==================== 全局配置（按需修改）====================

DRY_RUN = False          # True: 只打印映射后的指令，不下发

ARM_CONFIGS = [
    {
        "name":       "right",
        "serial_port": "/dev/ttyUSB0",
        "can_name":   "can_right",
        "safe_z_mm":  132.0,
    },
    {
        "name":       "left",
        "serial_port": "/dev/ttyUSB1",
        "can_name":   "can_left",
        "safe_z_mm":  133.0,
    },
]

# piper_sdk 额外搜索路径（已 pip install 则留空即可）
SDK_ROOT_CANDIDATES = [
    os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "piper_sdk")),
]

SERIAL_BAUDRATE   = 115200
CTRL_HZ           = 30          # 控制循环频率
CTRL_DT           = 1.0 / CTRL_HZ
SAFE_TCP_Z_MM     = 147.0        # 末端 Z 低于此值时触发安全约束
SAFE_CLAMP_JOINTS = [1,4]       # 安全区内只允许变小的关节（1-based 2/5）

# ==================== 工具函数 ====================

def _import_piper_sdk():
    for p in SDK_ROOT_CANDIDATES:
        if os.path.isdir(p) and p not in sys.path:
            sys.path.append(p)
    mod = importlib.import_module("piper_sdk")
    return mod.C_PiperInterface_V2


def _is_can_up(can_name: str) -> bool:
    path = f"/sys/class/net/{can_name}/operstate"
    if not os.path.exists(path):
        return False
    with open(path, "r", encoding="utf-8") as f:
        return f.read().strip().lower() == "up"


# ==================== 主臂串口读取 ====================

class ServoReader:
    """读取 7 路舵机角度（单位：度，相对零位）"""

    def __init__(self, port: str, baudrate: int = SERIAL_BAUDRATE):
        self.ser = serial.Serial(port, baudrate, timeout=0.05)
        self.zero_angles   = [0.0] * 7
        self.current_angles = [0.0] * 7
        self._lock = threading.Lock()
        self._init_servos()

    # ---------- 低层通信 ----------
    def _send(self, cmd: str) -> str:
        self.ser.write(cmd.encode("ascii"))
        time.sleep(0.008)
        return self.ser.read_all().decode("ascii", errors="ignore")

    @staticmethod
    def _pwm_to_angle(resp: str,
                      pwm_min: int = 500, pwm_max: int = 2500,
                      angle_range: float = 270.0) -> float | None:
        m = re.search(r"P(\d{4})", resp)
        if not m:
            return None
        pwm = int(m.group(1))
        return (pwm - pwm_min) / (pwm_max - pwm_min) * angle_range

    # ---------- 初始化零位 ----------
    def _init_servos(self):
        self._send("#000PVER!")
        for i in range(7):
            self._send("#000PCSK!")
            self._send(f"#{i:03d}PULK!")
            resp  = self._send(f"#{i:03d}PRAD!")
            angle = self._pwm_to_angle(resp.strip())
            self.zero_angles[i] = angle if angle is not None else 0.0

    # ---------- 后台读取线程 ----------
    def read_loop(self, hz: int = CTRL_HZ):
        dt = 1.0 / hz
        while True:
            new = []
            for i in range(7):
                resp  = self._send(f"#{i:03d}PRAD!")
                angle = self._pwm_to_angle(resp.strip())
                new.append((angle - self.zero_angles[i]) if angle is not None else 0.0)
            with self._lock:
                self.current_angles = new
            time.sleep(dt)

    def get_angles(self) -> list[float]:
        with self._lock:
            return list(self.current_angles)


# ==================== 从臂 Piper 控制 ====================

class PiperTeleop:
    """将主臂角度映射并发送到 Piper 从臂"""

    _RAD_TO_INT = 57295.7795   # rad -> SDK 整型因子


    def __init__(self, can_name: str, dry_run: bool = False, safe_z_mm: float = SAFE_TCP_Z_MM):
        self.dry_run  = dry_run
        self.piper    = None
        self.ctrl_dt  = CTRL_DT
        self.safe_z_mm = safe_z_mm

        if not dry_run:
            C_PiperInterface_V2 = _import_piper_sdk()
            self.piper = C_PiperInterface_V2(can_name)
            self.piper.ConnectPort()
            while not self.piper.EnablePiper():
                time.sleep(0.01)
            self.piper.ModeCtrl(0x01, 0x01, 30, 0x00)
            self.piper.GripperCtrl(0, 1000, 0x01, 0)

        # 映射参数
        self.dof    = 6
        self.scale  = [1.0] * self.dof
        self.offset = [0.0] * self.dof

        # 夹爪参数
        self.gripper_index     = 6
        self.gripper_open_deg  = 0.0
        self.gripper_close_deg = -30.0
        self.gripper_invert    = False
        self.gripper_gain      = 2.0
        self.gripper_max_m     = 0.08

        # 限速
        self.max_joint_vel  = np.array([1.1, 1.1, 1.1, 1.4, 1.4, 1.4])   # rad/s
        self.max_gripper_vel = 0.10                                         # m/s

        self._inited       = False
        self._last_pos     = np.zeros(self.dof)
        self._last_grip    = 0.0
        self._safe_active  = False
        self._safe_hold_pos = None


    # ---------- TCP Z 读取 ----------
    def _get_tcp_z(self) -> float | None:
        """读当前末端 Z（mm）；dry_run 或读取失败返回 None。"""
        if self.dry_run or self.piper is None:
            return None
        try:
            ep = self.piper.GetArmEndPoseMsgs().end_pose
            return ep.Z_axis * 1e-3   # SDK 单位 0.001mm → mm
        except Exception:
            return None
        
    # ---------- 角度映射 ----------
    def _map_joints(self, angles_deg: list[float]) -> np.ndarray:
        j = np.array([np.deg2rad(angles_deg[i]) * self.scale[i] + self.offset[i]
                      for i in range(self.dof)])
        j[3], j[4] = j[4], -j[3]   # 与仿真版保持一致
        return j

    def _map_gripper(self, angles_deg: list[float]) -> float:
        deg   = angles_deg[self.gripper_index]
        span  = max(1e-6, self.gripper_open_deg - self.gripper_close_deg)
        ratio = float(np.clip((deg - self.gripper_close_deg) / span, 0.0, 1.0))
        if self.gripper_invert:
            ratio = 1.0 - ratio
        return float(np.clip(ratio * self.gripper_gain, 0.0, 1.0)) * self.gripper_max_m

    # ---------- 限速并下发 ----------
    def send_cmd(self, angles_deg: list[float]):
        desired_pos_raw  = self._map_joints(angles_deg)
        desired_grip = self._map_gripper(angles_deg)

        tcp_z = self._get_tcp_z()
        if tcp_z is not None:
            if tcp_z < self.safe_z_mm:
                if not self._safe_active:
                    self._safe_active = True
                    self._safe_hold_pos = desired_pos_raw.copy()
            elif self._safe_active:
                self._safe_active = False
                self._safe_hold_pos = None

        if self._safe_active and self._safe_hold_pos is not None:
            desired_pos = self._safe_hold_pos.copy()
            desired_pos[0] = desired_pos_raw[0]
            for idx in SAFE_CLAMP_JOINTS:
                if 0 <= idx < self.dof:
                    desired_pos[idx] = min(desired_pos_raw[idx], self._safe_hold_pos[idx])
        else:
            desired_pos = desired_pos_raw

        if not self._inited:
            self._last_pos[:]  = desired_pos
            self._last_grip    = desired_grip
            self._inited       = True

        dt = self.ctrl_dt

        # 关节限速
        max_step = self.max_joint_vel * dt
        cmd_pos  = self._last_pos + np.clip(desired_pos - self._last_pos, -max_step, max_step)

        # 夹爪限速
        grip_step = self.max_gripper_vel * dt
        grip_cmd  = self._last_grip + float(
            np.clip(desired_grip - self._last_grip, -grip_step, grip_step))

        j_int    = [int(round(v * self._RAD_TO_INT)) for v in cmd_pos]
        grip_um  = int(round(abs(grip_cmd) * 1_000_000))

        if self.dry_run:
            self._print_count += 1
            if self._print_count % 10 == 0:
                print(f"[DRY_RUN] JointCtrl={j_int} | GripperCtrl={grip_um}")
        else:
            self.piper.JointCtrl(*j_int)
            self.piper.GripperCtrl(grip_um, 1000, 0x01, 0)

        self._last_pos[:]  = cmd_pos
        self._last_grip    = grip_cmd


# ==================== 滤波链（可选）====================

def _build_filter_chain():
    """尝试加载 arm_filters；若不存在则返回 None（直通）。"""
    try:
        from arm_filters import EMAFilter, KalmanFilter, FilterChain
        chain = FilterChain([
            EMAFilter(dof=7, alpha=0.1),
            KalmanFilter(dof=7, Q=0.1, R=5.0),
        ])
        return chain
    except ImportError:
        return None


# ==================== 单臂子进程入口 ====================

def _arm_process(cfg: dict, stop_event: mp.Event, dry_run: bool):
    """
    每个子进程运行一条臂的完整遥操作循环：
        ServoReader -> FilterChain -> PiperTeleop
    """
    name        = cfg["name"]
    serial_port = cfg["serial_port"]
    can_name    = cfg["can_name"]

    # 子进程忽略 SIGINT（由主进程统一处理）
    signal.signal(signal.SIGINT, signal.SIG_IGN)

    print(f"[{name}] 进程启动 | serial={serial_port} can={can_name}")

    # ---------- CAN 检查 ----------
    if not dry_run and not _is_can_up(can_name):
        print(f"[{name}] 错误：{can_name} 未 UP，子进程退出。")
        return

    # ---------- 初始化 ----------
    try:
        reader = ServoReader(port=serial_port)
        teleop = PiperTeleop(
            can_name=can_name,
            dry_run=dry_run,
            safe_z_mm=cfg.get("safe_z_mm", SAFE_TCP_Z_MM),
        )
    except Exception as exc:
        print(f"[{name}] 初始化失败：{exc}")
        return

    chain = _build_filter_chain()

    # 启动舵机读取线程
    t = threading.Thread(target=reader.read_loop, kwargs={"hz": CTRL_HZ}, daemon=True)
    t.start()

    print(f"[{name}] 遥操作循环开始。")

    # ---------- 控制循环 ----------
    while not stop_event.is_set():
        angles = reader.get_angles()
        if chain is not None:
            angles = chain.update(angles)
        teleop.send_cmd(angles)
        time.sleep(CTRL_DT)

    print(f"[{name}] 收到停止信号，子进程退出。")


# ==================== 主进程 ====================

def main():
    print("=== 双臂遥操作（多进程版）===")
    print(f"    DRY_RUN = {DRY_RUN}")
    for cfg in ARM_CONFIGS:
        print(f"    {cfg['name']:5s}: {cfg['serial_port']} -> {cfg['can_name']}")
    print()

    stop_event = mp.Event()

    # 创建子进程
    processes = []
    for cfg in ARM_CONFIGS:
        p = mp.Process(
            target=_arm_process,
            args=(cfg, stop_event, DRY_RUN),
            name=f"arm_{cfg['name']}",
            daemon=True,
        )
        processes.append(p)

    # 启动
    for p in processes:
        p.start()

    # 主进程捕获 Ctrl+C
    def _on_sigint(sig, frame):
        print("\n[Main] Ctrl+C 捕获，正在通知子进程停止...")
        stop_event.set()

    signal.signal(signal.SIGINT, _on_sigint)

    # 等待所有子进程结束
    try:
        for p in processes:
            p.join()
    except Exception:
        stop_event.set()
        for p in processes:
            p.join(timeout=3)

    print("[Main] 所有臂已停止，程序结束。")


if __name__ == "__main__":
    # Windows 需要 freeze_support()，Linux/macOS 可忽略
    mp.set_start_method("fork")   # Linux 默认即 fork，显式声明更稳定
    main()
