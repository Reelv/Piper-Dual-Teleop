#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
teleop_with_instructions.py
──────────────────────────
双臂遥操作 + 真机数据采集（多进程版）+ 录制前显示任务指令

与 teleop_with_recording.py 的区别：
  每次录制开始前，自动从 instructions/ 目录加载并打印对应的 episode{N}.json，
  方便遥操作时对照执行。

架构：
  ┌─────────────────────────────────────────────────────┐
  │  子进程 arm_left   ServoReader → Filter → PiperTeleop│
  │  子进程 arm_right  ServoReader → Filter → PiperTeleop│
  │       │                                              │
  │       └── mp.Queue(data_q) ──► 主进程 FrameMerger   │
  │                                    ↓                 │
  │                             QueuedDataRecorder       │
  │                                    ↓                 │
  │                    {save_dir}/data/episode{N}.hdf5   │
  └─────────────────────────────────────────────────────┘

录制字段（每帧）：
  timestamp              : float,    UNIX 时间戳（两臂均值）
  left/right_master_angles : list[7], 主臂舵机角度（度，相对零位）
  left/right_joint_cmd   : list[6],  发给从臂的关节指令（弧度，限速后）
  left/right_gripper_cmd : float,    发给从臂的夹爪指令（米，限速后）
  left/right_joint_state : ndarray[6], 从臂真实关节角度（弧度）  ← 新增
  left/right_end_pose    : ndarray[6], 从臂末端位姿 XYZ(mm)+RxRyRz(deg) ← 新增
  left/right_gripper_state : float,  从臂真实夹爪状态（米）← 新增
  [相机键]               : ndarray,  BGR 图像（如配置了相机）

键盘控制流程（主进程终端，阻塞式确认）：
  每条轨迹：
    [Enter]      → 开始录制
    [Enter]      → 停止录制
    保存？[y/n]  → y 写盘 / n 丢弃
    继续？[y/q]  → y 录制下一条 / q 退出程序

可选相机（在 CAMERA_CONFIGS 中配置）：
  支持 RealSense（需要 pyrealsense2），内参自动读取并写入 HDF5。
"""

import os
import sys
import re
import json
import time
import threading
import signal
import importlib
import multiprocessing as mp
import select
import cv2
import serial
import numpy as np

from real_data_recorder import QueuedDataRecorder
import pyrealsense2 as rs
# ======================== 全局配置 ========================

DRY_RUN    = False
RECORD_DIR = "./"

ARM_CONFIGS = [
    {"name": "right", "serial_port": "/dev/ttyUSB0", "can_name": "can_right"},
    {"name": "left",  "serial_port": "/dev/ttyUSB1", "can_name": "can_left"},
]

AUTO_DETECT_REALSENSE = False

REALSENSE_KEY_ORDER = [
    "head_camera",
    "wrist_left_camera",
    "wrist_right_camera",
]

CAMERA_CONFIGS: list[dict] = [
    # Fill these with your own RealSense serial numbers when recording images.
    # {"key": "head_camera",        "serial": "YOUR_HEAD_CAMERA_SERIAL"},
    # {"key": "wrist_left_camera",  "serial": "YOUR_LEFT_WRIST_CAMERA_SERIAL"},
    # {"key": "wrist_right_camera", "serial": "YOUR_RIGHT_WRIST_CAMERA_SERIAL"},
]

SDK_ROOT_CANDIDATES = [
    os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "piper_sdk")),
]

SERIAL_BAUDRATE = 115200
CTRL_HZ  = 50
CTRL_DT  = 1.0 / CTRL_HZ

DATA_QUEUE_MAXSIZE = 20000

INSTRUCTIONS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "instructions")

# ======================== 指令加载 ========================

def _load_and_print_instructions(ep_idx: int, instructions_dir: str = INSTRUCTIONS_DIR):
    """
    从 instructions/ 目录加载 episode{N}.json 并打印任务描述。
    如果文件不存在则静默跳过。
    """
    path = os.path.join(instructions_dir, f"episode{ep_idx}.json")
    if not os.path.exists(path):
        print(f"  [提示] 未找到指令文件 {path}，跳过。")
        return

    try:
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
    except Exception as e:
        print(f"  [警告] 读取指令文件失败：{e}")
        return

    print(f"\n{'─' * 55}")
    print(f"  📋 Episode {ep_idx} 任务指令")
    print(f"{'─' * 55}")

    for category, label in [("seen", "Seen"), ("unseen", "Unseen")]:
        items = data.get(category, [])
        if items:
            print(f"\n  [{label}]")
            for i, text in enumerate(items, 1):
                print(f"    {i}. {text}")

    print(f"{'─' * 55}\n")

# ======================== 工具函数 ========================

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


# ======================== 主臂串口读取 ========================

class ServoReader:
    """读取 7 路舵机角度（度，相对零位）"""

    def __init__(self, port: str, baudrate: int = SERIAL_BAUDRATE):
        self.ser = serial.Serial(port, baudrate, timeout=0.1)
        self.zero_angles    = [0.0] * 7
        self.current_angles = [0.0] * 7
        self._lock = threading.Lock()
        self._init_servos()

    def _send(self, cmd: str) -> str:
        self.ser.write(cmd.encode("ascii"))
        time.sleep(0.008)
        return self.ser.read_all().decode("ascii", errors="ignore")

    @staticmethod
    def _pwm_to_angle(resp: str,
                      pwm_min: int = 500, pwm_max: int = 2500,
                      angle_range: float = 270.0) -> "float | None":
        m = re.search(r"P(\d{4})", resp)
        if not m:
            return None
        pwm = int(m.group(1))
        return (pwm - pwm_min) / (pwm_max - pwm_min) * angle_range

    def _init_servos(self):
        self._send("#000PVER!")
        for i in range(7):
            self._send("#000PCSK!")
            self._send(f"#{i:03d}PULK!")
            resp  = self._send(f"#{i:03d}PRAD!")
            angle = self._pwm_to_angle(resp.strip())
            self.zero_angles[i] = angle if angle is not None else 0.0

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

    def get_angles(self) -> list:
        with self._lock:
            return list(self.current_angles)


# ======================== 从臂 Piper 控制 ========================

class PiperTeleop:
    """
    将主臂角度映射并发送到 Piper 从臂。

    send_cmd() 返回五元组：
        (joint_cmd, gripper_cmd, joint_state, gripper_state, end_pose)

        joint_cmd     : np.ndarray[6]  发出的关节指令（弧度，限速后）
        gripper_cmd   : float          发出的夹爪指令（米，限速后）
        joint_state   : np.ndarray[6]  从臂真实关节角度（弧度）
        gripper_state : float          夹爪真实状态（米）
        end_pose      : np.ndarray[6]  末端位姿 [X,Y,Z(mm), RX,RY,RZ(deg)]
    """

    _RAD_TO_INT = 57295.7795

    def __init__(self, can_name: str, dry_run: bool = False):
        self.dry_run = dry_run
        self.piper   = None
        self.ctrl_dt = CTRL_DT

        if not dry_run:
            C_PiperInterface_V2 = _import_piper_sdk()
            self.piper = C_PiperInterface_V2(can_name)
            self.piper.ConnectPort()
            while not self.piper.EnablePiper():
                time.sleep(0.01)
            self.piper.ModeCtrl(0x01, 0x01, 30, 0x00)
            self.piper.GripperCtrl(0, 1000, 0x01, 0)

        self.dof    = 6
        self.scale  = [1.0] * self.dof
        self.offset = [0.0] * self.dof

        self.gripper_index     = 6
        self.gripper_open_deg  = 0.0
        self.gripper_close_deg = -30.0
        self.gripper_invert    = False
        self.gripper_gain      = 2.0
        self.gripper_max_m     = 0.08

        self.max_joint_vel   = np.array([1.5, 1.5, 1.5, 2.0, 2.0, 2.0])
        self.max_gripper_vel = 0.10

        self._inited    = False
        self._last_pos  = np.zeros(self.dof)
        self._last_grip = 0.0
        self._print_cnt = 0

    def _map_joints(self, angles_deg: list) -> np.ndarray:
        j = np.array([np.deg2rad(angles_deg[i]) * self.scale[i] + self.offset[i]
                      for i in range(self.dof)])
        j[3], j[4] = j[4], -j[3]
        return j

    def _map_gripper(self, angles_deg: list) -> float:
        deg  = angles_deg[self.gripper_index]
        span = max(1e-6, self.gripper_open_deg - self.gripper_close_deg)
        ratio = float(np.clip((deg - self.gripper_close_deg) / span, 0.0, 1.0))
        if self.gripper_invert:
            ratio = 1.0 - ratio
        return float(np.clip(ratio * self.gripper_gain, 0.0, 1.0)) * self.gripper_max_m

    def _read_joint_state(self) -> np.ndarray:
        """
        读取从臂真实关节角度，返回弧度 ndarray[6]。
        SDK 返回值单位为 0.001 deg，乘以 1e-3 后转弧度。
        读取失败时返回上一次指令值（降级处理）。
        """
        try:
            js = self.piper.GetArmJointMsgs().joint_state
            deg = np.array([
                js.joint_1, js.joint_2, js.joint_3,
                js.joint_4, js.joint_5, js.joint_6,
            ], dtype=np.float64) * 1e-3          # → deg
            return np.deg2rad(deg).astype(np.float32)
        except Exception:
            return self._last_pos.copy().astype(np.float32)

    def _read_gripper_state(self) -> float:
        """
        读取从臂真实夹爪开合，返回米。
        SDK grippers_angle 单位为 0.001 deg；按 70 deg 满行程映射到 gripper_max_m。
        读取失败时返回上一次夹爪指令值（降级处理）。
        """
        try:
            gs = self.piper.GetArmGripperMsgs().gripper_state
            ratio = float(gs.grippers_angle) * 1e-3 / 70.0
            ratio = float(np.clip(ratio, 0.0, 1.0))
            return ratio * self.gripper_max_m
        except Exception:
            return float(self._last_grip)

    def _read_end_pose(self) -> np.ndarray:
        """
        读取从臂末端位姿，返回 ndarray[6]：
          [X(mm), Y(mm), Z(mm), RX(deg), RY(deg), RZ(deg)]
        SDK 返回值单位为 0.001 mm 或 0.001 deg。
        读取失败时返回零向量。
        """
        try:
            ep = self.piper.GetArmEndPoseMsgs().end_pose
            return np.array([
                ep.X_axis,  ep.Y_axis,  ep.Z_axis,
                ep.RX_axis, ep.RY_axis, ep.RZ_axis,
            ], dtype=np.float32) * 1e-3           # → mm / deg
        except Exception:
            return np.zeros(6, dtype=np.float32)

    def send_cmd(self, angles_deg: list) -> tuple:
        """
        发送指令并读取从臂真实状态。

        Returns
        -------
        joint_cmd     : np.ndarray[6]  关节指令（弧度）
        gripper_cmd   : float          夹爪指令（米）
        joint_state   : np.ndarray[6]  真实关节角度（弧度）
        gripper_state : float          真实夹爪状态（米）
        end_pose      : np.ndarray[6]  末端位姿（mm / deg）
        """
        desired_pos  = self._map_joints(angles_deg)
        desired_grip = self._map_gripper(angles_deg)

        if not self._inited:
            self._last_pos[:] = desired_pos
            self._last_grip   = desired_grip
            self._inited      = True

        dt = self.ctrl_dt
        max_step = self.max_joint_vel * dt
        cmd_pos  = self._last_pos + np.clip(desired_pos - self._last_pos,
                                            -max_step, max_step)

        grip_step = self.max_gripper_vel * dt
        grip_cmd  = self._last_grip + float(
            np.clip(desired_grip - self._last_grip, -grip_step, grip_step))

        j_int   = [int(round(v * self._RAD_TO_INT)) for v in cmd_pos]
        grip_um = int(round(abs(grip_cmd) * 1_000_000))

        if self.dry_run:
            self._print_cnt += 1
            if self._print_cnt % 10 == 0:
                print(f"[DRY_RUN] JointCtrl={j_int} | GripperCtrl={grip_um}")
            # dry_run：用指令值代替真实反馈
            joint_state   = cmd_pos.copy().astype(np.float32)
            gripper_state = grip_cmd
            end_pose      = np.zeros(6, dtype=np.float32)
        else:
            # ── 发送指令 ──────────────────────────────────
            self.piper.JointCtrl(*j_int)
            self.piper.GripperCtrl(grip_um, 1000, 0x01, 0)

            # ── 读取从臂真实状态 ───────────────────────────
            joint_state   = self._read_joint_state()   # ndarray[6], rad
            gripper_state = self._read_gripper_state() # float, m
            end_pose      = self._read_end_pose()      # ndarray[6], mm/deg

        self._last_pos[:] = cmd_pos
        self._last_grip   = grip_cmd

        return cmd_pos.copy(), grip_cmd, joint_state, gripper_state, end_pose


# ======================== 相机采集线程 ========================

def _rs_start_with_fallback(pipeline, serial_number: str = None):
    width, height, fps = 640, 480, 30
    # for fmt in [rs.format.bgr8, rs.format.rgb8, rs.format.yuyv]:
    for fmt in [rs.format.rgb8, rs.format.bgr8, rs.format.yuyv]: 
        cfg = rs.config()
        if serial_number:
            cfg.enable_device(serial_number)
        cfg.enable_stream(rs.stream.color, width, height, fmt, fps)
        try:
            cfg.resolve(rs.pipeline_wrapper(pipeline))
            profile = pipeline.start(cfg)
            return profile, fmt
        except RuntimeError:
            continue
    raise RuntimeError(f"相机 {serial_number or 'unknown'} 不支持 640x480@30 彩色流")


# def _rs_frame_to_bgr(color_frame) -> np.ndarray:
#     img = np.asanyarray(color_frame.get_data())
#     fmt = color_frame.profile.format()
#     if fmt == rs.format.bgr8:
#         return img
#     if fmt == rs.format.rgb8:
#         return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
#     if fmt == rs.format.yuyv:
#         return cv2.cvtColor(img, cv2.COLOR_YUV2BGR_YUY2)
#     if len(img.shape) == 2:
#         return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
#     return img
def _rs_frame_to_rgb(color_frame) -> np.ndarray:  # ← 改名，更清晰

    img = np.asanyarray(color_frame.get_data())
    fmt = color_frame.profile.format()
    
    # 修改：所有分支都返回 RGB
    if fmt == rs.format.rgb8:
        return img  # 已经是 RGB
    if fmt == rs.format.bgr8:
        return cv2.cvtColor(img, cv2.COLOR_BGR2RGB)  # BGR → RGB
    if fmt == rs.format.yuyv:
        return cv2.cvtColor(img, cv2.COLOR_YUV2RGB_YUY2)  # YUYV → RGB
    if len(img.shape) == 2:
        return cv2.cvtColor(img, cv2.COLOR_GRAY2RGB)  # Gray → RGB
    return img

def _rs_intrinsic_matrix(profile) -> "np.ndarray | None":
    """从 RealSense pipeline profile 中读取内参矩阵（3x3 float32）。"""
    try:
        import pyrealsense2 as rs
        streams = profile.get_streams()
        for s in streams:
            if s.stream_type() == rs.stream.color:
                intr = s.as_video_stream_profile().get_intrinsics()
                K = np.array([
                    [intr.fx,       0, intr.ppx],
                    [      0, intr.fy, intr.ppy],
                    [      0,       0,         1],
                ], dtype=np.float32)
                return K
    except Exception:
        pass
    return None


class CameraCapture:
    """
    管理多路 RealSense 相机，后台线程持续抓帧。
    get_frames() 返回 {key: bgr_ndarray or None}。
    intrinsics 属性返回 {key+"_intrinsic": 3x3 矩阵}。
    """

    def __init__(self, auto_detect: bool = True,
                 key_order: list = None,
                 configs: list = None):
        import pyrealsense2 as rs

        self._pipelines:  dict = {}
        self._frames:     dict = {}
        self._intrinsics: dict = {}
        self._lock  = threading.Lock()
        self._stop  = threading.Event()

        if auto_detect:
            ctx     = rs.context()
            devices = ctx.query_devices()
            if len(devices) == 0:
                print("[Camera] 未检测到 RealSense 设备，相机功能关闭。")
                return
            serials = [d.get_info(rs.camera_info.serial_number) for d in devices]
            keys    = (key_order or REALSENSE_KEY_ORDER)[:len(serials)]
            print(f"[Camera] 检测到 {len(serials)} 个 RealSense 相机：{serials}")
            cam_list = [{"key": k, "serial": s} for k, s in zip(keys, serials)]
        else:
            cam_list = configs or []

        for item in cam_list:
            key    = item["key"]
            serial = item.get("serial")
            pipe   = rs.pipeline()
            try:
                profile, fmt = _rs_start_with_fallback(pipe, serial)
                self._pipelines[key] = pipe
                self._frames[key]    = None
                K = _rs_intrinsic_matrix(profile)
                if K is not None:
                    self._intrinsics[f"{key}_intrinsic"] = K
                    print(f"[Camera] ✔ {key}  SN={serial}  fmt={fmt}  内参已读取")
                else:
                    print(f"[Camera] ✔ {key}  SN={serial}  fmt={fmt}  内参读取失败（使用占位）")
            except Exception as e:
                print(f"[Camera] ✘ {key}  SN={serial}  启动失败：{e}")

    def start(self):
        if not self._pipelines:
            return
        t = threading.Thread(target=self._capture_loop,
                             daemon=True, name="CamCapture")
        t.start()

    def stop(self):
        self._stop.set()
        for pipe in self._pipelines.values():
            try:
                pipe.stop()
            except Exception:
                pass

    def _capture_loop(self):
        while not self._stop.is_set():
            new = {}
            for key, pipe in self._pipelines.items():
                try:
                    frames = pipe.wait_for_frames(timeout_ms=50)
                    cf     = frames.get_color_frame()
                    new[key] = _rs_frame_to_rgb(cf) if cf else None
                except Exception:
                    new[key] = None
            with self._lock:
                self._frames.update(new)

    def get_frames(self) -> dict:
        """返回最新帧 + 内参（内参每帧重复写入，recorder 取第一帧存储）。"""
        with self._lock:
            frames = {k: (v.copy() if v is not None else None)
                      for k, v in self._frames.items()}
        frames.update(self._intrinsics)
        return frames

    @property
    def active_keys(self) -> list:
        return list(self._pipelines.keys())


# ======================== 单臂子进程 ========================

def _arm_process(cfg: dict, stop_event, data_queue, dry_run: bool):
    name        = cfg["name"]
    serial_port = cfg["serial_port"]
    can_name    = cfg["can_name"]

    signal.signal(signal.SIGINT, signal.SIG_IGN)

    print(f"[{name}] 子进程启动 | serial={serial_port} can={can_name}")

    if not dry_run and not _is_can_up(can_name):
        print(f"[{name}] 错误：{can_name} 未 UP，子进程退出。")
        return

    try:
        reader = ServoReader(port=serial_port)
        teleop = PiperTeleop(can_name=can_name, dry_run=dry_run)
    except Exception as exc:
        print(f"[{name}] 初始化失败：{exc}")
        return

    chain = None
    try:
        from arm_filters import EMAFilter, KalmanFilter, FilterChain
        chain = FilterChain([EMAFilter(dof=7, alpha=0.12),
                             KalmanFilter(dof=7, Q=0.1, R=5.0)])
    except ImportError:
        pass

    t = threading.Thread(target=reader.read_loop,
                         kwargs={"hz": CTRL_HZ}, daemon=True)
    t.start()

    print(f"[{name}] 遥操作循环开始。")

    while not stop_event.is_set():
        ts     = time.time()
        angles = reader.get_angles()

        if chain is not None:
            angles = chain.update(angles)

        # ── send_cmd 返回五元组（新增 joint_state / gripper_state / end_pose）──
        joint_cmd, gripper_cmd, joint_state, gripper_state, end_pose = \
            teleop.send_cmd(angles)

        frame_partial = {
            "arm":            name,
            "timestamp":      ts,
            "master_angles":  angles,
            # 指令（原有）
            "joint_cmd":      joint_cmd,
            "gripper_cmd":    gripper_cmd,
            # 从臂真实状态（新增）
            "joint_state":    joint_state,    # ndarray[6], rad
            "gripper_state":  gripper_state,  # float, m
            "end_pose":       end_pose,        # ndarray[6], mm/deg
        }
        try:
            data_queue.put_nowait(frame_partial)
        except Exception:
            pass

        time.sleep(CTRL_DT)

    print(f"[{name}] 收到停止信号，子进程退出。")


# ======================== 主进程：帧合并 ========================

class FrameMerger:
    """
    将来自 left/right 两个子进程的半帧合并为完整帧写入录制器。
    策略：两臂时间戳差在容差内时合并。
    """

    def __init__(self, recorder: QueuedDataRecorder,
                 cam_capture,
                 data_queue):
        self._recorder   = recorder
        self._cam        = cam_capture
        self._q          = data_queue
        self._half: dict = {}
        self._lock       = threading.Lock()
        self._stop       = threading.Event()
        self._thr        = None
        self._frame_ts_tol = 0.02

    def start(self):
        self._stop.clear()
        self._thr = threading.Thread(target=self._merge_loop,
                                     daemon=True, name="FrameMerger")
        self._thr.start()

    def stop(self):
        self._stop.set()
        if self._thr:
            self._thr.join(timeout=3)

    def _merge_loop(self):
        while not self._stop.is_set():
            try:
                part = self._q.get(timeout=0.05)
            except Exception:
                continue

            with self._lock:
                self._half[part["arm"]] = part

            with self._lock:
                lf = self._half.get("left")
                rf = self._half.get("right")

            if lf is None or rf is None:
                continue

            if abs(lf["timestamp"] - rf["timestamp"]) > self._frame_ts_tol:
                continue

            ts = (lf["timestamp"] + rf["timestamp"]) / 2.0

            frame: dict = {
                # ── 时间戳 ──────────────────────────────────
                "timestamp":               ts,

                # ── 主臂角度 ─────────────────────────────────
                "left_master_angles":      lf["master_angles"],
                "right_master_angles":     rf["master_angles"],

                # ── 发出的指令 ───────────────────────────────
                "left_joint_cmd":          lf["joint_cmd"].tolist(),
                "right_joint_cmd":         rf["joint_cmd"].tolist(),
                "left_gripper_cmd":        lf["gripper_cmd"],
                "right_gripper_cmd":       rf["gripper_cmd"],

                # ── 从臂真实状态（新增）─────────────────────
                "left_joint_state":        lf["joint_state"].tolist(),   # rad
                "right_joint_state":       rf["joint_state"].tolist(),   # rad
                "left_gripper_state":      lf["gripper_state"],          # m
                "right_gripper_state":     rf["gripper_state"],          # m
                "left_end_pose":           lf["end_pose"].tolist(),      # mm/deg
                "right_end_pose":          rf["end_pose"].tolist(),      # mm/deg
            }

            if self._cam is not None:
                frame.update(self._cam.get_frames())

            self._recorder.add_frame(frame)

            with self._lock:
                self._half.clear()


# ======================== 键盘控制（阻塞式确认流程）========================

def _blocking_confirm(prompt: str, valid: set) -> str:
    """
    阻塞等待用户输入单个有效字符（不需要回车，tty cbreak 模式）。
    返回小写字符。
    """
    import tty, termios
    fd  = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        while True:
            rlist, _, _ = select.select([sys.stdin], [], [], 0.5)
            if rlist:
                ch = sys.stdin.read(1).lower()
                if ch in valid:
                    return ch
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def _keyboard_loop(recorder: QueuedDataRecorder,
                   stop_event):
    """
    主录制控制循环（在独立线程中运行）。

    每轮流程：
      1. 提示按 [Enter] 开始
      2. 等待 Enter → 开始录制，实时显示帧数
      3. 提示按 [Enter] 停止
      4. 等待 Enter → 停止，显示帧数
      5. 询问「保存？[y/n]」
         y → 写盘，显示路径
         n → 丢弃
      6. 询问「继续下一条？[y/q]」
         y → 回到第 1 步
         q → 设置 stop_event，退出
    """
    import tty, termios

    ep_idx = _find_start_ep_idx(recorder)

    print("\n" + "=" * 50)
    print("  双臂遥操作数据采集  ")
    print("  数据目录：" + recorder._data_dir)
    print("=" * 50)

    def _wait_enter(hint: str):
        """阻塞等待用户按下 Enter，期间忽略其他键。"""
        import tty, termios
        fd  = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        print(hint, flush=True)
        try:
            tty.setcbreak(fd)
            while True:
                rlist, _, _ = select.select([sys.stdin], [], [], 0.3)
                if stop_event.is_set():
                    return False
                if rlist:
                    ch = sys.stdin.read(1)
                    if ch in ("\n", "\r", " "):
                        return True
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)

    def _wait_choice(prompt: str, valid: set) -> str:
        """阻塞等待用户输入合法单字符（cbreak 模式）。"""
        import tty, termios
        fd  = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        print(prompt, end=" ", flush=True)
        try:
            tty.setcbreak(fd)
            while True:
                rlist, _, _ = select.select([sys.stdin], [], [], 0.3)
                if stop_event.is_set():
                    return "q"
                if rlist:
                    ch = sys.stdin.read(1).lower()
                    if ch in valid:
                        print(ch)
                        return ch
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)

    try:
        while not stop_event.is_set():
            # ── 打印当前 episode 的任务指令 ─────────────────
            _load_and_print_instructions(ep_idx)

            # ── 步骤 1：等待开始 ──────────────────────────
            ok = _wait_enter(
                f"\n[Episode {ep_idx}] 准备好后按 [Enter] / [Space] 开始录制..."
            )
            if not ok:
                break

            # ── 步骤 2：开始录制 ─────────────────────────
            recorder.start_episode(ep_idx)
            print(f"  ● 正在录制 episode {ep_idx}...  按 [Enter] / [Space] 停止")

            _show_count = [True]

            def _count_display():
                while _show_count[0] and not stop_event.is_set():
                    print(f"\r  帧数: {recorder.frame_count:>6d}", end="", flush=True)
                    time.sleep(0.5)
                print()

            count_thr = threading.Thread(target=_count_display, daemon=True)
            count_thr.start()

            # ── 步骤 3：等待停止 ─────────────────────────
            ok = _wait_enter("")
            _show_count[0] = False
            count_thr.join(timeout=1)

            if not ok:
                recorder.stop_episode()
                break

            # ── 步骤 4：停止录制，显示帧数 ───────────────
            with recorder._lock:
                recorder._recording = False
                buf_snapshot = list(recorder._buf)

            n_frames = len(buf_snapshot)
            print(f"  ■ 录制停止，共 {n_frames} 帧。")

            # ── 步骤 5：询问是否保存 ─────────────────────
            if n_frames == 0:
                print("  [警告] 无数据帧，自动丢弃。")
                choice_save = "n"
            else:
                choice_save = _wait_choice("  保存本次轨迹？[y/n]:", {"y", "n"})

            if choice_save == "y":
                with recorder._lock:
                    recorder._recording = True
                path = recorder.stop_episode()
                if path:
                    print(f"  ✔ 已保存 → {path}")
                ep_idx += 1
            else:
                with recorder._lock:
                    recorder._buf = []
                print("  ✗ 已丢弃，不计入 episode 编号。")

            # ── 步骤 6：继续还是退出 ─────────────────────
            if stop_event.is_set():
                break
            choice_next = _wait_choice(
                "  继续录制下一条？[y=继续 / q=退出]:", {"y", "q"}
            )
            if choice_next == "q":
                print("[Keyboard] 退出...")
                stop_event.set()
                break

    except Exception as e:
        print(f"[Keyboard] 异常：{e}")
        import traceback; traceback.print_exc()
    finally:
        if recorder.is_recording:
            print("[Keyboard] 程序退出，自动保存当前录制...")
            recorder.stop_episode()
        stop_event.set()


def _find_start_ep_idx(recorder: QueuedDataRecorder) -> int:
    """从现有文件中推断下一个 episode 编号。"""
    idx = 0
    while os.path.exists(recorder._ep_path(idx)):
        idx += 1
    return idx


# ======================== 主函数 ========================

def main():
    print("=== 双臂遥操作 + 数据采集 ===")
    print(f"    DRY_RUN    = {DRY_RUN}")
    print(f"    RECORD_DIR = {RECORD_DIR}")
    for cfg in ARM_CONFIGS:
        print(f"    {cfg['name']:5s}: {cfg['serial_port']} -> {cfg['can_name']}")
    print()

    stop_event = mp.Event()
    data_queue = mp.Queue(maxsize=DATA_QUEUE_MAXSIZE)

    # ── 相机 ──
    cam_capture = None
    try:
        cam_capture = CameraCapture(
            auto_detect = AUTO_DETECT_REALSENSE,
            key_order   = REALSENSE_KEY_ORDER,
            configs     = CAMERA_CONFIGS,
        )
        cam_capture.start()
        if cam_capture.active_keys:
            print(f"[Main] 相机已启动：{cam_capture.active_keys}")
        else:
            print("[Main] 无相机，纯关节数据录制模式。")
            cam_capture = None
    except Exception as e:
        print(f"[Main] 相机初始化失败（{e}），以无相机模式运行。")
        cam_capture = None

    # ── 录制器 ──
    recorder = QueuedDataRecorder(
        data_queue=data_queue,
        save_dir=RECORD_DIR,
        ctrl_hz=CTRL_HZ,
    )
    # recorder.start_consume_thread()

    # ── 帧合并器 ──
    merger = FrameMerger(recorder, cam_capture, data_queue)
    merger.start()

    # ── 子进程 ──
    processes = []
    for cfg in ARM_CONFIGS:
        p = mp.Process(
            target=_arm_process,
            args=(cfg, stop_event, data_queue, DRY_RUN),
            name=f"arm_{cfg['name']}",
            daemon=True,
        )
        processes.append(p)

    for p in processes:
        p.start()

    # ── Ctrl+C 处理 ──
    def _on_sigint(sig, frame):
        print("\n[Main] Ctrl+C，正在保存并退出...")
        if recorder.is_recording:
            recorder.stop_episode()
        stop_event.set()

    signal.signal(signal.SIGINT, _on_sigint)

    # ── 键盘控制线程（主控流程）──
    kb_thr = threading.Thread(
        target=_keyboard_loop,
        args=(recorder, stop_event),
        daemon=False,
        name="KeyboardCtrl",
    )
    kb_thr.start()

    # ── 等待键盘线程或子进程结束 ──
    kb_thr.join()
    stop_event.set()

    for p in processes:
        p.join(timeout=3)

    merger.stop()
    # recorder.stop_consume_thread()
    if cam_capture:
        cam_capture.stop()

    print(f"\n[Main] 完成。数据已保存至 {RECORD_DIR}/data/")
                    

if __name__ == "__main__":
    mp.set_start_method("fork")
    main()                                                         
