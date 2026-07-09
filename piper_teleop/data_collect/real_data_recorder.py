#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
real_data_recorder.py
─────────────────────
真机遥操作数据录制器。

HDF5 结构（与仿真 RoboTwin 格式对齐）：
  {save_dir}/data/episode{N}.hdf5
  ├── endpose/
  │   ├── left_endpose    [T, 6]   float32   XYZ(mm) + RxRyRz(deg)，来自 SDK
  │   ├── left_gripper    [T]      float64   夹爪指令(m)
  │   ├── right_endpose   [T, 6]   float32
  │   └── right_gripper   [T]      float64
  ├── joint_action/
  │   ├── left_arm        [T, 6]   float32   下一帧真实关节状态(rad)
  │   ├── left_gripper    [T]      float32   下一帧真实夹爪状态(m)
  │   ├── right_arm       [T, 6]   float32
  │   ├── right_gripper   [T]      float32
  │   └── vector          [T, 14]  float64   [left_arm(6), left_gripper(1),
  │                                           right_arm(6), right_gripper(1)]
  ├── observation/
  │   ├── qpos            [T, 14]  float32   真实关节状态
  │   │                                      [left_joint(6), left_gripper(1),
  │   │                                       right_joint(6), right_gripper(1)]
  │   ├── head_camera/
  │   │   ├── cam2world_gl  [T, 4, 4]  float32  (占位，单位矩阵)
  │   │   ├── extrinsic_cv  [T, 3, 4]  float32  (占位，全0)
  │   │   ├── intrinsic_cv  [T, 3, 3]  float32  (若相机提供则真实值，否则占位)
  │   │   └── rgb           [T]        bytes     JPEG 压缩字节串
  │   ├── left_camera/     (wrist_left_camera → 对应仿真 left_camera)
  │   └── right_camera/    (wrist_right_camera → 对应仿真 right_camera)
  └── pointcloud          [T, 0]   float64  (占位)

  extra/                   （真机附加信息，训练时可忽略）
  ├── left_master_angles   [T, 7]  float32   主臂舵机角度(deg)
  ├── right_master_angles  [T, 7]  float32
  ├── timestamp            [T]     float64   UNIX 时间戳
  ├── left_joint_state     [T, 6]  float32   从臂真实关节角度(rad)
  ├── right_joint_state    [T, 6]  float32
  ├── left_gripper_state   [T]     float32   从臂真实夹爪状态(m)
  ├── right_gripper_state  [T]     float32
  ├── left_end_pose        [T, 6]  float32   末端位姿 XYZ(mm)+RxRyRz(deg)
  └── right_end_pose       [T, 6]  float32

附加 meta（根属性）：
  episode_idx, start_time, ctrl_hz, arm_names, frame_count

输入帧格式（由 FrameMerger 调用 add_frame 传入的 dict）：
    frame = {
        "timestamp":              float,
        "left_master_angles":     list[float],    # 长度 7，度
        "right_master_angles":    list[float],    # 长度 7，度
        "left_joint_cmd":         list[float],    # 长度 6，rad（指令）
        "right_joint_cmd":        list[float],    # 长度 6，rad（指令）
        "left_gripper_cmd":       float,          # m（指令）
        "right_gripper_cmd":      float,          # m（指令）
        "left_joint_state":       list[float],    # 长度 6，rad（真实）
        "right_joint_state":      list[float],    # 长度 6，rad（真实）
        "left_gripper_state":     float,          # m（真实）
        "right_gripper_state":    float,          # m（真实）
        "left_end_pose":          list[float],    # 长度 6，mm/deg（真实）
        "right_end_pose":         list[float],    # 长度 6，mm/deg（真实）
        # 可选相机帧
        "head_camera":            np.ndarray,     # HxWx3 BGR uint8
        "wrist_left_camera":      np.ndarray,     # → 存为 left_camera
        "wrist_right_camera":     np.ndarray,     # → 存为 right_camera
        # 可选相机内参
        "head_camera_intrinsic":        np.ndarray,  # 3x3 float32
        "wrist_left_camera_intrinsic":  np.ndarray,
        "wrist_right_camera_intrinsic": np.ndarray,
    }

【修改说明】
  1. 修复 Queue 双重消费 bug：QueuedDataRecorder 不再启动 consume_loop；
     帧的消费由 FrameMerger 负责，直接调用 add_frame()。
  2. 新增 observation/qpos [T,14]：从臂真实关节状态，供 IL 训练直接使用。
  3. endpose 填充真实 SDK 数据（[T,6] float32），不再全零；维度从 7→6 统一。
  4. 移除无效的 _VECTOR_KEYS 类属性。
  5. JPEG quality 提升为构造参数（默认 85）。
  6. 纯标量 dataset（单列）不再使用 gzip，减少无效压缩开销。
"""

import os
import threading
import numpy as np
import h5py
from datetime import datetime


# 相机 key 映射：输入 key → HDF5 存储 key（对齐仿真命名）
_CAM_KEY_MAP = {
    "head_camera":        "head_camera",
    "wrist_left_camera":  "left_camera",
    "wrist_right_camera": "right_camera",
}

# 输入帧中对应的内参 key
_CAM_INTRINSIC_KEY_MAP = {
    "head_camera":        "head_camera_intrinsic",
    "wrist_left_camera":  "wrist_left_camera_intrinsic",
    "wrist_right_camera": "wrist_right_camera_intrinsic",
}

_IDENTITY_4X4 = np.eye(4, dtype=np.float32)
_ZEROS_3X4    = np.zeros((3, 4), dtype=np.float32)
_IDENTITY_3X3 = np.eye(3, dtype=np.float32)


def _encode_jpeg(bgr: np.ndarray, quality: int = 85) -> bytes:
    """将 BGR ndarray 编码为 JPEG 字节串。"""
    import cv2
    ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        raise RuntimeError("JPEG 编码失败")
    return buf.tobytes()


class DataRecorder:
    """
    线程安全的帧缓冲 + HDF5 写盘。

    设计要点：
    - add_frame() 仅往内存缓冲写，不阻塞控制循环。
    - stop_episode() 将缓冲区数据写入 HDF5 并返回路径。
    - 数据目录：{save_dir}/data/episode{N}.hdf5
    """

    def __init__(self,
                 save_dir: str = "./real_data",
                 ctrl_hz: int = 50,
                 jpeg_quality: int = 85):
        self.save_dir     = save_dir
        self.ctrl_hz      = ctrl_hz
        self.jpeg_quality = jpeg_quality
        self._data_dir    = os.path.join(save_dir, "data")
        os.makedirs(self._data_dir, exist_ok=True)

        self._recording  = False
        self._buf: list  = []
        self._lock       = threading.Lock()
        self._ep_idx     = -1
        self._start_time = None

    # ──────────────────────────────────────────
    #  公共接口
    # ──────────────────────────────────────────

    def start_episode(self, episode_idx: int = None):
        """开始录制一段 episode。"""
        if self._recording:
            print("[Recorder] 警告：上一段未结束，先自动保存。")
            self.stop_episode()

        if episode_idx is None:
            episode_idx = self._next_episode_idx()

        with self._lock:
            self._buf        = []
            self._ep_idx     = episode_idx
            self._start_time = datetime.now()
            self._recording  = True

        print(f"[Recorder] ▶ 开始录制 episode {episode_idx}")

    def add_frame(self, frame: dict):
        """将一帧数据追加到缓冲区（非阻塞）。"""
        if not self._recording:
            return
        with self._lock:
            self._buf.append(frame)

    def stop_episode(self) -> "str | None":
        """
        停止录制，将缓冲区数据写入 HDF5 文件。
        返回写入的文件路径；若无数据则返回 None。
        """
        with self._lock:
            if not self._recording:
                return None
            self._recording = False
            buf    = self._buf
            ep_idx = self._ep_idx
            st     = self._start_time
            self._buf = []

        if not buf:
            print("[Recorder] 无数据，跳过写盘。")
            return None

        print(f"[Recorder] ■ 停止录制 episode {ep_idx}，共 {len(buf)} 帧，写盘中...")
        path = self._write_hdf5(buf, ep_idx, st)
        print(f"[Recorder] ✔ 已保存 → {path}")
        return path

    def discard_episode(self):
        """丢弃当前录制缓冲，不写盘。"""
        with self._lock:
            self._recording = False
            n = len(self._buf)
            self._buf = []
        print(f"[Recorder] ✗ 已丢弃 episode {self._ep_idx}（{n} 帧）。")

    @property
    def is_recording(self) -> bool:
        return self._recording

    @property
    def frame_count(self) -> int:
        with self._lock:
            return len(self._buf)

    # ──────────────────────────────────────────
    #  内部：路径管理
    # ──────────────────────────────────────────

    def _next_episode_idx(self) -> int:
        idx = 0
        while os.path.exists(self._ep_path(idx)):
            idx += 1
        return idx

    def _ep_path(self, idx: int) -> str:
        return os.path.join(self._data_dir, f"episode{idx}.hdf5")

    # ──────────────────────────────────────────
    #  内部：HDF5 写盘
    # ──────────────────────────────────────────

    def _write_hdf5(self, buf: list, ep_idx: int, start_time: datetime) -> str:
        T    = len(buf)
        path = self._ep_path(ep_idx)

        # ── 辅助聚合函数 ──────────────────────────────────────────────────
        def _stack_vec(key: str, length: int, dtype=np.float64) -> np.ndarray:
            """将每帧 frame[key] 堆叠为 [T, length] 数组，缺失帧填 0。"""
            arr = np.zeros((T, length), dtype=dtype)
            for t, frame in enumerate(buf):
                val = frame.get(key)
                if val is not None:
                    arr[t] = np.asarray(val, dtype=dtype).flat[:length]
            return arr

        def _stack_scalar(key: str, dtype=np.float64) -> np.ndarray:
            """将每帧 frame[key] 堆叠为 [T] 标量数组，缺失帧填 0。"""
            arr = np.zeros(T, dtype=dtype)
            for t, frame in enumerate(buf):
                val = frame.get(key)
                if val is not None:
                    arr[t] = float(val)
            return arr

        # ── 预计算各字段 ───────────────────────────────────────────────────

        # 末端/夹爪指令仍保留在 endpose 中，表示遥操作实际发出的控制目标。
        left_grip_cmd   = _stack_scalar("left_gripper_cmd")
        right_grip_cmd  = _stack_scalar("right_gripper_cmd")

        # 从臂真实状态（observation）
        left_joint_state  = _stack_vec("left_joint_state",  6, dtype=np.float32)
        right_joint_state = _stack_vec("right_joint_state", 6, dtype=np.float32)
        left_grip_state   = _stack_scalar("left_gripper_state",  dtype=np.float32)
        right_grip_state  = _stack_scalar("right_gripper_state", dtype=np.float32)

        # 末端位姿（SDK 真实值）
        left_end_pose  = _stack_vec("left_end_pose",  6, dtype=np.float32)
        right_end_pose = _stack_vec("right_end_pose", 6, dtype=np.float32)

        # observation/qpos: [left_joint(6), left_gripper(1), right_joint(6), right_gripper(1)]
        # 使用从臂真实状态，单位统一为 rad（gripper 为 m）
        qpos = np.concatenate([
            left_joint_state,
            left_grip_state[:, None],
            right_joint_state,
            right_grip_state[:, None],
        ], axis=1).astype(np.float32)   # [T, 14]

        # joint_action/vector: Scheme B. Use next real state as the absolute action target.
        # Keep length T by repeating the final state for the last no-op target.
        next_qpos = np.empty_like(qpos)
        if T > 1:
            next_qpos[:-1] = qpos[1:]
            next_qpos[-1] = qpos[-1]
        else:
            next_qpos[:] = qpos
        left_arm = next_qpos[:, :6]
        left_grip = next_qpos[:, 6]
        right_arm = next_qpos[:, 7:13]
        right_grip = next_qpos[:, 13]
        vector = next_qpos

        # ── 写文件 ────────────────────────────────────────────────────────
        with h5py.File(path, "w") as f:

            # ── endpose（填充 SDK 真实末端位姿，[T, 6]，单位 mm/deg）───
            ep_grp = f.create_group("endpose")
            ep_grp.create_dataset("left_endpose",
                                  data=left_end_pose,  compression="gzip")
            ep_grp.create_dataset("left_gripper",
                                  data=left_grip_cmd)                       # 标量，不压缩
            ep_grp.create_dataset("right_endpose",
                                  data=right_end_pose, compression="gzip")
            ep_grp.create_dataset("right_gripper",
                                  data=right_grip_cmd)

            # ── joint_action（下一帧真实状态作为绝对动作目标）────────────
            ja_grp = f.create_group("joint_action")
            ja_grp.create_dataset("left_arm",      data=left_arm,  compression="gzip")
            ja_grp.create_dataset("left_gripper",  data=left_grip)
            ja_grp.create_dataset("right_arm",     data=right_arm, compression="gzip")
            ja_grp.create_dataset("right_gripper", data=right_grip)
            ja_grp.create_dataset("vector",        data=vector,    compression="gzip")

            # ── observation ─────────────────────────────────────────────
            obs_grp = f.create_group("observation")

            # qpos: real follower state, used as the policy observation state.
            obs_grp.create_dataset("qpos", data=qpos, compression="gzip")

            # 相机
            # present_cams = [src_key for src_key in _CAM_KEY_MAP
            #                 if buf[0].get(src_key) is not None]
            probe = buf[:10]
            present_cams = [src_key for src_key in _CAM_KEY_MAP
                            if any(f.get(src_key) is not None for f in probe)]
            for src_key in present_cams:
                dst_key  = _CAM_KEY_MAP[src_key]
                intr_key = _CAM_INTRINSIC_KEY_MAP[src_key]

                cam_grp = obs_grp.create_group(dst_key)

                # cam2world_gl（占位：单位矩阵）
                cam_grp.create_dataset(
                    "cam2world_gl",
                    data=np.tile(_IDENTITY_4X4[None], (T, 1, 1)),
                    compression="gzip",
                )

                # extrinsic_cv（占位：全0）
                cam_grp.create_dataset(
                    "extrinsic_cv",
                    data=np.tile(_ZEROS_3X4[None], (T, 1, 1)),
                    compression="gzip",
                )

                # intrinsic_cv（优先使用相机提供的真实内参）
                sample_intr = buf[0].get(intr_key)
                base_intr = (
                    np.asarray(sample_intr, dtype=np.float32).reshape(3, 3)
                    if sample_intr is not None
                    else _IDENTITY_3X3
                )
                cam_grp.create_dataset(
                    "intrinsic_cv",
                    data=np.tile(base_intr[None], (T, 1, 1)),
                    compression="gzip",
                )

                # # rgb：每帧 JPEG 压缩，存为可变长字节串
                # jpeg_bytes = []
                # for frame in buf:
                #     img = frame.get(src_key)
                #     if img is not None:
                #         try:
                #             jpeg_bytes.append(
                #                 np.void(_encode_jpeg(img, self.jpeg_quality)))
                #         except Exception:
                #             jpeg_bytes.append(np.void(b""))
                #     else:
                #         jpeg_bytes.append(np.void(b""))

                # cam_grp.create_dataset(
                #     "rgb",
                #     data=np.array(jpeg_bytes),
                #     compression="gzip",
                #     compression_opts=4,
                # )
                jpeg_raw: list[bytes] = []
                for frame in buf:
                    img = frame.get(src_key)
                    if img is not None:
                        try:
                            jpeg_raw.append(_encode_jpeg(img, self.jpeg_quality))
                        except Exception:
                            jpeg_raw.append(b"")
                    else:
                        jpeg_raw.append(b"")

                # 使用 h5py 可变长 uint8 类型存储 JPEG 字节流
                # JPEG 本身已压缩，不再叠加 gzip
                vlen_u8 = h5py.vlen_dtype(np.uint8)
                cam_grp.create_dataset(
                    "rgb",
                    data=np.array(
                        [np.frombuffer(b, dtype=np.uint8) for b in jpeg_raw],
                        dtype=object,
                    ),
                    dtype=vlen_u8,
)
            # ── pointcloud（占位）────────────────────────────────────────
            f.create_dataset("pointcloud",
                             data=np.zeros((T, 0), dtype=np.float64),
                             compression="gzip")

            # ── extra（真机附加信息，训练时可忽略）─────────────────────
            extra = f.create_group("extra")
            extra.create_dataset("left_master_angles",
                                 data=_stack_vec("left_master_angles",  7,
                                                 dtype=np.float32),
                                 compression="gzip")
            extra.create_dataset("right_master_angles",
                                 data=_stack_vec("right_master_angles", 7,
                                                 dtype=np.float32),
                                 compression="gzip")
            extra.create_dataset("timestamp",
                                 data=_stack_scalar("timestamp",
                                                    dtype=np.float64))     # 不压缩
            extra.create_dataset("left_joint_state",
                                 data=left_joint_state,  compression="gzip")
            extra.create_dataset("right_joint_state",
                                 data=right_joint_state, compression="gzip")
            extra.create_dataset("left_gripper_state",  data=left_grip_state)
            extra.create_dataset("right_gripper_state", data=right_grip_state)
            extra.create_dataset("left_end_pose",
                                 data=left_end_pose,     compression="gzip")
            extra.create_dataset("right_end_pose",
                                 data=right_end_pose,    compression="gzip")
            extra.create_dataset("qpos", data=qpos, compression="gzip")

            # ── 根节点 meta 属性 ─────────────────────────────────────────
            f.attrs["episode_idx"] = ep_idx
            f.attrs["start_time"]  = start_time.isoformat()
            f.attrs["ctrl_hz"]     = self.ctrl_hz
            f.attrs["arm_names"]   = "left,right"
            f.attrs["frame_count"] = T

        return path


# ─────────────────────────────────────────────
#  多进程版本
# ─────────────────────────────────────────────

class QueuedDataRecorder(DataRecorder):
    """
    多进程环境下的录制器。

    【架构说明】
    帧的产生路径：
        子进程 → mp.Queue → FrameMerger（合并双臂）→ recorder.add_frame()

    FrameMerger 负责从 mp.Queue 消费并调用 add_frame()，
    本类不再启动额外的 consume_loop，避免与 FrameMerger 竞争同一 Queue。

    如果需要在没有 FrameMerger 的单臂场景下直接消费 Queue，
    可手动调用 start_consume_thread()。
    """

    def __init__(self, data_queue=None, **kwargs):
        super().__init__(**kwargs)
        self._q            = data_queue
        self._consume_thr  = None
        self._stop_consume = threading.Event()

    def start_consume_thread(self):
        """
        启动后台消费线程（仅在无 FrameMerger 的单臂场景中使用）。
        双臂 + FrameMerger 场景下请勿调用，否则与 FrameMerger 竞争 Queue。
        """
        if self._q is None:
            raise RuntimeError("data_queue 未设置，无法启动消费线程。")
        self._stop_consume.clear()
        self._consume_thr = threading.Thread(
            target=self._consume_loop, daemon=True, name="RecorderConsume")
        self._consume_thr.start()
        print("[Recorder] consume_loop 已启动（单臂模式）。")

    def stop_consume_thread(self):
        self._stop_consume.set()
        if self._consume_thr:
            self._consume_thr.join(timeout=3)
            self._consume_thr = None

    def _consume_loop(self):
        """直接从 Queue 消费完整帧（仅单臂场景）。"""
        while not self._stop_consume.is_set():
            try:
                frame = self._q.get(timeout=0.05)
                self.add_frame(frame)
            except Exception:
                pass
