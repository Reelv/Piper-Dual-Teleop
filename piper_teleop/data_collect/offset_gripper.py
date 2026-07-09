#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
offset_gripper.py
─────────────────
给所有夹爪通道统一减去 0.01，原始数据不动，保存到 ../data_gripper1/ 目录。

涉及的字段：
  joint_action/left_gripper, right_gripper
  joint_action/vector          → 第 6、13 列
  observation/qpos             → 第 6、13 列
  endpose/left_gripper, right_gripper
  extra/left_gripper_state, right_gripper_state

用法：
  python offset_gripper.py [episode0.hdf5]
"""

import os
import sys
import shutil
import numpy as np
import h5py

OFFSET = -0.01  # 所有夹爪减去此值


def _apply(dset, idx=None):
    """偏移并 clamp 负值为 0"""
    if idx is not None:
        col = dset[:, idx]
        col += OFFSET
        col[col < 0] = 0
    else:
        arr = dset[:]
        arr += OFFSET
        arr[arr < 0] = 0
        dset[:] = arr

# ====================== 输入 / 输出路径 ======================

SRC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")
DST_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data_gripper1")


def process_one(src_path: str):
    fname = os.path.basename(src_path)
    dst_path = os.path.join(DST_DIR, fname)

    os.makedirs(DST_DIR, exist_ok=True)

    print(f"读取: {src_path}")
    print(f"输出: {dst_path}")

    # 先完整拷贝原文件（保留所有 group/attr），再原地修改
    shutil.copy2(src_path, dst_path)

    with h5py.File(dst_path, "r+") as f:

        # ── joint_action 独立标量 ──
        for side in ("left", "right"):
            key = f"joint_action/{side}_gripper"
            if key in f:
                _apply(f[key])
                print(f"  ✔ {key}  offset+clamp")

        # ── joint_action/vector  [T,14]: 第6列=左夹爪, 第13列=右夹爪 ──
        if "joint_action/vector" in f:
            _apply(f["joint_action/vector"], 6)
            _apply(f["joint_action/vector"], 13)
            print(f"  ✔ joint_action/vector[:,6]  offset+clamp")
            print(f"  ✔ joint_action/vector[:,13] offset+clamp")

        # ── observation/qpos  [T,14]: 第6列=左夹爪, 第13列=右夹爪 ──
        if "observation/qpos" in f:
            _apply(f["observation/qpos"], 6)
            _apply(f["observation/qpos"], 13)
            print(f"  ✔ observation/qpos[:,6]  offset+clamp")
            print(f"  ✔ observation/qpos[:,13] offset+clamp")

        # ── endpose 独立标量 ──
        for side in ("left", "right"):
            key = f"endpose/{side}_gripper"
            if key in f:
                _apply(f[key])
                print(f"  ✔ {key}  offset+clamp")

        # ── extra 真实夹爪状态 ──
        for side in ("left", "right"):
            key = f"extra/{side}_gripper_state"
            if key in f:
                _apply(f[key])
                print(f"  ✔ {key}  offset+clamp")

    print(f"  ✓ 完成\n")


def main():
    import glob

    if len(sys.argv) > 1:
        # 命令行传入文件或目录
        src = sys.argv[1]
        if os.path.isdir(src):
            files = sorted(glob.glob(os.path.join(src, "*.hdf5")))
        elif os.path.isfile(src):
            files = [src]
        else:
            print(f"错误：路径不存在 → {src}")
            sys.exit(1)
    else:
        # 默认处理 data/ 下所有 hdf5
        files = sorted(glob.glob(os.path.join(SRC_DIR, "*.hdf5")))

    if not files:
        print(f"未找到 .hdf5 文件")
        sys.exit(1)

    print(f"找到 {len(files)} 个文件，夹爪偏移量 = {OFFSET}\n")
    for f in files:
        process_one(f)

    print(f"全部完成，输出目录: {DST_DIR}")


if __name__ == "__main__":
    main()
