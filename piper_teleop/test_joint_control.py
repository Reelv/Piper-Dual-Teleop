#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Piper SDK 简单关节测试（模仿 ARX/test_joint_control.py 用法）
用法:
  conda activate piper
  python3 src/uarm/scripts/Follower_Arm/PIPER/test_joint_control.py
"""

import os
import sys
import time
import importlib

SDK_ROOT_CANDIDATES = [
    os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "piper_sdk")),
]
for p in SDK_ROOT_CANDIDATES:
    if os.path.isdir(p) and p not in sys.path:
        sys.path.append(p)

_piper_sdk = importlib.import_module("piper_sdk")
C_PiperInterface_V2 = _piper_sdk.C_PiperInterface_V2


def ease_in_out_quad(t: float) -> float:
    t *= 2
    if t < 1:
        return 0.5 * t * t
    t -= 1
    return -0.5 * (t * (t - 2) - 1)


def rad_to_sdk_int(rad: float) -> int:
    return int(round(rad * 57295.7795))


def main():
    piper = C_PiperInterface_V2("can0")
    piper.ConnectPort()

    while not piper.EnablePiper():
        time.sleep(0.01)

    piper.ModeCtrl(0x01, 0x01, 30, 0x00)

    step_num = 800
    target = [0.5, 0.8, -0.6, 0.6, -0.5, 0.7]  # rad
    grip_open = 0.08

    print("[TEST] 去目标位...")
    for i in range(step_num):
        r = ease_in_out_quad(i / max(1, step_num - 1))
        cmd = [rad_to_sdk_int(r * v) for v in target]
        piper.JointCtrl(cmd[0], cmd[1], cmd[2], cmd[3], cmd[4], cmd[5])
        piper.GripperCtrl(int(round(r * grip_open * 1_000_000)), 1000, 0x01, 0)
        time.sleep(0.005)

    print("[TEST] 回零位...")
    for i in range(step_num):
        r = ease_in_out_quad(1.0 - i / max(1, step_num - 1))
        cmd = [rad_to_sdk_int(r * v) for v in target]
        piper.JointCtrl(cmd[0], cmd[1], cmd[2], cmd[3], cmd[4], cmd[5])
        piper.GripperCtrl(int(round(r * grip_open * 1_000_000)), 1000, 0x01, 0)
        time.sleep(0.005)

    # 最后回零
    piper.JointCtrl(0, 0, 0, 0, 0, 0)
    piper.GripperCtrl(0, 1000, 0x01, 0)
    print("[TEST] 完成。")


if __name__ == "__main__":
    main()
