#!/usr/bin/env python3
# -*-coding:utf8-*-
"""读取当前末端位姿和关节角度（双臂）。"""
import os
import sys
import time

PROJECT_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SDK_ROOT = os.path.join(PROJECT_ROOT, "piper_sdk")
if SDK_ROOT not in sys.path:
	sys.path.insert(0, SDK_ROOT)

from piper_sdk import *

CAN_PORT_CANDIDATES = [("left", ("can_left", "can1")), ("right", ("can_right", "can0"))]


def _is_can_up(can_name: str) -> bool:
    operstate_path = f"/sys/class/net/{can_name}/operstate"
    if not os.path.exists(operstate_path):
        return False
    with open(operstate_path, "r", encoding="utf-8") as handle:
        return handle.read().strip().lower() == "up"


def _connect_pipers():
    pipers = {}
    for name, candidates in CAN_PORT_CANDIDATES:
        port = next((can_name for can_name in candidates if _is_can_up(can_name)), None)
        if port is None:
            print(f"{name}: no CAN interface up, tried {', '.join(candidates)}")
            continue
        piper = C_PiperInterface_V2(port)
        piper.ConnectPort()
        pipers[name] = piper
        print(f"{name}: connected on {port}")
    return pipers


def _print_state(name: str, piper) -> None:
    end_pose_msg = piper.GetArmEndPoseMsgs()
    joint_msg = piper.GetArmJointMsgs()

    ep = end_pose_msg.end_pose
    js = joint_msg.joint_state

    print(
        f"[{name}] TCP(mm/deg): "
        f"X={ep.X_axis*1e-3:.3f}, Y={ep.Y_axis*1e-3:.3f}, Z={ep.Z_axis*1e-3:.3f}, "
        f"RX={ep.RX_axis*1e-3:.3f}, RY={ep.RY_axis*1e-3:.3f}, RZ={ep.RZ_axis*1e-3:.3f}"
    )
    print(
        f"[{name}] Joint(deg): "
        f"J1={js.joint_1*1e-3:.3f}, J2={js.joint_2*1e-3:.3f}, J3={js.joint_3*1e-3:.3f}, "
        f"J4={js.joint_4*1e-3:.3f}, J5={js.joint_5*1e-3:.3f}, J6={js.joint_6*1e-3:.3f}"
    )


if __name__ == "__main__":
    pipers = _connect_pipers()
    if not pipers:
        raise SystemExit("No CAN interface is up")

    while True:
        for name, piper in pipers.items():
            _print_state(name, piper)
        print("-" * 90)
        time.sleep(0.02)
