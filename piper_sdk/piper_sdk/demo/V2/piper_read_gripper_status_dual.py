#!/usr/bin/env python3
# -*-coding:utf8-*-

import os
import sys
import time

SDK_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
if SDK_ROOT not in sys.path:
    sys.path.insert(0, SDK_ROOT)

from piper_sdk import *

# ====================== Configuration ======================
CAN_RIGHT = "can_right"
CAN_LEFT = "can_left"


def _is_can_up(can_name):
    operstate_path = f"/sys/class/net/{can_name}/operstate"
    if not os.path.exists(operstate_path):
        return False
    with open(operstate_path, "r", encoding="utf-8") as handle:
        return handle.read().strip().lower() == "up"


# ====================== Main ======================

def main():
    print("=== Dual arm gripper status ===")

    if not _is_can_up(CAN_LEFT):
        raise RuntimeError(f"{CAN_LEFT} is not up")
    if not _is_can_up(CAN_RIGHT):
        raise RuntimeError(f"{CAN_RIGHT} is not up")

    left = C_PiperInterface_V2(CAN_LEFT)
    right = C_PiperInterface_V2(CAN_RIGHT)
    left.ConnectPort()
    right.ConnectPort()

    while True:
        print(f"left : {left.GetArmGripperMsgs()}")
        print(f"right: {right.GetArmGripperMsgs()}")
        time.sleep(0.005)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("Interrupted by user")
