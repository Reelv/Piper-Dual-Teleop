#!/usr/bin/env python3
# -*-coding:utf8-*-

import os
import sys
import time

PROJECT_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SDK_ROOT = os.path.join(PROJECT_ROOT, "piper_sdk")
if SDK_ROOT not in sys.path:
    sys.path.insert(0, SDK_ROOT)

from piper_sdk import *

# ====================== Configuration ======================
CAN_RIGHT_CANDIDATES = ("can_right", "can0")
CAN_LEFT_CANDIDATES = ("can_left", "can1")


def _is_can_up(can_name):
    operstate_path = f"/sys/class/net/{can_name}/operstate"
    if not os.path.exists(operstate_path):
        return False
    with open(operstate_path, "r", encoding="utf-8") as handle:
        return handle.read().strip().lower() == "up"


def _resolve_can(name, candidates):
    for can_name in candidates:
        if _is_can_up(can_name):
            return can_name
    raise RuntimeError(f"{name} CAN interface is not up. Tried: {', '.join(candidates)}")


def disable_arm(piper, name):
    while piper.DisablePiper():
        time.sleep(0.01)
    print(f"{name}: 失能成功!!!!")


# ====================== Main ======================

def main():
    print("=== Dual arm disable ===")

    can_left = _resolve_can("left", CAN_LEFT_CANDIDATES)
    can_right = _resolve_can("right", CAN_RIGHT_CANDIDATES)

    left = C_PiperInterface_V2(can_left)
    right = C_PiperInterface_V2(can_right)
    left.ConnectPort()
    right.ConnectPort()

    disable_arm(left, "left")
    disable_arm(right, "right")

    print("=== Done ===")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("Interrupted by user")
