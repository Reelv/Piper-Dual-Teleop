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

CAN_PORTS = ["can_left", "can_right"]


def _is_can_up(can_name: str) -> bool:
	operstate_path = f"/sys/class/net/{can_name}/operstate"
	if not os.path.exists(operstate_path):
		return False
	with open(operstate_path, "r", encoding="utf-8") as handle:
		return handle.read().strip().lower() == "up"


def reset_arm(can_name: str) -> bool:
	if not _is_can_up(can_name):
		print(f"{can_name}: interface down, skip reset")
		return False
	try:
		piper = C_PiperInterface(can_name)
		piper.ConnectPort()
		piper.MotionCtrl_1(0x02, 0, 0)
		piper.MotionCtrl_2(0, 0, 0, 0x00)
		print(f"{can_name}: reset ok")
		return True
	except Exception as exc:
		print(f"{can_name}: reset failed: {exc}")
		return False


if __name__ == "__main__":
	for port in CAN_PORTS:
		reset_arm(port)
