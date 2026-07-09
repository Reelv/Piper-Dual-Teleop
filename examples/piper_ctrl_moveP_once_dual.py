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
POSE_FACTOR = 1000          # mm -> um
GRIPPER_FACTOR = 1000000    # m -> um

MOVE_INTERVAL = 0.01        # control period
DEFAULT_SPEED = 30
TRAJ_POINTS = 100

CAN_RIGHT_CANDIDATES = ("can_right", "can0")
CAN_LEFT_CANDIDATES = ("can_left", "can1")

# Optional spacing between arms on Y axis (mm)
Y_OFFSET = 0.0


def wait_enable(piper, name):
    while not piper.EnablePiper():
        time.sleep(0.01)
    print(f"{name}: enabled")


def set_cartesian_mode(piper, name):
    piper.ModeCtrl(0x01, 0x00, DEFAULT_SPEED, 0x00)
    time.sleep(0.5)
    print(f"{name}: cartesian mode")


def _scale_pose(pose):
    return (
        round(pose[0] * POSE_FACTOR),
        round(pose[1] * POSE_FACTOR),
        round(pose[2] * POSE_FACTOR),
        round(pose[3] * POSE_FACTOR),
        round(pose[4] * POSE_FACTOR),
        round(pose[5] * POSE_FACTOR),
    )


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


def move_to_pose_dual(piper_left, piper_right, pose_left, pose_right, duration=5.0):
    left = _scale_pose(pose_left)
    right = _scale_pose(pose_right)
    steps = int(duration / MOVE_INTERVAL)

    for _ in range(steps):
        piper_left.MotionCtrl_2(0x01, 0x00, DEFAULT_SPEED, 0x00)
        piper_left.EndPoseCtrl(*left)
        piper_right.MotionCtrl_2(0x01, 0x00, DEFAULT_SPEED, 0x00)
        piper_right.EndPoseCtrl(*right)
        time.sleep(MOVE_INTERVAL)


def _s_curve_ratio(t):
    return 10 * (t ** 3) - 15 * (t ** 4) + 6 * (t ** 5)


def plan_s_curve_trajectory(start_pose, target_pose, num_points=100):
    traj = []
    for i in range(1, num_points + 1):
        t = i / num_points
        s = _s_curve_ratio(t)
        point = [start_pose[j] + s * (target_pose[j] - start_pose[j]) for j in range(6)]
        traj.append(point)
    return traj


def execute_trajectory_dual(piper_left, piper_right, traj_left, traj_right):
    if len(traj_left) != len(traj_right):
        raise ValueError("Left/right trajectories must have the same length.")

    for pose_left, pose_right in zip(traj_left, traj_right):
        left = _scale_pose(pose_left)
        right = _scale_pose(pose_right)
        piper_left.MotionCtrl_2(0x01, 0x00, DEFAULT_SPEED, 0x00)
        piper_left.EndPoseCtrl(*left)
        piper_right.MotionCtrl_2(0x01, 0x00, DEFAULT_SPEED, 0x00)
        piper_right.EndPoseCtrl(*right)
        time.sleep(MOVE_INTERVAL)


def control_gripper(piper, value, name):
    grip = round(abs(value) * GRIPPER_FACTOR)
    piper.GripperCtrl(grip, 1000, 0x01, 0)
    print(f"{name}: gripper {value:.3f} m")
    time.sleep(0.5)


def safe_stop(piper, name):
    print(f"{name}: stopping")
    piper.GripperCtrl(0, 1000, 0x01, 0)
    time.sleep(0.5)


# ====================== Main ======================

def main():
    print("=== Dual arm moveP once ===")

    can_left = _resolve_can("left", CAN_LEFT_CANDIDATES)
    can_right = _resolve_can("right", CAN_RIGHT_CANDIDATES)
    print(f"left CAN: {can_left}")
    print(f"right CAN: {can_right}")

    left = C_PiperInterface_V2(can_left)
    right = C_PiperInterface_V2(can_right)
    left.ConnectPort()
    right.ConnectPort()

    wait_enable(left, "left")
    wait_enable(right, "right")

    set_cartesian_mode(left, "left")
    set_cartesian_mode(right, "right")

    pose_init = [57.0, 0.0, 215.0, 0.0, 85.0, 0.0]
    pose_target = [57.0, 0.0, 400.0, 0.0, 85.0, 0.0]

    pose_init_left = [pose_init[0], pose_init[1] + Y_OFFSET, pose_init[2], pose_init[3], pose_init[4], pose_init[5]]
    pose_init_right = [pose_init[0], pose_init[1] - Y_OFFSET, pose_init[2], pose_init[3], pose_init[4], pose_init[5]]
    pose_target_left = [pose_target[0], pose_target[1] + Y_OFFSET, pose_target[2], pose_target[3], pose_target[4], pose_target[5]]
    pose_target_right = [pose_target[0], pose_target[1] - Y_OFFSET, pose_target[2], pose_target[3], pose_target[4], pose_target[5]]

    print("[1] Move to init")
    move_to_pose_dual(left, right, pose_init_left, pose_init_right, duration=2.0)
    control_gripper(left, 0.08, "left")
    control_gripper(right, 0.08, "right")

    # print(f"[2] S-curve to target ({TRAJ_POINTS} points)")
    # traj_left = plan_s_curve_trajectory(pose_init_left, pose_target_left, TRAJ_POINTS)
    # traj_right = plan_s_curve_trajectory(pose_init_right, pose_target_right, TRAJ_POINTS)
    # execute_trajectory_dual(left, right, traj_left, traj_right)
    # control_gripper(left, 0.08, "left")
    # control_gripper(right, 0.08, "right")

    # print(f"[3] S-curve back ({TRAJ_POINTS} points)")
    # traj_left = plan_s_curve_trajectory(pose_target_left, pose_init_left, TRAJ_POINTS)
    # traj_right = plan_s_curve_trajectory(pose_target_right, pose_init_right, TRAJ_POINTS)
    # execute_trajectory_dual(left, right, traj_left, traj_right)
    # control_gripper(left, 0.0, "left")
    # control_gripper(right, 0.0, "right")

    # safe_stop(left, "left")
    # safe_stop(right, "right")
    # print("=== Done ===")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("Interrupted by user")
