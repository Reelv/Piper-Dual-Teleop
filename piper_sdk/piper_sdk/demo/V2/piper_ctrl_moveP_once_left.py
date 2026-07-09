#!/usr/bin/env python3
# -*-coding:utf8-*-

import os
import time
from piper_sdk import *

# ====================== Configuration ======================
POSE_FACTOR = 1000          # mm -> um
GRIPPER_FACTOR = 1000000    # m -> um

MOVE_INTERVAL = 0.01        # control period
DEFAULT_SPEED = 30
TRAJ_POINTS = 100

CAN_LEFT = "can_left"


def wait_enable(piper):
    while not piper.EnablePiper():
        time.sleep(0.01)
    print("left: enabled")


def set_cartesian_mode(piper):
    piper.ModeCtrl(0x01, 0x00, DEFAULT_SPEED, 0x00)
    time.sleep(0.5)
    print("left: cartesian mode")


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


def move_to_pose(piper, pose, duration=5.0):
    scaled = _scale_pose(pose)
    steps = int(duration / MOVE_INTERVAL)

    for _ in range(steps):
        piper.MotionCtrl_2(0x01, 0x00, DEFAULT_SPEED, 0x00)
        piper.EndPoseCtrl(*scaled)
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


def execute_trajectory(piper, trajectory):
    for pose in trajectory:
        scaled = _scale_pose(pose)
        piper.MotionCtrl_2(0x01, 0x00, DEFAULT_SPEED, 0x00)
        piper.EndPoseCtrl(*scaled)
        time.sleep(MOVE_INTERVAL)


def control_gripper(piper, value):
    grip = round(abs(value) * GRIPPER_FACTOR)
    piper.GripperCtrl(grip, 1000, 0x01, 0)
    print(f"left: gripper {value:.3f} m")
    time.sleep(0.5)


def safe_stop(piper):
    print("left: stopping")
    piper.GripperCtrl(0, 1000, 0x01, 0)
    time.sleep(0.5)


def main():
    print("=== Left arm moveP once ===")

    if not _is_can_up(CAN_LEFT):
        raise RuntimeError(f"{CAN_LEFT} is not up")

    left = C_PiperInterface_V2(CAN_LEFT)
    left.ConnectPort()

    wait_enable(left)
    set_cartesian_mode(left)

    pose_init = [57.0, 0.0, 215.0, 0.0, 85.0, 0.0]
    pose_target = [57.0, 0.0, 400.0, 0.0, 85.0, 0.0]

    print("[1] Move to init")
    move_to_pose(left, pose_init, duration=2.0)
    control_gripper(left, 0.0)

    print(f"[2] S-curve to target ({TRAJ_POINTS} points)")
    traj_forward = plan_s_curve_trajectory(pose_init, pose_target, TRAJ_POINTS)
    execute_trajectory(left, traj_forward)
    control_gripper(left, 0.08)

    print(f"[3] S-curve back ({TRAJ_POINTS} points)")
    traj_backward = plan_s_curve_trajectory(pose_target, pose_init, TRAJ_POINTS)
    execute_trajectory(left, traj_backward)
    control_gripper(left, 0.0)

    safe_stop(left)
    print("=== Done ===")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("Interrupted by user")
