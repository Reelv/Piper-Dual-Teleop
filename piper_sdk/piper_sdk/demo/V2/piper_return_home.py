#!/usr/bin/env python3
# -*-coding:utf8-*-

import time
from piper_sdk import *

# ====================== 参数配置 ======================
POSE_FACTOR = 1000          # mm → μm
GRIPPER_FACTOR = 1000000    # m → μm（非常关键）

MOVE_INTERVAL = 0.01        # 控制周期 就是发送指令的频率，100Hz，用time.sleep实现
DEFAULT_SPEED = 30
TRAJ_POINTS = 100

def wait_enable(piper):
    """等待机械臂使能"""
    while not piper.EnablePiper():
        time.sleep(0.01)
    print("机械臂已使能")


def set_cartesian_mode(piper):
    """切换到笛卡尔（末端位姿）控制模式"""
    piper.ModeCtrl(0x01, 0x00, DEFAULT_SPEED, 0x00)
    time.sleep(0.5)
    print("已切换到笛卡尔控制模式")


def move_to_pose(piper, pose, duration=5.0):
    """
    平滑移动到目标位姿
    pose: [X, Y, Z, RX, RY, RZ] （单位：mm / deg）
    """
    X = round(pose[0] * POSE_FACTOR)
    Y = round(pose[1] * POSE_FACTOR)
    Z = round(pose[2] * POSE_FACTOR)
    RX = round(pose[3] * POSE_FACTOR)
    RY = round(pose[4] * POSE_FACTOR)
    RZ = round(pose[5] * POSE_FACTOR)

    steps = int(duration / MOVE_INTERVAL)

    for _ in range(steps):
        piper.MotionCtrl_2(0x01, 0x00, DEFAULT_SPEED, 0x00)
        piper.EndPoseCtrl(X, Y, Z, RX, RY, RZ)
        time.sleep(MOVE_INTERVAL)


def control_gripper(piper, value):
    """
    控制夹爪
    value: 0.0 ~ 0.08（单位：米）
    """
    grip = round(abs(value) * GRIPPER_FACTOR)
    piper.GripperCtrl(grip, 1000, 0x01, 0)
    print(f"✔ 夹爪控制: {value:.3f} m")
    time.sleep(0.5)   # 必须留时间执行


def safe_stop(piper):
    """安全停止（回零位夹爪）"""
    print("⚠ 正在安全停止...")
    piper.GripperCtrl(0, 1000, 0x01, 0)
    time.sleep(0.5)
    print("✔ 已停止")


# ====================== 主流程 ======================
def main():
    print("=== Piper 回家程序启动 ===")

    # 1. 初始化
    piper = C_PiperInterface_V2("can0")
    piper.ConnectPort()
    wait_enable(piper)

    # 2. 设置模式（关键）
    set_cartesian_mode(piper)

    # ====================== 定义初始位置 ======================
    pose_home = [57.0, 0.0, 215.0, 0.0, 85.0, 0.0]

    print("\n=== 开始执行回家任务 ===")

    # ====================== Step 1：回到初始位置 ======================
    print("\n[1] 移动到初始位置（家）")
    move_to_pose(piper, pose_home, duration=2.0)
    time.sleep(0.5)  # 到位后稍等一下，确保稳定
    control_gripper(piper, 0.0)   # 张开
    time.sleep(0.5)

    print("\n=== 回家动作执行完成 ===")

    # ====================== 收尾 ======================
    safe_stop(piper)
    print("=== 程序结束 ===")


# ====================== 入口 ======================
if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n⚠ 用户中断程序")