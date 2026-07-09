#!/usr/bin/env python3
# -*-coding:utf8-*-
"""读取当前末端位姿和关节角度。"""
import time
from piper_sdk import *

# 测试代码
if __name__ == "__main__":
    piper = C_PiperInterface_V2("can0")
    piper.ConnectPort()

    while True:
        end_pose_msg = piper.GetArmEndPoseMsgs()
        joint_msg = piper.GetArmJointMsgs()

        ep = end_pose_msg.end_pose
        js = joint_msg.joint_state

        print(
            f"TCP(mm/deg): "
            f"X={ep.X_axis*1e-3:.3f}, Y={ep.Y_axis*1e-3:.3f}, Z={ep.Z_axis*1e-3:.3f}, "
            f"RX={ep.RX_axis*1e-3:.3f}, RY={ep.RY_axis*1e-3:.3f}, RZ={ep.RZ_axis*1e-3:.3f}"
        )
        print(
            f"Joint(deg): "
            f"J1={js.joint_1*1e-3:.3f}, J2={js.joint_2*1e-3:.3f}, J3={js.joint_3*1e-3:.3f}, "
            f"J4={js.joint_4*1e-3:.3f}, J5={js.joint_5*1e-3:.3f}, J6={js.joint_6*1e-3:.3f}"
        )
        print("-" * 90)
        time.sleep(0.02)