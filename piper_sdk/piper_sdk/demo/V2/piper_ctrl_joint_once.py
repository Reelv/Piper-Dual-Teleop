#!/usr/bin/env python3
# -*-coding:utf8-*-
import time
from piper_sdk import *

if __name__ == "__main__":
    piper = C_PiperInterface_V2("can0")
    piper.ConnectPort()
    while not piper.EnablePiper():
        time.sleep(0.01)
    # 先切到关节控制模式，否则关节指令可能不生效
    piper.ModeCtrl(0x01, 0x01, 30, 0x00)
    
    piper.GripperCtrl(0,1000,0x01, 0)
    factor = 57295.7795
    position = [0,0,0,0,0,0,0]

    print("=== 开始动作：一次出去 + 一次回零 ===")
    
    # 1. 停在零位
    print("1----------- 零位")
    position = [0,0,0,0,0,0,0]
    for _ in range(300):
        joint_0 = round(position[0]*factor)
        joint_1 = round(position[1]*factor)
        joint_2 = round(position[2]*factor)
        joint_3 = round(position[3]*factor)
        joint_4 = round(position[4]*factor)
        joint_5 = round(position[5]*factor)
        joint_6 = round(position[6]*1000*1000)
        piper.JointCtrl(joint_0, joint_1, joint_2, joint_3, joint_4, joint_5)
        piper.GripperCtrl(abs(joint_6), 1000, 0x01, 0)
        time.sleep(0.005)

    # 2. 移动到目标位
    print("2----------- 目标位")
    position = [0.2,0.2,-0.2,0.3,-0.2,0.5,0.08]
    for _ in range(300):
        joint_0 = round(position[0]*factor)
        joint_1 = round(position[1]*factor)
        joint_2 = round(position[2]*factor)
        joint_3 = round(position[3]*factor)
        joint_4 = round(position[4]*factor)
        joint_5 = round(position[5]*factor)
        joint_6 = round(position[6]*1000*1000)
        piper.JointCtrl(joint_0, joint_1, joint_2, joint_3, joint_4, joint_5)
        piper.GripperCtrl(abs(joint_6), 1000, 0x01, 0)
        time.sleep(0.005)

    # 3. 回到零位
    print("3----------- 回到零位")
    position = [0,0,0,0,0,0,0]
    for _ in range(300):
        joint_0 = round(position[0]*factor)
        joint_1 = round(position[1]*factor)
        joint_2 = round(position[2]*factor)
        joint_3 = round(position[3]*factor)
        joint_4 = round(position[4]*factor)
        joint_5 = round(position[5]*factor)
        joint_6 = round(position[6]*1000*1000)
        piper.JointCtrl(joint_0, joint_1, joint_2, joint_3, joint_4, joint_5)
        piper.GripperCtrl(abs(joint_6), 1000, 0x01, 0)
        time.sleep(0.005)

    print("=== 单次动作完成 ===")
    
    # ====================== 最后回到原始位置 ======================
    print("=== 正在回到原始零位 ===")
    # 发送零位指令
    piper.JointCtrl(0, 0, 0, 0, 0, 0)
    piper.GripperCtrl(0, 1000, 0x01, 0)
    time.sleep(2)  # 等待机械臂回到原位
    
    print("=== 已回到初始位置，程序结束 ===")
