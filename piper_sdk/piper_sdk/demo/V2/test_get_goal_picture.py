#!/usr/bin/env python3
# -*-coding:utf8-*-

"""
仅做轨迹仿真，不控制机械臂。
基于 test_get_goal.py 的 S 曲线 + 四元数 SLERP 规划，绘制并保存轨迹图。
"""

import os
import numpy as np
import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation, Slerp

# ====================== 参数配置 ======================
TRAJ_POINTS = 100

# 仿真起点（可按需修改）
START_TCP_POSE = [57.0, 0.0, 215.0, 0.0, 85.0, 0.0]  # [X,Y,Z,RX,RY,RZ] mm/deg

# 目标位姿（与 test_get_goal.py 一致）
TARGET_TCP_POSE = [449.171, 6.486, 185.620, -178.205, 3.866, 174.914]
APPROACH_HEIGHT_MM = 80.0
LIFT_HEIGHT_MM = 120.0


def _s_curve_ratio(t: float) -> float:
    """五次多项式 S 曲线: 10t^3 - 15t^4 + 6t^5"""
    return 10 * (t ** 3) - 15 * (t ** 4) + 6 * (t ** 5)


def plan_s_curve_trajectory(start_pose, target_pose, num_points=100):
    """位置做 S 曲线插值，姿态做四元数 SLERP"""
    start_pos = np.array(start_pose[:3], dtype=float)
    target_pos = np.array(target_pose[:3], dtype=float)

    start_rpy = np.array(start_pose[3:], dtype=float)
    target_rpy = np.array(target_pose[3:], dtype=float)

    key_rots = Rotation.from_euler('xyz', [start_rpy, target_rpy], degrees=True)
    slerp = Slerp([0.0, 1.0], key_rots)

    traj = []
    for i in range(1, num_points + 1):
        t = i / num_points
        s = _s_curve_ratio(t)

        pos = start_pos + s * (target_pos - start_pos)
        rot = slerp([s])[0]
        rpy = rot.as_euler('xyz', degrees=True)

        traj.append([pos[0], pos[1], pos[2], rpy[0], rpy[1], rpy[2]])
    return traj


def build_full_trajectory(start_pose):
    target = TARGET_TCP_POSE.copy()
    pose_above = target.copy()
    pose_above[2] = target[2] + APPROACH_HEIGHT_MM
    pose_lift = target.copy()
    pose_lift[2] = target[2] + LIFT_HEIGHT_MM

    seg1 = plan_s_curve_trajectory(start_pose, pose_above, TRAJ_POINTS)
    seg2 = plan_s_curve_trajectory(pose_above, target, TRAJ_POINTS)
    seg3 = plan_s_curve_trajectory(target, pose_lift, TRAJ_POINTS)

    full = np.array(seg1 + seg2 + seg3, dtype=float)
    stage = np.array(
        ["approach"] * len(seg1) + ["down_grasp"] * len(seg2) + ["lift"] * len(seg3)
    )
    return full, stage, pose_above, target, pose_lift


def save_plots(traj, stage, out_png):
    x, y, z = traj[:, 0], traj[:, 1], traj[:, 2]
    rx, ry, rz = traj[:, 3], traj[:, 4], traj[:, 5]
    t = np.arange(len(traj))

    fig = plt.figure(figsize=(14, 9))

    # 3D 路径
    ax3d = fig.add_subplot(2, 2, 1, projection='3d')
    ax3d.plot(x, y, z, linewidth=2)
    ax3d.scatter(x[0], y[0], z[0], s=40, label='start')
    ax3d.scatter(x[-1], y[-1], z[-1], s=40, label='end')
    ax3d.set_title('TCP 3D path (mm)')
    ax3d.set_xlabel('X')
    ax3d.set_ylabel('Y')
    ax3d.set_zlabel('Z')
    ax3d.legend()

    # 位置曲线
    ax_pos = fig.add_subplot(2, 2, 2)
    ax_pos.plot(t, x, label='X')
    ax_pos.plot(t, y, label='Y')
    ax_pos.plot(t, z, label='Z')
    ax_pos.set_title('Position curve (mm)')
    ax_pos.set_xlabel('Waypoint index')
    ax_pos.set_ylabel('mm')
    ax_pos.grid(True, alpha=0.3)
    ax_pos.legend()

    # 姿态曲线
    ax_rot = fig.add_subplot(2, 1, 2)
    ax_rot.plot(t, rx, label='RX')
    ax_rot.plot(t, ry, label='RY')
    ax_rot.plot(t, rz, label='RZ')
    ax_rot.set_title('Orientation curve (deg, quaternion SLERP)')
    ax_rot.set_xlabel('Waypoint index')
    ax_rot.set_ylabel('deg')
    ax_rot.grid(True, alpha=0.3)
    ax_rot.legend()

    # 阶段分割线
    for boundary in [TRAJ_POINTS, TRAJ_POINTS * 2]:
        ax_pos.axvline(boundary, linestyle='--', alpha=0.5)
        ax_rot.axvline(boundary, linestyle='--', alpha=0.5)

    fig.tight_layout()
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


def save_csv(traj, stage, out_csv):
    header = 'stage,index,X_mm,Y_mm,Z_mm,RX_deg,RY_deg,RZ_deg'
    with open(out_csv, 'w', encoding='utf-8') as f:
        f.write(header + '\n')
        for i, p in enumerate(traj):
            f.write(
                f"{stage[i]},{i},{p[0]:.6f},{p[1]:.6f},{p[2]:.6f},{p[3]:.6f},{p[4]:.6f},{p[5]:.6f}\n"
            )


def main():
    traj, stage, pose_above, target, pose_lift = build_full_trajectory(START_TCP_POSE)

    base_dir = os.path.dirname(os.path.abspath(__file__))
    out_png = os.path.join(base_dir, 'test_get_goal_trajectory.png')
    out_csv = os.path.join(base_dir, 'test_get_goal_trajectory.csv')

    save_plots(traj, stage, out_png)
    save_csv(traj, stage, out_csv)

    print('=== 仿真完成（未控制机械臂）===')
    print(f'START : {START_TCP_POSE}')
    print(f'ABOVE : {pose_above}')
    print(f'TARGET: {target}')
    print(f'LIFT  : {pose_lift}')
    print(f'轨迹点数: {len(traj)}')
    print(f'曲线图: {out_png}')
    print(f'轨迹CSV: {out_csv}')


if __name__ == '__main__':
    main()
