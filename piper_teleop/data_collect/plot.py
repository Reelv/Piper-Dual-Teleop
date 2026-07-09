import numpy as np
import matplotlib.pyplot as plt
from pathlib import Path
import h5py  # 假设是 hdf5 格式，如果是其他格式请调整

# 读取数据（假设你的 read.py 已经加载了数据）
# 如果你有数据对象 data，直接使用下面的绘制代码
# 否则，这里是一个完整的读取和绘制脚本：

def plot_joint_actions(data):
    """绘制 joint_action 数据的波形"""
    
    # 读取 joint_action 数据
    left_arm = data['joint_action/left_arm'][:]  # (1476, 6)
    left_gripper = data['joint_action/left_gripper'][:]  # (1476,)
    right_arm = data['joint_action/right_arm'][:]  # (1476, 6)
    right_gripper = data['joint_action/right_gripper'][:]  # (1476,)
    joint_vector = data['joint_action/vector'][:]  # (1476, 14)
    
    # 创建时间轴（基于帧数）
    time = np.arange(len(left_arm)) / 50.0  # 假设 ctrl_hz=50，时间单位为秒
    
    # 创建大图
    fig, axes = plt.subplots(4, 1, figsize=(15, 12))
    
    # 1. 左臂关节角度（6个关节）
    ax1 = axes[0]
    for i in range(6):
        ax1.plot(time, left_arm[:, i], label=f'Left Joint {i+1}', linewidth=1.5)
    ax1.set_ylabel('Joint Angle (rad)')
    ax1.set_title('Left Arm Joint Actions')
    ax1.legend(loc='best', ncol=3, fontsize=9)
    ax1.grid(True, alpha=0.3)
    
    # 2. 右臂关节角度（6个关节）
    ax2 = axes[1]
    for i in range(6):
        ax2.plot(time, right_arm[:, i], label=f'Right Joint {i+1}', linewidth=1.5)
    ax2.set_ylabel('Joint Angle (rad)')
    ax2.set_title('Right Arm Joint Actions')
    ax2.legend(loc='best', ncol=3, fontsize=9)
    ax2.grid(True, alpha=0.3)
    
    # 3. 夹爪状态
    ax3 = axes[2]
    ax3.plot(time, left_gripper, label='Left Gripper', linewidth=1.5)
    ax3.plot(time, right_gripper, label='Right Gripper', linewidth=1.5)
    ax3.set_ylabel('Gripper State')
    ax3.set_title('Gripper States')
    ax3.legend(loc='best')
    ax3.grid(True, alpha=0.3)
    
    # 4. 完整的14维动作向量
    ax4 = axes[3]
    # 可以选择显示所有维度或者部分维度
    for i in range(min(14, joint_vector.shape[1])):
        ax4.plot(time, joint_vector[:, i], label=f'Dim {i+1}', linewidth=1, alpha=0.7)
    ax4.set_xlabel('Time (s)')
    ax4.set_ylabel('Action Value')
    ax4.set_title('Full Action Vector (14 dimensions)')
    ax4.legend(loc='best', ncol=7, fontsize=8)
    ax4.grid(True, alpha=0.3)
    
    plt.tight_layout()
    plt.show()
    
    # 额外：分开绘制左臂和右臂的关节图（更清晰）
    fig2, axes2 = plt.subplots(2, 1, figsize=(15, 10))
    
    # 左臂详细图
    ax_left = axes2[0]
    for i in range(6):
        ax_left.plot(time, left_arm[:, i], label=f'Joint {i+1}', linewidth=1.5)
    ax_left.set_ylabel('Joint Angle (rad)')
    ax_left.set_title('Left Arm - 6 Joints Trajectory')
    ax_left.legend(loc='best', ncol=3)
    ax_left.grid(True, alpha=0.3)
    
    # 右臂详细图
    ax_right = axes2[1]
    for i in range(6):
        ax_right.plot(time, right_arm[:, i], label=f'Joint {i+1}', linewidth=1.5)
    ax_right.set_xlabel('Time (s)')
    ax_right.set_ylabel('Joint Angle (rad)')
    ax_right.set_title('Right Arm - 6 Joints Trajectory')
    ax_right.legend(loc='best', ncol=3)
    ax_right.grid(True, alpha=0.3)
    
    plt.tight_layout()
    plt.show()

# 如果需要单独绘制每个关节的对比
def plot_joint_comparison(data):
    """绘制左右臂相同关节的对比"""
    left_arm = data['joint_action/left_arm'][:]
    right_arm = data['joint_action/right_arm'][:]
    time = np.arange(len(left_arm)) / 50.0
    
    fig, axes = plt.subplots(2, 3, figsize=(15, 10))
    axes = axes.flatten()
    
    joint_names = ['Shoulder', 'Elbow', 'Wrist 1', 'Wrist 2', 'Wrist 3', 'Gripper']
    
    for i in range(6):
        ax = axes[i]
        ax.plot(time, left_arm[:, i], label='Left Arm', linewidth=1.5)
        ax.plot(time, right_arm[:, i], label='Right Arm', linewidth=1.5)
        ax.set_ylabel('Angle (rad)')
        ax.set_xlabel('Time (s)')
        ax.set_title(f'Joint {i+1} - {joint_names[i]}')
        ax.legend()
        ax.grid(True, alpha=0.3)
    
    plt.tight_layout()
    plt.show()

def plot_statistics(data):
    """打印所有字段的统计信息：均值、标准差、最小值、最大值、范围"""
    left_arm = data['joint_action/left_arm'][:]
    right_arm = data['joint_action/right_arm'][:]
    left_grip = data['joint_action/left_gripper'][:]
    right_grip = data['joint_action/right_gripper'][:]

    # ========== 基础信息 ==========
    n_frames = len(left_arm)
    ctrl_hz = data.attrs.get('ctrl_hz', 50)
    duration = n_frames / ctrl_hz

    print("=" * 70)
    print("  📊 数据集统计信息")
    print("=" * 70)
    print(f"  总帧数      : {n_frames}")
    print(f"  控制频率    : {ctrl_hz} Hz")
    print(f"  持续时间    : {duration:.2f} s")
    print(f"  Episode     : {data.attrs.get('episode_idx', 'N/A')}")

    def _print_joint_stats(name, arr, unit="rad"):
        print(f"\n  ── {name} ({unit}) ──")
        print(f"  {'Joint':<10} {'Mean':>10} {'Std':>10} {'Min':>10} {'Max':>10} {'Range':>10}")
        print(f"  {'-'*10:10} {'-'*10:>10} {'-'*10:>10} {'-'*10:>10} {'-'*10:>10} {'-'*10:>10}")
        for i in range(arr.shape[1]):
            col = arr[:, i]
            print(f"  Joint {i+1:<4} {col.mean():>10.4f} {col.std():>10.4f} "
                  f"{col.min():>10.4f} {col.max():>10.4f} {(col.max()-col.min()):>10.4f}")

    def _print_scalar_stats(name, arr, unit=""):
        print(f"\n  ── {name} {unit} ──")
        print(f"  {'':10} {'Mean':>10} {'Std':>10} {'Min':>10} {'Max':>10} {'Range':>10}")
        print(f"  {'':10} {'-'*10:>10} {'-'*10:>10} {'-'*10:>10} {'-'*10:>10} {'-'*10:>10}")
        print(f"  {'':10} {arr.mean():>10.4f} {arr.std():>10.4f} "
              f"{arr.min():>10.4f} {arr.max():>10.4f} {(arr.max()-arr.min()):>10.4f}")

    # ========== joint_action ==========
    print(f"\n{'─' * 70}")
    print("  [joint_action]  下一帧真实关节状态 (训练用 action)")
    print(f"{'─' * 70}")
    _print_joint_stats("Left Arm  (joint_action)", left_arm)
    _print_joint_stats("Right Arm (joint_action)", right_arm)
    _print_scalar_stats("Left Gripper  (joint_action)", left_grip, "(m)")
    _print_scalar_stats("Right Gripper (joint_action)", right_grip, "(m)")

    # ========== observation/qpos ==========
    if 'observation/qpos' in data:
        qpos = data['observation/qpos'][:]
        print(f"\n{'─' * 70}")
        print("  [observation/qpos]  真实关节+夹爪状态")
        print(f"{'─' * 70}")
        # [left_joint(6), left_gripper(1), right_joint(6), right_gripper(1)]
        _print_joint_stats("Left Joint  (qpos[0:6])", qpos[:, 0:6])
        _print_scalar_stats("Left Gripper  (qpos[6])", qpos[:, 6], "(m)")
        _print_joint_stats("Right Joint (qpos[7:13])", qpos[:, 7:13])
        _print_scalar_stats("Right Gripper (qpos[13])", qpos[:, 13], "(m)")

    # ========== endpose ==========
    if 'endpose/left_endpose' in data:
        lep = data['endpose/left_endpose'][:]
        rep = data['endpose/right_endpose'][:]
        print(f"\n{'─' * 70}")
        print("  [endpose]  末端位姿 XYZ(mm) + RxRyRz(deg)")
        print(f"{'─' * 70}")
        end_labels = ['X(mm)', 'Y(mm)', 'Z(mm)', 'RX(deg)', 'RY(deg)', 'RZ(deg)']
        _print_joint_stats("Left EndPose", lep, "mm/deg")

        print(f"\n  ── Right EndPose (mm/deg) ──")
        print(f"  {'Axis':<10} {'Mean':>10} {'Std':>10} {'Min':>10} {'Max':>10} {'Range':>10}")
        print(f"  {'-'*10:10} {'-'*10:>10} {'-'*10:>10} {'-'*10:>10} {'-'*10:>10} {'-'*10:>10}")
        for i, label in enumerate(end_labels):
            col = rep[:, i]
            print(f"  {label:<10} {col.mean():>10.4f} {col.std():>10.4f} "
                  f"{col.min():>10.4f} {col.max():>10.4f} {(col.max()-col.min()):>10.4f}")

    # ========== extra（真机附加） ==========
    extra_keys = [
        ('left_joint_state',  'extra/left_joint_state',  'joint',   'rad'),
        ('right_joint_state', 'extra/right_joint_state', 'joint',   'rad'),
        ('left_gripper_state','extra/left_gripper_state','scalar',  'm'),
        ('right_gripper_state','extra/right_gripper_state','scalar', 'm'),
        ('left_master_angles','extra/left_master_angles','joint',   'deg'),
        ('right_master_angles','extra/right_master_angles','joint', 'deg'),
        ('left_end_pose',     'extra/left_end_pose',     'joint',   'mm/deg'),
        ('right_end_pose',    'extra/right_end_pose',    'joint',   'mm/deg'),
    ]
    has_extra = any(path in data for _, path, _, _ in extra_keys)
    if has_extra:
        print(f"\n{'─' * 70}")
        print("  [extra]  真机附加信息")
        print(f"{'─' * 70}")
        for name, path, kind, unit in extra_keys:
            if path in data:
                arr = data[path][:]
                if kind == 'joint':
                    _print_joint_stats(name, arr, unit)
                else:
                    _print_scalar_stats(name, arr, unit)

    print(f"\n{'=' * 70}\n")

    # 绘制直方图
    fig, axes = plt.subplots(2, 3, figsize=(15, 10))
    axes = axes.flatten()

    for i in range(6):
        ax = axes[i]
        ax.hist(left_arm[:, i], bins=50, alpha=0.5, label='Left Arm', density=True)
        ax.hist(right_arm[:, i], bins=50, alpha=0.5, label='Right Arm', density=True)
        ax.set_xlabel('Joint Angle (rad)')
        ax.set_ylabel('Density')
        ax.set_title(f'Joint {i+1} Distribution')
        ax.legend()
        ax.grid(True, alpha=0.3)

    plt.tight_layout()
    plt.show()

# 主程序
if __name__ == "__main__":
    import os
    import sys
    script_dir = os.path.dirname(os.path.abspath(__file__))
    filepath = os.path.join(script_dir, "data", "episode0.hdf5")

    # 支持命令行传入文件路径
    if len(sys.argv) > 1:
        filepath = sys.argv[1]

    print(f"读取文件: {filepath}")
    with h5py.File(filepath, 'r') as f:
        # 1) 先打印统计信息（纯文本，不阻塞）
        plot_statistics(f)

    # 2) 再绘制波形图（需重新打开，因为 h5py 文件在 with 外已关闭）
    with h5py.File(filepath, 'r') as f:
        plot_joint_actions(f)
