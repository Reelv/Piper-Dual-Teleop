import argparse
import numpy as np
import matplotlib.pyplot as plt
from pathlib import Path
import h5py

def plot_multiple_episodes(data_dir, episode_pattern="episode*.hdf5", max_episodes=None, episode_indices=None):
    """
    绘制多个episode的joint_action数据，按子图排列
    
    Parameters:
    - data_dir: 数据文件夹路径
    - episode_pattern: episode文件匹配模式
    - max_episodes: 最多显示多少个episode
    """
    # 获取所有episode文件
    data_path = Path(data_dir)
    all_files = sorted(data_path.glob(episode_pattern))
    if episode_indices is not None:
        episode_files = [all_files[i] for i in episode_indices if 0 <= i < len(all_files)]
    else:
        episode_files = all_files if max_episodes is None else all_files[:max_episodes]
    
    if not episode_files:
        print(f"No files found matching {episode_pattern} in {data_dir}")
        return
    
    n_episodes = len(episode_files)
    print(f"Found {n_episodes} episode files")
    
    # 创建大图 - 按episode数量排列子图
    fig, axes = plt.subplots(n_episodes, 4, figsize=(20, 4 * n_episodes))
    if n_episodes == 1:
        axes = axes.reshape(1, -1)
    
    # 为每个episode绘图
    for idx, episode_file in enumerate(episode_files):
        print(f"Loading {episode_file.name}...")
        
        with h5py.File(episode_file, 'r') as f:
            # 读取数据
            left_arm = f['joint_action/left_arm'][:]  # (N, 6)
            left_gripper = f['joint_action/left_gripper'][:]  # (N,)
            right_arm = f['joint_action/right_arm'][:]  # (N, 6)
            right_gripper = f['joint_action/right_gripper'][:]  # (N,)
            joint_vector = f['joint_action/vector'][:]  # (N, 14)
            
            # 创建时间轴（假设控制频率50Hz）
            time = np.arange(len(left_arm)) / 50.0
            
            # 获取当前episode的轴
            ax1, ax2, ax3, ax4 = axes[idx]
            
            # 设置标题
            ax1.set_title(f'{episode_file.stem} - Left Arm', fontsize=10)
            ax2.set_title(f'{episode_file.stem} - Right Arm', fontsize=10)
            ax3.set_title(f'{episode_file.stem} - Grippers', fontsize=10)
            ax4.set_title(f'{episode_file.stem} - Full Vector', fontsize=10)
            
            # 1. 左臂关节
            for i in range(6):
                ax1.plot(time, left_arm[:, i], label=f'J{i+1}', linewidth=1, alpha=0.8)
            ax1.set_ylabel('Angle (rad)', fontsize=8)
            ax1.grid(True, alpha=0.3)
            ax1.legend(loc='best', ncol=3, fontsize=6)
            
            # 2. 右臂关节
            for i in range(6):
                ax2.plot(time, right_arm[:, i], label=f'J{i+1}', linewidth=1, alpha=0.8)
            ax2.set_ylabel('Angle (rad)', fontsize=8)
            ax2.grid(True, alpha=0.3)
            ax2.legend(loc='best', ncol=3, fontsize=6)
            
            # 3. 夹爪状态
            ax3.plot(time, left_gripper, label='Left', linewidth=1.5)
            ax3.plot(time, right_gripper, label='Right', linewidth=1.5)
            ax3.set_ylabel('State', fontsize=8)
            ax3.grid(True, alpha=0.3)
            ax3.legend(loc='best', fontsize=8)
            
            # 4. 完整向量（显示前8个维度避免过于拥挤）
            n_dims = min(8, joint_vector.shape[1])
            for i in range(n_dims):
                ax4.plot(time, joint_vector[:, i], label=f'D{i+1}', linewidth=0.8, alpha=0.7)
            ax4.set_xlabel('Time (s)', fontsize=8)
            ax4.set_ylabel('Value', fontsize=8)
            ax4.grid(True, alpha=0.3)
            ax4.legend(loc='best', ncol=4, fontsize=5)
    
    plt.tight_layout()
    plt.show()

def plot_episode_matrix(data_dir, episode_pattern="episode*.hdf5", max_episodes=None, episode_indices=None):
    """
    以矩阵形式显示多个episode的关节轨迹（每个子图显示一个关节）
    """
    data_path = Path(data_dir)
    all_files = sorted(data_path.glob(episode_pattern))
    if episode_indices is not None:
        episode_files = [all_files[i] for i in episode_indices if 0 <= i < len(all_files)]
    else:
        episode_files = all_files if max_episodes is None else all_files[:max_episodes]
    
    if not episode_files:
        print(f"No files found")
        return
    
    n_episodes = len(episode_files)
    
    # 创建6个关节的子图（左右臂各6个关节）
    fig, axes = plt.subplots(2, 6, figsize=(24, 8))
    fig.suptitle('Joint Trajectories Across Episodes', fontsize=16, y=1.02)
    
    # 左臂关节
    for joint_idx in range(6):
        ax = axes[0, joint_idx]
        ax.set_title(f'Left Joint {joint_idx+1}', fontsize=10)
        
        for ep_idx, episode_file in enumerate(episode_files):
            with h5py.File(episode_file, 'r') as f:
                arm_data = f['joint_action/left_arm'][:]
                time = np.arange(len(arm_data)) / 50.0
                label = episode_file.stem if joint_idx == 0 else ""
                ax.plot(time, arm_data[:, joint_idx], alpha=0.7, linewidth=1,
                    label=label)
        
        ax.set_xlabel('Time (s)')
        ax.set_ylabel('Angle (rad)')
        ax.grid(True, alpha=0.3)
        if joint_idx == 0:
            ax.legend(loc='best', fontsize=7, ncol=2)
    
    # 右臂关节
    for joint_idx in range(6):
        ax = axes[1, joint_idx]
        ax.set_title(f'Right Joint {joint_idx+1}', fontsize=10)
        
        for ep_idx, episode_file in enumerate(episode_files):
            with h5py.File(episode_file, 'r') as f:
                arm_data = f['joint_action/right_arm'][:]
                time = np.arange(len(arm_data)) / 50.0
                label = episode_file.stem if joint_idx == 0 else ""
                ax.plot(time, arm_data[:, joint_idx], alpha=0.7, linewidth=1,
                    label=label)
        
        ax.set_xlabel('Time (s)')
        ax.set_ylabel('Angle (rad)')
        ax.grid(True, alpha=0.3)
    
    plt.tight_layout()
    plt.show()

def plot_episode_stats_summary(data_dir, episode_pattern="episode*.hdf5", max_episodes=None, episode_indices=None):
    """
    显示多个episode的统计信息摘要
    """
    data_path = Path(data_dir)
    all_files = sorted(data_path.glob(episode_pattern))
    if episode_indices is not None:
        episode_files = [all_files[i] for i in episode_indices if 0 <= i < len(all_files)]
    else:
        episode_files = all_files if max_episodes is None else all_files[:max_episodes]
    
    if not episode_files:
        print(f"No files found")
        return
    
    n_episodes = len(episode_files)
    
    # 统计每个episode的时长和关节范围
    durations = []
    left_joint_ranges = []
    right_joint_ranges = []
    
    for episode_file in episode_files:
        with h5py.File(episode_file, 'r') as f:
            left_arm = f['joint_action/left_arm'][:]
            right_arm = f['joint_action/right_arm'][:]
            
            duration = len(left_arm) / 50.0
            durations.append(duration)
            
            left_joint_ranges.append(np.max(left_arm, axis=0) - np.min(left_arm, axis=0))
            right_joint_ranges.append(np.max(right_arm, axis=0) - np.min(right_arm, axis=0))
    
    # 绘制统计图
    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    
    # 1. Episode时长
    ax1 = axes[0, 0]
    ax1.bar(range(n_episodes), durations, alpha=0.7)
    ax1.set_xlabel('Episode Index')
    ax1.set_ylabel('Duration (s)')
    ax1.set_title('Episode Durations')
    ax1.grid(True, alpha=0.3)
    
    # 2. 左臂关节范围
    ax2 = axes[0, 1]
    left_ranges = np.array(left_joint_ranges)
    for i in range(6):
        ax2.plot(range(n_episodes), left_ranges[:, i], marker='o', label=f'Joint {i+1}', markersize=4)
    ax2.set_xlabel('Episode Index')
    ax2.set_ylabel('Joint Range (rad)')
    ax2.set_title('Left Arm - Joint Motion Range')
    ax2.legend()
    ax2.grid(True, alpha=0.3)
    
    # 3. 右臂关节范围
    ax3 = axes[1, 0]
    right_ranges = np.array(right_joint_ranges)
    for i in range(6):
        ax3.plot(range(n_episodes), right_ranges[:, i], marker='o', label=f'Joint {i+1}', markersize=4)
    ax3.set_xlabel('Episode Index')
    ax3.set_ylabel('Joint Range (rad)')
    ax3.set_title('Right Arm - Joint Motion Range')
    ax3.legend()
    ax3.grid(True, alpha=0.3)
    
    # 4. 平均关节范围
    ax4 = axes[1, 1]
    mean_left_range = np.mean(left_ranges, axis=0)
    mean_right_range = np.mean(right_ranges, axis=0)
    x = np.arange(6)
    width = 0.35
    ax4.bar(x - width/2, mean_left_range, width, label='Left Arm', alpha=0.7)
    ax4.bar(x + width/2, mean_right_range, width, label='Right Arm', alpha=0.7)
    ax4.set_xlabel('Joint Index')
    ax4.set_ylabel('Average Range (rad)')
    ax4.set_title('Average Joint Motion Range')
    ax4.set_xticks(x)
    ax4.set_xticklabels([f'J{i+1}' for i in range(6)])
    ax4.legend()
    ax4.grid(True, alpha=0.3)
    
    plt.tight_layout()
    plt.show()
    
    # 打印统计信息
    print(f"\n=== Summary Statistics ===")
    print(f"Total episodes: {n_episodes}")
    print(f"Average duration: {np.mean(durations):.2f} ± {np.std(durations):.2f} seconds")
    print(f"Duration range: {np.min(durations):.2f} - {np.max(durations):.2f} seconds")
    print(f"\nLeft arm average joint ranges: {np.mean(left_ranges, axis=0)}")
    print(f"Right arm average joint ranges: {np.mean(right_ranges, axis=0)}")

def plot_episode_comparison(data_dir, episode_indices=None, 
                           episode_pattern="episode*.hdf5",
                           joints_to_plot=None):
    """
    绘制特定关节在多个episode之间的对比
    
    Parameters:
    - data_dir: 数据文件夹路径
    - episode_indices: 要显示的episode索引列表，如 [0,1,2] 或 None（显示所有）
    - episode_pattern: episode文件匹配模式
    - joints_to_plot: 要绘制的关节列表，格式为 [(arm, joint_idx, title), ...]
                      arm: 'left' 或 'right'
                      例如: [('left', 0, 'Shoulder'), ('right', 0, 'Shoulder')]
    """
    data_path = Path(data_dir)
    episode_files = sorted(data_path.glob(episode_pattern))
    
    if episode_indices is not None:
        # ensure valid indices and clip to available files
        episode_files = [episode_files[i] for i in episode_indices if 0 <= i < len(episode_files)]
    
    n_episodes = len(episode_files)
    if n_episodes == 0:
        print("No episodes found")
        return
    
    # 默认要绘制的关节（如果没有指定）
    if joints_to_plot is None:
        joints_to_plot = [
            ('left', 0, 'Left Joint 1 - Shoulder'),
            ('left', 1, 'Left Joint 2 - Elbow'),
            ('left', 2, 'Left Joint 3 - Wrist 1'),
            ('right', 0, 'Right Joint 1 - Shoulder'),
            ('right', 1, 'Right Joint 2 - Elbow'),
            ('right', 2, 'Right Joint 3 - Wrist 1'),
            ('left', 3, 'Left Joint 4 - Wrist 2'),
            ('left', 4, 'Left Joint 5 - Wrist 3'),
            ('right', 3, 'Right Joint 4 - Wrist 2'),
        ]
    
    # 计算子图布局
    n_plots = len(joints_to_plot)
    n_cols = min(3, n_plots)
    n_rows = (n_plots + n_cols - 1) // n_cols
    fig, axes = plt.subplots(n_rows, n_cols, figsize=(5*n_cols, 4*n_rows))
    
    # 确保axes是一维数组
    if n_plots == 1:
        axes = [axes]
    else:
        axes = axes.flatten()
    
    for plot_idx, (arm_type, joint_idx, title) in enumerate(joints_to_plot):
        ax = axes[plot_idx]
        
        for ep_idx, episode_file in enumerate(episode_files):
            with h5py.File(episode_file, 'r') as f:
                if arm_type == 'right':
                    arm_data = f['joint_action/right_arm'][:]
                else:
                    arm_data = f['joint_action/left_arm'][:]
                
                time = np.arange(len(arm_data)) / 50.0
                # use filename stem as legend label so it matches user's selection
                ax.plot(time, arm_data[:, joint_idx], label=episode_file.stem, 
                        linewidth=1.5, alpha=0.7)
        
        ax.set_title(title, fontsize=10)
        ax.set_xlabel('Time (s)')
        ax.set_ylabel('Angle (rad)')
        ax.legend(loc='best', fontsize=8)
        ax.grid(True, alpha=0.3)
    
    # 隐藏多余的子图
    for idx in range(plot_idx + 1, len(axes)):
        axes[idx].set_visible(False)
    
    plt.tight_layout()
    plt.show()
# helper: parse episode index specification like "0,1,3" or "0-3" or "all"
def parse_episode_spec(spec):
    if spec is None:
        return None
    s = spec.strip().lower()
    if s in ('all', '*'):
        return None

    indices = set()
    parts = [p.strip() for p in spec.split(',') if p.strip()]
    for p in parts:
        if '-' in p:
            try:
                a, b = p.split('-', 1)
                a_i = int(a)
                b_i = int(b)
            except Exception:
                raise ValueError(f'Invalid range in episode spec: {p}')
            if a_i <= b_i:
                indices.update(range(a_i, b_i + 1))
            else:
                indices.update(range(b_i, a_i + 1))
        else:
            try:
                indices.add(int(p))
            except Exception:
                raise ValueError(f'Invalid index in episode spec: {p}')

    return sorted(indices)


def build_arg_parser():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    default_data_dir = os.path.join(script_dir, 'data')
    p = argparse.ArgumentParser(description='Plot episode data and comparisons')
    p.add_argument('--data-dir', '-d', default=default_data_dir,
                   help='Directory containing episode hdf5 files')
    p.add_argument('--mode', '-m', choices=['multiple', 'compare', 'matrix', 'stats'], default='multiple',
                   help='Which plot to show')
    p.add_argument('--max', type=int, default=None, help='Maximum number of episodes to load (where applicable)')
    p.add_argument('--episodes', type=str, default=None,
                   help='Episode indices to compare, e.g. "0,2,5" or "0-3" or "all"')
    return p
# 主程序
if __name__ == "__main__":
    parser = build_arg_parser()
    args = parser.parse_args()

    data_directory = args.data_dir

    if args.mode == 'multiple':
        max_eps = args.max
        try:
            ep_indices = parse_episode_spec(args.episodes)
        except ValueError as e:
            print(f'Error parsing --episodes: {e}')
            raise
        plot_multiple_episodes(data_directory, max_episodes=max_eps, episode_indices=ep_indices)
    elif args.mode == 'compare':
        try:
            ep_indices = parse_episode_spec(args.episodes)
        except ValueError as e:
            print(f'Error parsing --episodes: {e}')
            raise
        plot_episode_comparison(data_directory, episode_indices=ep_indices)
    elif args.mode == 'matrix':
        max_eps = args.max
        try:
            ep_indices = parse_episode_spec(args.episodes)
        except ValueError as e:
            print(f'Error parsing --episodes: {e}')
            raise
        plot_episode_matrix(data_directory, max_episodes=max_eps, episode_indices=ep_indices)
    elif args.mode == 'stats':
        max_eps = args.max
        try:
            ep_indices = parse_episode_spec(args.episodes)
        except ValueError as e:
            print(f'Error parsing --episodes: {e}')
            raise
        plot_episode_stats_summary(data_directory, max_episodes=max_eps, episode_indices=ep_indices)

# # 多episode模式，指定要展示的索引
# python plot_all.py --mode multiple --episodes 0,1,6,7

# # 或比较模式（以前也支持）
# python plot_all.py --mode compare --episodes 0,1,6,7

# # 展示所有 episode（不限制数量）
# python plot_all.py --mode 
