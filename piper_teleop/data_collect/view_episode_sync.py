#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
view_episode_sync.py
────────────────────
同步查看 HDF5 episode 的视频帧与关节状态，验证数据对齐。

用法：
    python view_episode_sync.py <hdf5_path> [--cam head_camera] [--fps 15]

键盘控制：
    Space / p       播放/暂停
    ← / → / a / d   上一帧 / 下一帧（暂停时）
    ↑ / ↓            快进/快退 10 帧（暂停时）
    j                跳到指定帧（终端输入）
    c                切换显示相机 (head_camera / left_camera / right_camera)
    m                切换显示模式 (仅视频 / 视频+关节曲线)
    1-6              切换显示关节组
    q / Esc          退出

HDF5 数据结构（由 real_data_recorder.py 生成）：
    observation/<cam>/rgb          [T]       bytes (JPEG)
    joint_action/left_arm          [T, 6]    float32  (下一帧真实状态 rad)
    joint_action/right_arm         [T, 6]    float32
    joint_action/left_gripper      [T]       float32  (下一帧真实夹爪状态 m)
    joint_action/right_gripper     [T]       float32
    joint_action/vector            [T, 14]   float32
    observation/qpos               [T, 14]   float32  (真实关节状态)
    endpose/left_endpose           [T, 6]    float32  (末端位姿)
    endpose/right_endpose          [T, 6]    float32
    extra/left_joint_state         [T, 6]    float32  (真实关节角度)
    extra/right_joint_state        [T, 6]    float32
    extra/left_joint_state         [T, 6]    float32
"""

import argparse
import os
import sys
import numpy as np
import h5py
import cv2
import matplotlib
matplotlib.use("Agg")  # 非交互式后端，我们用 OpenCV 做主界面
import matplotlib.pyplot as plt
from matplotlib.backends.backend_agg import FigureCanvasAgg


# ====================== 配置 ======================

DEFAULT_CTRL_HZ = 50  # 默认控制频率


def load_episode(hdf5_path: str) -> dict:
    """加载 HDF5 episode 的全部数据到内存。"""
    data = {}
    with h5py.File(hdf5_path, "r") as f:
        # 读取 attrs
        data["attrs"] = dict(f.attrs)

        # 读取相机帧（JPEG 字节串）
        data["cameras"] = {}
        if "observation" in f:
            obs = f["observation"]
            for cam_name in ["head_camera", "left_camera", "right_camera"]:
                if cam_name in obs:
                    cam_grp = obs[cam_name]
                    if "rgb" in cam_grp:
                        raw = cam_grp["rgb"][:]
                        data["cameras"][cam_name] = raw
                        print(f"  相机 {cam_name}: {len(raw)} 帧")

        # 读取动作目标。新数据中 joint_action 是下一帧真实状态。
        data["joint_action"] = {}
        if "joint_action" in f:
            ja = f["joint_action"]
            for key in ["left_arm", "right_arm", "left_gripper",
                         "right_gripper", "vector"]:
                if key in ja:
                    data["joint_action"][key] = ja[key][:]
                    print(f"  joint_action/{key}: {ja[key].shape}")

        # 读取 observation/qpos（真实关节状态）
        if "observation" in f and "qpos" in f["observation"]:
            data["qpos"] = f["observation/qpos"][:]
            print(f"  observation/qpos: {data['qpos'].shape}")

        # 读取 endpose
        data["endpose"] = {}
        if "endpose" in f:
            ep = f["endpose"]
            for key in ["left_endpose", "right_endpose", "left_gripper", "right_gripper"]:
                if key in ep:
                    data["endpose"][key] = ep[key][:]
                    print(f"  endpose/{key}: {ep[key].shape}")

        # 读取 extra（真实从臂状态）
        data["extra"] = {}
        if "extra" in f:
            ex = f["extra"]
            for key in ex.keys():
                data["extra"][key] = ex[key][:]
                print(f"  extra/{key}: {ex[key].shape}")

    return data


def decode_frame(jpeg_bytes: bytes) -> np.ndarray:
    """将 JPEG 字节串解码为 BGR 图像 (H, W, 3)。"""
    raw = np.frombuffer(jpeg_bytes, np.uint8)
    return cv2.imdecode(raw, cv2.IMREAD_COLOR)


def draw_joint_curve(data: dict, frame_idx: int, total_frames: int,
                     cam_name: str = "head_camera",
                     show_joint_type: str = "action",
                     compact: bool = False) -> np.ndarray:
    """
    用 matplotlib 绘制关节状态曲线图，返回 BGR 图像。

    Parameters
    ----------
    show_joint_type : str
        "action" - 显示 joint_action（下一帧真实状态目标）
        "state"  - 显示 extra 中的真实状态
        "both"   - 同时显示指令和真实状态
    compact : bool
        紧凑模式（多相机时使用），减小图表高度
    """
    dpi = 100
    fig_h = 3.6 if compact else 5
    fig_w, fig_h = 10, fig_h
    fig, axes = plt.subplots(2, 2, figsize=(fig_w, fig_h), dpi=dpi)
    fig.patch.set_facecolor('#2b2b2b')

    time = np.arange(total_frames) / DEFAULT_CTRL_HZ
    colors = ['#e74c3c', '#3498db', '#2ecc71', '#f39c12', '#9b59b6', '#1abc9c']

    # --- 左上：左臂关节 ---
    ax = axes[0, 0]
    ax.set_facecolor('#1e1e1e')
    ja = data.get("joint_action", {})
    if "left_arm" in ja:
        left_arm = ja["left_arm"]
        for j in range(min(6, left_arm.shape[1])):
            ax.plot(time[:len(left_arm)], left_arm[:, j],
                     color=colors[j], linewidth=1.0, alpha=0.7,
                     label=f'J{j+1}')
    # 如果有真实状态，也用虚线画
    ex = data.get("extra", {})
    if "left_joint_state" in ex and show_joint_type in ("state", "both"):
        ls = ex["left_joint_state"]
        for j in range(min(6, ls.shape[1])):
            ax.plot(time[:len(ls)], ls[:, j], '--', color=colors[j],
                     linewidth=0.8, alpha=0.5)
    ax.axvline(x=time[frame_idx], color='yellow', linewidth=2, alpha=0.8)
    ax.set_title('Left Arm Joints', color='white', fontsize=10)
    ax.tick_params(colors='gray', labelsize=7)
    ax.grid(True, alpha=0.2)
    ax.legend(loc='upper right', fontsize=5, ncol=3)
    if left_arm.shape[1] >= 6:
        ax.set_ylabel('Angle (rad)', color='gray', fontsize=8)

    # --- 右上：右臂关节 ---
    ax = axes[0, 1]
    ax.set_facecolor('#1e1e1e')
    if "right_arm" in ja:
        right_arm = ja["right_arm"]
        for j in range(min(6, right_arm.shape[1])):
            ax.plot(time[:len(right_arm)], right_arm[:, j],
                     color=colors[j], linewidth=1.0, alpha=0.7,
                     label=f'J{j+1}')
    if "right_joint_state" in ex and show_joint_type in ("state", "both"):
        rs = ex["right_joint_state"]
        for j in range(min(6, rs.shape[1])):
            ax.plot(time[:len(rs)], rs[:, j], '--', color=colors[j],
                     linewidth=0.8, alpha=0.5)
    ax.axvline(x=time[frame_idx], color='yellow', linewidth=2, alpha=0.8)
    ax.set_title('Right Arm Joints', color='white', fontsize=10)
    ax.tick_params(colors='gray', labelsize=7)
    ax.grid(True, alpha=0.2)
    ax.legend(loc='upper right', fontsize=5, ncol=3)
    if right_arm.shape[1] >= 6:
        ax.set_ylabel('Angle (rad)', color='gray', fontsize=8)

    # --- 左下：夹爪 + 末端 ---
    ax = axes[1, 0]
    ax.set_facecolor('#1e1e1e')
    if "left_gripper" in ja:
        ax.plot(time[:len(ja["left_gripper"])], ja["left_gripper"],
                 color='#e74c3c', linewidth=1.2, label='L Grip cmd')
    if "right_gripper" in ja:
        ax.plot(time[:len(ja["right_gripper"])], ja["right_gripper"],
                 color='#3498db', linewidth=1.2, label='R Grip cmd')
    # endpose 位置
    ep_data = data.get("endpose", {})
    if "left_endpose" in ep_data:
        le = ep_data["left_endpose"]
        dist = np.sqrt(le[:, 0]**2 + le[:, 1]**2 + le[:, 2]**2) / 1000.0  # mm -> m
        ax.plot(time[:len(dist)], dist, color='#2ecc71', linewidth=0.8,
                alpha=0.6, label='L EndPos(m)')
    if "right_endpose" in ep_data:
        re = ep_data["right_endpose"]
        dist_r = np.sqrt(re[:, 0]**2 + re[:, 1]**2 + re[:, 2]**2) / 1000.0
        ax.plot(time[:len(dist_r)], dist_r, color='#f39c12', linewidth=0.8,
                alpha=0.6, label='R EndPos(m)')
    ax.axvline(x=time[frame_idx], color='yellow', linewidth=2, alpha=0.8)
    ax.set_title('Gripper & End-Effector', color='white', fontsize=10)
    ax.tick_params(colors='gray', labelsize=7)
    ax.grid(True, alpha=0.2)
    ax.legend(loc='upper right', fontsize=5)

    # --- 右下：当前帧关节值柱状图 ---
    ax = axes[1, 1]
    ax.set_facecolor('#1e1e1e')
    x_labels = []
    x_values = []
    bar_colors_cmd = []
    if "left_arm" in ja and frame_idx < ja["left_arm"].shape[0]:
        for j in range(min(6, ja["left_arm"].shape[1])):
            x_labels.append(f'LJ{j+1}')
            x_values.append(ja["left_arm"][frame_idx, j])
            bar_colors_cmd.append(colors[j])
    if "right_arm" in ja and frame_idx < ja["right_arm"].shape[0]:
        for j in range(min(6, ja["right_arm"].shape[1])):
            x_labels.append(f'RJ{j+1}')
            x_values.append(ja["right_arm"][frame_idx, j])
            bar_colors_cmd.append(colors[j])
    if "left_gripper" in ja and frame_idx < len(ja["left_gripper"]):
        x_labels.append('LGrip')
        x_values.append(ja["left_gripper"][frame_idx])
        bar_colors_cmd.append('#e74c3c')
    if "right_gripper" in ja and frame_idx < len(ja["right_gripper"]):
        x_labels.append('RGrip')
        x_values.append(ja["right_gripper"][frame_idx])
        bar_colors_cmd.append('#3498db')

    if x_values:
        x = np.arange(len(x_values))
        bars = ax.bar(x, x_values, color=bar_colors_cmd, alpha=0.8)
        ax.set_xticks(x)
        ax.set_xticklabels(x_labels, fontsize=6, color='gray', rotation=45)
        ax.set_title(f'Frame {frame_idx} Joint Cmds', color='white', fontsize=10)
        ax.tick_params(colors='gray', labelsize=7)
        ax.axhline(y=0, color='gray', linewidth=0.5)

    plt.tight_layout()

    # 渲染为 numpy 数组（RGB），再显式转 BGR
    canvas = FigureCanvasAgg(fig)
    canvas.draw()
    img_rgba = np.asarray(canvas.buffer_rgba())
    img_rgb = img_rgba[:, :, :3]  # 去掉 alpha 通道
    img = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2BGR)
    plt.close(fig)
    return img


def put_text_with_bg(img, text, pos, font_scale=0.7, color=(255, 255, 255),
                     bg_color=(0, 0, 0, 150), thickness=1):
    """在图像上绘制带半透明背景的文字。"""
    # 防止传入非连续内存（例如 img[:, :, ::-1] 产生的反向视图）导致
    # cv2 系列函数报 "Layout of the output array img is incompatible with cv::Mat"
    if not img.flags['C_CONTIGUOUS']:
        img = np.ascontiguousarray(img)

    (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, font_scale, thickness)
    overlay = img.copy()
    cv2.rectangle(overlay, (pos[0], pos[1] - th - 8),
                  (pos[0] + tw + 6, pos[1] + 4), bg_color[:3], -1)
    blended = cv2.addWeighted(overlay, 0.6, img, 0.4, 0)
    img[:] = blended
    cv2.putText(img, text, (pos[0] + 3, pos[1]), cv2.FONT_HERSHEY_SIMPLEX,
                font_scale, color, thickness, cv2.LINE_AA)


def hstack_images(img1, img2, target_height=None):
    """水平拼接两张图，高度统一。"""
    if target_height is not None:
        scale = target_height / img1.shape[0]
        new_w = int(img1.shape[1] * scale)
        img1 = cv2.resize(img1, (new_w, target_height))
    h = img1.shape[0]
    scale_h2 = h / img2.shape[0]
    new_w2 = int(img2.shape[1] * scale_h2)
    img2 = cv2.resize(img2, (new_w2, h))
    return np.hstack([img1, img2])


def _resize_to_height(img: np.ndarray, target_h: int) -> np.ndarray:
    """等比缩放图像到目标高度。"""
    h, w = img.shape[:2]
    scale = target_h / h
    return cv2.resize(img, (int(w * scale), target_h))


def _tile_row(images: list, target_h: int, gap: int = 4) -> np.ndarray:
    """将多张图像水平排列成一行，统一高度，中间加黑色间隔。"""
    resized = [_resize_to_height(im, target_h) for im in images]
    sep = np.zeros((target_h, gap, 3), dtype=np.uint8)
    result = resized[0]
    for im in resized[1:]:
        result = np.hstack([result, sep, im])
    return result


def _make_multi_cam_panel(data: dict, frame_idx: int, total_frames: int,
                          cams: list, swap_rb: bool,
                          cam_h: int = 240) -> np.ndarray:
    """
    创建多相机面板：3 个相机画面水平排列。
    每个画面上方标注相机名，下方标注关节值。
    返回 BGR 图像。
    """
    cam_imgs = []
    for cam_name in cams:
        jpeg_data = data["cameras"][cam_name]
        idx = min(frame_idx, len(jpeg_data) - 1)
        frame = decode_frame(jpeg_data[idx])
        if swap_rb:
            # ::-1 切片会产生负 stride 的视图，内存不连续，
            # 后续 cv2.putText / cv2.rectangle 原地绘制会报错，需转为连续数组
            frame = np.ascontiguousarray(frame[:, :, ::-1])

        # 标注相机名
        put_text_with_bg(frame, cam_name, (4, 18),
                         font_scale=0.45, color=(0, 255, 255),
                         bg_color=(0, 0, 0, 180))
        cam_imgs.append(frame)

    panel = _tile_row(cam_imgs, cam_h)

    # 底部叠加关节状态文字
    ja = data.get("joint_action", {})
    y0 = panel.shape[0] - 50
    if "left_arm" in ja and frame_idx < ja["left_arm"].shape[0]:
        la = ja["left_arm"][frame_idx]
        jtext = f"L: [{la[0]:.3f},{la[1]:.3f},{la[2]:.3f},{la[3]:.3f},{la[4]:.3f},{la[5]:.3f}]"
        put_text_with_bg(panel, jtext, (6, y0),
                         font_scale=0.38, color=(200, 200, 200),
                         bg_color=(0, 0, 0, 180))
    if "right_arm" in ja and frame_idx < ja["right_arm"].shape[0]:
        ra = ja["right_arm"][frame_idx]
        jtext = f"R: [{ra[0]:.3f},{ra[1]:.3f},{ra[2]:.3f},{ra[3]:.3f},{ra[4]:.3f},{ra[5]:.3f}]"
        put_text_with_bg(panel, jtext, (6, y0 + 30),
                         font_scale=0.38, color=(180, 180, 180),
                         bg_color=(0, 0, 0, 180))

    return panel


def main():
    parser = argparse.ArgumentParser(description="同步查看 HDF5 episode 视频与关节状态")
    parser.add_argument("hdf5_path", help="HDF5 文件路径")
    parser.add_argument("--cam", default="head_camera",
                        choices=["head_camera", "left_camera", "right_camera"],
                        help="单相机模式下默认显示的相机 (default: head_camera)")
    parser.add_argument("--all", "-a", action="store_true",
                        help="同时显示所有可用相机（三视角并排）")
    parser.add_argument("--fps", type=int, default=15,
                        help="播放帧率 (default: 15)")
    parser.add_argument("--ctrl-hz", type=int, default=50,
                        help="控制频率 (default: 50)")
    args = parser.parse_args()

    global DEFAULT_CTRL_HZ
    DEFAULT_CTRL_HZ = args.ctrl_hz

    if not os.path.exists(args.hdf5_path):
        print(f"[ERROR] 文件不存在: {args.hdf5_path}")
        sys.exit(1)

    print(f"加载: {args.hdf5_path}")
    data = load_episode(args.hdf5_path)

    # 确定可用相机
    available_cams = list(data["cameras"].keys())
    if not available_cams:
        print("[ERROR] 没有找到任何相机数据！")
        sys.exit(1)

    multi_cam = args.all
    cam_order = ["head_camera", "left_camera", "right_camera"]
    active_cams = [c for c in cam_order if c in available_cams]

    if multi_cam:
        cur_cam = active_cams[0]
        print(f"多相机模式: {', '.join(active_cams)}")
    else:
        cur_cam = args.cam if args.cam in available_cams else available_cams[0]
        active_cams = [cur_cam]
        print(f"单相机模式: {cur_cam}")

    frames_jpeg = data["cameras"][cur_cam]
    total_frames = len(frames_jpeg)
    print(f"   共 {total_frames} 帧")

    # 状态
    frame_idx = 0
    playing = False
    show_curve = True
    show_joint_type = "action"
    swap_rb = False
    delay_ms = int(1000.0 / args.fps)

    # 窗口
    win_name = "Episode Viewer - Sync"
    cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)
    if multi_cam:
        cv2.resizeWindow(win_name, 1800, 1050)
    else:
        cv2.resizeWindow(win_name, 1600, 900)

    print("\n键盘控制:")
    print("   Space/p    播放/暂停")
    print("   ← → a d    上一帧/下一帧")
    print("   ↑ ↓        快进/快退 10 帧")
    if not multi_cam:
        print("   c          切换相机")
    print("   m          切换显示模式（纯视频 / 视频+曲线）")
    print("   r          视频帧 BGR↔RGB 通道互换（颜色不对时按）")
    print("   1          joint_action (下一帧状态目标)")
    print("   2          extra state (真实)")
    print("   3          both (指令+真实)")
    print("   q/Esc      退出")
    print()

    while True:
        # ── 解码当前帧 ──────────────────────────────────
        cam_frames = {}
        for cam_name in active_cams:
            jpeg_data = data["cameras"][cam_name]
            idx = min(frame_idx, len(jpeg_data) - 1)
            frm = decode_frame(jpeg_data[idx])
            if swap_rb:
                # ::-1 切片产生负 stride 的视图，内存不连续；
                # 后面 put_text_with_bg 里会做 cv2.rectangle / cv2.putText
                # 原地绘制，必须先转成连续内存的数组，否则报
                # "Layout of the output array img is incompatible with cv::Mat"
                frm = np.ascontiguousarray(frm[:, :, ::-1])
            cam_frames[cam_name] = frm

        primary_frame = cam_frames[cur_cam]
        video_h, video_w = primary_frame.shape[:2]

        # ── 叠加信息 ────────────────────────────────────
        status_text = f"Frame: {frame_idx+1}/{total_frames}  |  "
        status_text += f"Time: {frame_idx/DEFAULT_CTRL_HZ:.2f}s  |  "
        status_text += f"{'[PLAYING]' if playing else '[PAUSED]'}  |  "
        status_text += f"Joint: {show_joint_type}"
        if swap_rb:
            status_text += "  |  [SWAP]"
        put_text_with_bg(primary_frame, status_text,
                         (6, 16), font_scale=0.45, color=(0, 255, 0),
                         bg_color=(0, 0, 0, 180))

        # ── 组装显示 ────────────────────────────────────
        if multi_cam:
            # 多相机模式：上半部分 = 三路视频并排，下半部分 = 关节曲线
            cam_panel = _make_multi_cam_panel(
                data, frame_idx, total_frames, active_cams, swap_rb,
                cam_h=400)
            if show_curve:
                curve_img = draw_joint_curve(data, frame_idx, total_frames,
                                              cur_cam, show_joint_type,
                                              compact=True)
                # 曲线图宽度适配相机面板宽度
                target_w = cam_panel.shape[1]
                scale_c = target_w / curve_img.shape[1]
                curve_resized = cv2.resize(
                    curve_img,
                    (target_w, int(curve_img.shape[0] * scale_c)))
                display_img = np.vstack([cam_panel, curve_resized])
            else:
                display_img = cam_panel
        else:
            # 单相机模式：左边视频、右边曲线
            if show_curve:
                curve_img = draw_joint_curve(data, frame_idx, total_frames,
                                              cur_cam, show_joint_type)
                display_img = hstack_images(primary_frame, curve_img,
                                             target_height=min(video_h, 540))
            else:
                display_img = primary_frame

        cv2.imshow(win_name, display_img)

        # ── 键盘处理 ────────────────────────────────────
        key = cv2.waitKey(1 if playing else delay_ms) & 0xFF

        if key == ord('q') or key == 27:
            break
        elif key == ord(' ') or key == ord('p'):
            playing = not playing
        elif not multi_cam and key == ord('c'):
            idx_cam = available_cams.index(cur_cam)
            cur_cam = available_cams[(idx_cam + 1) % len(available_cams)]
            frames_jpeg = data["cameras"][cur_cam]
            total_frames = len(frames_jpeg)
            if frame_idx >= total_frames:
                frame_idx = total_frames - 1
            print(f"切换到: {cur_cam} ({total_frames} 帧)")
        elif key == ord('r'):
            swap_rb = not swap_rb
            print(f"视频通道互换: {'ON' if swap_rb else 'OFF'}")
        elif key == ord('m'):
            show_curve = not show_curve
            print(f"曲线显示: {'ON' if show_curve else 'OFF'}")
        elif key == ord('1'):
            show_joint_type = "action"
            print("显示: joint_action (下一帧状态目标)")
        elif key == ord('2'):
            show_joint_type = "state"
            print("显示: extra state (真实关节状态)")
        elif key == ord('3'):
            show_joint_type = "both"
            print("显示: 指令 + 真实状态")
        elif key == ord('j'):
            try:
                target = int(input(f"跳转到帧 (0-{total_frames-1}): "))
                frame_idx = max(0, min(target, total_frames - 1))
            except (ValueError, EOFError):
                pass
        elif key in (81, ord('a')):
            playing = False
            frame_idx = max(0, frame_idx - 1)
        elif key in (83, ord('d')):
            playing = False
            frame_idx = min(total_frames - 1, frame_idx + 1)
        elif key == 82 or key == ord('w'):
            playing = False
            frame_idx = max(0, frame_idx - 10)
        elif key == 84 or key == ord('s'):
            playing = False
            frame_idx = min(total_frames - 1, frame_idx + 10)

        # 自动播放
        if playing:
            frame_idx += 1
            if frame_idx >= total_frames:
                frame_idx = 0

    cv2.destroyAllWindows()
    print("退出。")


if __name__ == "__main__":
    main()

# python view_episode_sync.py ./data/episode0.hdf5 --all