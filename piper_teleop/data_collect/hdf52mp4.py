import h5py, cv2, numpy as np, os, subprocess, shutil, argparse



# 所有可用的摄像头 key
ALL_CAM_KEYS = [
    "observation/head_camera/rgb",
    "observation/left_camera/rgb",
    "observation/right_camera/rgb",
]

# 摄像头简称映射 (方便用户输入简写)
CAM_SHORT_NAMES = {k.split('/')[1]: k for k in ALL_CAM_KEYS}



def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    default_hdf5 = os.path.join(script_dir, "data", "episode0.hdf5")
    default_out = os.path.join(script_dir, "video")
    parser = argparse.ArgumentParser(description="将 HDF5 中的摄像头数据转换为 MP4 视频")
    parser.add_argument("--hdf5", default=default_hdf5,
                        help="HDF5 文件路径")
    parser.add_argument("--out", default=default_out,
                        help="输出目录")
    parser.add_argument("--fps", type=int, default=30, help="视频帧率 (默认 30)")
    parser.add_argument("--cameras", nargs="+", default=None,
                        help="要生成的摄像头，可用: head_camera left_camera right_camera，多个用空格分隔")
    parser.add_argument("--list", action="store_true", help="列出所有可用的摄像头")
    args = parser.parse_args()

    # 列出可用摄像头
    available = {}
    with h5py.File(args.hdf5, 'r') as f:
        for cam_key in ALL_CAM_KEYS:
            if cam_key in f:
                name = cam_key.split('/')[1]
                available[name] = cam_key

    if args.list:
        print("📷 HDF5 中可用的摄像头:")
        for name in available:
            print(f"   - {name}")
        print("\n用法示例:")
        print("  python hdf52mp4.py --cameras head_camera")
        print("  python hdf52mp4.py --cameras head_camera left_camera")
        print("  python hdf52mp4.py --cameras head_camera right_camera")
        return

    # 确定要处理的摄像头
    if args.cameras:
        cam_keys = []
        for cam in args.cameras:
            if cam in CAM_SHORT_NAMES and cam in available:
                cam_keys.append(CAM_SHORT_NAMES[cam])
            elif cam in available:
                cam_keys.append(available[cam])
            else:
                print(f"⚠️ 摄像头 '{cam}' 在 HDF5 中不存在，已跳过。可用: {list(available.keys())}")
    else:
        # 未指定 --cameras 时交互选择
        print("📷 HDF5 中可用的摄像头:")
        for i, name in enumerate(available.keys()):
            print(f"   [{i}] {name}")
        print(f"   [a] 全部")
        choice = input("请输入编号 (如 0 1 或 a): ").strip()
        if choice.lower() == 'a':
            cam_keys = list(available.values())
        else:
            indices = [int(x.strip()) for x in choice.split() if x.strip().isdigit()]
            names = list(available.keys())
            cam_keys = [available[names[i]] for i in indices if 0 <= i < len(names)]

    if not cam_keys:
        print("❌ 没有选择任何摄像头，退出。")
        return

    print(f"\n🎬 将生成视频: {[k.split('/')[1] for k in cam_keys]}")
    print(f"   帧率: {args.fps} FPS")
    print(f"   输出目录: {args.out}")

    with h5py.File(args.hdf5, 'r') as f:
        for cam_key in cam_keys:
            data     = f[cam_key]
            n        = data.shape[0]
            cam_name = cam_key.split('/')[1]

            frame_dir = os.path.join(args.out, f"frames_{cam_name}")
            os.makedirs(frame_dir, exist_ok=True)

            for i in range(n):
                raw = np.frombuffer(data[i], np.uint8)
                frame_bgr = cv2.imdecode(raw, cv2.IMREAD_COLOR)
                if frame_bgr is not None:
                    frame_rgb = frame_bgr[:, :, ::-1]
                    cv2.imwrite(os.path.join(frame_dir, f"{i:05d}.jpg"), frame_rgb)

                    if i == 0:
                        sample_img_path = os.path.join(args.out, f"{cam_name}_sample.jpg")
                        cv2.imwrite(sample_img_path, frame_rgb)
                        h, w = frame_rgb.shape[:2]
                        file_size_bytes = os.path.getsize(sample_img_path)
                        file_size_kb = file_size_bytes / 1024
                        print(f"📷 {cam_name} 第一帧已保存: {sample_img_path}")
                        print(f"   尺寸: {w} x {h} (宽 x 高), 文件大小: {file_size_kb:.2f} KB")

                print(f"  {cam_name}: {i+1}/{n}", end='\r')
            print()

            out_mp4 = os.path.join(args.out, f"{cam_name}.mp4")
            cmd = [
                "ffmpeg", "-y",
                "-framerate", str(args.fps),
                "-i", os.path.join(frame_dir, "%05d.jpg"),
                "-c:v", "libx264",
                "-pix_fmt", "yuv420p",
                out_mp4
            ]
            subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            shutil.rmtree(frame_dir)
            print(f"✅ {out_mp4}")


if __name__ == "__main__":
    main()

# # 只生成 head_camera
# python hdf52mp4.py --cameras head_camera

# # 生成 head_camera 和 left_camera
# python hdf52mp4.py --cameras head_camera left_camera

# # 只生成 right_camera
# python hdf52mp4.py --cameras right_camera

#查看所有可用摄像头
# python hdf52mp4.py --list
