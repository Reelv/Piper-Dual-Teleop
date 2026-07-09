import h5py, cv2, numpy as np, os, subprocess, shutil



HDF5_PATH = "/mnt/data/lzr/RoboTwin/data/pen_trans/demo_clean/data/episode1.hdf5"
OUT_DIR   = "/mnt/data/lzr/RoboTwin/data/aaa_test_video"
FPS       = 15



cam_keys = [
    "observation/head_camera/rgb",
    "observation/left_camera/rgb",
    "observation/right_camera/rgb",
]



with h5py.File(HDF5_PATH, 'r') as f:
    for cam_key in cam_keys:
        data     = f[cam_key]
        n        = data.shape[0]
        cam_name = cam_key.split('/')[1]



        frame_dir = os.path.join(OUT_DIR, f"frames_{cam_name}")
        os.makedirs(frame_dir, exist_ok=True)

        for i in range(n):
            raw = np.frombuffer(data[i], np.uint8)
            # ★ 关键修改:IMREAD_COLOR → BGR,再转 RGB
            frame_bgr = cv2.imdecode(raw, cv2.IMREAD_COLOR)
            if frame_bgr is not None:
                # ★ RGB 解码
                frame_rgb = frame_bgr[:, :, ::-1]
                # frame_rgb = frame_bgr
                cv2.imwrite(os.path.join(frame_dir, f"{i:05d}.jpg"), frame_rgb)
                
                # ★ 保存第一帧图片并输出尺寸
                if i == 0:
                    sample_img_path = os.path.join(OUT_DIR, f"{cam_name}_sample.jpg")
                    cv2.imwrite(sample_img_path, frame_rgb)
                    h, w = frame_rgb.shape[:2]
                    file_size_bytes = os.path.getsize(sample_img_path)
                    file_size_kb = file_size_bytes / 1024
                    print(f"📷 {cam_name} 第一帧已保存: {sample_img_path}")
                    print(f"   尺寸: {w} x {h} (宽 x 高), 文件大小: {file_size_kb:.2f} KB")
                    
            print(f"  {cam_name}: {i+1}/{n}", end='\r')
        print()



        out_mp4 = os.path.join(OUT_DIR, f"{cam_name}.mp4")
        cmd = [
            "ffmpeg", "-y",
            "-framerate", str(FPS),
            "-i", os.path.join(frame_dir, "%05d.jpg"),
            "-c:v", "libx264",
            "-pix_fmt", "yuv420p",
            out_mp4
        ]
        subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        shutil.rmtree(frame_dir)
        print(f"✅ {out_mp4}")

# python view_episode_sync.py ./data/episode1.hdf5 --all