import h5py, cv2, numpy as np, os, glob

CAM_KEY = "observation/head_camera/rgb"

def main():
    data_dir = os.path.join(os.path.dirname(__file__), "data")
    img_dir  = os.path.join(os.path.dirname(__file__), "img")
    os.makedirs(img_dir, exist_ok=True)

    hdf5_files = sorted(glob.glob(os.path.join(data_dir, "episode*.hdf5")))
    if not hdf5_files:
        print(f"❌ 在 {data_dir} 中未找到任何 episode*.hdf5 文件")
        return

    print(f"📂 找到 {len(hdf5_files)} 个 HDF5 文件")
    img_idx = 0

    for hdf5_path in hdf5_files:
        ep_name = os.path.splitext(os.path.basename(hdf5_path))[0]
        print(f"\n📁 处理: {ep_name}")

        with h5py.File(hdf5_path, 'r') as f:
            if CAM_KEY not in f:
                print(f"   ⚠️ 没有 head_camera 数据，跳过")
                continue

            data = f[CAM_KEY]

            # 取第一帧
            raw = np.frombuffer(data[0], np.uint8)
            frame_bgr = cv2.imdecode(raw, cv2.IMREAD_COLOR)

            if frame_bgr is None:
                print(f"   ⚠️ 无法解码第一帧，跳过")
                continue

            # BGR -> RGB
            frame_rgb = frame_bgr[:, :, ::-1]

            out_name = f"{img_idx}.jpg"
            out_path = os.path.join(img_dir, out_name)
            cv2.imwrite(out_path, frame_rgb)

            h, w = frame_rgb.shape[:2]
            size_kb = os.path.getsize(out_path) / 1024
            print(f"   📷 -> {out_name}  ({w}x{h}, {size_kb:.1f} KB)")

            img_idx += 1

    print(f"\n✅ 完成! 共保存 {img_idx} 张图片到 {img_dir}")


if __name__ == "__main__":
    main()
