#!/usr/bin/env python3
"""Research-grounded, non-destructive processing for Piper demonstrations.

Pipeline:
  1. robust Hampel-style spike replacement on the 12 arm joints;
  2. uniform resampling from the recorded timestamps;
  3. zero-phase Butterworth low-pass filtering on arm joints only;
  4. nearest-time image/calibration sampling;
  5. reconstruction of Scheme-B action[t] = qpos[t + 1].

The raw file is never modified. Grippers are deliberately not smoothed because
their transitions often encode contact. See README_zh.md for literature context.
"""
from __future__ import annotations

import argparse
import json
from datetime import datetime, timezone
from pathlib import Path

import h5py
import numpy as np
from scipy.signal import butter, sosfiltfilt

JOINT_COLS = np.r_[0:6, 7:13]
NEAREST_PREFIXES = ("observation/head_camera/", "observation/left_camera/",
                    "observation/right_camera/")


def hampel(values: np.ndarray, radius: int, sigma: float) -> tuple[np.ndarray, int]:
    """Replace isolated samples using a rolling median and scaled MAD."""
    out = values.astype(np.float64, copy=True)
    source = values.astype(np.float64, copy=False)
    changed = 0
    for col in range(source.shape[1]):
        for i in range(len(source)):
            lo, hi = max(0, i - radius), min(len(source), i + radius + 1)
            window = source[lo:hi, col]
            med = np.median(window)
            scale = 1.4826 * np.median(np.abs(window - med))
            # MAD=0 is common during stationary motion. Avoid marking normal
            # quantisation noise; only replace a genuinely different singleton.
            threshold = sigma * scale if scale > 1e-12 else 1e-9
            if abs(source[i, col] - med) > threshold:
                out[i, col] = med
                changed += 1
    return out, changed


def interp_time(data: np.ndarray, old_t: np.ndarray, new_t: np.ndarray) -> np.ndarray:
    shape = data.shape
    flat = data.reshape(len(data), -1).astype(np.float64)
    if flat.shape[1] == 0:
        return np.empty((len(new_t),) + shape[1:], dtype=data.dtype)
    result = np.column_stack([np.interp(new_t, old_t, flat[:, i]) for i in range(flat.shape[1])])
    return result.reshape((len(new_t),) + shape[1:]).astype(data.dtype)


def nearest_indices(old_t: np.ndarray, new_t: np.ndarray) -> np.ndarray:
    right = np.searchsorted(old_t, new_t, side="left")
    right = np.clip(right, 0, len(old_t) - 1)
    left = np.maximum(right - 1, 0)
    return np.where(np.abs(new_t - old_t[left]) <= np.abs(old_t[right] - new_t), left, right)


def dataset_kwargs(ds: h5py.Dataset) -> dict:
    kwargs = {}
    if ds.compression is not None:
        kwargs.update(compression=ds.compression, compression_opts=ds.compression_opts)
    return kwargs


def copy_resampled(src: h5py.Group, dst: h5py.Group, prefix: str, old_t: np.ndarray,
                   new_t: np.ndarray, nearest: np.ndarray) -> None:
    total = len(old_t)
    for key, obj in src.items():
        name = f"{prefix}{key}"
        if isinstance(obj, h5py.Group):
            made = dst.create_group(key)
            copy_resampled(obj, made, name + "/", old_t, new_t, nearest)
        else:
            if obj.ndim and len(obj) == total:
                raw = obj[:]
                use_nearest = name.startswith(NEAREST_PREFIXES) or raw.dtype.kind not in "fiu"
                data = raw[nearest] if use_nearest else interp_time(raw, old_t, new_t)
            else:
                data = obj[()]
            made = dst.create_dataset(key, data=data, dtype=obj.dtype, **dataset_kwargs(obj))
        for attr, value in obj.attrs.items():
            made.attrs[attr] = value


def rebuild_state_fields(root: h5py.File, qpos: np.ndarray) -> None:
    """Make all redundant state/action fields agree with processed qpos."""
    mapping = {
        "observation/qpos": qpos, "extra/qpos": qpos,
        "extra/left_joint_state": qpos[:, :6],
        "extra/left_gripper_state": qpos[:, 6],
        "extra/right_joint_state": qpos[:, 7:13],
        "extra/right_gripper_state": qpos[:, 13],
    }
    action = np.empty_like(qpos)
    action[:-1] = qpos[1:]
    action[-1] = qpos[-1]
    mapping.update({
        "joint_action/vector": action,
        "joint_action/left_arm": action[:, :6],
        "joint_action/left_gripper": action[:, 6],
        "joint_action/right_arm": action[:, 7:13],
        "joint_action/right_gripper": action[:, 13],
    })
    for key, values in mapping.items():
        if key in root:
            root[key][...] = values.astype(root[key].dtype)


def main() -> None:
    parser = argparse.ArgumentParser(description="论文常用方法组合：去尖峰、重采样、零相位低通、重建 action")
    parser.add_argument("source")
    parser.add_argument("output")
    parser.add_argument("--target-hz", type=float, default=50.0)
    parser.add_argument("--hampel-radius", type=int, default=3, help="Hampel 半窗口帧数，0=关闭")
    parser.add_argument("--hampel-sigma", type=float, default=3.5)
    parser.add_argument("--cutoff-hz", type=float, default=5.0, help="Butterworth 截止频率，0=关闭")
    parser.add_argument("--filter-order", type=int, default=4)
    args = parser.parse_args()

    source, output = Path(args.source).resolve(), Path(args.output).resolve()
    if source == output:
        parser.error("输出文件不得覆盖原始文件")
    if output.exists():
        parser.error(f"输出文件已存在，拒绝覆盖: {output}")
    if args.target_hz <= 0:
        parser.error("target-hz 必须大于 0")
    if args.cutoff_hz < 0 or args.cutoff_hz >= args.target_hz / 2:
        parser.error("cutoff-hz 必须为 0，或小于 target-hz 的一半")

    with h5py.File(source, "r") as src:
        for key in ("observation/qpos", "extra/timestamp"):
            if key not in src:
                parser.error(f"缺少必需字段 {key}")
        qpos_raw = src["observation/qpos"][:]
        timestamps = src["extra/timestamp"][:].astype(np.float64)
        if len(qpos_raw) < max(8, 3 * args.filter_order):
            parser.error("episode 太短，不适合此处理管线")
        if not np.isfinite(qpos_raw).all() or not np.isfinite(timestamps).all():
            parser.error("输入含 NaN/Inf，请先隔离或人工修复")
        if np.any(np.diff(timestamps) <= 0):
            parser.error("时间戳不是严格递增，拒绝猜测排序关系")

        # Robust replacement precedes interpolation so a spike cannot pollute
        # neighbouring resampled points.
        qpos_clean = qpos_raw.astype(np.float64, copy=True)
        replacements = 0
        if args.hampel_radius > 0:
            fixed, replacements = hampel(qpos_clean[:, JOINT_COLS], args.hampel_radius, args.hampel_sigma)
            qpos_clean[:, JOINT_COLS] = fixed

        step = 1.0 / args.target_hz
        new_t = timestamps[0] + np.arange(int(np.floor((timestamps[-1] - timestamps[0]) / step)) + 1) * step
        nearest = nearest_indices(timestamps, new_t)
        qpos = interp_time(qpos_clean, timestamps, new_t).astype(np.float64)

        if args.cutoff_hz > 0:
            sos = butter(args.filter_order, args.cutoff_hz, btype="lowpass",
                         fs=args.target_hz, output="sos")
            try:
                qpos[:, JOINT_COLS] = sosfiltfilt(sos, qpos[:, JOINT_COLS], axis=0)
            except ValueError as exc:
                parser.error(f"序列太短，无法进行零相位滤波: {exc}")

        output.parent.mkdir(parents=True, exist_ok=True)
        with h5py.File(output, "w") as dst:
            copy_resampled(src, dst, "", timestamps, new_t, nearest)
            for key, value in src.attrs.items():
                dst.attrs[key] = value
            dst.attrs["frame_count"] = len(new_t)
            dst.attrs["ctrl_hz"] = args.target_hz

    with h5py.File(output, "r+") as dst:
        rebuild_state_fields(dst, qpos)
        dst["extra/timestamp"][...] = new_t
        record = {
            "method": "hampel_uniform_resample_zero_phase_butterworth",
            "source": str(source), "source_frames": len(timestamps),
            "output_frames": len(new_t), "target_hz": args.target_hz,
            "hampel_radius": args.hampel_radius, "hampel_sigma": args.hampel_sigma,
            "hampel_replacements": replacements, "cutoff_hz": args.cutoff_hz,
            "filter_order": args.filter_order,
            "images": "nearest control timestamp; source has no camera timestamp",
            "grippers": "linear resampling only; no outlier removal or smoothing",
        }
        dst.attrs["research_postprocess_utc"] = datetime.now(timezone.utc).isoformat()
        dst.attrs["research_postprocess_parameters"] = json.dumps(record, ensure_ascii=False)

    report_path = output.with_suffix(output.suffix + ".postprocess.json")
    report_path.write_text(json.dumps(record, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"完成: {source} -> {output}")
    print(f"帧数: {len(timestamps)} -> {len(new_t)}，Hampel 替换点数: {replacements}")
    print(f"处理记录: {report_path}")
    print("原始文件未修改；请运行 check_data_quality.py 检查输出。")


if __name__ == "__main__":
    main()
