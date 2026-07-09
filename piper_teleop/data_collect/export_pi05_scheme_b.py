#!/usr/bin/env python3
"""
Export U-Arm collection episodes to the PI05 pre-LeRobot HDF5 layout.

Scheme B semantics:
  observations/qpos[t] = real follower state at frame t
  action[t]            = real follower state at frame t + 1

The source episode is not modified. The exported layout matches the
RoboTwin PI05 converter expectation:
  episode_N/episode_N.hdf5
  episode_N/instructions.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import h5py
import numpy as np


CAMERA_MAP = {
    "head_camera": "cam_high",
    "left_camera": "cam_left_wrist",
    "right_camera": "cam_right_wrist",
}


def _read_qpos(root: h5py.File) -> np.ndarray:
    if "observation/qpos" in root:
        return root["observation/qpos"][:].astype(np.float32)
    if "extra/qpos" in root:
        return root["extra/qpos"][:].astype(np.float32)
    raise KeyError("Missing real qpos. Expected observation/qpos or extra/qpos.")


def _decode_jpeg_item(item) -> np.ndarray:
    if isinstance(item, np.void):
        raw = bytes(item)
    elif isinstance(item, bytes):
        raw = item
    else:
        raw = np.asarray(item, dtype=np.uint8).tobytes()

    img = cv2.imdecode(np.frombuffer(raw, dtype=np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise ValueError("Failed to decode JPEG frame.")
    return img


def _encode_jpeg_frames(frames: list[np.ndarray]) -> tuple[list[bytes], int]:
    encoded: list[bytes] = []
    max_len = 0
    for frame in frames:
        ok, buf = cv2.imencode(".jpg", frame)
        if not ok:
            raise RuntimeError("Failed to encode JPEG frame.")
        data = buf.tobytes()
        encoded.append(data)
        max_len = max(max_len, len(data))
    return [data.ljust(max_len, b"\0") for data in encoded], max_len


def _load_camera(root: h5py.File, camera_name: str, frame_count: int, image_size: tuple[int, int]) -> list[np.ndarray]:
    key = f"observation/{camera_name}/rgb"
    if key not in root:
        raise KeyError(f"Missing camera dataset: {key}")

    frames = []
    raw_frames = root[key]
    for i in range(frame_count):
        frame = _decode_jpeg_item(raw_frames[i])
        if image_size is not None:
            frame = cv2.resize(frame, image_size)
        frames.append(frame)
    return frames


def _load_instructions(source_root: Path, episode_index: int) -> list[str]:
    instr_path = source_root / "instructions" / f"episode{episode_index}.json"
    if not instr_path.exists():
        return ["DEBUG"]

    with instr_path.open("r", encoding="utf-8") as f:
        payload = json.load(f)

    if isinstance(payload, dict):
        if isinstance(payload.get("seen"), list):
            return payload["seen"]
        if isinstance(payload.get("instructions"), list):
            return payload["instructions"]
        values = [v for v in payload.values() if isinstance(v, list)]
        if values:
            return values[0]

    return ["DEBUG"]


def export_episode(
    source_hdf5: Path,
    source_root: Path,
    output_root: Path,
    episode_index: int,
    image_size: tuple[int, int],
) -> None:
    out_dir = output_root / f"episode_{episode_index}"
    out_dir.mkdir(parents=True, exist_ok=True)

    with h5py.File(source_hdf5, "r") as src:
        qpos = _read_qpos(src)
        if qpos.shape[0] < 2:
            raise ValueError(f"{source_hdf5} has fewer than 2 frames.")

        states = qpos[:-1]
        actions = qpos[1:]
        frame_count = states.shape[0]

        images = {
            dst_name: _load_camera(src, src_name, frame_count, image_size)
            for src_name, dst_name in CAMERA_MAP.items()
        }

    out_hdf5 = out_dir / f"episode_{episode_index}.hdf5"
    with h5py.File(out_hdf5, "w") as dst:
        dst.create_dataset("action", data=actions.astype(np.float32))
        obs = dst.create_group("observations")
        obs.create_dataset("qpos", data=states.astype(np.float32))
        img_group = obs.create_group("images")

        for camera_name, frames in images.items():
            encoded, max_len = _encode_jpeg_frames(frames)
            img_group.create_dataset(camera_name, data=encoded, dtype=f"S{max_len}")

    instructions = _load_instructions(source_root, episode_index)
    with (out_dir / "instructions.json").open("w", encoding="utf-8") as f:
        json.dump({"instructions": instructions}, f, indent=2, ensure_ascii=False)

    print(f"exported {source_hdf5.name} -> {out_hdf5} ({frame_count} frames)")


def _episode_index(path: Path) -> int:
    stem = path.stem
    if not stem.startswith("episode"):
        raise ValueError(f"Unexpected episode filename: {path.name}")
    return int(stem[len("episode") :])


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source-dir", default=".", help="Directory containing data/ and optional instructions/.")
    parser.add_argument("--output-dir", default="./pi05_scheme_b", help="Output directory.")
    parser.add_argument("--start", type=int, default=None, help="First episode index to export.")
    parser.add_argument("--end", type=int, default=None, help="Last episode index to export, inclusive.")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    args = parser.parse_args()

    source_root = Path(args.source_dir).resolve()
    data_dir = source_root / "data"
    output_root = Path(args.output_dir).resolve()
    output_root.mkdir(parents=True, exist_ok=True)

    episode_files = sorted(data_dir.glob("episode*.hdf5"), key=_episode_index)
    for source_hdf5 in episode_files:
        idx = _episode_index(source_hdf5)
        if args.start is not None and idx < args.start:
            continue
        if args.end is not None and idx > args.end:
            continue
        export_episode(source_hdf5, source_root, output_root, idx, (args.width, args.height))


if __name__ == "__main__":
    main()
