#!/usr/bin/env python3
"""Unified post-processing workflow for teleop-collected HDF5 episodes.

This script stitches together the existing Piper post-processing helpers into a
single non-destructive pipeline:
  1. Calibra-style read-only quality checks before and after processing.
  2. Optional stationary trimming and gripper zero-point adjustment.
  3. Optional Hampel spike removal, uniform resampling, low-pass filtering,
     and Scheme-B action reconstruction.
  4. Optional export to the PI05 pre-LeRobot layout.

The raw source file is never modified.
"""

from __future__ import annotations

import argparse
import json
import shutil
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import h5py
import numpy as np

try:
    from .check_data_quality import check as quality_check
    from .export_pi05_scheme_b import export_episode
    from .postprocess_episode import apply_grip, bounds, copy_group
    from .research_postprocess import (
        JOINT_COLS,
        copy_resampled,
        hampel,
        interp_time,
        nearest_indices,
        rebuild_state_fields,
    )
except ImportError:  # pragma: no cover - fallback for direct execution.
    from check_data_quality import check as quality_check
    from export_pi05_scheme_b import export_episode
    from postprocess_episode import apply_grip, bounds, copy_group
    from research_postprocess import (  # type: ignore
        JOINT_COLS,
        copy_resampled,
        hampel,
        interp_time,
        nearest_indices,
        rebuild_state_fields,
    )


def _episode_index(path: Path) -> int:
    stem = path.stem
    if not stem.startswith("episode"):
        raise ValueError(f"Unexpected episode filename: {path.name}")
    return int(stem[len("episode") :])


def _source_root(source: Path, explicit: str | None) -> Path:
    if explicit:
        return Path(explicit).resolve()
    if source.is_file() and source.parent.name == "data":
        return source.parent.parent.resolve()
    return source.parent.resolve()


def _quality_args(args: argparse.Namespace) -> SimpleNamespace:
    return SimpleNamespace(
        zero_run=args.zero_run,
        duplicate_run=args.duplicate_run,
        max_joint_step=args.max_joint_step,
        stationary_epsilon=args.stationary_epsilon,
    )


def _ensure_not_overwriting(source: Path, output: Path) -> None:
    if source.resolve() == output.resolve():
        raise ValueError("output must not overwrite the source file")
    if output.exists():
        raise FileExistsError(f"output already exists: {output}")


def _trim_and_offset_episode(source: Path, output: Path, args: argparse.Namespace) -> dict[str, Any]:
    with h5py.File(source, "r") as src:
        if "observation/qpos" not in src:
            raise KeyError(f"Missing observation/qpos in {source}")

        qpos = src["observation/qpos"][:]
        total_frames = len(qpos)
        start, stop = (
            bounds(qpos, args.stationary_epsilon, args.padding)
            if args.trim_stationary
            else (0, total_frames)
        )

        _ensure_not_overwriting(source, output)
        output.parent.mkdir(parents=True, exist_ok=True)

        with h5py.File(output, "w") as dst:
            for key, value in src.attrs.items():
                dst.attrs[key] = value
            copy_group(src, dst, total_frames, start, stop)
            dst.attrs["frame_count"] = stop - start
            params = {
                "stage": "trim_and_offset",
                "trim_stationary": args.trim_stationary,
                "source_frames": total_frames,
                "slice": [start, stop],
                "stationary_epsilon": args.stationary_epsilon,
                "padding": args.padding,
                "left_gripper_offset_m": args.left_gripper_offset,
                "right_gripper_offset_m": args.right_gripper_offset,
                "gripper_clip_m": [args.gripper_min, args.gripper_max],
            }
            dst.attrs["postprocess_source"] = str(source)
            dst.attrs["postprocess_utc"] = datetime.now(timezone.utc).isoformat()
            dst.attrs["postprocess_parameters"] = json.dumps(params, ensure_ascii=False)

    with h5py.File(output, "r+") as dst:
        apply_grip(dst, "left", args.left_gripper_offset, args.gripper_min, args.gripper_max)
        apply_grip(dst, "right", args.right_gripper_offset, args.gripper_min, args.gripper_max)

    return {
        "stage": "trim_and_offset",
        "source": str(source),
        "output": str(output),
        "start": int(start),
        "stop": int(stop),
        "frame_count_before": int(total_frames),
        "frame_count_after": int(stop - start),
    }


def _research_process_episode(source: Path, output: Path, args: argparse.Namespace) -> dict[str, Any]:
    _ensure_not_overwriting(source, output)
    output.parent.mkdir(parents=True, exist_ok=True)

    with h5py.File(source, "r") as src:
        for key in ("observation/qpos", "extra/timestamp"):
            if key not in src:
                raise KeyError(f"Missing required field {key} in {source}")

        qpos_raw = src["observation/qpos"][:]
        timestamps = src["extra/timestamp"][:].astype(np.float64)
        if len(qpos_raw) < max(8, 3 * args.filter_order):
            raise ValueError("episode is too short for this processing pipeline")
        if not np.isfinite(qpos_raw).all() or not np.isfinite(timestamps).all():
            raise ValueError("input contains NaN/Inf; please clean it first")
        if np.any(np.diff(timestamps) <= 0):
            raise ValueError("timestamps must be strictly increasing")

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
            from scipy.signal import butter, sosfiltfilt

            sos = butter(args.filter_order, args.cutoff_hz, btype="lowpass", fs=args.target_hz, output="sos")
            try:
                qpos[:, JOINT_COLS] = sosfiltfilt(sos, qpos[:, JOINT_COLS], axis=0)
            except ValueError as exc:
                raise ValueError(f"sequence too short for zero-phase filtering: {exc}") from exc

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
                "stage": "research_process",
                "method": "hampel_uniform_resample_zero_phase_butterworth",
                "source": str(source),
                "source_frames": int(len(timestamps)),
                "output_frames": int(len(new_t)),
                "target_hz": args.target_hz,
                "hampel_radius": args.hampel_radius,
                "hampel_sigma": args.hampel_sigma,
                "hampel_replacements": int(replacements),
                "cutoff_hz": args.cutoff_hz,
                "filter_order": args.filter_order,
                "images": "nearest control timestamp; source has no camera timestamp",
                "grippers": "linear resampling only; no outlier removal or smoothing",
            }
            dst.attrs["research_postprocess_utc"] = datetime.now(timezone.utc).isoformat()
            dst.attrs["research_postprocess_parameters"] = json.dumps(record, ensure_ascii=False)

    return {
        "stage": "research_process",
        "source": str(source),
        "output": str(output),
        "source_frames": int(len(timestamps)),
        "output_frames": int(len(new_t)),
        "hampel_replacements": int(replacements),
        "target_hz": args.target_hz,
    }


def _collect_sources(path: Path) -> list[Path]:
    if path.is_file():
        return [path]
    return sorted(path.glob("episode*.hdf5"), key=_episode_index)


def _render_markdown(report: dict[str, Any]) -> str:
    lines = [
        "# Piper 双臂遥操作数据后处理报告",
        "",
        f"- 生成时间: {report['generated_utc']}",
        f"- 输入路径: {report['source_path']}",
        f"- 输出目录: {report['output_root']}",
        f"- 源数据根目录: {report['source_root']}",
        "",
        "## 汇总",
        "",
        f"- 总 episode 数: {report['summary']['episodes']}",
        f"- 前置检查: PASS {report['summary']['pre_pass']} / WARNING {report['summary']['pre_warning']} / FAIL {report['summary']['pre_fail']}",
        f"- 后置检查: PASS {report['summary']['post_pass']} / WARNING {report['summary']['post_warning']} / FAIL {report['summary']['post_fail']}",
        f"- PI05 导出: {report['summary']['exported_pi05']}",
        "",
        "## 工作流",
        "",
        "- 这条流水线借鉴了 Calibra 的非破坏式处理思路：始终输出新文件，保留原始 episode，不直接覆盖源数据。",
        "- 先做只读质量检查，再做裁剪、夹爪偏移、鲁棒去尖峰、统一采样、低通滤波和 Scheme-B action 重建。",
        "- 如果开启 PI05 导出，会继续写出 LeRobot 期望的目录布局。",
        "",
        "## 逐条结果",
        "",
    ]

    for item in report["episodes"]:
        lines.extend(
            [
                f"### {item['episode']}",
                f"- 源文件: {item['source']}",
                f"- 输出文件: {item['output']}",
                f"- 步骤: {', '.join(item['steps']) if item['steps'] else '仅检查/复制'}",
                f"- 前置检查: {item['pre_status']}（{len(item['pre_issues'])} 个问题）",
                f"- 后置检查: {item['post_status']}（{len(item['post_issues'])} 个问题）",
                f"- 帧数变化: {item.get('frame_count_before', 'N/A')} -> {item.get('frame_count_after', 'N/A')}",
            ]
        )
        if item.get("pi05_output"):
            lines.append(f"- PI05 输出: {item['pi05_output']}")
        if item["post_issues"]:
            lines.append("- 后置问题:")
            for issue in item["post_issues"][:8]:
                lines.append(f"  - {issue['level']}: {issue['message']}")
        lines.append("")

    lines.extend(
        [
            "## 使用建议",
            "",
            "- 如果主要问题是开头/结尾静止段，优先开 `--trim-stationary`。",
            "- 如果是单帧尖峰和控制抖动，优先开 `--hampel-radius` 和 `--cutoff-hz`。",
            "- 导出到 PI05 之前，建议先看后置质量检查结果，确认 Scheme-B 一致性和相机帧数对齐。",
        ]
    )

    return "\n".join(lines) + "\n"


def _run_one(source: Path, output_root: Path, args: argparse.Namespace, source_root: Path) -> dict[str, Any]:
    output_path = output_root / source.name
    report_entry: dict[str, Any] = {
        "episode": source.stem,
        "source": str(source),
        "output": str(output_path),
        "steps": [],
        "pre_issues": [],
        "post_issues": [],
        "pi05_output": None,
    }

    pre = quality_check(source, _quality_args(args))
    report_entry["pre_status"] = pre["status"]
    report_entry["pre_issues"] = pre["issues"]
    report_entry["frame_count_before"] = pre.get("metrics", {}).get("frame_count")

    current = source
    stage_dir = output_root / "_staging"
    trim_enabled = args.trim_stationary or args.left_gripper_offset != 0 or args.right_gripper_offset != 0
    research_enabled = args.hampel_radius > 0 or args.cutoff_hz > 0

    if trim_enabled:
        if research_enabled or args.export_pi05:
            current = stage_dir / f"{source.stem}.trimmed{source.suffix}"
        else:
            current = output_path
        trim_result = _trim_and_offset_episode(source, current, args)
        report_entry["steps"].append(trim_result["stage"])
        report_entry["trim"] = trim_result

    if research_enabled:
        next_output = output_path
        if current == output_path:
            current = stage_dir / f"{source.stem}.research{source.suffix}"
        research_result = _research_process_episode(current, next_output, args)
        report_entry["steps"].append(research_result["stage"])
        report_entry["research"] = research_result
        current = next_output

    if not trim_enabled and not research_enabled:
        _ensure_not_overwriting(source, output_path)
        output_path.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, output_path)

    post = quality_check(current, _quality_args(args))
    report_entry["post_status"] = post["status"]
    report_entry["post_issues"] = post["issues"]
    report_entry["frame_count_after"] = post.get("metrics", {}).get("frame_count")

    if args.export_pi05:
        export_episode(current, source_root, args.pi05_output_root, _episode_index(source), (args.width, args.height))
        report_entry["pi05_output"] = str(args.pi05_output_root / f"episode_{_episode_index(source)}")
        report_entry["steps"].append("export_pi05")

    return report_entry


def main() -> None:
    parser = argparse.ArgumentParser(description="Piper 遥操作数据统一后处理工作流")
    parser.add_argument("path", help="单个 episode.hdf5 或包含 episode*.hdf5 的目录")
    parser.add_argument("--output-dir", default="./processed_data", help="处理后 HDF5 的输出目录")
    parser.add_argument("--report-dir", default=None, help="报告输出目录，默认使用 output-dir/reports")
    parser.add_argument("--source-root", default=None, help="数据集根目录，用于 PI05 导出时定位 instructions/")
    parser.add_argument("--trim-stationary", action="store_true", help="裁剪首尾静止段")
    parser.add_argument("--stationary-epsilon", type=float, default=1e-3)
    parser.add_argument("--padding", type=int, default=25)
    parser.add_argument("--left-gripper-offset", type=float, default=0.0)
    parser.add_argument("--right-gripper-offset", type=float, default=0.0)
    parser.add_argument("--gripper-min", type=float, default=0.0)
    parser.add_argument("--gripper-max", type=float, default=None)
    parser.add_argument("--target-hz", type=float, default=50.0)
    parser.add_argument("--hampel-radius", type=int, default=3)
    parser.add_argument("--hampel-sigma", type=float, default=3.5)
    parser.add_argument("--cutoff-hz", type=float, default=5.0)
    parser.add_argument("--filter-order", type=int, default=4)
    parser.add_argument("--max-joint-step", type=float, default=0.20)
    parser.add_argument("--zero-run", type=int, default=5)
    parser.add_argument("--duplicate-run", type=int, default=15)
    parser.add_argument("--export-pi05", action="store_true", help="导出为 PI05 pre-LeRobot 目录结构")
    parser.add_argument("--pi05-output-root", default="./pi05_scheme_b", help="PI05 导出根目录")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    args = parser.parse_args()

    source_path = Path(args.path).resolve()
    sources = _collect_sources(source_path)
    if not sources:
        parser.error(f"没有找到 HDF5 episode: {source_path}")

    output_root = Path(args.output_dir).resolve()
    output_root.mkdir(parents=True, exist_ok=True)

    report_dir = Path(args.report_dir).resolve() if args.report_dir else output_root / "reports"
    report_dir.mkdir(parents=True, exist_ok=True)

    source_root = _source_root(source_path, args.source_root)
    args.pi05_output_root = Path(args.pi05_output_root).resolve()
    if args.export_pi05:
        args.pi05_output_root.mkdir(parents=True, exist_ok=True)

    episode_reports = []
    for source in sources:
        episode_reports.append(_run_one(source, output_root, args, source_root))

    summary = {
        "episodes": len(episode_reports),
        "pre_pass": sum(item["pre_status"] == "PASS" for item in episode_reports),
        "pre_warning": sum(item["pre_status"] == "WARNING" for item in episode_reports),
        "pre_fail": sum(item["pre_status"] == "FAIL" for item in episode_reports),
        "post_pass": sum(item["post_status"] == "PASS" for item in episode_reports),
        "post_warning": sum(item["post_status"] == "WARNING" for item in episode_reports),
        "post_fail": sum(item["post_status"] == "FAIL" for item in episode_reports),
        "exported_pi05": sum(item["pi05_output"] is not None for item in episode_reports),
    }

    report = {
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "source_path": str(source_path),
        "source_root": str(source_root),
        "output_root": str(output_root),
        "report_dir": str(report_dir),
        "summary": summary,
        "episodes": episode_reports,
    }

    report_json = report_dir / "postprocess_report.json"
    report_json.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")

    report_md = report_dir / "postprocess_report.md"
    report_md.write_text(_render_markdown(report), encoding="utf-8")

    print(f"完成: {len(episode_reports)} 个 episode")
    print(f"报告: {report_json}")
    print(f"Markdown: {report_md}")
    print(f"前置检查 PASS/WARNING/FAIL: {summary['pre_pass']}/{summary['pre_warning']}/{summary['pre_fail']}")
    print(f"后置检查 PASS/WARNING/FAIL: {summary['post_pass']}/{summary['post_warning']}/{summary['post_fail']}")


if __name__ == "__main__":
    main()