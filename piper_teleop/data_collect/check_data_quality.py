#!/usr/bin/env python3
"""只读检查单个 episode 或整个目录，并输出 JSON/CSV/分布图报告。"""
from __future__ import annotations

import argparse, csv, hashlib, json
from pathlib import Path
import cv2, h5py, numpy as np

REQUIRED = {"observation/qpos": (14,), "joint_action/vector": (14,), "extra/timestamp": ()}
CAMERAS = ("head_camera", "left_camera", "right_camera")

def issue(r, level, text): r["issues"].append({"level": level, "message": text})

def jpeg_bytes(x):
    if isinstance(x, (bytes, np.bytes_)): return bytes(x).rstrip(b"\0")
    if isinstance(x, np.void): return bytes(x)
    return np.asarray(x, dtype=np.uint8).tobytes()

def zero_run(a):
    mask = np.all(np.isclose(a.reshape(len(a), -1), 0), axis=1)
    longest = run = 0
    for value in mask:
        run = run + 1 if value else 0; longest = max(longest, run)
    return longest, int(mask.sum())

def check(path, args):
    r = {"path": str(path.resolve()), "episode": path.stem, "status": "PASS", "metrics": {}, "issues": []}
    try: root = h5py.File(path, "r")
    except Exception as e:
        issue(r, "FAIL", f"HDF5 无法打开: {e}"); r["status"] = "FAIL"; return r
    with root:
        lengths = {}
        for key, tail in REQUIRED.items():
            if key not in root: issue(r, "FAIL", f"缺少必需字段 {key}"); continue
            ds = root[key]
            if ds.ndim < 1 or tuple(ds.shape[1:]) != tail: issue(r, "FAIL", f"{key} 形状错误: {ds.shape}")
            else: lengths[key] = len(ds)
        if not lengths: r["status"] = "FAIL"; return r
        T = lengths.get("observation/qpos", next(iter(lengths.values())))
        r["metrics"]["frame_count"] = T
        if len(set(lengths.values())) > 1: issue(r, "FAIL", f"核心字段长度不一致: {lengths}")
        if "frame_count" in root.attrs and int(root.attrs["frame_count"]) != T:
            issue(r, "FAIL", f"frame_count 属性={root.attrs['frame_count']}，实际={T}")
        mismatched = []
        root.visititems(lambda n, o: mismatched.append(f"{n}={len(o)}") if isinstance(o, h5py.Dataset) and o.ndim and len(o) not in (0, T) else None)
        if mismatched: issue(r, "FAIL", "时间序列长度不一致: " + ", ".join(mismatched[:12]))

        if "observation/qpos" in root:
            q = root["observation/qpos"][:].astype(float)
            if not np.isfinite(q).all(): issue(r, "FAIL", "qpos 含 NaN/Inf")
            longest, total = zero_run(q); r["metrics"].update(all_zero_qpos_frames=total, longest_all_zero_qpos_run=longest)
            if longest >= args.zero_run: issue(r, "WARNING", f"qpos 连续全零 {longest} 帧，可能是缺失字段被补零")
            if len(q) > 1:
                step = np.abs(np.diff(q[:, np.r_[0:6, 7:13]], axis=0))
                jumps = int(np.any(step > args.max_joint_step, axis=1).sum())
                stationary = float(1 - np.any(step > args.stationary_epsilon, axis=1).mean())
                r["metrics"].update(max_joint_step_rad=float(step.max()), joint_jump_frames=jumps, stationary_ratio=stationary)
                if jumps: issue(r, "WARNING", f"{jumps} 帧关节跳变超过 {args.max_joint_step:g} rad")

        if "extra/timestamp" in root:
            ts = root["extra/timestamp"][:].astype(float)
            if not np.isfinite(ts).all() or np.any(ts <= 0): issue(r, "FAIL", "timestamp 含 NaN/Inf/非正值")
            if len(ts) > 1:
                dt = np.diff(ts); positive = dt[dt > 0]
                if np.any(dt <= 0): issue(r, "FAIL", f"timestamp 有 {int((dt <= 0).sum())} 次重复或倒退")
                if len(positive):
                    hz0 = float(root.attrs.get("ctrl_hz", 50)); hz = 1 / np.median(positive); gaps = int((dt > 2 / hz0).sum())
                    r["metrics"].update(duration_s=float(ts[-1]-ts[0]), actual_hz_median=float(hz),
                        dt_p95_ms=float(np.percentile(positive,95)*1000), dt_max_ms=float(positive.max()*1000), long_gap_count=gaps)
                    if abs(hz-hz0)/hz0 > .1: issue(r, "WARNING", f"实际频率 {hz:.1f} Hz 与配置 {hz0:g} Hz 偏差超过 10%")
                    if gaps: issue(r, "WARNING", f"发现 {gaps} 个超过两倍理论周期的长间隔")

        if all(k in root for k in ("observation/qpos", "joint_action/vector")):
            q, a = root["observation/qpos"][:], root["joint_action/vector"][:]; n = min(len(q),len(a))
            if n > 1:
                err = float(np.max(np.abs(a[:n-1]-q[1:n]))); r["metrics"]["scheme_b_max_error"] = err
                if not np.allclose(a[:n-1], q[1:n], atol=1e-6, rtol=1e-5): issue(r,"FAIL",f"Scheme B 不一致，最大误差 {err:.3g}")

        cams = {}
        for cam in CAMERAS:
            key=f"observation/{cam}/rgb"
            if key not in root: continue
            empty=bad=dup=longest=run=0; previous=None; shapes=set(); ds=root[key]
            for item in ds:
                raw=jpeg_bytes(item)
                if not raw: empty+=1; previous=None; continue
                digest=hashlib.blake2b(raw,digest_size=8).digest()
                if digest==previous: dup+=1; run+=1; longest=max(longest,run)
                else: run=0
                previous=digest; image=cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_COLOR)
                if image is None: bad+=1
                else: shapes.add(tuple(image.shape))
            cams[cam]={"frames":len(ds),"empty_frames":empty,"decode_failures":bad,"exact_duplicate_ratio":dup/max(len(ds)-1,1),"longest_exact_duplicate_run":longest,"image_shapes":[list(x) for x in sorted(shapes)]}
            if len(ds)!=T: issue(r,"FAIL",f"{cam} 帧数 {len(ds)} != {T}")
            if empty or bad: issue(r,"FAIL",f"{cam}: 空帧 {empty}，解码失败 {bad}")
            if len(shapes)>1: issue(r,"WARNING",f"{cam} 图像尺寸不统一")
            if longest>=args.duplicate_run: issue(r,"WARNING",f"{cam} 连续重复 {longest+1} 帧，可能冻结")
        r["metrics"]["cameras"]=cams
    levels={x["level"] for x in r["issues"]}; r["status"]="FAIL" if "FAIL" in levels else "WARNING" if "WARNING" in levels else "PASS"
    return r

def plots(paths, output):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    arrays=[]
    for p in paths:
        with h5py.File(p,"r") as f:
            if "observation/qpos" in f: arrays.append(f["observation/qpos"][:])
    if not arrays:return
    q=np.concatenate(arrays); fig,axes=plt.subplots(3,4,figsize=(16,10))
    for ax,col in zip(axes.flat,list(range(6))+list(range(7,13))):
        ax.hist(q[:,col],bins=60,color="#3572A5"); ax.set_title(("L" if col<6 else "R")+f" joint {col+1 if col<6 else col-6}"); ax.grid(alpha=.2)
    fig.tight_layout(); fig.savefig(output/"joint_distribution.png",dpi=140); plt.close(fig)

def main():
    p=argparse.ArgumentParser(description="检查 Piper HDF5 数据质量（只读）")
    p.add_argument("path",nargs="?",default="./data"); p.add_argument("--output",default="./quality_report"); p.add_argument("--plot",action="store_true")
    p.add_argument("--max-joint-step",type=float,default=.20); p.add_argument("--stationary-epsilon",type=float,default=1e-3)
    p.add_argument("--zero-run",type=int,default=5); p.add_argument("--duplicate-run",type=int,default=15); args=p.parse_args()
    src=Path(args.path); paths=[src] if src.is_file() else sorted(src.glob("episode*.hdf5"))
    if not paths:p.error(f"没有找到 HDF5 episode: {src}")
    out=Path(args.output); out.mkdir(parents=True,exist_ok=True); reports=[check(x,args) for x in paths]
    summary={s:sum(r["status"]==s for r in reports) for s in ("PASS","WARNING","FAIL")}
    (out/"quality_report.json").write_text(json.dumps({"summary":summary,"episodes":reports},ensure_ascii=False,indent=2),encoding="utf-8")
    fields=["episode","status","frame_count","duration_s","actual_hz_median","dt_max_ms","long_gap_count","joint_jump_frames","stationary_ratio","issue_count"]
    with (out/"quality_summary.csv").open("w",newline="",encoding="utf-8-sig") as f:
        w=csv.DictWriter(f,fieldnames=fields); w.writeheader()
        for r in reports:
            row={"episode":r["episode"],"status":r["status"],"issue_count":len(r["issues"])}; row.update({k:r["metrics"].get(k,"") for k in fields if k not in row}); w.writerow(row)
    if args.plot:plots(paths,out)
    for r in reports:
        print(f"[{r['status']:^7}] {r['episode']}: {len(r['issues'])} 个问题")
        for x in r["issues"]:print(f"          {x['level']}: {x['message']}")
    print(f"\n汇总: {summary}\n报告: {out.resolve()}")
if __name__=="__main__":main()
