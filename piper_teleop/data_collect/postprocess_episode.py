#!/usr/bin/env python3
"""非破坏式裁剪 episode 首尾静止段，并按左右臂分别修正夹爪零点。"""
from __future__ import annotations
import argparse, json
from datetime import datetime, timezone
from pathlib import Path
import h5py, numpy as np

GRIP={"left":(("observation/qpos",6),("joint_action/vector",6),("joint_action/left_gripper",None),("endpose/left_gripper",None),("extra/left_gripper_state",None),("extra/qpos",6)),
      "right":(("observation/qpos",13),("joint_action/vector",13),("joint_action/right_gripper",None),("endpose/right_gripper",None),("extra/right_gripper_state",None),("extra/qpos",13))}

def bounds(q, epsilon, padding):
    if len(q)<2:return 0,len(q)
    moving=np.flatnonzero(np.any(np.abs(np.diff(q[:,np.r_[0:6,7:13]],axis=0))>epsilon,axis=1))
    if not len(moving):return 0,len(q)
    return max(0,int(moving[0])-padding),min(len(q),int(moving[-1])+2+padding)

def copy_group(src,dst,T,start,stop):
    for key,obj in src.items():
        if isinstance(obj,h5py.Group):
            child=dst.create_group(key); copy_group(obj,child,T,start,stop)
        else:
            data=obj[start:stop] if obj.ndim and len(obj)==T else obj[()]
            kw={}
            if obj.compression is not None:kw.update(compression=obj.compression,compression_opts=obj.compression_opts)
            made=dst.create_dataset(key,data=data,dtype=obj.dtype,**kw)
            for name,value in obj.attrs.items():made.attrs[name]=value
        for name,value in obj.attrs.items():dst[key].attrs[name]=value

def apply_grip(root,side,offset,low,high):
    for key,col in GRIP[side]:
        if key not in root:continue
        ds=root[key]
        if col is None:ds[:]=np.clip(ds[:].astype(float)+offset,low,high)
        else:ds[:,col]=np.clip(ds[:,col].astype(float)+offset,low,high)

def main():
    p=argparse.ArgumentParser(description="非破坏式后处理；始终写入新文件")
    p.add_argument("source");p.add_argument("output");p.add_argument("--trim-stationary",action="store_true")
    p.add_argument("--stationary-epsilon",type=float,default=1e-3);p.add_argument("--padding",type=int,default=25)
    p.add_argument("--left-gripper-offset",type=float,default=0.0);p.add_argument("--right-gripper-offset",type=float,default=0.0)
    p.add_argument("--gripper-min",type=float,default=0.0);p.add_argument("--gripper-max",type=float,default=None);args=p.parse_args()
    src_path,out_path=Path(args.source).resolve(),Path(args.output).resolve()
    if src_path==out_path:p.error("输出不得覆盖源文件")
    if out_path.exists():p.error(f"输出已存在，拒绝覆盖: {out_path}")
    out_path.parent.mkdir(parents=True,exist_ok=True)
    with h5py.File(src_path,"r") as src:
        if "observation/qpos" not in src:p.error("源文件缺少 observation/qpos")
        q=src["observation/qpos"][:];T=len(q);start,stop=(bounds(q,args.stationary_epsilon,args.padding) if args.trim_stationary else (0,T))
        with h5py.File(out_path,"w") as dst:
            for k,v in src.attrs.items():dst.attrs[k]=v
            copy_group(src,dst,T,start,stop);dst.attrs["frame_count"]=stop-start
            params={"trim_stationary":args.trim_stationary,"source_frames":T,"slice":[start,stop],"stationary_epsilon":args.stationary_epsilon,"padding":args.padding,
                    "left_gripper_offset_m":args.left_gripper_offset,"right_gripper_offset_m":args.right_gripper_offset,"gripper_clip_m":[args.gripper_min,args.gripper_max]}
            dst.attrs["postprocess_source"]=str(src_path);dst.attrs["postprocess_utc"]=datetime.now(timezone.utc).isoformat();dst.attrs["postprocess_parameters"]=json.dumps(params,ensure_ascii=False)
    with h5py.File(out_path,"r+") as dst:
        apply_grip(dst,"left",args.left_gripper_offset,args.gripper_min,args.gripper_max);apply_grip(dst,"right",args.right_gripper_offset,args.gripper_min,args.gripper_max)
    print(f"完成: {src_path} -> {out_path}\n帧范围: [{start}, {stop})，{T} -> {stop-start} 帧\n原始文件未修改，处理参数已写入 HDF5 属性。")
if __name__=="__main__":main()
