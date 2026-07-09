#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gen_16_31.py
根据 0-15 已有的 Type 0 组合，生成 16~31 补全缺失的 2 种组合。
  0-15 已有:
    A 左笔近+螺丝刀远 右数据线近+胶带远   ×8
    B 左胶带近+数据线远 右螺丝刀近+笔远   ×8
  16~31 补充:
    C 左笔近+数据线远 右螺丝刀近+胶带远   ×8
    D 左胶带近+螺丝刀远 右数据线近+笔远   ×8

最终 0~31: Type 0 四种 combo 各 ×8，完全均衡。
输出到 data/instructions/
"""

import json, os

S = ["笔", "胶带"]
T = ["数据线", "螺丝刀"]
LB = "左侧白盒"
RB = "右侧收纳盒"

PICK   = ["拿起", "抓起", "拾取", "捏起", "夹取"]
CROSS  = ["横跨中线放", "越过中线放入", "跨过中线放到", "穿过中线放入", "跨越中线放进"]
RETR   = ["撤回", "收回", "退回原位", "退回", "归位"]
DIRECT = ["直接放入", "径直放入", "直接放进", "就近放入", "顺手放入"]
SIMUL  = ["同时", "与此同时", "同步", "同一时间", "一齐"]
XFER   = ["从中转区取", "从中转区拿起", "从中转区取出", "到中转区拿", "从中转台取"]

# Type 0 缺失的 2 种（与 0-15 互补）
# C: ns=笔, fs=胶带, nt=螺丝刀, ft=数据线
# D: ns=胶带, fs=笔, nt=数据线, ft=螺丝刀
COMBO_C = (S[0], S[1], T[1], T[0])  # 笔, 胶带, 螺丝刀, 数据线
COMBO_D = (S[1], S[0], T[0], T[1])  # 胶带, 笔, 数据线, 螺丝刀


def gen_episodes():
    out_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           "data", "instructions")
    os.makedirs(out_dir, exist_ok=True)

    episodes = []

    # ── 16~23: combo C ×8 ──
    ns_C, fs_C, nt_C, ft_C = COMBO_C
    ns_D, fs_D, nt_D, ft_D = COMBO_D
    for i in range(8):
        v = i % 5
        ep = 16 + i
        seen = (
            f"【场景】左侧：{ns_C}(近)、{ft_C}(远)；右侧：{nt_C}(近)、{fs_C}(远)。\n"
            f"1. 左臂{PICK[v]}{ns_C}，{CROSS[v]}右侧中转区，{RETR[v]}。\n"
            f"2. 右臂{PICK[v]}{nt_C}，{CROSS[v]}左侧中转区，{RETR[v]}。\n"
            f"3. 左臂取{ft_C}放入{LB}；{SIMUL[v]}右臂取{fs_C}放入{RB}。\n"
            f"4. 左臂{XFER[v]}{nt_C}放入{LB}；{SIMUL[v]}右臂{XFER[v]}{ns_C}放入{RB}。"
        )
        # unseen: combo D
        unseen = (
            f"【场景】左侧：{ns_D}(近)、{ft_D}(远)；右侧：{nt_D}(近)、{fs_D}(远)。\n"
            f"1. 左臂{PICK[v]}{ns_D}，{CROSS[v]}右侧中转区，{RETR[v]}。\n"
            f"2. 右臂{PICK[v]}{nt_D}，{CROSS[v]}左侧中转区，{RETR[v]}。\n"
            f"3. 左臂取{ft_D}放入{LB}；{SIMUL[v]}右臂取{fs_D}放入{RB}。\n"
            f"4. 左臂{XFER[v]}{nt_D}放入{LB}；{SIMUL[v]}右臂{XFER[v]}{ns_D}放入{RB}。"
        )
        episodes.append((ep, {"seen": [seen], "unseen": [unseen]}))

    # ── 24~31: combo D ×8 ──
    for i in range(8):
        v = i % 5
        ep = 24 + i
        seen = (
            f"【场景】左侧：{ns_D}(近)、{ft_D}(远)；右侧：{nt_D}(近)、{fs_D}(远)。\n"
            f"1. 左臂{PICK[v]}{ns_D}，{CROSS[v]}右侧中转区，{RETR[v]}。\n"
            f"2. 右臂{PICK[v]}{nt_D}，{CROSS[v]}左侧中转区，{RETR[v]}。\n"
            f"3. 左臂取{ft_D}放入{LB}；{SIMUL[v]}右臂取{fs_D}放入{RB}。\n"
            f"4. 左臂{XFER[v]}{nt_D}放入{LB}；{SIMUL[v]}右臂{XFER[v]}{ns_D}放入{RB}。"
        )
        # unseen: combo C
        unseen = (
            f"【场景】左侧：{ns_C}(近)、{ft_C}(远)；右侧：{nt_C}(近)、{fs_C}(远)。\n"
            f"1. 左臂{PICK[v]}{ns_C}，{CROSS[v]}右侧中转区，{RETR[v]}。\n"
            f"2. 右臂{PICK[v]}{nt_C}，{CROSS[v]}左侧中转区，{RETR[v]}。\n"
            f"3. 左臂取{ft_C}放入{LB}；{SIMUL[v]}右臂取{fs_C}放入{RB}。\n"
            f"4. 左臂{XFER[v]}{nt_C}放入{LB}；{SIMUL[v]}右臂{XFER[v]}{ns_C}放入{RB}。"
        )
        episodes.append((ep, {"seen": [seen], "unseen": [unseen]}))

    # ── 写入 ──
    print(f"📂 输出: {out_dir}")
    for ep, data in episodes:
        fn = os.path.join(out_dir, f"episode{ep}.json")
        with open(fn, "w", encoding="utf-8") as f:
            json.dump(data, f, indent=2, ensure_ascii=False)
        scene = data["seen"][0].split("\n")[0]
        tag = "C" if ep < 24 else "D"
        print(f"  ✔ ep{ep} [{tag}] {scene}")

    print(f"\n✅ 完成! 16~31 共 {len(episodes)} 条 (combo C×8 + D×8)")


if __name__ == "__main__":
    gen_episodes()
