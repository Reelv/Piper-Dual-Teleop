#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
instructions_create.py
双臂分拣任务指令生成器（修复版）

规则：
  左白盒 ← 工具；右收纳盒 ← 文具
  左侧桌面：1文具+1工具；右侧桌面：1工具+1文具
  → 文具需跨侧中转至右方，工具可直放左盒
  → 工具需跨侧中转至左方，文具可直放右盒

修复说明：
  原版中 ns/fs 和 nt/ft 绑定同一个 i%2，导致文具与工具的近/远排列
  永远同步，只出现2种组合而非完整4种。
  修复方式：显式枚举4种近/远组合，用 i%4 轮转，保证全覆盖。

4 种场景类型 × 4 种近远组合 × NUM 条 = 4×4×NUM 个 episode
"""

NUM =  8 # ← 每类每种组合的条数，4×4×NUM 个 episode

import json, os

S = ["笔", "胶带"]
T = ["数据线", "螺丝刀"]
LB = "左侧白盒"
RB = "右侧收纳盒"

# 动作描述变体（5 组，循环使用使指令略有区别）
PICK   = ["拿起", "抓起", "拾取", "捏起", "夹取"]
CROSS  = ["横跨中线放", "越过中线放入", "跨过中线放到", "穿过中线放入", "跨越中线放进"]
RETR   = ["撤回", "收回", "退回原位", "退回", "归位"]
DIRECT = ["直接放入", "径直放入", "直接放进", "就近放入", "顺手放入"]
SIMUL  = ["同时", "与此同时", "同步", "同一时间", "一齐"]
XFER   = ["从中转区取", "从中转区拿起", "从中转区取出", "到中转区拿", "从中转台取"]
TOOL   = ["工具", "物件", "物品"]

# ── 4种文具近/远 × 工具近/远 的完整组合 ──────────────────────────────
# 每条: (文具近, 文具远, 工具近, 工具远)
# 左侧桌面格式: 文具(近) + 工具(远) 或 工具(近) + 文具(远)
# 此处 COMBOS_ST 用于"左文具近"场景（左近=文具，左远=工具；右近=工具，右远=文具）
# ns=左近文具, fs=左远文具（用于right_far）, nt=右近工具, ft=左远工具
COMBOS_ST = [
    # (左近文具, 右远文具, 右近工具, 左远工具)
    (S[0], S[1], T[0], T[1]),
    (S[0], S[1], T[1], T[0]),
    (S[1], S[0], T[0], T[1]),
    (S[1], S[0], T[1], T[0]),
]

# 用于"左工具近"场景（左近=工具，左远=文具；右近=文具，右远=工具）
COMBOS_TS = [
    # (左近工具, 右远工具, 右近文具, 左远文具)
    (T[0], T[1], S[0], S[1]),
    (T[0], T[1], S[1], S[0]),
    (T[1], T[0], S[0], S[1]),
    (T[1], T[0], S[1], S[0]),
]

# 用于"左文具近+右文具近"场景
# (左近文具sL, 左远工具tL, 右近文具sR, 右远工具tR)
COMBOS_SS = [
    (S[0], T[0], S[1], T[1]),
    (S[0], T[1], S[1], T[0]),
    (S[1], T[0], S[0], T[1]),
    (S[1], T[1], S[0], T[0]),
]

# 用于"左工具近+右工具近"场景
# (左近工具tL, 左远文具sL, 右近工具tR, 右远文具sR)
COMBOS_TT = [
    (T[0], S[0], T[1], S[1]),
    (T[0], S[1], T[1], S[0]),
    (T[1], S[0], T[0], S[1]),
    (T[1], S[1], T[0], S[0]),
]


# ═══ Type 0: 左文具近 + 右工具近（冲突串行型）═══
# 左近=文具→右中转, 左远=工具→直放左盒
# 右近=工具→左中转, 右远=文具→直放右盒
T0 = []
for i in range(NUM * 4):
    v = i % 5
    ns, fs, nt, ft = COMBOS_ST[i % 4]
    # 场景: 左侧 ns(近文具) ft(远工具)；右侧 nt(近工具) fs(远文具)
    seen = (
        f"【场景】左侧：{ns}(近)、{ft}(远)；右侧：{nt}(近)、{fs}(远)。\n"
        f"1. 左臂{PICK[v]}{ns}，{CROSS[v]}右侧中转区，{RETR[v]}。\n"
        f"2. 右臂{PICK[v]}{nt}，{CROSS[v]}左侧中转区，{RETR[v]}。\n"
        f"3. 左臂取{ft}放入{LB}；{SIMUL[v]}右臂取{fs}放入{RB}。\n"
        f"4. 左臂{XFER[v]}{nt}放入{LB}；{SIMUL[v]}右臂{XFER[v]}{ns}放入{RB}。"
    )
    # unseen: 交换文具和工具的近远位置
    ns2, fs2, nt2, ft2 = COMBOS_ST[(i + 2) % 4]
    unseen = (
        f"【场景】左侧：{ns2}(近)、{ft2}(远)；右侧：{nt2}(近)、{fs2}(远)。\n"
        f"1. 左臂{PICK[v]}{ns2}，{CROSS[v]}右侧中转区，{RETR[v]}。\n"
        f"2. 右臂{PICK[v]}{nt2}，{CROSS[v]}左侧中转区，{RETR[v]}。\n"
        f"3. 左臂取{ft2}放入{LB}；{SIMUL[v]}右臂取{fs2}放入{RB}。\n"
        f"4. 左臂{XFER[v]}{nt2}放入{LB}；{SIMUL[v]}右臂{XFER[v]}{ns2}放入{RB}。"
    )
    T0.append({"seen": [seen], "unseen": [unseen]})


# ═══ Type 1: 左文具近 + 右文具近（左边先中转）═══
# 左近=文具→右中转, 左远=工具→直放左盒
# 右近=文具→直放右盒, 右远=工具→左中转
T1 = []
for i in range(NUM * 4):
    v = i % 5
    sL, tL, sR, tR = COMBOS_SS[i % 4]
    seen = (
        f"【场景】左侧：{sL}(近)、{tL}(远)；右侧：{sR}(近)、{tR}(远)。\n"
        f"1. 左臂{PICK[v]}{sL}，{CROSS[v]}右侧中转区，{RETR[v]}；"
        f"{SIMUL[v]}右臂{PICK[v]}{sR}，{DIRECT[v]}{RB}。\n"
        f"2. 左臂取{tL}放入{LB}；{SIMUL[v]}右臂{XFER[v]}{sL}放入{RB}。\n"
        f"3. 右臂{PICK[v]}{tR}，{CROSS[v]}左侧中转区，{RETR[v]}。\n"
        f"4. 左臂{XFER[v]}{tR}放入{LB}。"
    )
    sL2, tL2, sR2, tR2 = COMBOS_SS[(i + 2) % 4]
    unseen = (
        f"【场景】左侧：{sL2}(近)、{tL2}(远)；右侧：{sR2}(近)、{tR2}(远)。\n"
        f"1. 左臂{PICK[v]}{sL2}，{CROSS[v]}右侧中转区，{RETR[v]}；"
        f"{SIMUL[v]}右臂{PICK[v]}{sR2}，{DIRECT[v]}{RB}。\n"
        f"2. 左臂取{tL2}放入{LB}；{SIMUL[v]}右臂{XFER[v]}{sL2}放入{RB}。\n"
        f"3. 右臂{PICK[v]}{tR2}，{CROSS[v]}左侧中转区，{RETR[v]}。\n"
        f"4. 左臂{XFER[v]}{tR2}放入{LB}。"
    )
    T1.append({"seen": [seen], "unseen": [unseen]})


# ═══ Type 2: 左工具近 + 右工具近（右边先中转）═══
# 左近=工具→直放左盒, 左远=文具→右中转
# 右近=工具→左中转, 右远=文具→直放右盒
T2 = []
for i in range(NUM * 4):
    v = i % 5
    tL, sL, tR, sR = COMBOS_TT[i % 4]
    seen = (
        f"【场景】左侧：{tL}(近)、{sL}(远)；右侧：{tR}(近)、{sR}(远)。\n"
        f"1. 右臂{PICK[v]}{tR}，{CROSS[v]}左侧中转区，{RETR[v]}；"
        f"{SIMUL[v]}左臂{PICK[v]}{tL}，{DIRECT[v]}{LB}。\n"
        f"2. 右臂取{sR}放入{RB}；{SIMUL[v]}左臂{XFER[v]}{tR}放入{LB}。\n"
        f"3. 左臂{PICK[v]}{sL}，{CROSS[v]}右侧中转区，{RETR[v]}。\n"
        f"4. 右臂{XFER[v]}{sL}放入{RB}。"
    )
    tL2, sL2, tR2, sR2 = COMBOS_TT[(i + 2) % 4]
    unseen = (
        f"【场景】左侧：{tL2}(近)、{sL2}(远)；右侧：{tR2}(近)、{sR2}(远)。\n"
        f"1. 右臂{PICK[v]}{tR2}，{CROSS[v]}左侧中转区，{RETR[v]}；"
        f"{SIMUL[v]}左臂{PICK[v]}{tL2}，{DIRECT[v]}{LB}。\n"
        f"2. 右臂取{sR2}放入{RB}；{SIMUL[v]}左臂{XFER[v]}{tR2}放入{LB}。\n"
        f"3. 左臂{PICK[v]}{sL2}，{CROSS[v]}右侧中转区，{RETR[v]}。\n"
        f"4. 右臂{XFER[v]}{sL2}放入{RB}。"
    )
    T2.append({"seen": [seen], "unseen": [unseen]})


# ═══ Type 3: 左工具近 + 右文具近（双方直达型）═══
# 左近=工具→直放左盒, 左远=文具→右中转
# 右近=文具→直放右盒, 右远=工具→左中转
T3 = []
for i in range(NUM * 4):
    v = i % 5
    tL, tR, sR, sL = COMBOS_TS[i % 4]
    # 场景: 左侧 tL(近工具) sL(远文具)；右侧 sR(近文具) tR(远工具)
    seen = (
        f"【场景】左侧：{tL}(近)、{sL}(远)；右侧：{sR}(近)、{tR}(远)。\n"
        f"1. 左臂{PICK[v]}{tL}放入{LB}；{SIMUL[v]}右臂{PICK[v]}{sR}放入{RB}。\n"
        f"2. 左臂{PICK[v]}{sL}，{CROSS[v]}右侧中转区，{RETR[v]}。\n"
        f"3. 右臂{XFER[v]}{sL}放入{RB}。\n"
        f"4. 右臂{PICK[v]}{tR}，{CROSS[v]}左侧中转区，{RETR[v]}。\n"
        f"5. 左臂{XFER[v]}{tR}放入{LB}。"
    )
    tL2, tR2, sR2, sL2 = COMBOS_TS[(i + 2) % 4]
    unseen = (
        f"【场景】左侧：{tL2}(近)、{sL2}(远)；右侧：{sR2}(近)、{tR2}(远)。\n"
        f"1. 左臂{PICK[v]}{tL2}放入{LB}；{SIMUL[v]}右臂{PICK[v]}{sR2}放入{RB}。\n"
        f"2. 左臂{PICK[v]}{sL2}，{CROSS[v]}右侧中转区，{RETR[v]}。\n"
        f"3. 右臂{XFER[v]}{sL2}放入{RB}。\n"
        f"4. 右臂{PICK[v]}{tR2}，{CROSS[v]}左侧中转区，{RETR[v]}。\n"
        f"5. 左臂{XFER[v]}{tR2}放入{LB}。"
    )
    T3.append({"seen": [seen], "unseen": [unseen]})


# ═══ 输出 ═══
ALL = [T0, T1, T2, T3]
NAMES = [
    "左文具近+右工具近（冲突串行）",
    "左文具近+右文具近（左先中转）",
    "左工具近+右工具近（右先中转）",
    "左工具近+右文具近（双方直达）",
]

def main():
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "instructions")
    os.makedirs(out, exist_ok=True)
    ep = 0
    for ti, ins_list in enumerate(ALL):
        print(f"\n{'='*50}\n  Type {ti}: {NAMES[ti]}\n{'='*50}")
        # 验证：打印本类型出现的所有场景组合
        combos_seen = set()
        for ins in ins_list:
            first_line = ins["seen"][0].split("\n")[0]
            combos_seen.add(first_line)
        print(f"  出现的场景组合数：{len(combos_seen)}")
        for c in sorted(combos_seen):
            print(f"    {c}")
        for ins in ins_list:
            fn = os.path.join(out, f"episode{ep}.json")
            with open(fn, "w", encoding="utf-8") as f:
                json.dump(ins, f, indent=2, ensure_ascii=False)
            ep += 1
        print(f"  ✔ 共 {len(ins_list)} 个 episode")
    print(f"\n 完成！共 {ep} 个文件 → {os.path.abspath(out)}")

if __name__ == "__main__":
    main()