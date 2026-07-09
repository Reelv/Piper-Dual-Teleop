#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
instructions_create_dual_pen_trans.py
双臂传笔任务指令生成器

规则：
  笔筒在左/右，笔在右/左
  靠近笔的手臂拿起笔，在空中传递给另一臂
  靠近笔筒的手臂接过后放入笔筒
  只考虑传递情况（不直接放入）

2 种场景类型 × NUM 条 = 2×NUM 个 episode
"""

NUM = 20   # 每种类型的条数，2×NUM 个 episode

import json, os

PENS = ["钢笔", "圆珠笔", "铅笔", "马克笔"]
HOLDER = "笔筒"

# 动作描述变体（5 组，循环使用使指令略有区别）
PICK     = ["拿起", "抓起", "拾取", "捏起", "夹取"]
PASS_AIR = ["在空中递给", "在空中传递给", "举到空中交给", "抬起递给", "悬空交给"]
RECEIVE  = ["接住", "接过来", "接过", "接到", "接取"]
PLACE    = ["放入", "放进", "插进", "装入", "置入"]
SIMUL    = ["同时", "与此同时", "同步", "同一时间", "一齐"]


def _gen_episodes(holder_side, pen_side, pick_arm, place_arm):
    """
    holder_side: '左'|'右' — 笔筒在哪侧
    pen_side:    '左'|'右' — 笔在哪侧
    pick_arm:    '左臂'|'右臂'
    place_arm:   '左臂'|'右臂'
    """
    episodes = []
    for i in range(NUM):
        v = i % 5
        pen = PENS[i % len(PENS)]

        seen = (
            f"【场景】{holder_side}侧：{HOLDER}；{pen_side}侧：{pen}。\n"
            f"1. {pick_arm}{PICK[v]}{pen_side}侧的{pen}。\n"
            f"2. {pick_arm}{PASS_AIR[v]}{place_arm}；"
            f"{SIMUL[v]}{place_arm}{RECEIVE[v]}{pen}。\n"
            f"3. {place_arm}{PLACE[v]}{holder_side}侧的{HOLDER}。"
        )

        pen2 = PENS[(i + 1) % len(PENS)]
        unseen = (
            f"【场景】{holder_side}侧：{HOLDER}；{pen_side}侧：{pen2}。\n"
            f"1. {pick_arm}{PICK[v]}{pen_side}侧的{pen2}。\n"
            f"2. {pick_arm}{PASS_AIR[v]}{place_arm}；"
            f"{SIMUL[v]}{place_arm}{RECEIVE[v]}{pen2}。\n"
            f"3. {place_arm}{PLACE[v]}{holder_side}侧的{HOLDER}。"
        )

        episodes.append({"seen": [seen], "unseen": [unseen]})
    return episodes


# ═══ Type 0: 笔筒在左，笔在右（右臂拿笔 → 空中传 → 左臂放筒）═══
T0 = _gen_episodes(holder_side="左", pen_side="右", pick_arm="右臂", place_arm="左臂")

# ═══ Type 1: 笔筒在右，笔在左（左臂拿笔 → 空中传 → 右臂放筒）═══
T1 = _gen_episodes(holder_side="右", pen_side="左", pick_arm="左臂", place_arm="右臂")


# ═══ 输出 ═══
ALL = [T0, T1]
NAMES = [
    "笔筒在左+笔在右（右臂拿笔，空中传，左臂放筒）",
    "笔筒在右+笔在左（左臂拿笔，空中传，右臂放筒）",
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

