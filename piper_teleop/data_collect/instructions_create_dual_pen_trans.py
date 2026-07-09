#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
instructions_create_dual_pen_trans.py
双臂传笔任务指令生成器（双笔版）

规则：
  两支笔：一支与笔筒同侧（pen_same），另一支在对侧（pen_other）
  同时开始：
    - 同侧臂：拿起 pen_same（近）
    - 对侧臂：拿起 pen_other，移至交接位置等待
  同侧臂放入 pen_same 至笔筒
  同侧臂移至交接位置取 pen_other，对侧臂完成交接后回归原位
  同侧臂将 pen_other 放入笔筒，回归原位

2 种场景类型（笔筒+一支笔在左 or 右）× NUM 条 = 2×NUM 个 episode
"""

NUM = 20   # 每种组合的条数

import json, os

PENS = ["马克笔", "马克笔", "马克笔", "马克笔"]
HOLDER = "笔筒"

# 动作描述变体（5 组，循环使用）
PICK      = ["拿起", "抓起", "拾取", "捏起", "夹取"]
MOVE_TO   = ["移至", "移向", "移到", "伸向", "挪至"]
READY     = ["保持交接姿势等待", "维持递接姿势等待", "保持传递位置等待", "悬停于交接位置等待", "静止于传递点等待"]
PLACE     = ["放入", "放进", "插进", "装入", "置入"]
RECEIVE   = ["接住", "接过来", "接过", "接到", "接取"]
PASS_VERB = ["递给", "传给", "交给", "转交给", "移交给"]
RETURN    = ["回归原位", "复位", "返回初始位置", "回到待机位", "恢复原位"]
SIMUL     = ["同时", "与此同时", "同步", "同一时间", "一齐"]
THEN      = ["随后", "接着", "之后", "继而", "然后"]


def _gen_episodes(holder_side, same_side, other_side, same_arm, other_arm):
    """
    holder_side : '左'|'右' — 笔筒所在侧（同时也是 pen_same 所在侧）
    same_side   : '左'|'右' — pen_same 所在侧（== holder_side）
    other_side  : '左'|'右' — pen_other 所在侧
    same_arm    : '左臂'|'右臂' — 操作 same_side 的臂（负责放两支笔）
    other_arm   : '左臂'|'右臂' — 操作 other_side 的臂（负责拿 pen_other 并传递）
    """
    episodes = []
    for i in range(NUM):
        v = i % 5
        pen_same  = PENS[i % len(PENS)]
        pen_other = PENS[(i + 1) % len(PENS)]

        # 近/远标注用于 pen_same（与笔筒同侧的笔）
        near_far = "近" if (i // len(PENS)) % 2 == 0 else "远"

        scene_header = (
            f"【场景】{same_side}侧：{HOLDER}、{pen_same}（{near_far}）；"
            f"{other_side}侧：{pen_other}。"
        )

        instruction = (
            f"{scene_header}\n"
            f"1. {same_arm}{PICK[v]}{same_side}侧的{pen_same}；"
            f"{SIMUL[v]}{other_arm}{PICK[v]}{other_side}侧的{pen_other}，"
            f"{MOVE_TO[v]}交接区域，{READY[v]}。\n"
            f"2. {same_arm}将{pen_same}{PLACE[v]}{same_side}侧的{HOLDER}。\n"
            f"3. {same_arm}{MOVE_TO[v]}交接区域，{RECEIVE[v]}{other_arm}{PASS_VERB[v]}的{pen_other}；"
            f"{SIMUL[v]}{other_arm}完成传递后{RETURN[v]}。\n"
            f"4. {same_arm}将{pen_other}{PLACE[v]}{same_side}侧的{HOLDER}，{THEN[v]}{RETURN[v]}。"
        )

        # unseen：交换两支笔 & 翻转近/远
        pen_same2  = PENS[(i + 2) % len(PENS)]
        pen_other2 = PENS[(i + 3) % len(PENS)]
        near_far2  = "远" if near_far == "近" else "近"

        scene_header2 = (
            f"【场景】{same_side}侧：{HOLDER}、{pen_same2}（{near_far2}）；"
            f"{other_side}侧：{pen_other2}。"
        )

        instruction2 = (
            f"{scene_header2}\n"
            f"1. {same_arm}{PICK[v]}{same_side}侧的{pen_same2}；"
            f"{SIMUL[v]}{other_arm}{PICK[v]}{other_side}侧的{pen_other2}，"
            f"{MOVE_TO[v]}交接区域，{READY[v]}。\n"
            f"2. {same_arm}将{pen_same2}{PLACE[v]}{same_side}侧的{HOLDER}。\n"
            f"3. {same_arm}{MOVE_TO[v]}交接区域，{RECEIVE[v]}{other_arm}{PASS_VERB[v]}的{pen_other2}；"
            f"{SIMUL[v]}{other_arm}完成传递后{RETURN[v]}。\n"
            f"4. {same_arm}将{pen_other2}{PLACE[v]}{same_side}侧的{HOLDER}，{THEN[v]}{RETURN[v]}。"
        )

        episodes.append({"seen": [instruction], "unseen": [instruction2]})
    return episodes


# ═══ Type 0: 笔筒+pen_same 在左，pen_other 在右 ═══
#     左臂负责放两支笔；右臂拿 pen_other 并传给左臂
T0 = _gen_episodes(
    holder_side="左", same_side="左", other_side="右",
    same_arm="左臂", other_arm="右臂"
)

# ═══ Type 1: 笔筒+pen_same 在右，pen_other 在左 ═══
#     右臂负责放两支笔；左臂拿 pen_other 并传给右臂
T1 = _gen_episodes(
    holder_side="右", same_side="右", other_side="左",
    same_arm="右臂", other_arm="左臂"
)


# ═══ 输出 ═══
ALL = [T0, T1]
NAMES = [
    "笔筒+pen_same 在左，pen_other 在右（左臂放笔，右臂传笔）",
    "笔筒+pen_same 在右，pen_other 在左（右臂放笔，左臂传笔）",
]


def main():
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "instructions")
    os.makedirs(out, exist_ok=True)
    ep = 0
    for ti, ins_list in enumerate(ALL):
        print(f"\n{'='*60}\n  Type {ti}: {NAMES[ti]}\n{'='*60}")
        combos_seen = set()
        for ins in ins_list:
            first_line = ins["seen"][0].split("\n")[0]
            combos_seen.add(first_line)
        print(f"  出现的场景组合数：{len(combos_seen)}")
        for c in sorted(combos_seen):
            print(f"    {c}")

        # 打印前两条示例
        for demo_idx, ins in enumerate(ins_list[:2]):
            print(f"\n  --- 示例 episode {ep + demo_idx} ---")
            print("  [seen]\n" + ins["seen"][0])
            print("  [unseen]\n" + ins["unseen"][0])

        for ins in ins_list:
            fn = os.path.join(out, f"episode{ep}.json")
            with open(fn, "w", encoding="utf-8") as f:
                json.dump(ins, f, indent=2, ensure_ascii=False)
            ep += 1
        print(f"\n  ✔ 共 {len(ins_list)} 个 episode")
    print(f"\n 完成！共 {ep} 个文件 → {os.path.abspath(out)}")


if __name__ == "__main__":
    main()