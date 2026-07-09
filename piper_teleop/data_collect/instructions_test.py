import json
import os
import random
from typing import List, Dict

# 定义碗的描述词汇
bowls = {
    "bottom_bowls": [
        "ceramic bowl with earthy brown trim",
        "dark inside bowl light blue outside",
        "rounded bowl with light blue color",
        "blue bowl with slightly rounded base",
        "bowl with brown outer rim",
        "bowl with shiny texture",
        "curved bowl light blue shade",
        "glazed bowl with curved sides"
    ],
    "top_bowls": [
        "white bowl with smooth texture",
        "bowl with deep black hollow",
        "bowl for holding items",
        "simple serving bowl",
        "round white bowl",
        "ceramic bowl with glossy surface",
        "smooth bowl with curved edges",
        "medium bowl for food or items",
        "round ceramic bowl with black inner"
    ],
}

def generate_left_arm_instruction(bottom_bowl: str, top_bowl: str) -> str:
    """生成使用左臂堆叠碗的指令"""
    
    # 使用左臂的专用模板
    templates = [
        # 基础左臂操作
        f"Using the left arm, pick up the {top_bowl} and stack it on the {bottom_bowl}.",
        f"Using the left arm, lift the {top_bowl} and place it onto the {bottom_bowl}.",
        f"Using the left arm, grab the {top_bowl} and stack it carefully on the {bottom_bowl}.",
        
        # 左臂拿碗堆叠
        f"With the left arm, take the {top_bowl} and stack it on top of the {bottom_bowl}.",
        f"With the left arm, hold the {top_bowl} and place it onto the {bottom_bowl}.",
        f"With the left arm, grasp the {top_bowl} and put it on the {bottom_bowl}.",
        
        # 更详细的左臂操作
        f"Using your left arm, pick up the {top_bowl} from the surface, then stack it on the {bottom_bowl}.",
        f"With your left arm, carefully lift the {top_bowl} and position it above the {bottom_bowl}, then stack them.",
        f"Use the left arm to grab the {top_bowl} and stack it neatly on top of the {bottom_bowl}.",
        
        # 左臂对齐堆叠
        f"Using the left arm, align the {top_bowl} over the {bottom_bowl} and stack it on top.",
        f"With the left arm, lift the {top_bowl}, align it with the {bottom_bowl}, and place it down.",
        
        # 强调左臂操作
        f"Stack the {top_bowl} on the {bottom_bowl} using only the left arm.",
        f"Using the left arm exclusively, pick up the {top_bowl} and stack it onto the {bottom_bowl}.",
        
        # 左臂两步操作
        f"Using the left arm, first pick up the {top_bowl}, then stack it on the {bottom_bowl}.",
        f"With the left arm, take the {top_bowl} and carefully stack it above the {bottom_bowl}.",
        
        # 左臂稳定堆叠
        f"Using the left arm, stabilize the {bottom_bowl} and stack the {top_bowl} on top.",
        f"With the left arm, hold the {bottom_bowl} steady and place the {top_bowl} onto it.",
    ]
    
    return random.choice(templates)

def generate_episode(num_instructions: int = 50) -> Dict[str, List[str]]:
    """生成一个episode，包含seen和unseen指令（全部使用左臂）"""
    
    seen_instructions = []
    unseen_instructions = []
    
    # 生成seen指令（使用配对组合）
    seen_pairs = []
    for _ in range(num_instructions):
        bottom = random.choice(bowls["bottom_bowls"])
        top = random.choice(bowls["top_bowls"])
        seen_pairs.append((bottom, top))
    
    # 生成seen指令，每个pair可能生成多个变体
    for bottom, top in seen_pairs:
        # 每个配对生成1-2个指令变体
        num_variants = random.randint(1, 2)
        for _ in range(num_variants):
            instruction = generate_left_arm_instruction(bottom, top)
            seen_instructions.append(instruction)
    
    # 生成unseen指令（使用新的配对组合）
    unseen_bottom_bowls = [
        "small smooth brown-rimmed bowl",
        "light blue bowl with darkened rim",
        "smooth bowl with glossy finish",
        "wide ceramic bowl with flat base",
        "deep blue serving bowl"
    ]
    
    unseen_top_bowls = [
        "black and white round bowl",
        "medium-sized white serving bowl",
        "palm-sized glossy bowl",
        "small porcelain bowl",
        "delicate glass-like bowl"
    ]
    
    # 生成unseen指令
    for _ in range(num_instructions):
        bottom = random.choice(unseen_bottom_bowls)
        top = random.choice(unseen_top_bowls)
        instruction = generate_left_arm_instruction(bottom, top)
        unseen_instructions.append(instruction)
    
    # 随机打乱顺序
    random.shuffle(seen_instructions)
    random.shuffle(unseen_instructions)
    
    return {
        "seen": seen_instructions[:num_instructions],
        "unseen": unseen_instructions[:num_instructions]
    }

def batch_generate_episodes(
    output_dir: str = "./left_arm_data",
    num_episodes: int = 100,
    instructions_per_episode: int = 50,
    start_index: int = 0
):
    """批量生成episode JSON文件（全部使用左臂堆叠指令）"""
    
    # 创建输出目录
    os.makedirs(output_dir, exist_ok=True)
    
    print(f"开始生成 {num_episodes} 个episode...")
    print(f"输出目录: {output_dir}")
    print(f"每个episode包含 {instructions_per_episode} 条seen指令和 {instructions_per_episode} 条unseen指令")
    print(f"指令类型: 使用左臂将一个碗堆叠到另一个碗上面")
    print("-" * 60)
    
    generated_stats = []
    
    for i in range(num_episodes):
        episode_num = start_index + i
        episode_data = generate_episode(instructions_per_episode)
        
        # 构建文件名
        filename = f"episode{episode_num}.json"
        filepath = os.path.join(output_dir, filename)
        
        # 写入JSON文件
        with open(filepath, 'w', encoding='utf-8') as f:
            json.dump(episode_data, f, indent=2, ensure_ascii=False)
        
        # 统计信息
        stats = {
            "episode": episode_num,
            "seen_count": len(episode_data["seen"]),
            "unseen_count": len(episode_data["unseen"])
        }
        generated_stats.append(stats)
        
        # 打印进度
        if (i + 1) % 10 == 0:
            print(f"✓ 已生成 {i + 1}/{num_episodes} 个文件...")
        
        # 打印第一个episode的内容示例
        if i == 0:
            print(f"\n📝 示例 episode{episode_num}.json 内容:")
            print("=" * 60)
            print("seen指令示例 (前3条):")
            for j, inst in enumerate(episode_data["seen"][:3]):
                print(f"  {j+1}. {inst}")
            print("\nunseen指令示例 (前3条):")
            for j, inst in enumerate(episode_data["unseen"][:3]):
                print(f"  {j+1}. {inst}")
            print("=" * 60 + "\n")
    
    print("-" * 60)
    print(f"✅ 完成！共生成 {num_episodes} 个JSON文件")
    print(f"📁 文件保存在: {os.path.abspath(output_dir)}")
    
    # 保存生成统计
    stats_file = os.path.join(output_dir, "generation_stats.json")
    with open(stats_file, 'w', encoding='utf-8') as f:
        json.dump({
            "total_episodes": num_episodes,
            "instructions_per_episode": instructions_per_episode,
            "total_seen_instructions": num_episodes * instructions_per_episode,
            "total_unseen_instructions": num_episodes * instructions_per_episode,
            "episodes": generated_stats,
            "instruction_type": "left_arm_bowl_stacking"
        }, f, indent=2, ensure_ascii=False)
    
    print(f"📊 统计文件: {stats_file}")

def generate_specific_episodes(
    output_dir: str = "./left_arm_data",
    episode_indices: List[int] = [1, 2, 3, 4, 5],
    instructions_per_episode: int = 50
):
    """生成指定编号的episode文件（全部使用左臂堆叠指令）"""
    
    os.makedirs(output_dir, exist_ok=True)
    
    print(f"生成指定编号的episode文件...")
    print(f"指令类型: 使用左臂堆叠碗")
    print("-" * 40)
    
    for idx in episode_indices:
        episode_data = generate_episode(instructions_per_episode)
        filename = f"episode{idx}.json"
        filepath = os.path.join(output_dir, filename)
        
        with open(filepath, 'w', encoding='utf-8') as f:
            json.dump(episode_data, f, indent=2, ensure_ascii=False)
        
        print(f"✅ 已生成: {filename} (包含 {len(episode_data['seen'])} 条seen指令和 {len(episode_data['unseen'])} 条unseen指令)")
    
    print(f"\n📁 所有文件保存在: {os.path.abspath(output_dir)}")

def demo_instructions(num_examples: int = 10):
    """演示生成的左臂堆叠指令示例"""
    
    print("\n" + "=" * 60)
    print("左臂堆叠指令示例")
    print("=" * 60)
    
    bottom_bowls = bowls["bottom_bowls"]
    top_bowls = bowls["top_bowls"]
    
    for i in range(num_examples):
        bottom = random.choice(bottom_bowls)
        top = random.choice(top_bowls)
        instruction = generate_left_arm_instruction(bottom, top)
        print(f"{i+1}. {instruction}")
    
    print("=" * 60 + "\n")

if __name__ == "__main__":
    # 先演示一些示例指令
    demo_instructions(10)
    
    # 配置参数 - 在这里修改你的设置
    OUTPUT_DIR = "./instructions"  # 输出目录
    NUM_EPISODES = 15 # 生成episode的数量
    INSTRUCTIONS_PER_EPISODE = 2 # 每个episode中seen和unseen各50条指令
    START_INDEX = 0  # 起始编号（如从0开始或从1开始）
    
    # 方式1：批量生成连续编号的episode（推荐）
    batch_generate_episodes(
        output_dir=OUTPUT_DIR,
        num_episodes=NUM_EPISODES,
        instructions_per_episode=INSTRUCTIONS_PER_EPISODE,
        start_index=START_INDEX
    )
    
    # 方式2：生成指定编号的episode（如需要，取消注释）
    # generate_specific_episodes(
    #     output_dir="./left_arm_instructions",
    #     episode_indices=[1, 5, 10, 15, 20],
    #     instructions_per_episode=50
    # )
    
    # 方式3：生成单个episode用于测试（如需要，取消注释）
    # test_episode = generate_episode(5)
    # print("\n单个测试episode:")
    # print(json.dumps(test_episode, indent=2, ensure_ascii=False))