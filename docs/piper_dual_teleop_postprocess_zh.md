# Piper 双臂遥操作数据后处理说明

这份说明对应 `piper_teleop/data_collect/postprocess_workflow.py`。它把 Piper 工程里分散的后处理能力串成了一条可直接用于摇操采集后的工作流，并参考了 Calibra 的做法：

- 始终非破坏式处理，原始 HDF5 不会被覆盖。
- 每一步都保留可追溯参数，便于复现实验和回查问题。
- 先做只读质量检查，再做清洗与导出，避免把坏数据继续传到下游。

## 适用场景

适合在遥操作录制完成后，直接对 `episode*.hdf5` 做下面这些处理：

- 裁剪开头和结尾的静止段。
- 修正左右夹爪零点偏移。
- 对关节轨迹做鲁棒去尖峰、统一采样和低通滤波。
- 重建 Scheme-B 的 `action[t] = qpos[t+1]`。
- 导出为 PI05 / LeRobot 期待的目录结构。

## 推荐流程

1. 先录制数据，确认 `data/episode*.hdf5` 已落盘。
2. 运行统一后处理脚本，生成新目录中的处理后数据。
3. 查看生成的 `postprocess_report.json` 和 `postprocess_report.md`。
4. 如果要训练 PI05 风格数据，再导出一次 PI05 目录。

## 命令示例

### 1. 仅做裁剪和夹爪偏移

```bash
python piper_teleop/data_collect/postprocess_workflow.py ./data/episode0.hdf5 \
  --output-dir ./data_processed \
  --trim-stationary \
  --padding 25 \
  --left-gripper-offset -0.001 \
  --right-gripper-offset -0.001
```

### 2. 做完整研究型处理

```bash
python piper_teleop/data_collect/postprocess_workflow.py ./data/episode0.hdf5 \
  --output-dir ./data_research \
  --target-hz 50 \
  --hampel-radius 3 \
  --hampel-sigma 3.5 \
  --cutoff-hz 5 \
  --filter-order 4
```

### 3. 批量处理整个目录并导出 PI05

```bash
python piper_teleop/data_collect/postprocess_workflow.py ./data \
  --output-dir ./data_processed \
  --source-root . \
  --trim-stationary \
  --target-hz 50 \
  --hampel-radius 3 \
  --cutoff-hz 5 \
  --export-pi05 \
  --pi05-output-root ./pi05_scheme_b
```

如果数据目录下有 `instructions/episodeN.json`，导出时会自动带上说明文本。

## 参数说明

- `--trim-stationary`：根据 `observation/qpos` 自动裁剪首尾静止段。
- `--stationary-epsilon`：判定“运动”的阈值。
- `--padding`：在静止段边界前后保留的帧数。
- `--left-gripper-offset` / `--right-gripper-offset`：左右夹爪零点修正。
- `--target-hz`：统一重采样到的频率。
- `--hampel-radius` / `--hampel-sigma`：鲁棒尖峰替换参数。
- `--cutoff-hz` / `--filter-order`：零相位 Butterworth 低通参数。
- `--export-pi05`：把处理后的 episode 再导出成 PI05 目录。

## 生成文件

统一工作流会在输出目录下生成：

- 处理后的 `episode*.hdf5`
- `reports/postprocess_report.json`
- `reports/postprocess_report.md`

如果开启 `--export-pi05`，还会在 `--pi05-output-root` 下生成：

- `episode_N/episode_N.hdf5`
- `episode_N/instructions.json`

## 轨迹对比

下面这张图来自仓库里的 `episode0.hdf5`，使用 `--trim-stationary` 跑了一次统一后处理后生成。

![episode0 轨迹对比](episode0_trajectory_compare_v2.png)

这张图只对比轨迹，不强调 RGB 图像，因为这条流水线的重点是清洗关节轨迹、时间戳和动作对齐。橙色是原始轨迹，绿色是处理后轨迹，紫色是两者的绝对差值。第一版之所以看起来几乎只有绿色，是因为两条曲线叠在一起，后画的绿色把橙色盖住了；现在这版把原始、处理后和差值分开显示，更容易看出处理效果。可以看到，后处理后轨迹更规整，帧数也从 1799 增加到 1947。

如果只关心左右臂关节的局部变化，可以看下面这张放大图：

![episode0 左右臂关节放大对比](episode0_arm_zoom_compare.png)

这张图把左右臂关节单独放大，方便观察处理前后的关节曲线细节差异，也更适合检查是否存在抖动、尖峰或边界裁剪效果。

## 和现有脚本的关系

原有脚本仍然可以单独使用：

- `check_data_quality.py`：只读质量检查
- `postprocess_episode.py`：静态段裁剪和夹爪偏移
- `research_postprocess.py`：去尖峰、重采样、低通和 action 重建
- `export_pi05_scheme_b.py`：导出 PI05 目录结构

新的 `postprocess_workflow.py` 只是把它们串起来，适合摇操录制结束后的一键后处理。