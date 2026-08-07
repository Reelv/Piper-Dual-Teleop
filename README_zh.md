# Piper 双臂遥操作

[English](README.md) | [中文](README_zh.md)

基于两个 U-Arm Config 1 主臂，实现对两个 AgileX Piper 从臂的双臂遥操作及单轮数据采集。

本仓库集成了 Piper CAN SDK、U-Arm 串口遥操作逻辑、双臂工具以及一个简单的 HDF5 录制器，方便新用户：

1. 启动两个 Piper CAN 接口。
2. 运行实时双臂遥操作。
3. 录制一轮遥操作演示数据，保存为 `episodeN.hdf5`。

## 相机预览

![头部相机预览](./piper_teleop/data_collect/video/head_camera_preview.gif)

## 硬件

前置条件：使用本仓库前，需要先根据上游硬件项目完成两套 U-Arm Config 1 主臂的搭建。在上游 `LeRobot-Anything-U-Arm` README 中，Agile PiPER 被列为 Config 1 兼容从臂。

已测试的硬件布局：

| 角色 | 硬件 | 脚本中的默认名称 |
| --- | --- | --- |
| 右侧主臂 | U-Arm Config 1，7 路舵机 | `/dev/ttyUSB0` |
| 左侧主臂 | U-Arm Config 1，7 路舵机 | `/dev/ttyUSB1` |
| 右侧从臂 | AgileX Piper | `can_right` |
| 左侧从臂 | AgileX Piper | `can_left` |

U-Arm Config 1 是上游项目中与 Agile PiPER 兼容的 U-Arm 机械构型：

- [LeRobot-Anything-U-Arm](https://github.com/MINT-SJTU/LeRobot-Anything-U-Arm)
- [众灵舵机 Config1 STL](https://github.com/MINT-SJTU/LeRobot-Anything-U-Arm/tree/main/mechanical/Zhonglin_servo/Config1_STL)
- [飞特舵机 Config1 STL](https://github.com/MINT-SJTU/LeRobot-Anything-U-Arm/tree/main/mechanical/Feetech_servo/Config1_STL)

当前遥操作映射读取 7 路 U-Arm 舵机通道：

- 舵机 `0` 至 `5`：对应 Piper 关节 `1` 至 `6`
- 舵机 `6`：对应 Piper 夹爪

启动时，每个 U-Arm 的当前姿态将作为其零位姿态。请在开始遥操作前将两个 U-Arm 置于舒适的中立姿态。

### 舵机参考范围

U-Arm 舵机约有 `270 deg` 机械行程。遥操作前，建议先将 U-Arm 摆到中立姿态，并检查每个舵机剩余的正向/负向行程：

```bash
cd Uarm_teleop
python servo_range.py
```

本项目包含一组来自两套已装配 U-Arm Config 1 主臂的参考测量：

![U-Arm Config 1 舵机参考范围](Uarm_teleop/servo_range.png)

参考值：

| 舵机 | 主臂 A 初始角度 | 主臂 A 正向剩余 | 主臂 A 负向剩余 | 主臂 B 初始角度 | 主臂 B 正向剩余 | 主臂 B 负向剩余 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 0 | 127.2 deg | 142.8 deg | 127.2 deg | 121.2 deg | 148.8 deg | 121.2 deg |
| 1 | 62.9 deg | 207.1 deg | 62.9 deg | 56.2 deg | 213.8 deg | 56.2 deg |
| 2 | 114.6 deg | 155.4 deg | 114.6 deg | 147.7 deg | 122.3 deg | 147.7 deg |
| 3 | 121.9 deg | 148.1 deg | 121.9 deg | 135.1 deg | 134.9 deg | 135.1 deg |
| 4 | 126.4 deg | 143.6 deg | 126.4 deg | 132.7 deg | 137.3 deg | 132.7 deg |
| 5 | 157.1 deg | 112.9 deg | 157.1 deg | 162.5 deg | 107.5 deg | 162.5 deg |
| 6 | 152.5 deg | 117.5 deg | 152.5 deg | 195.9 deg | 74.1 deg | 195.9 deg |

这些值不是强制标定常量，而是推荐的安全起始姿态参考。不同打印件、舵机安装角度、舵盘齿位和接线方式都可能导致数值不同。如果某个舵机在中立姿态下已经接近一侧行程末端，请先重新安装舵盘或调整中立姿态，再运行真实 Piper 从臂。

## 重要：替换本地硬件 ID

在自己的机器上运行前，请检查并更新以下机器相关的值：

| 内容 | 位置 |
| --- | --- |
| U-Arm 串口号，如 `/dev/ttyUSB0` 和 `/dev/ttyUSB1` | `piper_teleop/piper_teleop_dual.py` 和 `piper_teleop/data_collect/teleop_with_recording.py` 中的 `ARM_CONFIGS` |
| Piper CAN 名称，默认 `can_right` 和 `can_left` | 遥操作/录制脚本中的 `ARM_CONFIGS` 以及 `tools/*.py` 中的 `CAN_LEFT` / `CAN_RIGHT` |
| CAN 适配器的 USB bus-info 值 | `piper_sdk/piper_sdk/can_muti_activate.sh` 中的 `USB_PORTS` |
| RealSense 相机序列号（如使用） | 运行 `python tools/test_3acm.py` 获取，再填入 `piper_teleop/data_collect/teleop_with_recording.py` 中的 `CAMERA_CONFIGS` |

如果 fork 本项目，请勿公开私人相机序列号、本地 USB bus-info 值或机器相关的路径。

## 仓库结构

```text
Piper-Dual-Teleop/
├── piper_teleop/
│   ├── piper_teleop_dual.py              # 双臂遥操作
│   ├── piper_teleop_dual_safe.py         # 更保守的遥操作变体
│   ├── piper_teleop.py                   # 单臂遥操作
│   └── data_collect/
│       ├── teleop_with_recording.py      # 遥操作 + HDF5 录制
│       ├── teleop_with_instructions.py   # 带任务指令的录制
│       └── real_data_recorder.py         # HDF5 写入器
├── tools/
│   ├── enable_dual.py
│   ├── disable_dual.py
│   ├── reset_dual.py
│   ├── read_states_dual.py
│   └── test_3acm.py                     # 检测并预览最多 3 个 RealSense 相机
├── examples/
│   └── piper_ctrl_moveP_once_dual.py
├── Uarm_teleop/
│   ├── servo_range.py                     # 检查 U-Arm 中立姿态剩余行程
│   └── servo_range.png                    # 参考范围截图
├── piper_sdk/                            # 绑定的 Piper SDK
├── simulation/                           # 可选的 ManiSkill 检查
└── requirements.txt
```

Python 脚本会自动将仓库本地的 `piper_sdk/` 目录添加到 `sys.path`，因此即使你在 `piper_sdk/piper_sdk/demo/V2` 这种深层目录直接运行脚本，`import piper_sdk` 也会解析到仓库内绑定的 SDK。

## 安装

创建或激活 Python 环境：

```bash
conda create -n piper_teleop python=3.10 -y
conda activate piper_teleop
```

安装依赖：

```bash
cd Piper-Dual-Teleop
pip install -r requirements.txt
```

仅遥操作所需的核心包为 `numpy`、`pyserial` 和 `python-can`。数据录制还需要 `h5py`、`opencv-python`，以及可选的 `pyrealsense2`。仿真脚本需要额外依赖，请单独安装：`pip install -r requirements_sim.txt`。

### 内置 Piper SDK

本仓库有意使用自带的 `piper_sdk/` 快照，因为本项目里的双臂工具和额外 demo 脚本都是围绕这份 SDK 调整的。不需要额外安装官方 SDK。

位于深层目录的脚本，例如 `piper_sdk/piper_sdk/demo/V2` 下的 demo，会在导入前自动把仓库内 SDK 根目录加入 `sys.path`：

```python
from piper_sdk import *
```

因此新增的 demo 程序可以直接在自己的目录下运行，也能成功 import `piper_sdk`。

## 配置 CAN

插入两个 CAN 适配器，然后检查检测到的 CAN 接口：

```bash
ip -br link show type can
```

默认遥操作和录制脚本使用稳定接口名 `can_right` 和 `can_left`。CAN 激活辅助脚本会优先尝试 Linux 默认接口名 `can0` 和 `can1`；如果不存在，会自动使用系统当前检测到的 CAN 接口，例如 `can_left` 和 `can_right`：

```bash
cd piper_sdk/piper_sdk
bash can_muti_activate.sh
cd ../..
```

如果你需要按物理 USB 口固定左右臂，可以用 `sudo ethtool -i can_right` 和 `sudo ethtool -i can_left` 查看 bus-info，然后填写 `piper_sdk/piper_sdk/can_muti_activate.sh` 中的 `USB_PORTS`。保持 `USB_PORTS` 为空时，脚本会使用已有 CAN 接口。

预期结果：

```bash
ip -br link show type can
```

应能看到两个 CAN 接口处于 `UP` 状态，通常是 `can_right/can_left`。如果你的机器使用 `can0/can1`，需要对应修改 `ARM_CONFIGS`。

## 配置 U-Arm 串口

插入两个 U-Arm 并检查串口设备：

```bash
ls -l /dev/ttyUSB*
```

更新 `piper_teleop/piper_teleop_dual.py` 中的 `ARM_CONFIGS`：

```python
ARM_CONFIGS = [
    {"name": "right", "serial_port": "/dev/ttyUSB0", "can_name": "can_right"},
    {"name": "left",  "serial_port": "/dev/ttyUSB1", "can_name": "can_left"},
]
```

如果遇到串口权限问题，可以临时运行：

```bash
sudo chmod a+rw /dev/ttyUSB0 /dev/ttyUSB1
```

或将当前用户加入 `dialout` 组并重新登录：

```bash
sudo usermod -aG dialout $USER
```

## 遥操作前检查 Piper

在移动 U-Arm 前，先确认两台 Piper 从臂可以通过 SDK 正常使能、失能和执行基础动作。可以使用仓库根目录下的工具：

```bash
python tools/enable_dual.py
python tools/disable_dual.py
python examples/piper_ctrl_moveP_once_dual.py
```

这些仓库级工具会自动尝试两种 CAN 命名：`can_left/can_right` 和 `can1/can0`。

也可以直接运行绑定 SDK 中的 demo：

```bash
cd piper_sdk/piper_sdk/demo/V2
python piper_ctrl_enable_dual.py
python piper_ctrl_disable_dual.py
python piper_ctrl_moveP_once_dual.py
```

这些检查通过后，再启动 U-Arm 遥操作。

## 运行双臂遥操作

在仓库根目录下执行：

```bash
conda activate piper_teleop
cd Piper-Dual-Teleop
python piper_teleop/piper_teleop_dual.py
```

预期启动输出：

```text
=== 双臂遥操作（多进程版）===
    DRY_RUN = False
    right: /dev/ttyUSB0 -> can_right
    left : /dev/ttyUSB1 -> can_left

[right] 进程启动 | serial=/dev/ttyUSB0 can=can_right
[left] 进程启动 | serial=/dev/ttyUSB1 can=can_left
[left] 遥操作循环开始。
[right] 遥操作循环开始。
```

缓慢移动两个 U-Arm，验证两个 Piper 从臂是否跟随。按 `Ctrl+C` 停止。

首次调试时，建议在 `piper_teleop/piper_teleop_dual.py` 中设置：

```python
DRY_RUN = True
```

`DRY_RUN=True` 会打印映射后的关节/夹爪指令，但不会向 Piper 从臂发送 CAN 控制指令。

## 录制一轮演示数据

遥操作正常运行后，可使用录制脚本。

首先，更新 `piper_teleop/data_collect/teleop_with_recording.py` 中的 `ARM_CONFIGS` 以匹配你的串口号和 CAN 名称。

如果首次测试不使用 RealSense 相机，请设置：

```python
AUTO_DETECT_REALSENSE = False
CAMERA_CONFIGS = []
```

如果使用相机，请先检测并预览相机序列号：

```bash
python tools/test_3acm.py
```

窗口会显示最多三路 RealSense 彩色画面，并在终端打印每个相机序列号。然后将这些序列号填入 `CAMERA_CONFIGS`。

运行录制：

```bash
cd piper_teleop/data_collect
python teleop_with_recording.py
```

键盘操作流程：

1. 将两个 U-Arm 置于中立起始姿态。
2. 按 `Enter` 或 `Space` 开始录制。
3. 遥操作两个 Piper 从臂完成一次任务。
4. 按 `Enter` 或 `Space` 停止。
5. 输入 `y` 保存该轮数据。
6. 按提示退出，或按 `Ctrl+C` 停止。

文件保存路径：

```text
piper_teleop/data_collect/data/episode0.hdf5
```

仓库会保留 `piper_teleop/data_collect/data/` 作为默认输出目录，并在 `data/instructions/episode0.json` 中保留一条任务指令示例。真实 `.hdf5` episode 默认会被 git 忽略，因为它们通常较大且属于具体数据集。

后续录制的数据序号会递增：

```text
episode1.hdf5
episode2.hdf5
...
```

保存一条 episode 后，建议立即检查数据是否可读取、相机和关节曲线是否同步：

```bash
python view_episode_sync.py ./data/episode0.hdf5 --all
```

请在 `piper_teleop/data_collect` 目录下运行该命令。查看器会显示已录制的相机画面、左右臂关节曲线、夹爪/末端曲线，以及当前帧的关节指令柱状图。确认这一条数据正常后，再继续采集更多数据。

还可以运行只读的自动质量检查。单条检查：

```bash
python check_data_quality.py ./data/episode0.hdf5
```

检查整个目录并生成关节分布图：

```bash
python check_data_quality.py ./data --plot --output ./quality_report
```

它会检查字段和长度、NaN/Inf、时间戳与实际频率、长间隔、连续全零状态、
关节跳变、Scheme B 的 `action[t] == qpos[t+1]` 一致性，以及相机空帧、
JPEG 解码失败、尺寸变化和长时间重复。报告包含 JSON、CSV 和可选 PNG。

需要裁剪首尾静止段或分别修正左右夹爪零点时，使用非破坏式后处理：

```bash
python postprocess_episode.py ./data/episode0.hdf5 \
  ./data_processed/episode0.hdf5 \
  --trim-stationary --padding 25 \
  --left-gripper-offset -0.001 --right-gripper-offset -0.001
```

脚本拒绝覆盖源文件，并把处理参数写入输出 HDF5 属性。后处理完成后，建议对
输出文件再次运行 `check_data_quality.py`。所有阈值和选项可通过 `--help` 查看。

对于需要统一采样率并抑制遥操作尖峰和高频抖动的数据，可使用独立的研究型处理管线：

```bash
python research_postprocess.py ./data/episode0.hdf5 \
  ./data_research/episode0.hdf5 \
  --target-hz 50 --hampel-radius 3 --hampel-sigma 3.5 \
  --cutoff-hz 5 --filter-order 4
```

处理顺序为：Hampel/MAD 鲁棒尖峰替换、按真实时间戳均匀重采样、关节零相位
Butterworth 低通、相机最近时间索引取样、重新生成 Scheme B action。夹爪只做
线性时间重采样，不做去尖峰或低通，避免抹掉接触瞬间。原数据、处理参数及
JSON 记录都会保留。截止频率需要结合实际任务调节；快速接触任务不宜设置过低。

如果你想把“检查 -> 裁剪 -> 研究型处理 -> PI05 导出”串成一条链路，直接用统一工作流：

```bash
python postprocess_workflow.py ./data \
  --output-dir ./data_processed \
  --source-root . \
  --trim-stationary \
  --target-hz 50 \
  --hampel-radius 3 \
  --cutoff-hz 5 \
  --export-pi05 \
  --pi05-output-root ./pi05_scheme_b
```

这条流水线会保留原始文件，输出处理后的 HDF5、JSON 报告和 Markdown 报告。详细说明见 [Piper 双臂遥操作数据后处理说明](docs/piper_dual_teleop_postprocess_zh.md)。

数据检查界面示例：

![Episode 同步检查界面](docs/data_check.png)

处理后对比示例：

![episode0 轨迹对比](docs/episode0_trajectory_compare_v2.png)

![episode0 左右臂关节放大对比](docs/episode0_arm_zoom_compare.png)

上面两张图展示的是后处理后的轨迹结果，而不是原始相机图像。第一张是整体轨迹对比，第二张是左右臂关节的局部放大图，便于查看裁剪、重采样和滤波之后的变化。

## HDF5 输出格式

录制器写入一个 RoboTwin 风格的 HDF5 文件，结构如下：

```text
episodeN.hdf5
├── observation/
│   └── qpos              # [T, 14]，左右关节 + 夹爪
├── joint_action/
│   └── vector            # [T, 14]
├── endpose/
│   ├── left_endpose
│   └── right_endpose
├── extra/
│   ├── left_master_angles
│   ├── right_master_angles
│   ├── left_joint_state
│   ├── right_joint_state
│   └── timestamp
└── pointcloud            # 占位
```

如果配置了相机，还会存储 `head_camera`、`left_camera` 和 `right_camera` 等图像组。

## 常用工具命令

读取双臂状态：

```bash
python tools/read_states_dual.py
```

使能双臂：

```bash
python tools/enable_dual.py
```

禁用双臂：

```bash
python tools/disable_dual.py
```

复位双臂：

```bash
python tools/reset_dual.py
```

运行简单的双臂笛卡尔冒烟测试：

```bash
python examples/piper_ctrl_moveP_once_dual.py
```

仅在确认工作空间畅通且 CAN 名称与左右臂对应无误后，再运行运动测试。

## 故障排除

### `can_right is not up` 或 `can_left is not up`

检查：

```bash
ip -br link show type can
```

如果缺少预期名称，先检查 CAN 适配器并重新运行上面的手动 `ip link` 命令。如果使用 `can_muti_activate.sh`，请先编辑 `USB_PORTS` 再重新运行：

```bash
cd piper_sdk/piper_sdk
bash can_muti_activate.sh
```

### 找不到串口

检查：

```bash
ls -l /dev/ttyUSB*
```

然后更新 `ARM_CONFIGS`。

### Piper 运动方向错误

立即停止。先使用 `DRY_RUN=True`，然后在遥操作脚本中调整关节符号/映射。逐个关节低速验证。

### RealSense 无法打开

首次数据采集测试时，建议不使用相机：

```python
CAMERA_CONFIGS = []
```

待确认相机序列号后再逐个添加。

## 开源发布注意事项

在发布 fork 或数据集之前，请移除或替换以下内容：

- 本地绝对路径
- 相机序列号
- CAN 适配器的 USB bus-info 值
- 私有数据采集输出
- HDF5 数据轮次、视频和回放文件夹（除非有意发布）

`.gitignore` 已排除常见的生成数据文件，但发布前仍应检查 `git status`。

## 许可证与归属

本仓库包含：

- AgileX Piper SDK 组件，遵循 `licenses/PIPER_SDK_MIT_LICENSE` 中的 Piper SDK 许可协议。
- 由 [MINT-SJTU/LeRobot-Anything-U-Arm](https://github.com/MINT-SJTU/LeRobot-Anything-U-Arm) 改编的 U-Arm 遥操作思路和工作流程。

请保留上游项目的归属声明，并在重新分发数据集、机器人网格或生成的媒体文件之前核实资产/数据许可协议。
