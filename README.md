# Piper Dual Teleop

[English](README.md) | [中文](README_zh.md)

Dual-arm teleoperation and one-episode data collection for two AgileX Piper arms using two U-Arm Config 1 leader arms.

This repository bundles the Piper CAN SDK, U-Arm serial teleoperation logic, dual-arm tools, and a simple HDF5 recorder so a new user can:

1. Bring up two Piper CAN interfaces.
2. Run real-time dual-arm teleoperation.
3. Record one teleoperated demonstration as `episodeN.hdf5`.

## Camera Preview

![Head camera preview](./piper_teleop/data_collect/video/head_camera_preview.gif)

## Hardware

Prerequisite: build two U-Arm Config 1 leader arms from the upstream hardware project before using this repository. In the upstream `LeRobot-Anything-U-Arm` README, Agile PiPER is listed as a Config 1 compatible follower arm.

Tested hardware layout:

| Role | Hardware | Default name in scripts |
| --- | --- | --- |
| Right leader | U-Arm Config 1, 7 servo channels | `/dev/ttyUSB0` |
| Left leader | U-Arm Config 1, 7 servo channels | `/dev/ttyUSB1` |
| Right follower | AgileX Piper | `can_right` |
| Left follower | AgileX Piper | `can_left` |

U-Arm Config 1 is the compatible U-Arm mechanical configuration for Agile PiPER in the upstream project:

- [LeRobot-Anything-U-Arm](https://github.com/MINT-SJTU/LeRobot-Anything-U-Arm)
- [Zhonglin servo Config1 STL](https://github.com/MINT-SJTU/LeRobot-Anything-U-Arm/tree/main/mechanical/Zhonglin_servo/Config1_STL)
- [Feetech servo Config1 STL](https://github.com/MINT-SJTU/LeRobot-Anything-U-Arm/tree/main/mechanical/Feetech_servo/Config1_STL)

The current teleoperation mapping reads 7 U-Arm servo channels:

- Servo `0` to `5`: Piper joint `1` to `6`
- Servo `6`: Piper gripper

At startup, each U-Arm's current pose is used as its zero pose. Put both U-Arms in a comfortable neutral pose before starting teleoperation.

### Reference Servo Range

The U-Arm servos have about `270 deg` of mechanical travel. Before teleoperation, place the U-Arm in a neutral pose and check how much positive/negative travel remains for each servo:

```bash
cd Uarm_teleop
python servo_range.py
```

The project includes one reference measurement from two assembled U-Arm Config 1 leaders:

![U-Arm Config 1 reference servo range](Uarm_teleop/servo_range.png)

Reference values:

| Servo | Leader A initial angle | Leader A + travel | Leader A - travel | Leader B initial angle | Leader B + travel | Leader B - travel |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 0 | 127.2 deg | 142.8 deg | 127.2 deg | 121.2 deg | 148.8 deg | 121.2 deg |
| 1 | 62.9 deg | 207.1 deg | 62.9 deg | 56.2 deg | 213.8 deg | 56.2 deg |
| 2 | 114.6 deg | 155.4 deg | 114.6 deg | 147.7 deg | 122.3 deg | 147.7 deg |
| 3 | 121.9 deg | 148.1 deg | 121.9 deg | 135.1 deg | 134.9 deg | 135.1 deg |
| 4 | 126.4 deg | 143.6 deg | 126.4 deg | 132.7 deg | 137.3 deg | 132.7 deg |
| 5 | 157.1 deg | 112.9 deg | 157.1 deg | 162.5 deg | 107.5 deg | 162.5 deg |
| 6 | 152.5 deg | 117.5 deg | 152.5 deg | 195.9 deg | 74.1 deg | 195.9 deg |

These values are not mandatory calibration constants. They are recommended reference ranges for a safe starting posture. Your printed parts, servo installation angles, horn indexing, and wiring may differ. If any servo is close to one end of travel in your neutral pose, mechanically re-index that servo horn or adjust the neutral posture before running the real Piper arms.

## Important: Replace Local Hardware IDs

Before running on your machine, check and update these machine-specific values:

| What | Where |
| --- | --- |
| U-Arm serial ports, for example `/dev/ttyUSB0` and `/dev/ttyUSB1` | `ARM_CONFIGS` in `piper_teleop/piper_teleop_dual.py` and `piper_teleop/data_collect/teleop_with_recording.py` |
| Piper CAN names, default `can_right` and `can_left` | `ARM_CONFIGS` in teleop/recording scripts and `CAN_LEFT` / `CAN_RIGHT` in `tools/*.py` |
| CAN adapter USB bus-info values | `USB_PORTS` in `piper_sdk/piper_sdk/can_muti_activate.sh` |
| RealSense serial numbers, if using cameras | Run `python tools/test_3acm.py`, then fill `CAMERA_CONFIGS` in `piper_teleop/data_collect/teleop_with_recording.py` |

Do not publish private camera serial numbers, local USB bus-info values, or machine-specific paths if you fork this project.

## Repository Layout

```text
Piper-Dual-Teleop/
├── piper_teleop/
│   ├── piper_teleop_dual.py              # dual-arm teleoperation
│   ├── piper_teleop_dual_safe.py         # more conservative teleoperation variant
│   ├── piper_teleop.py                   # single-arm teleoperation
│   └── data_collect/
│       ├── teleop_with_recording.py      # teleop + HDF5 recording
│       ├── teleop_with_instructions.py   # recording with episode instructions
│       └── real_data_recorder.py         # HDF5 writer
├── tools/
│   ├── enable_dual.py
│   ├── disable_dual.py
│   ├── reset_dual.py
│   ├── read_states_dual.py
│   └── test_3acm.py                     # detect and preview up to 3 RealSense cameras
├── examples/
│   └── piper_ctrl_moveP_once_dual.py
├── Uarm_teleop/
│   ├── servo_range.py                     # inspect U-Arm neutral pose travel
│   └── servo_range.png                    # reference range screenshot
├── piper_sdk/                            # bundled Piper SDK
├── simulation/                           # optional ManiSkill check
└── requirements.txt
```

The Python scripts add the repository-local `piper_sdk/` directory to `sys.path`, so `import piper_sdk` resolves to the bundled SDK even if you run scripts from nested folders such as `piper_sdk/piper_sdk/demo/V2`.

## Install

Create or activate a Python environment:

```bash
conda create -n piper_teleop python=3.10 -y
conda activate piper_teleop
```

Install dependencies:

```bash
cd Piper-Dual-Teleop
pip install -r requirements.txt
```

For teleoperation only, the essential packages are `numpy`, `pyserial`, and `python-can`. Data recording also uses `h5py`, `opencv-python`, and optionally `pyrealsense2`. Simulation scripts need additional packages — install them separately with `pip install -r requirements_sim.txt`.

### Bundled Piper SDK

This repository intentionally uses the bundled `piper_sdk/` snapshot because the dual-arm tools and extra demo scripts in this project are adapted around it. You do not need to install the official SDK separately.

Scripts that live under nested folders, such as `piper_sdk/piper_sdk/demo/V2`, insert the repository-local SDK root into `sys.path` before importing:

```python
from piper_sdk import *
```

This is why the added demo programs can be run directly from their own folders and still import `piper_sdk` successfully.

## Configure CAN

Plug in both CAN adapters, then inspect the detected CAN interfaces:

```bash
ip -br link show type can
```

The default teleoperation and recording scripts use stable interface names, `can_right` and `can_left`. The CAN activation helper first tries Linux's default interface names, `can0` and `can1`; if they are not present, it falls back to the CAN interfaces already detected by the system, such as `can_left` and `can_right`:

```bash
cd piper_sdk/piper_sdk
bash can_muti_activate.sh
cd ../..
```

If you need stable left/right assignment by physical USB port, inspect bus-info with `sudo ethtool -i can_right` and `sudo ethtool -i can_left`, then fill `USB_PORTS` in `piper_sdk/piper_sdk/can_muti_activate.sh`. Leave `USB_PORTS` empty to let the helper use existing CAN interfaces.

Expected result:

```bash
ip -br link show type can
```

You should see two CAN interfaces in the `UP` state, typically `can_right/can_left`. If your machine uses `can0/can1`, update `ARM_CONFIGS` accordingly.

## Configure U-Arm Serial Ports

Plug in both U-Arms and check serial devices:

```bash
ls -l /dev/ttyUSB*
```

Update `ARM_CONFIGS` in `piper_teleop/piper_teleop_dual.py`:

```python
ARM_CONFIGS = [
    {"name": "right", "serial_port": "/dev/ttyUSB0", "can_name": "can_right"},
    {"name": "left",  "serial_port": "/dev/ttyUSB1", "can_name": "can_left"},
]
```

If serial permissions fail, either temporarily run:

```bash
sudo chmod a+rw /dev/ttyUSB0 /dev/ttyUSB1
```

or add your user to the `dialout` group and log in again:

```bash
sudo usermod -aG dialout $USER
```

## Check Piper Before Teleoperation

Before moving the U-Arms, verify that the two Piper arms can be enabled, disabled, and moved by the SDK. You can use the repository-level tools:

```bash
python tools/enable_dual.py
python tools/disable_dual.py
python examples/piper_ctrl_moveP_once_dual.py
```

These repository-level tools automatically try both naming schemes: `can_left/can_right` and `can1/can0`.

Or run the bundled SDK demo scripts directly:

```bash
cd piper_sdk/piper_sdk/demo/V2
python piper_ctrl_enable_dual.py
python piper_ctrl_disable_dual.py
python piper_ctrl_moveP_once_dual.py
```

Only start U-Arm teleoperation after these checks pass.

## Run Dual-Arm Teleoperation

From the repository root:

```bash
conda activate piper_teleop
cd Piper-Dual-Teleop
python piper_teleop/piper_teleop_dual.py
```

Expected startup output:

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

Move the two U-Arms slowly and verify that the two Piper arms follow. Press `Ctrl+C` to stop.

For first-time bring-up, set this in `piper_teleop/piper_teleop_dual.py`:

```python
DRY_RUN = True
```

`DRY_RUN=True` prints mapped joint/gripper commands without sending CAN control commands to the Piper arms.

## Record One Demonstration

Use the recording script after teleoperation is working.

First, update `ARM_CONFIGS` in `piper_teleop/data_collect/teleop_with_recording.py` to match your serial ports and CAN names.

If you are not using RealSense cameras for the first test, set:

```python
AUTO_DETECT_REALSENSE = False
CAMERA_CONFIGS = []
```

If you are using cameras, detect and preview the camera serial numbers first:

```bash
python tools/test_3acm.py
```

The window shows up to three RealSense color streams and prints each detected serial number. Fill those serial numbers into `CAMERA_CONFIGS`.

Run recording:

```bash
cd piper_teleop/data_collect
python teleop_with_recording.py
```

Keyboard flow:

1. Put both U-Arms in the neutral start pose.
2. Press `Enter` or `Space` to start recording.
3. Teleoperate the two Piper arms for one task.
4. Press `Enter` or `Space` to stop.
5. Type `y` to save the episode.
6. Exit when prompted, or stop with `Ctrl+C`.

The file is saved under:

```text
piper_teleop/data_collect/data/episode0.hdf5
```

The repository keeps `piper_teleop/data_collect/data/` as the default output directory and includes one example instruction file under `data/instructions/episode0.json`. Real `.hdf5` episodes are ignored by git by default because they are large and usually dataset-specific.

Subsequent saved episodes increment the index:

```text
episode1.hdf5
episode2.hdf5
...
```

After saving one episode, verify that the data is readable and synchronized:

```bash
python view_episode_sync.py ./data/episode0.hdf5 --all
```

Run this command from `piper_teleop/data_collect`. The viewer should show the recorded camera streams, left/right joint curves, gripper/end-effector curves, and the current-frame command bars. Use this check before collecting a larger dataset.

You can also run the read-only automatic quality checker on one episode:

```bash
python check_data_quality.py ./data/episode0.hdf5
```

To inspect every episode in a directory and generate joint-distribution plots:

```bash
python check_data_quality.py ./data --plot --output ./quality_report
```

It checks field presence and lengths, NaN/Inf values, timestamps and effective
sample rate, long timing gaps, consecutive all-zero states, joint jumps, the
Scheme B `action[t] == qpos[t+1]` invariant, empty camera frames, JPEG decoding,
image-size changes, and long runs of identical frames. It produces JSON and CSV
reports and, with `--plot`, a PNG summary.

For non-destructive start/end stationary trimming or separate left/right gripper
zero corrections, run:

```bash
python postprocess_episode.py ./data/episode0.hdf5 \
  ./data_processed/episode0.hdf5 \
  --trim-stationary --padding 25 \
  --left-gripper-offset -0.001 --right-gripper-offset -0.001
```

The script refuses to overwrite the source and records its parameters in the
output HDF5 attributes. Run `check_data_quality.py` on the result afterward.
Use `--help` to inspect all options and thresholds.

For a timestamp-aware processing pipeline that suppresses isolated teleoperation
spikes and high-frequency joint noise, run:

```bash
python research_postprocess.py ./data/episode0.hdf5 \
  ./data_research/episode0.hdf5 \
  --target-hz 50 --hampel-radius 3 --hampel-sigma 3.5 \
  --cutoff-hz 5 --filter-order 4
```

This pipeline performs robust Hampel/MAD spike replacement, uniform resampling
from recorded timestamps, zero-phase Butterworth filtering of arm joints,
nearest-time camera-frame sampling, and Scheme B action reconstruction. Gripper
signals are only resampled; they are not filtered, which helps preserve contact
transitions. The source, processing parameters, and a JSON provenance record are
retained. Tune the cutoff for the task: fast contact-rich tasks should not use an
overly low cutoff.

Example data check:

![Episode viewer sync check](docs/data_check.png)

Processed-data comparison:

![episode0 trajectory comparison](docs/episode0_trajectory_compare_v2.png)

![episode0 arm-joint zoom comparison](docs/episode0_arm_zoom_compare.png)

The two plots above focus on the processed trajectory output rather than RGB frames. The first is the full trajectory comparison, and the second zooms in on the left/right arm joints so you can inspect trimming, resampling, and filtering effects more clearly.

## HDF5 Output

The recorder writes a RoboTwin-style HDF5 file with:

```text
episodeN.hdf5
├── observation/
│   └── qpos              # [T, 14], left/right joints + grippers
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
└── pointcloud            # placeholder
```

If cameras are configured, image groups such as `head_camera`, `left_camera`, and `right_camera` are also stored.

## Utility Commands

Read dual-arm state:

```bash
python tools/read_states_dual.py
```

Enable both arms:

```bash
python tools/enable_dual.py
```

Disable both arms:

```bash
python tools/disable_dual.py
```

Reset both arms:

```bash
python tools/reset_dual.py
```

Run a simple dual-arm Cartesian smoke test:

```bash
python examples/piper_ctrl_moveP_once_dual.py
```

Only run motion tests after confirming the workspace is clear and the CAN names match the intended left/right arms.

## Troubleshooting

### `can_right is not up` or `can_left is not up`

Check:

```bash
ip -br link show type can
```

If the expected names are missing, check the CAN adapters and rerun the manual `ip link` commands above. If you use `can_muti_activate.sh`, edit `USB_PORTS` first and rerun:

```bash
cd piper_sdk/piper_sdk
bash can_muti_activate.sh
```

### Serial port not found

Check:

```bash
ls -l /dev/ttyUSB*
```

Then update `ARM_CONFIGS`.

### Piper moves in the wrong direction

Stop immediately. Use `DRY_RUN=True` first, then adjust the joint sign/mapping in the teleoperation script. Verify one joint at a time at low speed.

### RealSense fails to open

For the first data collection test, use no cameras:

```python
CAMERA_CONFIGS = []
```

Then add cameras back one by one after checking their serials.

## Notes for Open-Source Release

Before publishing a fork or dataset, remove or replace:

- Local absolute paths
- Camera serial numbers
- CAN adapter USB bus-info values
- Private data collection outputs
- HDF5 episodes, videos, and replay folders unless intentionally released

The `.gitignore` excludes common generated data files, but you should still inspect `git status` before publishing.

## License and Attribution

This repository combines:

- AgileX Piper SDK components under the Piper SDK license included in `licenses/PIPER_SDK_MIT_LICENSE`.
- U-Arm teleoperation ideas and workflow adapted from [MINT-SJTU/LeRobot-Anything-U-Arm](https://github.com/MINT-SJTU/LeRobot-Anything-U-Arm).

Please keep upstream attribution and verify asset/data licenses before redistributing datasets, robot meshes, or generated media.
