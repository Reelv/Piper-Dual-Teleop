#!/usr/bin/env python3
# -*-coding:utf8-*-

import time
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from piper_sdk import *

# ====================== 参数配置 ======================
POSE_FACTOR = 1000          # mm -> 0.001mm
GRIPPER_FACTOR = 1000000    # m -> 0.001mm
MOVE_INTERVAL = 0.01        # 100Hz
DEFAULT_SPEED = 30          # 速度百分比，越小越慢
TRAJ_POINTS = 500
MIN_TRAJ_POINTS = 30
MAX_TRAJ_POINTS = 500
MM_PER_POINT = 2.0          # 平移每 2mm 分配 1 个点
DEG_PER_POINT = 1.0         # 姿态每 1deg 分配 1 个点
POSE_INIT = [57.0, 0.0, 215.0, 0.0, 85.0, 0.0]

# 目标位姿
TARGET_TCP_POSE = [449.171, 6.486, 185.620, -178.205, 3.866, 174.914]
APPROACH_HEIGHT_MM = 80.0   # 目标点上方的接近高度
LIFT_HEIGHT_MM = 50.0      # 抓取后抬升高度
LIFT_STEP_MM = 12.0         # 自适应抬升单步高度
STALL_DZ_MM = 2.0           # 单步抬升小于该值认为“抬不动”
ATTITUDE_ADJUST_DEG = 2.0   # 每次姿态微调角度
MAX_ATTITUDE_OFFSET_DEG = 30.0  # 姿态累计微调上限


def wait_enable(piper):
	while not piper.EnablePiper():
		time.sleep(0.01)
	print("机械臂已使能")


def set_cartesian_mode(piper):
	piper.ModeCtrl(0x01, 0x00, DEFAULT_SPEED, 0x00)
	time.sleep(0.5)
	print("已切换到笛卡尔控制模式")


def _s_curve_ratio(t):
	"""五次多项式S曲线: 10t^3 - 15t^4 + 6t^5"""
	return 10 * (t ** 3) - 15 * (t ** 4) + 6 * (t ** 5)


def plan_s_curve_trajectory(start_pose, target_pose, num_points=100):
	start_pos = np.array(start_pose[:3], dtype=float)
	target_pos = np.array(target_pose[:3], dtype=float)

	start_rpy = np.array(start_pose[3:], dtype=float)
	target_rpy = np.array(target_pose[3:], dtype=float)

	key_rots = Rotation.from_euler('xyz', [start_rpy, target_rpy], degrees=True)
	slerp = Slerp([0.0, 1.0], key_rots)

	traj = []
	for i in range(1, num_points + 1):
		t = i / num_points
		s = _s_curve_ratio(t)

		# 位置: S曲线插值
		pos = start_pos + s * (target_pos - start_pos)

		# 姿态: 四元数SLERP插值
		rot = slerp([s])[0]
		rpy = rot.as_euler('xyz', degrees=True)

		point = [pos[0], pos[1], pos[2], rpy[0], rpy[1], rpy[2]]
		traj.append(point)
	return traj


def execute_trajectory(piper, trajectory):
	for pose in trajectory:
		X = round(pose[0] * POSE_FACTOR)
		Y = round(pose[1] * POSE_FACTOR)
		Z = round(pose[2] * POSE_FACTOR)
		RX = round(pose[3] * POSE_FACTOR)
		RY = round(pose[4] * POSE_FACTOR)
		RZ = round(pose[5] * POSE_FACTOR)

		piper.MotionCtrl_2(0x01, 0x00, DEFAULT_SPEED, 0x00)
		piper.EndPoseCtrl(X, Y, Z, RX, RY, RZ)
		time.sleep(MOVE_INTERVAL)


def calc_adaptive_traj_points(start_pose, target_pose):
	start_pos = np.array(start_pose[:3], dtype=float)
	target_pos = np.array(target_pose[:3], dtype=float)
	pos_dist_mm = np.linalg.norm(target_pos - start_pos)

	r0 = Rotation.from_euler('xyz', start_pose[3:], degrees=True)
	r1 = Rotation.from_euler('xyz', target_pose[3:], degrees=True)
	rot_dist_deg = np.degrees((r0.inv() * r1).magnitude())

	points_by_pos = int(np.ceil(pos_dist_mm / MM_PER_POINT))
	points_by_rot = int(np.ceil(rot_dist_deg / DEG_PER_POINT))

	num_points = max(MIN_TRAJ_POINTS, points_by_pos, points_by_rot)
	num_points = min(MAX_TRAJ_POINTS, num_points)
	return num_points


def move_to_pose_by_s_curve(piper, target_pose, num_points=None):
	start_pose = get_current_end_pose(piper)
	if num_points is None:
		num_points = calc_adaptive_traj_points(start_pose, target_pose)
	traj = plan_s_curve_trajectory(start_pose, target_pose, num_points)
	execute_trajectory(piper, traj)
	return num_points


def adaptive_lift_with_attitude_adjustment(piper, lift_mm):
	"""
	边抬升边自适应姿态微调：
	- 每次抬升 LIFT_STEP_MM
	- 若单步实际抬升不足，则切换一组微调姿态继续尝试
	返回: (总抬升mm, 最终位姿)
	"""
	start_pose = get_current_end_pose(piper)
	base_rx, base_ry, base_rz = start_pose[3], start_pose[4], start_pose[5]

	# 微调方向候选（单位方向），触发受限后从中选一组尝试
	direction_seq = [
		(1.0, 0.0),
		(-1.0, 0.0),
		(0.0, 1.0),
		(0.0, -1.0),
		(1.0, 1.0),
		(-1.0, -1.0),
		(1.0, -1.0),
		(-1.0, 1.0),
	]
	dir_idx = 0
	active_dir = np.array([0.0, 0.0], dtype=float)   # 当前有效方向
	offset_r = np.array([0.0, 0.0], dtype=float)      # 当前累计偏置 (RX, RY)

	goal_z = start_pose[2] + lift_mm
	last_pose = start_pose

	max_iter = int(np.ceil(lift_mm / max(1.0, LIFT_STEP_MM))) + 20
	for _ in range(max_iter):
		cur = get_current_end_pose(piper)
		if cur[2] >= goal_z - 1.0:
			break

		step_target = cur.copy()
		step_target[2] = min(goal_z, cur[2] + LIFT_STEP_MM)

		step_target[3] = base_rx + offset_r[0]
		step_target[4] = base_ry + offset_r[1]
		step_target[5] = base_rz

		move_to_pose_by_s_curve(piper, step_target, num_points=60)
		time.sleep(0.15)
		now = get_current_end_pose(piper)
		dz = now[2] - cur[2]

		# 如果该步几乎没抬起来，切换姿态微调方向
		if dz < STALL_DZ_MM:
			active_dir = np.array(direction_seq[dir_idx], dtype=float)
			norm = np.linalg.norm(active_dir)
			if norm > 1e-6:
				active_dir = active_dir / norm
			dir_idx = (dir_idx + 1) % len(direction_seq)
			offset_r = active_dir * ATTITUDE_ADJUST_DEG
			print(
				f"抬升受限，切换微调方向: dRX={active_dir[0]:+.2f}, dRY={active_dir[1]:+.2f}, "
				f"当前偏置 RX={offset_r[0]:+.1f}°, RY={offset_r[1]:+.1f}°"
			)
		else:
			# 如果上次微调有效，则保持同方向、同步长继续调整
			if np.linalg.norm(active_dir) > 1e-6:
				offset_r = offset_r + active_dir * ATTITUDE_ADJUST_DEG
				offset_r = np.clip(offset_r, -MAX_ATTITUDE_OFFSET_DEG, MAX_ATTITUDE_OFFSET_DEG)
				print(f"微调有效，继续同方向: RX={offset_r[0]:+.1f}°, RY={offset_r[1]:+.1f}°")

		last_pose = now

	total_lift = last_pose[2] - start_pose[2]
	return total_lift, last_pose


def control_gripper(piper, value):
	grip = round(abs(value) * GRIPPER_FACTOR)
	piper.GripperCtrl(grip, 1000, 0x01, 0)
	print(f"夹爪控制: {value:.3f} m")
	time.sleep(0.5)


def get_current_end_pose(piper):
	state = piper.GetArmEndPoseMsgs().end_pose
	return [
		state.X_axis / 1000.0,
		state.Y_axis / 1000.0,
		state.Z_axis / 1000.0,
		state.RX_axis / 1000.0,
		state.RY_axis / 1000.0,
		state.RZ_axis / 1000.0,
	]


def safe_stop(piper):
	print("正在安全停止...")
	piper.GripperCtrl(0, 1000, 0x01, 0)
	time.sleep(0.5)
	print("已停止")


def main():
	print("=== test_get_goal 启动 ===")
	piper = C_PiperInterface_V2("can0")
	piper.ConnectPort()
	wait_enable(piper)
	set_cartesian_mode(piper)
	print("初始化：先打开夹爪")
	control_gripper(piper, 0.08)
	time.sleep(0.5)
	print(f"设定初始TCP(mm/deg): {POSE_INIT}")
	n0 = move_to_pose_by_s_curve(piper, POSE_INIT)
	print(f"[0] S曲线移动到初始位姿（{n0}点）")

	target = TARGET_TCP_POSE.copy()
	pose_above = target.copy()
	pose_above[2] = target[2] + APPROACH_HEIGHT_MM
	pose_lift = target.copy()
	pose_lift[2] = target[2] + LIFT_HEIGHT_MM

	print(f"目标TCP(mm/deg): {target}")
	print(f"接近点TCP(mm/deg): {pose_above}")

	# 1) 先张开夹爪
	# control_gripper(piper, 0.08)

	# 2) 到目标正上方
	n1 = move_to_pose_by_s_curve(piper, pose_above)
	print(f"[1] S曲线到目标上方（{n1}点）")

	# 3) 从上向下抓取
	n2 = move_to_pose_by_s_curve(piper, target)
	time.sleep(0.5)  # 到位后稍等一下，确保稳定
	print(f"[2] S曲线向下抓取（{n2}点）")
	control_gripper(piper, 0.0)
	time.sleep(0.5)

	# 4) 抓后抬升
	print("[3] 自适应抬升（边抬边微调姿态）")
	total_lift, lift_pose = adaptive_lift_with_attitude_adjustment(piper, LIFT_HEIGHT_MM)
	time.sleep(0.5)
	print(f"[3] 抬升完成: 期望ΔZ={LIFT_HEIGHT_MM:.1f} mm, 实际ΔZ={total_lift:.1f} mm, 当前Z={lift_pose[2]:.2f} mm")

	# 5) 放回原抓取高度
	n4 = move_to_pose_by_s_curve(piper, target)
	time.sleep(0.5)
	print(f"[4] S曲线下放到抓取高度（{n4}点）")
	control_gripper(piper, 0.08)  # 打开夹爪，放下物体
	time.sleep(0.5)

	# 6) 返回原位置
	n5 = move_to_pose_by_s_curve(piper, POSE_INIT)
	print(f"[5] S曲线返回初始位置（{n5}点）")
	time.sleep(0.5)
	control_gripper(piper, 0.0)
	time.sleep(0.2)

	fb = get_current_end_pose(piper)
	print(
		"反馈TCP(mm/deg): "
		f"X={fb[0]:.3f}, Y={fb[1]:.3f}, Z={fb[2]:.3f}, "
		f"RX={fb[3]:.3f}, RY={fb[4]:.3f}, RZ={fb[5]:.3f}"
	)

	safe_stop(piper)
	print("=== 程序结束 ===")


if __name__ == "__main__":
	try:
		main()
	except KeyboardInterrupt:
		print("\n用户中断")

