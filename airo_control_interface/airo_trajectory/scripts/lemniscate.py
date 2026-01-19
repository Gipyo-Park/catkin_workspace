#!/usr/bin/env python3

import numpy as np
import rospy,rospkg

rospy.init_node('generate_traj_node',anonymous=True)
frequency = rospy.get_param('/airo_control_node/fsm/fsm_frequency')

rospack = rospkg.RosPack()
package_path = rospack.get_path('airo_trajectory')
output_path = package_path + '/scripts/lemniscate.txt'

# Parameters
sample_time = 1 / frequency         # seconds, 샘플링 주기
# --- 접근 구간 ---
approach_duration = 10.0            # 중심 좌표로 이동하는 시간 [s]
# --- 렘니스케이트 구간 ---
lemniscate_duration = 60            # 8자 비행 시간 [s]

amp = 2                             # 궤적 크기 (반경) [m]
period = 20.0                       # 한 바퀴 도는 시간 [s]
frq = 2 * np.pi / period            # 각속도 [rad/s]

x0 = 0                              # 궤적 중심 위치
y0 = 0
z0 = 5

# --- Z축 변화 (선택적) ---
enable_z_variation = False   # True: Z 높이 변화 활성화
z_amp = 0.5                  # Z 진폭 [m]
z_frq = 1.0                  # Z 주파수 [rad/s]


# --- 속도 레퍼런스 ---
include_velocity = False      # True: 속도 레퍼런스 포함


# Trajectory
total_duration = approach_duration + lemniscate_duration
num_samples = int(total_duration / sample_time + 1)
traj = np.zeros((num_samples, 6))  # x y z vx vy vz

# 시간 배열
t_all = np.arange(0, total_duration + sample_time, sample_time)[:num_samples]

for i, t in enumerate(t_all):
    if t < approach_duration:
        # ========== 접근 구간: 중심 좌표로 이동 ==========
        # 렘니스케이트 시작점은 (x0, y0, z0)
        start_x = x0  
        start_y = y0       
        start_z = z0
        
        traj[i, 0] = start_x
        traj[i, 1] = start_y
        traj[i, 2] = start_z
        traj[i, 3:6] = 0  # 속도 = 0 (호버링)
        
    else:
        # ========== 렘니스케이트 구간 ==========
        t_lem = t - approach_duration  # 렘니스케이트 시작 시점 기준 시간
        
        # ✅ 수정: 위상을 π/2 만큼 shift하여 중심에서 시작
        # cos(π/2) = 0, sin(π/2)*cos(π/2) = 0 → 시작점 (x0, y0)
        phase = np.pi / 2

        traj[i, 0] = amp * np.cos(t_lem * frq + phase) + x0
        traj[i, 1] = amp * np.sin(t_lem * frq + phase) * np.cos(t_lem * frq + phase) + y0
        
        if enable_z_variation:
            traj[i, 2] = z0 + z_amp * np.sin(t_lem * z_frq)
        else:
            traj[i, 2] = z0
        
        if include_velocity:
            traj[i, 3] = -amp * frq * np.sin(t_lem * frq + phase)
            traj[i, 4] = amp * frq * (np.cos(t_lem * frq + phase)**2 - np.sin(t_lem * frq + phase)**2)
            if enable_z_variation:
                traj[i, 5] = z_amp * z_frq * np.cos(t_lem * z_frq)
            else:
                traj[i, 5] = 0
        else:
            traj[i, 3:6] = 0

# Write to txt
np.savetxt(output_path, traj, fmt='%f')

# 정보 출력
print("=" * 50)
print("Lemniscate trajectory generated!")
print("=" * 50)
print(f"  Approach:   {approach_duration} s (hover at start point)")
print(f"  Lemniscate: {lemniscate_duration} s")
print(f"  Total:      {total_duration} s")
print(f"  Samples:    {num_samples}")
print(f"  Start:      ({x0}, {y0}, {z0}) m")
print(f"  Center:     ({x0}, {y0}, {z0}) m")
print(f"  Size:       {amp} m")
print(f"  Period:     {period:.2f} s (frq={frq:.3f} rad/s)")
print(f"  Z variation: {'ON (amp=' + str(z_amp) + 'm)' if enable_z_variation else 'OFF'}")
print(f"  Velocity ref: {'ON' if include_velocity else 'OFF'}")
print(f"  Output:     {output_path}")
print("=" * 50)
