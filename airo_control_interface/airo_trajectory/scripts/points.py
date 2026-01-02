#!/usr/bin/env python3

import numpy as np
import rospy, rospkg

rospy.init_node('generate_traj_node', anonymous=True)
frequency = rospy.get_param('/airo_control_node/fsm/fsm_frequency')

rospack = rospkg.RosPack()
package_path = rospack.get_path('airo_trajectory')
output_path = package_path + '/scripts/points.txt'

# Parameters
sample_time = 1 / frequency  # seconds
cycles = 1
step_interval = 7.5

points_matrix = np.array([[-1,-1,0.7],[1,-1,0.7],[-1,-1,0.7],[-1,1,0.7],[-1,-1,0.7],[-1,-1,2.7],[-1,-1,0.7]])
# points_matrix = np.array([[-1,-1,1.0],[0,-1,1.0]])

# Trajectory
duration = cycles * np.size(points_matrix, 0) * step_interval

# ✅ 수정: linspace로 정확한 샘플 개수 생성
num_samples = int(np.round(duration / sample_time)) + 1
t = np.linspace(0, duration, num_samples)
traj = np.zeros((num_samples, np.size(points_matrix, 1)))

for i in range(1, cycles + 1):
    for j in range(1, np.size(points_matrix, 0) + 1):
        traj_start_time = (i - 1) * np.size(points_matrix, 0) * step_interval + (j - 1) * step_interval
        traj_end_time = (i - 1) * np.size(points_matrix, 0) * step_interval + j * step_interval
        
        # ✅ 수정: 시간 범위에 맞는 인덱스 찾기
        start_idx = np.argmin(np.abs(t - traj_start_time))
        end_idx = np.argmin(np.abs(t - traj_end_time))
        
        # ✅ 수정: 정확한 길이만큼 타일링
        num_tiles = end_idx - start_idx
        traj[start_idx:end_idx, :] = np.tile(points_matrix[j - 1, :], (num_tiles, 1))

traj[-1, :] = traj[-2, :]

# Write to txt
np.savetxt(output_path,traj,fmt='%f')
print("points.txt updated!")