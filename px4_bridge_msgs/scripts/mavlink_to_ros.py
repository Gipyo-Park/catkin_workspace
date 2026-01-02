#!/usr/bin/env python

import rospy
from pymavlink import mavutil
from px4_bridge_msgs.msg import TorqueSetpoint, ThrustSetpoint  # ROS 메시지 임포트
from geometry_msgs.msg import Vector3  # Simulink 호환 메시지

# ROS 노드 초기화
rospy.init_node('mavlink_setpoint_node')

# ROS 퍼블리셔 설정
torque_pub = rospy.Publisher('/torque_setpoint', TorqueSetpoint, queue_size=10)
torque_vector_pub = rospy.Publisher('/torque_vector', Vector3, queue_size=10)  # Simulink에서 이용하기 위해 메세지 형태를 바꿈

thrust_pub = rospy.Publisher('/thrust_setpoint', ThrustSetpoint, queue_size=10)
thrust_vector_pub = rospy.Publisher('/thrust_vector', Vector3, queue_size=10)  # Simulink에서 이용하기 위해 메세지 형태를 바꿈

# MAVLink 연결 설정
master = mavutil.mavlink_connection('udpin:127.0.0.1:14552')
master.wait_heartbeat()
rospy.loginfo("Connected to MAVLink")

rate = rospy.Rate(100)  # 주기 설정 (Hz)

while not rospy.is_shutdown():
    msg = master.recv_match()
    if msg:
        # TorqueSetpoint 메시지 처리
        if msg.get_type() == 'CUSTOM_VEHICLE_TORQUE_SETPOINT':
            ros_msg = TorqueSetpoint()
            ros_msg.timestamp = rospy.Time.from_sec(msg.timestamp / 1e6)
            ros_msg.timestamp_sample = rospy.Time.from_sec(msg.timestamp_sample / 1e6)
            ros_msg.x = msg.x
            ros_msg.y = msg.y
            ros_msg.z = msg.z
            torque_pub.publish(ros_msg)

            # Simulink 호환 Vector3 메시지 생성 및 퍼블리시
            torque_vector_msg = Vector3()
            torque_vector_msg.x = msg.x
            torque_vector_msg.y = msg.y
            torque_vector_msg.z = msg.z
            torque_vector_pub.publish(torque_vector_msg)

            rospy.loginfo("Published TorqueSetpoint: x=%f, y=%f, z=%f" % (ros_msg.x, ros_msg.y, ros_msg.z))

        # ThrustSetpoint 메시지 처리
        if msg.get_type() == 'CUSTOM_VEHICLE_THRUST_SETPOINT':
            ros_msg = ThrustSetpoint()
            ros_msg.timestamp = rospy.Time.from_sec(msg.timestamp / 1e6)
            ros_msg.timestamp_sample = rospy.Time.from_sec(msg.timestamp_sample / 1e6)
            ros_msg.x = msg.x
            ros_msg.y = msg.y
            ros_msg.z = msg.z
            thrust_pub.publish(ros_msg)

            # Simulink 호환 Vector3 메시지 생성 및 퍼블리시
            thrust_vector_msg = Vector3()
            thrust_vector_msg.x = msg.x
            thrust_vector_msg.y = msg.y
            thrust_vector_msg.z = msg.z
            thrust_vector_pub.publish(thrust_vector_msg)

            rospy.loginfo("Published ThrustSetpoint: x=%f, y=%f, z=%f" % (ros_msg.x, ros_msg.y, ros_msg.z))
        else:
            # 수신된 메시지가 다른 타입일 경우
            rospy.loginfo(f"Received other message type: {msg.get_type()}")

    rate.sleep()
