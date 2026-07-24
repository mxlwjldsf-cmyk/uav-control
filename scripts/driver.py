#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from std_msgs.msg import String

class UAVDriver:
    def __init__(self):
        rospy.init_node('uav_driver', anonymous=True)

        self.current_state = State()
        self.sys_cmd = "IDLE"   
        
        # 初始目标位置 (原点)
        self.target_pose = PoseStamped()
        self.target_pose.header.frame_id = "map"
        self.target_pose.pose.orientation.w = 1.0

        # MAVROS 接口定义
        rospy.Subscriber("iris_0/mavros/state", State, lambda msg: setattr(self, 'current_state', msg))
        rospy.Subscriber("uav/driver/pose_cmd", PoseStamped, lambda msg: setattr(self, 'target_pose', msg))
        rospy.Subscriber("uav/driver/sys_cmd", String, lambda msg: setattr(self, 'sys_cmd', msg.data))

        self.local_pos_pub = rospy.Publisher("iris_0/mavros/setpoint_position/local", PoseStamped, queue_size=10)
        self.arming_client = rospy.ServiceProxy("iris_0/mavros/cmd/arming", CommandBool)
        self.set_mode_client = rospy.ServiceProxy("iris_0/mavros/set_mode", SetMode)

        self.rate = rospy.Rate(20)

    def run(self):
        # 1. 等待 PX4 飞控连接
        while not rospy.is_shutdown() and not self.current_state.connected:
            rospy.loginfo_throttle(2.0, "等待 PX4 飞控连接...")
            self.rate.sleep()

        # 2. 预热流下发
        rospy.loginfo("开始预热本地位置流...")
        for _ in range(50):
            if rospy.is_shutdown(): return
            self.target_pose.header.stamp = rospy.Time.now()
            self.local_pos_pub.publish(self.target_pose)
            self.rate.sleep()

        last_req = rospy.Time.now()

        while not rospy.is_shutdown():
            current_time = rospy.Time.now()

            # 3. 自动切 OFFBOARD 并解锁逻辑
            if self.sys_cmd == "ARM_AND_OFFBOARD":
                if not self.current_state.armed or self.current_state.mode != "OFFBOARD":
                    if (current_time - last_req).to_sec() > 2.0:
                        if self.current_state.mode != "OFFBOARD":
                            self.set_mode_client(custom_mode="OFFBOARD")
                        if not self.current_state.armed:
                            self.arming_client(True)
                        last_req = current_time

            elif self.sys_cmd == "LAND":
                if self.current_state.mode != "AUTO.LAND" and (current_time - last_req).to_sec() > 2.0:
                    self.set_mode_client(custom_mode="AUTO.LAND")
                    last_req = current_time

            # 4. 持续刷位姿心跳
            self.target_pose.header.stamp = rospy.Time.now()
            self.local_pos_pub.publish(self.target_pose)
            self.rate.sleep()

if __name__ == '__main__':
    try:
        UAVDriver().run()
    except rospy.ROSInterruptException:
        pass