#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
from geometry_msgs.msg import PoseStamped, Twist
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from std_msgs.msg import String

class UAVDriver:
    def __init__(self):
        rospy.init_node('uav_driver', anonymous=True)

        self.current_state = State()
        
        self.ctrl_mode = "POSE" 
        self.sys_cmd = "IDLE"   
        
        # 初始化保底位置目标 (原点 0,0,0)
        self.target_pose = PoseStamped()
        self.target_pose.header.frame_id = "map"
        self.target_pose.pose.position.x = 0.0
        self.target_pose.pose.position.y = 0.0
        self.target_pose.pose.position.z = 0.0
        self.target_pose.pose.orientation.w = 1.0

        self.target_vel = Twist()

        # === 订阅 solo_0 命名空间 ===
        rospy.Subscriber("solo_0/mavros/state", State, self.state_cb)
        rospy.Subscriber("uav/driver/ctrl_mode", String, self.ctrl_mode_cb)
        rospy.Subscriber("uav/driver/pose_cmd", PoseStamped, self.pose_cmd_cb)
        rospy.Subscriber("uav/driver/vel_cmd", Twist, self.vel_cmd_cb)
        rospy.Subscriber("uav/driver/sys_cmd", String, self.sys_cmd_cb)

        # === 发布到 solo_0 命名空间 ===
        self.local_pos_pub = rospy.Publisher("solo_0/mavros/setpoint_position/local", PoseStamped, queue_size=10)
        self.vel_pub = rospy.Publisher("solo_0/mavros/setpoint_velocity/cmd_vel_unstamped", Twist, queue_size=10)

        # === MAVROS 服务 ===
        self.arming_client = rospy.ServiceProxy("solo_0/mavros/cmd/arming", CommandBool)
        self.set_mode_client = rospy.ServiceProxy("solo_0/mavros/set_mode", SetMode)

        self.rate = rospy.Rate(20) # 20Hz 稳定输出
        rospy.loginfo("底层驱动节点已启动，等待主控指令...")

    def state_cb(self, msg):
        self.current_state = msg

    def ctrl_mode_cb(self, msg):
        self.ctrl_mode = msg.data

    def pose_cmd_cb(self, msg):
        self.target_pose = msg

    def vel_cmd_cb(self, msg):
        self.target_vel = msg

    def sys_cmd_cb(self, msg):
        self.sys_cmd = msg.data

    def run(self):
        # 1. 等待飞控连接
        while not rospy.is_shutdown() and not self.current_state.connected:
            rospy.loginfo_throttle(2.0, "等待 PX4 飞控连接...")
            self.rate.sleep()
        rospy.loginfo("PX4 飞控连接成功！")

        # 2. 预热阶段：连续下发零点心跳
        rospy.loginfo("正在进行位置数据预热，发布初始零点流...")
        for _ in range(100):
            if rospy.is_shutdown():
                return
            self.target_pose.header.stamp = rospy.Time.now()
            self.local_pos_pub.publish(self.target_pose)
            self.rate.sleep()
            
        rospy.loginfo("预热完成，等待主控切模式！")
        last_req = rospy.Time.now()

        while not rospy.is_shutdown():
            current_time = rospy.Time.now()

            # 3. 处理解锁与切 OFFBOARD 指令
            if self.sys_cmd == "ARM_AND_OFFBOARD":
                # 只有未解锁或未进 OFFBOARD 时，每隔 2 秒尝试一次原子操作
                if not self.current_state.armed or self.current_state.mode != "OFFBOARD":
                    if (current_time - last_req).to_sec() > 2.0:
                        if self.current_state.mode != "OFFBOARD":
                            rospy.loginfo("尝试切换至 OFFBOARD 模式...")
                            self.set_mode_client(custom_mode="OFFBOARD")
                        
                        if not self.current_state.armed:
                            rospy.loginfo("尝试解锁 (ARM)...")
                            self.arming_client(True)
                            
                        last_req = current_time
            
            # 处理降落指令
            elif self.sys_cmd == "LAND":
                if self.current_state.mode != "AUTO.LAND" and (current_time - last_req).to_sec() > 2.0:
                    self.set_mode_client(custom_mode="AUTO.LAND")
                    last_req = current_time

            # 4. 无间断心跳维持：每轮循环刷新时间戳
            if self.ctrl_mode == "POSE":
                self.target_pose.header.stamp = rospy.Time.now()
                self.target_pose.header.frame_id = "map"
                self.local_pos_pub.publish(self.target_pose)
            elif self.ctrl_mode == "VEL":
                self.vel_pub.publish(self.target_vel)

            self.rate.sleep()

if __name__ == '__main__':
    try:
        driver = UAVDriver()
        driver.run()
    except rospy.ROSInterruptException:
        pass