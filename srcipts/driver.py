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

        # 飞控状态
        self.current_state = State()
        
        # 接收主控指令的变量
        self.ctrl_mode = "POSE"  # 默认位置控制模式 ("POSE" 或 "VEL")
        self.target_pose = PoseStamped()
        self.target_vel = Twist()
        self.sys_cmd = "IDLE"    # 系统指令

        # 初始化一个安全的默认位置 (原点，地面)
        self.target_pose.pose.position.z = 0.0

        # === 订阅 MAVROS 和 主控话题 ===
        rospy.Subscriber("risi_0/mavros/state", State, self.state_cb)
        rospy.Subscriber("uav/driver/ctrl_mode", String, self.ctrl_mode_cb)
        rospy.Subscriber("uav/driver/pose_cmd", PoseStamped, self.pose_cmd_cb)
        rospy.Subscriber("uav/driver/vel_cmd", Twist, self.vel_cmd_cb)
        rospy.Subscriber("uav/driver/sys_cmd", String, self.sys_cmd_cb)

        # === 发布到 MAVROS 的话题 ===
        self.local_pos_pub = rospy.Publisher("risi_0/mavros/setpoint_position/local", PoseStamped, queue_size=10)
        self.vel_pub = rospy.Publisher("risi_0/mavros/setpoint_velocity/cmd_vel_unstamped", Twist, queue_size=10)

        # === MAVROS 服务 ===
        self.arming_client = rospy.ServiceProxy("risi_0/mavros/cmd/arming", CommandBool)
        self.set_mode_client = rospy.ServiceProxy("risi_0/mavros/set_mode", SetMode)

        self.rate = rospy.Rate(20)  # Offboard 要求 > 2Hz，设为 20Hz
        rospy.loginfo("底层驱动节点已启动，等待主控指令...")

    # --- 回调函数 ---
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
        # 等待飞控连接
        while not rospy.is_shutdown() and not self.current_state.connected:
            self.rate.sleep()
        rospy.loginfo("飞控已连接！")

        rospy.loginfo("正在进行位置数据预热，发布初始零点流...")
        
        # 实例化一个临时的预热位置消息（0, 0, 0）
        warmup_pose = PoseStamped()
        warmup_pose.header.frame_id = "map"
        warmup_pose.pose.position.x = 0.0
        warmup_pose.pose.position.y = 0.0
        warmup_pose.pose.position.z = 0.0
        warmup_pose.pose.orientation.w = 1.0

        for i in range(100):
            if rospy.is_shutdown():
                return
            warmup_pose.header.stamp = rospy.Time.now()
            self.local_pos_pub.publish(warmup_pose)
            self.rate.sleep()
            
        rospy.loginfo("位置预热完成，允许主控介入控制。")

        last_req = rospy.Time.now()

        while not rospy.is_shutdown():
            current_time = rospy.Time.now()

            # 处理系统级指令 (解锁与切换 Offboard)
            if self.sys_cmd == "ARM_AND_OFFBOARD":

                if current_time - last_req > rospy.Duration(2.0): # 缩短到2秒判断一次，响应更快
                    if self.current_state.mode != "OFFBOARD":
                        self.set_mode_client(custom_mode="OFFBOARD")
                        rospy.loginfo("切换到 OFFBOARD 模式...")
                    if not self.current_state.armed:
                        self.arming_client(True)
                    last_req = current_time
            
            # 处理降落指令
            elif self.sys_cmd == "LAND":
                if self.current_state.mode != "AUTO.LAND" and (current_time - last_req > rospy.Duration(3.0)): # 时间大于3秒是为了避免频繁发送降落指令，给飞控足够的时间响应
                    self.set_mode_client(custom_mode="AUTO.LAND")
                    last_req = current_time

            # 维持心跳：根据控制模式持续下发指令
            if self.ctrl_mode == "POSE":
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
