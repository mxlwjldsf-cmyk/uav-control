#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped

class OdomToVisionNode:
    def __init__(self):
        # 初始化 ROS 节点
        rospy.init_node('odom_to_vision_relay', anonymous=True)

        # 参数设置：目标发布频率
        # FAST_LIO2 的输出频率往往高达 100Hz，但这会塞满串口带宽并让飞控 CPU 过载。
        # 飞控 EKF 融合视觉数据通常只需要 30Hz - 50Hz，这里默认设为 30Hz。
        self.target_freq = rospy.get_param('~target_freq', 30.0)
        self.pub_interval = rospy.Duration(1.0 / self.target_freq)
        self.last_pub_time = rospy.Time.now()

        # 订阅 FAST_LIO2 的里程计话题
        # 注意：你需要根据实际情况确认话题名。有时 FAST_LIO 默认发布在 /Odometry
        self.odom_sub = rospy.Subscriber('/Fast_LIO/odometry', Odometry, self.odom_callback, queue_size=10)

        # 发布 MAVROS 需要的位姿话题
        self.vision_pub = rospy.Publisher('/mavros/vision_pose/pose', PoseStamped, queue_size=10)

        rospy.loginfo("【坐标转换节点启动】正在监听 FAST_LIO 话题，降频至 30Hz 发送给 MAVROS...")

    def odom_callback(self, msg):
        current_time = rospy.Time.now()

        # 降频逻辑：如果距离上次发布的时间太短，则直接跳过，不发送
        if current_time - self.last_pub_time < self.pub_interval:
            return

        self.last_pub_time = current_time

        # 实例化一个 PoseStamped 消息
        vision_msg = PoseStamped()

        # 【核心细节 1：时间戳】
        # 必须原封不动地把 FAST_LIO 算出来的时间戳传给 MAVROS。
        # 如果你这里用了 rospy.Time.now()，飞控的 EKF 会因为时间不同步（延迟）而拒绝融合数据！
        vision_msg.header.stamp = msg.header.stamp 
        vision_msg.header.frame_id = "map" # 告诉飞控，这个坐标是基于全局 map 坐标系的

        # 【核心细节 2：数据提取】
        # Odometry 消息结构比较深 (msg.pose.pose)，而 PoseStamped 比较浅 (msg.pose)
        # 提取 x, y, z 位置
        vision_msg.pose.position.x = msg.pose.pose.position.x
        vision_msg.pose.position.y = msg.pose.pose.position.y
        vision_msg.pose.position.z = msg.pose.pose.position.z

        # 提取 四元数 姿态 (x, y, z, w)
        vision_msg.pose.orientation.x = msg.pose.pose.orientation.x
        vision_msg.pose.orientation.y = msg.pose.pose.orientation.y
        vision_msg.pose.orientation.z = msg.pose.pose.orientation.z
        vision_msg.pose.orientation.w = msg.pose.pose.orientation.w

        # 发布转换后的消息
        self.vision_pub.publish(vision_msg)

if __name__ == '__main__':
    try:
        node = OdomToVisionNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.logwarn("坐标转换节点已关闭")