#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped

class GazeboOdomRelay:
    def __init__(self):
        rospy.init_node('gazebo_odom_relay')
        # 订阅 Gazebo 仿真中无人机的真实状态话题（根据你的模型修改话题名，通常为 /mavros/local_position/odom 或 /gazebo/model_states）
        # 这里以 MAVROS 直接从 Gazebo 拿到的真实里程计为例：
        self.sub = rospy.Subscriber('/mavros/local_position/odom', Odometry, self.callback)
        self.pub = rospy.Publisher('/mavros/vision_pose/pose', PoseStamped, queue_size=10)
        [span_1](start_span)self.rate = rospy.Rate(30) # 保持 30Hz 发送频率[span_1](end_span)

    def callback(self, msg):
        vision_msg = PoseStamped()
        [span_2](start_span)vision_msg.header.stamp = msg.header.stamp  # 保持时间戳同步[span_2](end_span)
        [span_3](start_span)vision_msg.header.frame_id = "map"[span_3](end_span)
        
        # [span_4](start_span)提取位置和姿态[span_4](end_span)
        [span_5](start_span)vision_msg.pose.position = msg.pose.pose.position[span_5](end_span)
        [span_6](start_span)vision_msg.pose.orientation = msg.pose.pose.orientation[span_6](end_span)
        
        self.pub.publish(vision_msg)

if __name__ == '__main__':
    node = GazeboOdomRelay()
    rospy.spin()
