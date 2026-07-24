#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import math
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import String, Bool

class InspectionMissionController:
    def __init__(self):
        rospy.init_node('inspection_mission_controller', anonymous=True)

        self.current_pose = PoseStamped()
        
        # 记录当前航点索引和状态
        self.wp_index = 0
        self.mission_state = "PREPARE"  
        self.scan_start_time = None

        # 偏航角定义 (弧度)
        self.YAW_FACE_AC = 0.0      # 面向 +X 方向 (看A面和C面)
        self.YAW_FACE_BD = 3.14159  # 面向 -X 方向 (看B面和D面)

        # 坐标常量定义
        X_A = 0.25
        X_B = 1.25
        X_C = 2.25
        X_D = 3.25

        # === Y 轴反向修改处 ===
        # 原来在 Y 负半轴的货架位置，现在全部变为 Y 正半轴 (+0.75, +1.25, +1.75)
        Y_TOP = 1.75
        Y_MID = 1.25
        Y_BOT = 0.75
        
        # 绕过底部红杆(Y=0.25)的 35cm 安全走廊 Y 坐标 (向下方退让变为 -0.10)
        Y_SAFE = -0.10  

        Z_HIGH = 1.2
        Z_LOW = 0.8
        Z_CRUISE = 1.5

        # 降落点坐标 (X=3.5, Y=+2.5)
        X_LAND = 3.50
        Y_LAND = 2.50

        # === 严格按照指定顺序的航点列 (Y 轴符号已调换) ===
        self.waypoints = [
            (0.0, 0.0, Z_CRUISE, self.YAW_FACE_AC, "TAKEOFF_POINT", False),
            (X_A, 0.0, Z_CRUISE, self.YAW_FACE_AC, "APPROACH_A", False),

            # A面扫描: A3->A2->A1->A4->A5->A6
            (X_A, Y_BOT, Z_HIGH, self.YAW_FACE_AC, "A3", True),
            (X_A, Y_MID, Z_HIGH, self.YAW_FACE_AC, "A2", True),
            (X_A, Y_TOP, Z_HIGH, self.YAW_FACE_AC, "A1", True),
            (X_A, Y_TOP, Z_LOW,  self.YAW_FACE_AC, "A4", True),
            (X_A, Y_MID, Z_LOW,  self.YAW_FACE_AC, "A5", True),
            (X_A, Y_BOT, Z_LOW,  self.YAW_FACE_AC, "A6", True),

            # 掉头过渡 A -> B (退至 Y=-0.10 安全区绕过下方红杆)
            (X_A, Y_SAFE, Z_LOW, self.YAW_FACE_AC, "TRANS_A_B_1", False),
            (X_B, Y_SAFE, Z_LOW, self.YAW_FACE_BD, "TRANS_A_B_2", False),

            # B面扫描: B4->B5->B6->B3->B2->B1
            (X_B, Y_BOT, Z_LOW,  self.YAW_FACE_BD, "B4", True),
            (X_B, Y_MID, Z_LOW,  self.YAW_FACE_BD, "B5", True),
            (X_B, Y_TOP, Z_LOW,  self.YAW_FACE_BD, "B6", True),
            (X_B, Y_TOP, Z_HIGH, self.YAW_FACE_BD, "B3", True),
            (X_B, Y_MID, Z_HIGH, self.YAW_FACE_BD, "B2", True),
            (X_B, Y_BOT, Z_HIGH, self.YAW_FACE_BD, "B1", True),

            # 过渡 B -> C (直接跨越)
            (X_C, Y_BOT, Z_HIGH, self.YAW_FACE_AC, "C3", True),
            
            # C面扫描: C3->C2->C1->C4->C5->C6
            (X_C, Y_MID, Z_HIGH, self.YAW_FACE_AC, "C2", True),
            (X_C, Y_TOP, Z_HIGH, self.YAW_FACE_AC, "C1", True),
            (X_C, Y_TOP, Z_LOW,  self.YAW_FACE_AC, "C4", True),
            (X_C, Y_MID, Z_LOW,  self.YAW_FACE_AC, "C5", True),
            (X_C, Y_BOT, Z_LOW,  self.YAW_FACE_AC, "C6", True),

            # 掉头过渡 C -> D (退至 Y=-0.10 安全区绕过下方红杆)
            (X_C, Y_SAFE, Z_LOW,  self.YAW_FACE_AC, "TRANS_C_D_1", False),
            (X_D, Y_SAFE, Z_HIGH, self.YAW_FACE_BD, "TRANS_C_D_2", False),

            # D面扫描: D1->D2->D3->D6->D5->D4
            (X_D, Y_BOT, Z_HIGH, self.YAW_FACE_BD, "D1", True),
            (X_D, Y_MID, Z_HIGH, self.YAW_FACE_BD, "D2", True),
            (X_D, Y_TOP, Z_HIGH, self.YAW_FACE_BD, "D3", True),
            (X_D, Y_TOP, Z_LOW,  self.YAW_FACE_BD, "D6", True),
            (X_D, Y_MID, Z_LOW,  self.YAW_FACE_BD, "D5", True),
            (X_D, Y_BOT, Z_LOW,  self.YAW_FACE_BD, "D4", True),

            # 返航降落
            (X_D, Y_BOT,  Z_CRUISE, self.YAW_FACE_BD, "RETURN_CLIMB", False),
            (X_LAND, Y_LAND, Z_CRUISE, 0.0, "ABOVE_LANDING_PAD", False)
        ]

        rospy.Subscriber("/solo_0/mavros/local_position/pose", PoseStamped, self.pose_cb)
        self.ctrl_mode_pub = rospy.Publisher("/uav/driver/ctrl_mode", String, queue_size=10)
        self.pose_cmd_pub = rospy.Publisher("/uav/driver/pose_cmd", PoseStamped, queue_size=10)
        self.sys_cmd_pub = rospy.Publisher("/uav/driver/sys_cmd", String, queue_size=10)
        self.light_pub = rospy.Publisher("/drone/light", Bool, queue_size=1) 
        self.rate = rospy.Rate(10) 

    def pose_cb(self, msg):
        self.current_pose = msg

    def distance_to(self, x, y, z):
        dx = self.current_pose.pose.position.x - x
        dy = self.current_pose.pose.position.y - y
        dz = self.current_pose.pose.position.z - z
        return math.sqrt(dx**2 + dy**2 + dz**2)

    def send_pose(self, x, y, z, yaw): 
        self.ctrl_mode_pub.publish(String(data="POSE"))
        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z
        
        # 确保四元数在全零时合法 (w=1.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        
        self.pose_cmd_pub.publish(pose)

    def run(self):
        rospy.sleep(1.0) 
        rospy.loginfo("开始执行遍历盘点任务...")

        while not rospy.is_shutdown():
            current_time = rospy.Time.now()

            if self.mission_state == "PREPARE":
                # 先持续下发 20 次初始位置，覆盖底层 driver 消息
                for _ in range(20):
                    self.send_pose(0, 0, 0, 0)
                    rospy.sleep(0.05) 
                
                self.sys_cmd_pub.publish(String(data="ARM_AND_OFFBOARD"))
                rospy.loginfo("请求解锁并切入 OFFBOARD，准备起飞...")
                self.mission_state = "NAVIGATING"

            elif self.mission_state == "NAVIGATING":
                if self.wp_index < len(self.waypoints):
                    tx, ty, tz, tyaw, name, is_scan = self.waypoints[self.wp_index]
                    self.send_pose(tx, ty, tz, tyaw)
                    
                    if self.distance_to(tx, ty, tz) < 0.15:
                        if is_scan:
                            rospy.loginfo(f"到达识别点 [{name}]，开始识别...")
                            self.mission_state = "SCANNING_WAIT"
                            self.scan_start_time = None
                        else:
                            rospy.loginfo(f"经过航点 [{name}]")
                            self.wp_index += 1
                else:
                    if self.current_pose.pose.position.z > 0.5:
                        self.send_pose(3.50, 2.50, 0.2, 0.0) # Y 变为 +2.50
                    else:
                        rospy.loginfo("已平稳下降，发送降落指令！")
                        self.sys_cmd_pub.publish(String(data="LAND"))
                        self.mission_state = "END"

            elif self.mission_state == "SCANNING_WAIT":
                tx, ty, tz, tyaw, name, _ = self.waypoints[self.wp_index]
                self.send_pose(tx, ty, tz, tyaw)

                if self.scan_start_time is None:
                    self.scan_start_time = current_time
                    self.light_pub.publish(Bool(True)) 
                    rospy.loginfo(f"已点亮激光笔照准 {name} 二维码")

                elif (current_time - self.scan_start_time).to_sec() >= 0.5:
                    self.light_pub.publish(Bool(False)) 
                    rospy.loginfo(f"点 {name} 盘点完成，前往下一处。")
                    self.scan_start_time = None
                    self.wp_index += 1
                    self.mission_state = "NAVIGATING"

            elif self.mission_state == "END":
                pass 

            self.rate.sleep()

if __name__ == '__main__':
    try:
        mission = InspectionMissionController()
        mission.run()
    except rospy.ROSInterruptException:
        pass