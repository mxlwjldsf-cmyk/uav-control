#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import math
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String, Bool
from mavros_msgs.msg import State

class InspectionMissionController:
    def __init__(self):
        rospy.init_node('inspection_mission_controller', anonymous=True)

        self.current_pose = PoseStamped()
        self.mavros_state = State()  # 初始化飞控状态变量
        self.wp_index = 0
        self.mission_state = "PREPARE"  
        self.scan_start_time = None
        self.hold_start_time = None 

        # 偏航角定义 (弧度)
        self.YAW_AC = 0.0      
        self.YAW_BD = math.pi  
        YAW_CCW_90 = math.pi / 2.0 

        # 坐标常量定义
        X_A, X_B, X_C, X_D = 0, 1.50, 2.00, 3.50
        Y_TOP, Y_MID, Y_BOT, Y_SAFE = 1.75, 1.25, 0.75, -0.20  
        Z_HIGH, Z_LOW, Z_CRUISE = 1.2, 0.8, 1.4
        X_LAND, Y_LAND = 3.50, 2.50

        # === 航点列 ===
        self.waypoints = [
            (0.0, 0.0, Z_CRUISE, self.YAW_AC, "TAKEOFF_POINT", False),
            (X_A, 0.0, Z_CRUISE, self.YAW_AC, "APPROACH_A", False),

            # A面扫描: A3->A2->A1->A4->A5->A6
            (X_A, Y_BOT-0.05, Z_HIGH, self.YAW_AC, "A3", True),
            (X_A, Y_MID, Z_HIGH, self.YAW_AC, "A2", True),
            (X_A, Y_TOP, Z_HIGH, self.YAW_AC, "A1", True),
            (X_A, Y_TOP, Z_LOW,  self.YAW_AC, "A4", True),
            (X_A, Y_MID, Z_LOW,  self.YAW_AC, "A5", True),
            (X_A, Y_BOT, Z_LOW,  self.YAW_AC, "A6", True),

            # A -> B 逆时针掉头
            (X_A, Y_SAFE, Z_LOW, self.YAW_AC, "TRANS_A_B_1", False),            
            (X_A, Y_SAFE, Z_LOW, YAW_CCW_90, "TRANS_A_B_ROT_90", False),   
            (X_A, Y_SAFE, Z_LOW, self.YAW_BD, "TRANS_A_B_ROT_180", False),  
            (X_B, Y_SAFE, Z_LOW, self.YAW_BD, "TRANS_A_B_2", False),            

            # B面扫描: B4->B5->B6->B3->B2->B1
            (X_B, Y_BOT-0.05, Z_LOW,  self.YAW_BD, "B4", True),
            (X_B, Y_MID, Z_LOW,  self.YAW_BD, "B5", True),
            (X_B, Y_TOP, Z_LOW,  self.YAW_BD, "B6", True),
            (X_B, Y_TOP, Z_HIGH, self.YAW_BD, "B3", True),
            (X_B, Y_MID, Z_HIGH, self.YAW_BD, "B2", True),
            (X_B, Y_BOT, Z_HIGH, self.YAW_BD, "B1", True),

            # 过渡 B -> C
            (1.75, Y_BOT, Z_HIGH, self.YAW_BD, "C3", True),
            (1.75, Y_BOT, Z_HIGH, self.YAW_AC, "C3", True),
            (X_C , Y_BOT, Z_HIGH, self.YAW_AC, "C3", True),
            
            # C面扫描: C3->C2->C1->C4->C5->C6
            (X_C, Y_MID, Z_HIGH, self.YAW_AC, "C2", True),
            (X_C, Y_TOP, Z_HIGH, self.YAW_AC, "C1", True),
            (X_C, Y_TOP, Z_LOW,  self.YAW_AC, "C4", True),
            (X_C, Y_MID, Z_LOW,  self.YAW_AC, "C5", True),
            (X_C, Y_BOT, Z_LOW,  self.YAW_AC, "C6", True),

            # C -> D 逆时针掉头
            (X_C, Y_SAFE, Z_LOW, self.YAW_AC, "TRANS_C_D_1", False),           
            (X_C, Y_SAFE, Z_LOW, YAW_CCW_90, "TRANS_C_D_ROT_90", False),  
            (X_C, Y_SAFE, Z_LOW, self.YAW_BD, "TRANS_C_D_ROT_180", False), 
            (X_D, Y_SAFE, Z_LOW, self.YAW_BD, "TRANS_C_D_2", False),           

            # D面扫描: D4->D5->D6->D3->D2->D1
            (X_D, Y_BOT-0.05, Z_LOW,  self.YAW_BD, "D4", True),
            (X_D, Y_MID, Z_LOW,  self.YAW_BD, "D5", True),
            (X_D, Y_TOP, Z_LOW,  self.YAW_BD, "D6", True),
            (X_D, Y_TOP, Z_HIGH, self.YAW_BD, "D3", True),
            (X_D, Y_MID, Z_HIGH, self.YAW_BD, "D2", True),
            (X_D, Y_BOT, Z_HIGH, self.YAW_BD, "D1", True),

            # 返航降落前置点
            (X_D, Y_BOT, Z_CRUISE, self.YAW_BD, "RETURN_CLIMB", False),
            (X_LAND, Y_LAND, Z_CRUISE, self.YAW_BD, "ABOVE_LANDING_PAD", False)
        ]

        # 订阅与发布
        rospy.Subscriber("/iris_0/mavros/state", State, lambda msg: setattr(self, 'mavros_state', msg))
        rospy.Subscriber("/iris_0/mavros/local_position/pose", PoseStamped, lambda msg: setattr(self, 'current_pose', msg))
        self.pose_cmd_pub = rospy.Publisher("/uav/driver/pose_cmd", PoseStamped, queue_size=10)
        self.sys_cmd_pub = rospy.Publisher("/uav/driver/sys_cmd", String, queue_size=10)
        self.light_pub = rospy.Publisher("/drone/light", Bool, queue_size=1) 
        self.rate = rospy.Rate(10) 

    def is_waypoint_reached(self, tx, ty, tz, xy_tol=0.18, z_tol=0.12):
        dx = self.current_pose.pose.position.x - tx
        dy = self.current_pose.pose.position.y - ty
        dz = self.current_pose.pose.position.z - tz
        return (math.hypot(dx, dy) <= xy_tol) and (abs(dz) <= z_tol)

    def send_pose(self, x, y, z, yaw): 
        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        self.pose_cmd_pub.publish(pose)

    def run(self):
        rospy.sleep(1.0) 
        rospy.loginfo("主控节点启动...")

        while not rospy.is_shutdown():
            current_time = rospy.Time.now()

            # 1. 准备/解锁起飞阶段
            if self.mission_state == "PREPARE":
                # 1. 持续发送零点心跳数据，维持 Offboard 使能
                self.send_pose(0, 0, 0, 0)
    
                # 2. 发送解锁和切 Offboard 请求
                self.sys_cmd_pub.publish(String(data="ARM_AND_OFFBOARD"))
    
                # 3. 严谨判断：只要飞控真的解锁了，且模式变成了 OFFBOARD，就立刻切入 NAVIGATING！
                if self.mavros_state.armed and self.mavros_state.mode == "OFFBOARD":
                    rospy.loginfo("无人机已成功解锁并切入 OFFBOARD，开始执行起飞航线！")
                    self.mission_state = "NAVIGATING"

            # 2. 巡航盘点阶段
            elif self.mission_state == "NAVIGATING":
                if self.wp_index < len(self.waypoints):
                    tx, ty, tz, tyaw, name, is_scan = self.waypoints[self.wp_index]
                    self.send_pose(tx, ty, tz, tyaw)
                    
                    if self.is_waypoint_reached(tx, ty, tz):
                        if self.hold_start_time is None:
                            self.hold_start_time = current_time
                        elif (current_time - self.hold_start_time).to_sec() >= 1.0:
                            self.hold_start_time = None
                            if is_scan:
                                rospy.loginfo(f"到达识别点 [{name}]，开始扫描...")
                                self.mission_state = "SCANNING_WAIT"
                                self.scan_start_time = None
                            else:
                                rospy.loginfo(f"经过航点 [{name}]")
                                self.wp_index += 1
                    else:
                        self.hold_start_time = None

                else:
                    # 3. 降落阶段
                    X_PAD, Y_PAD = 3.50, 2.50
                    curr_x = self.current_pose.pose.position.x
                    curr_y = self.current_pose.pose.position.y
                    curr_z = self.current_pose.pose.position.z

                    if math.hypot(curr_x - X_PAD, curr_y - Y_PAD) > 0.12:
                        self.send_pose(X_PAD, Y_PAD, 1.4, self.YAW_BD)
                    else:
                        self.send_pose(X_PAD, Y_PAD, 0.20, self.YAW_BD)
                        if curr_z <= 0.25:
                            rospy.loginfo("达到预定降落高度，触发 LAND 指令！")
                            self.sys_cmd_pub.publish(String(data="LAND"))
                            self.mission_state = "END"

            # 4. 二维码拍照等待阶段
            elif self.mission_state == "SCANNING_WAIT":
                tx, ty, tz, tyaw, name, _ = self.waypoints[self.wp_index]
                self.send_pose(tx, ty, tz, tyaw)

                if self.scan_start_time is None:
                    self.scan_start_time = current_time
                    self.light_pub.publish(Bool(True)) 
                    rospy.loginfo(f"点亮照准灯识别 {name}")

                elif (current_time - self.scan_start_time).to_sec() >= 0.5:
                    self.light_pub.publish(Bool(False)) 
                    self.scan_start_time = None
                    self.wp_index += 1  
                    self.mission_state = "NAVIGATING"

            elif self.mission_state == "END":
                pass 

            self.rate.sleep()

if __name__ == '__main__':
    try:
        InspectionMissionController().run()
    except rospy.ROSInterruptException:
        pass