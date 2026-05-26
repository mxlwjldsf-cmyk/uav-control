#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import math
from geometry_msgs.msg import PoseStamped, Twist, PointStamped
from std_msgs.msg import String, Bool

class FlightMissionController:
    def __init__(self):
        rospy.init_node('flight_mission_controller', anonymous=True)

        # 无人机当前位姿、视觉目标
        self.current_pose = PoseStamped()
        self.vision_error = PointStamped()
        self.target_detected = False
        self.last_target_time = None 

        # 任务参数
        self.cruise_z = 1.0   # 巡航高度
        self.descend_z = 0.5  # 悬停探测高度
        self.hover_time = 3.0 # 悬停时间

        # === 动态加载速度限制参数 ===
        self.max_vel_xy = rospy.get_param('~max_vel_xy', 0.25)       # 水平最大速度默认 0.25 m/s
        self.max_vel_z_up = rospy.get_param('~max_vel_z_up', 1.0)    # 最大上升速度默认 1 m/s
        self.max_vel_z_dn = rospy.get_param('~max_vel_z_dn', 0.5)    # 最大下降速度默认 0.5 m/s
        rospy.loginfo(f"加载限速参数: 水平={self.max_vel_xy}m/s, 上升={self.max_vel_z_up}m/s, 下降={self.max_vel_z_dn}m/s")

        # 规划航线 (4x4.8m，间距 0.8m，向 Y 轴负半轴，X轴每 0.5m 拆分一个点)
        self.waypoints = self.generate_waypoints(width=3.2, length=4.0, spacing=0.8, margin=0, x_step=0.5)
        self.wp_index = 0
        
        # 返航专属航点队列
        self.return_waypoints = []
        self.return_wp_index = 0

        self.mission_state = "PREPARE"  
        self.has_detected_once = False  

        # === 订阅 === 
        rospy.Subscriber("/solo_0/mavros/local_position/pose", PoseStamped, self.pose_cb)
        rospy.Subscriber("/target/center", PointStamped, self.vision_cb) 

        # === 发布 === 
        self.ctrl_mode_pub = rospy.Publisher("/uav/driver/ctrl_mode", String, queue_size=10)
        self.pose_cmd_pub = rospy.Publisher("/uav/driver/pose_cmd", PoseStamped, queue_size=10)
        self.vel_cmd_pub = rospy.Publisher("/uav/driver/vel_cmd", Twist, queue_size=10)
        self.sys_cmd_pub = rospy.Publisher("/uav/driver/sys_cmd", String, queue_size=10)
        self.buzzer_pub = rospy.Publisher("/drone/buzzer_light", Bool, queue_size=1) 

        self.rate = rospy.Rate(10) 

    def generate_waypoints(self, width, length, spacing, margin=0, x_step=0.5):
        """生成向 Y 轴负半轴覆盖的弓字形航线"""
        wps = []# 存储生成的航点列表
        y = 0.0
        direction = 1
        
        # 计算 X 轴的边界
        min_x = margin                     
        max_x = width - margin             
        
        # 预先计算出单条 X 轴线上的所有 0.5m 间隔点
        x_points = []
        curr_x = min_x
        while curr_x <= max_x + 1e-4: #1e-4中的e是科学计数法表示10的-4次方，即0.0001。这个值被用来处理浮点数比较时的精度问题。 
            x_points.append(curr_x)
            curr_x += x_step
            
        # 如果最后一个间隔点没有刚好压在 max_x 上，强行补全最边缘的点
        if abs(x_points[-1] - max_x) > 1e-4:
            x_points.append(max_x)
        
        while y >= -length:
            if direction == 1:
                for x in x_points:
                    wps.append((x, y))
            else:
                for x in reversed(x_points):
                    wps.append((x, y))
                
            y -= spacing  # 向 Y 轴负半轴推进
            direction *= -1
            
        rospy.loginfo(f"巡逻航线生成完毕，共 {len(wps)} 个航点。")
        return wps

    def pose_cb(self, msg):
        self.current_pose = msg

    def vision_cb(self, msg):
        self.vision_error = msg
        self.target_detected = True
        self.last_target_time = rospy.Time.now()

    def distance_to(self, x, y, z):
        dx = self.current_pose.pose.position.x - x
        dy = self.current_pose.pose.position.y - y
        dz = self.current_pose.pose.position.z - z
        return math.sqrt(dx**2 + dy**2 + dz**2)

    def limit_velocity(self, vx, vy, vz):
        v_xy_magnitude = math.hypot(vx, vy)
        if v_xy_magnitude > self.max_vel_xy:
            scale = self.max_vel_xy / v_xy_magnitude
            vx_limited = vx * scale
            vy_limited = vy * scale
        else:
            vx_limited = vx
            vy_limited = vy

        if vz > self.max_vel_z_up:
            vz_limited = self.max_vel_z_up   
        elif vz < -self.max_vel_z_dn:
            vz_limited = -self.max_vel_z_dn  
        else:
            vz_limited = vz

        return vx_limited, vy_limited, vz_limited

    def send_pose(self, x, y, z):
        self.ctrl_mode_pub.publish(String(data="POSE"))
        pose = PoseStamped()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z
        self.pose_cmd_pub.publish(pose)

    def send_vel(self, vx, vy, vz):
        safe_vx, safe_vy, safe_vz = self.limit_velocity(vx, vy, vz)
        self.ctrl_mode_pub.publish(String(data="VEL"))
        vel = Twist()
        vel.linear.x = safe_vx
        vel.linear.y = safe_vy
        vel.linear.z = safe_vz
        self.vel_cmd_pub.publish(vel)

    def generate_return_waypoints(self, start_x, start_y, target_x=0.0, target_y=0.0, step=0.5):
        """动态生成返航路径上的 0.5m 间隔航点"""
        dist = math.hypot(target_x - start_x, target_y - start_y)
        waypoints = []
        
        if dist < 0.2:
            waypoints.append((target_x, target_y))
        else:
            curr_dist = step
            while curr_dist < dist:
                ratio = curr_dist / dist
                rx = start_x + (target_x - start_x) * ratio
                ry = start_y + (target_y - start_y) * ratio
                waypoints.append((rx, ry))
                curr_dist += step
            waypoints.append((target_x, target_y))
            
        return waypoints

    def run(self):
        hover_start = None
        
        rospy.loginfo("主控节点已注册，等待 1 秒建立通信...")
        rospy.sleep(1.0) 
        
        while rospy.Time.now() == rospy.Time(0):
            rospy.logwarn_throttle(1.0, "等待有效 ROS Time (Sim Time)...")
            rospy.sleep(0.1)

        rospy.loginfo("开始执行飞行状态机...")

        while not rospy.is_shutdown():
            current_time = rospy.Time.now()

            if self.mission_state == "PREPARE":
                self.sys_cmd_pub.publish(String(data="ARM_AND_OFFBOARD"))
                self.send_pose(0, 0, 0)
                rospy.sleep(0.5)
                self.mission_state = "TAKEOFF"

            elif self.mission_state == "TAKEOFF":
                self.send_pose(0, 0, self.cruise_z)
                if self.distance_to(0, 0, self.cruise_z) < 0.1:
                    rospy.loginfo("起飞完成，进入巡逻")
                    self.mission_state = "PATROL"

            # 根据视觉反馈动态切换状态机
            elif self.mission_state == "PATROL":
                if self.target_detected and self.last_target_time is not None:
                    if (current_time - self.last_target_time).to_sec() < 1.0 and not self.has_detected_once:
                        rospy.loginfo("发现火源探测点！切入视觉对准。")
                        self.mission_state = "ALIGN"
                        continue

                # 按照预设航线巡逻
                if self.wp_index < len(self.waypoints):
                    wp_x, wp_y = self.waypoints[self.wp_index]
                    self.send_pose(wp_x, wp_y, self.cruise_z)
                    
                    if self.distance_to(wp_x, wp_y, self.cruise_z) < 0.1:
                        self.wp_index += 1
                        rospy.loginfo(f"到达巡逻航点 {self.wp_index}/{len(self.waypoints)} -> 坐标({wp_x:.2f}, {wp_y:.2f})")
                else:
                    # 巡航结束，生成返航航点
                    rospy.loginfo("区域覆盖完毕，规划返航航点...")
                    curr_x = self.current_pose.pose.position.x
                    curr_y = self.current_pose.pose.position.y
                    self.return_waypoints = self.generate_return_waypoints(curr_x, curr_y, target_x=0.0, target_y=0.0, step=0.5)
                    self.return_wp_index = 0
                    self.mission_state = "RETURN"

            elif self.mission_state == "ALIGN":
                err_x = self.vision_error.point.x
                err_y = self.vision_error.point.y
                
                kp = 0.002
                vx = kp * err_y  
                vy = kp * err_x  
                
                self.send_vel(vx, vy, 0.0)

                if abs(err_x) < 5 and abs(err_y) < 5:
                    rospy.loginfo("对准完成，开始下降。")
                    self.current_align_x = self.current_pose.pose.position.x
                    self.current_align_y = self.current_pose.pose.position.y
                    self.mission_state = "DESCEND"

            elif self.mission_state == "DESCEND":
                self.send_pose(self.current_align_x, self.current_align_y, self.descend_z)
                if abs(self.current_pose.pose.position.z - self.descend_z) < 0.15:
                    rospy.loginfo("到达探测高度，悬停并报警")
                    hover_start = current_time
                    self.mission_state = "HOVER"

            elif self.mission_state == "HOVER":
                self.send_pose(self.current_align_x, self.current_align_y, self.descend_z)
                self.buzzer_pub.publish(Bool(True))  
                
                if (current_time - hover_start).to_sec() >= self.hover_time:
                    rospy.loginfo("探测完毕，拉升恢复高度。")
                    self.buzzer_pub.publish(Bool(False)) 
                    self.has_detected_once = True
                    self.mission_state = "ASCEND"

            elif self.mission_state == "ASCEND":
                self.send_pose(self.current_align_x, self.current_align_y, self.cruise_z)
                if abs(self.current_pose.pose.position.z - self.cruise_z) < 0.15:
                    rospy.loginfo("恢复巡航高度，继续航线")
                    self.mission_state = "PATROL"

            elif self.mission_state == "RETURN":
                # 按 0.5m 间隔逐个打卡返航
                if self.return_wp_index < len(self.return_waypoints):
                    rx, ry = self.return_waypoints[self.return_wp_index]
                    self.send_pose(rx, ry, self.cruise_z)
                    
                    if self.distance_to(rx, ry, self.cruise_z) < 0.1:
                        self.return_wp_index += 1
                        rospy.loginfo(f"返航打卡... {self.return_wp_index}/{len(self.return_waypoints)} -> ({rx:.2f}, {ry:.2f})")
                else:
                    # ====== 关键修改部分：降落前判断高度 ======
                    # 到达起飞点上方，开始下放高度到贴近地面 (设定为 0.2m)
                    self.send_pose(0, 0, 0.2) 
                    
                    # 只有当实际高度低于 0.3 米时，才切换底层 LAND 模式
                    if self.current_pose.pose.position.z < 0.3:
                        rospy.loginfo("已平稳下降至 0.3m 以下，启动底层降落模式 (LAND)！")
                        self.sys_cmd_pub.publish(String(data="LAND"))
                        self.mission_state = "END"
                    else:
                        rospy.loginfo_throttle(1.0, f"正在贴地飞行降落中... 当前高度: {self.current_pose.pose.position.z:.2f}m")

            elif self.mission_state == "END":
                pass 

            self.rate.sleep()

if __name__ == '__main__':
    try:
        mission = FlightMissionController()
        mission.run()
    except rospy.ROSInterruptException:
        pass