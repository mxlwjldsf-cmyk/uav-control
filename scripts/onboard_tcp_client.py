#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import socket
import json
import threading
import time
from std_msgs.msg import String

class OnboardTCPClient:
    def __init__(self):
        # 初始化 ROS 节点
        rospy.init_node('onboard_tcp_client_node', anonymous=True)
        
        # 从 ROS 参数服务器获取地面站的 IP 和端口 (请确保修改为地面站真实IP)
        self.gs_ip = rospy.get_param("~ground_station_ip", "10.51.33.25") 
        self.gs_port = rospy.get_param("~ground_station_port", 8080)
        
        self.tcp_client = None
        self.is_connected = False
        
        # 启动后台守护线程，专门负责维护TCP断线重连
        self.conn_thread = threading.Thread(target=self.maintain_connection, daemon=True)
        self.conn_thread.start()

        rospy.loginfo("机载 TCP 通讯节点已启动，准备连接地面站...")

        # ==========================================
        # 订阅视觉与主控节点的 ROS 话题
        # 统一约定使用 std_msgs/String 类型传输字符串
        # ==========================================
        
        # 1. 遍历盘点结果 (格式: "货物编号,坐标" -> 例如 "5,A2")
        rospy.Subscriber("/vision/traverse_inventory", String, self.cb_traverse_inventory)
        
        # 2. 定向盘点：起飞前识别目标 (格式: "货物编号" -> 例如 "12")
        rospy.Subscriber("/vision/target_init", String, self.cb_target_init)
        
        # 3. 定向盘点：航线规划图 (格式: JSON数组字符串 -> 例如 "[[20,100], [150,100]]")
        rospy.Subscriber("/control/route_plan", String, self.cb_route_plan)

        # 4. 定向盘点：到达目标后的结果 (格式: "货物编号,坐标" -> 例如 "12,C4")
        rospy.Subscriber("/vision/target_result", String, self.cb_target_result)

    # ================= TCP 网络通讯 =================

    def maintain_connection(self):
        """保持与地面站的TCP连接，断线自动重连"""
        while not rospy.is_shutdown():
            if not self.is_connected:
                try:
                    self.tcp_client = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                    # 设置超时时间，避免长时间阻塞
                    self.tcp_client.settimeout(3.0) 
                    self.tcp_client.connect((self.gs_ip, self.gs_port))
                    self.tcp_client.settimeout(None) # 连接成功后恢复阻塞模式
                    self.is_connected = True
                    rospy.loginfo(f"【成功】已连接到地面站: {self.gs_ip}:{self.gs_port}")
                except Exception as e:
                    rospy.logwarn(f"无法连接地面站，3秒后重试... ({e})")
                    time.sleep(3)
            else:
                time.sleep(1)

    def send_json(self, data_dict):
        """将字典转为JSON并发送，自动添加换行符防粘包"""
        if self.is_connected and self.tcp_client:
            try:
                # 序列化为JSON，并添加 \n 分隔符与地面站的 split('\n') 对应
                json_str = json.dumps(data_dict) + '\n'
                self.tcp_client.sendall(json_str.encode('utf-8'))
                rospy.logdebug(f"已发送: {json_str.strip()}")
            except Exception as e:
                rospy.logerr(f"发送失败，连接已断开: {e}")
                self.is_connected = False
                if self.tcp_client:
                    self.tcp_client.close()
        else:
            rospy.logwarn_throttle(2, "数据未发送：当前未连接到地面站！")

    # ================= 话题回调函数 =================

    def cb_traverse_inventory(self, msg):
        """处理: 遍历盘点数据"""
        try:
            parts = msg.data.split(',')
            if len(parts) == 2:
                payload = {
                    "type": "INVENTORY_RESULT",
                    "id": int(parts[0].strip()),
                    "position": parts[1].strip()
                }
                self.send_json(payload)
        except Exception as e:
            rospy.logerr(f"遍历盘点数据解析失败: {e}")

    def cb_target_init(self, msg):
        """处理: 定向盘点 - 初始目标"""
        try:
            payload = {
                "type": "TARGET_INIT",
                "id": int(msg.data.strip())
            }
            self.send_json(payload)
        except Exception as e:
            rospy.logerr(f"初始目标数据解析失败: {e}")

    def cb_route_plan(self, msg):
        """处理: 定向盘点 - 航点规划"""
        try:
            waypoints = json.loads(msg.data)
            payload = {
                "type": "ROUTE_PLAN",
                "waypoints": waypoints
            }
            self.send_json(payload)
        except Exception as e:
            rospy.logerr(f"航线数据解析失败: {e}")

    def cb_target_result(self, msg):
        """处理: 定向盘点 - 最终结果"""
        try:
            parts = msg.data.split(',')
            if len(parts) == 2:
                payload = {
                    "type": "TARGET_RESULT",
                    "id": int(parts[0].strip()),
                    "position": parts[1].strip()
                }
                self.send_json(payload)
        except Exception as e:
            rospy.logerr(f"定向结果数据解析失败: {e}")

if __name__ == '__main__':
    try:
        node = OnboardTCPClient()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass