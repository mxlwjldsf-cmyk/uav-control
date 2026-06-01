#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import numpy as np
import cv2
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped

# 新增全局变量，用于存储从仿真环境中接收到的最新图像
current_frame = None

# 新增ROS图像订阅的回调函数
def image_callback(msg):
    global current_frame
    bridge = CvBridge()
    try:
        current_frame = bridge.imgmsg_to_cv2(msg, "bgr8")
    except Exception as e:
        rospy.logerr(f"Error converting image: {e}")

def main():
    rospy.init_node('vision_target_tracker',anonymous=True)
    image_pub = rospy.Publisher('/camera/image_processed', Image, queue_size=10)# 发布处理后的图像，供调试使用
    target_pub = rospy.Publisher('/target/center', PointStamped, queue_size=10)# 发布目标中心点坐标，供后端驱动使用
    bridge = CvBridge()
    
    # 【核心修改点】订阅由 SDF 模型发出的仿真图像话题，替代 cap = cv2.VideoCapture(0)
    rospy.Subscriber('/solo_0/camera/image_raw', Image, image_callback)

    # 假定标定发现激光点在相机坐标系下坐标为(345,210)
    larser_pixel_x = 320.0
    larser_pixel_y = 240.0

    deadzone = 5
    principal_point_x = 320.0
    principal_point_y = 240.0
    
    MIN_AREA = 500    # 最小面积（排除噪点，根据你的目标大小调整）
    MAX_AREA = 200000  # 最大面积（排除背景大物体）
    lower_red = np.array([0, 90, 40])
    upper_red = np.array([10, 255, 255])
    lower_red2 = np.array([170, 90, 40])
    upper_red2 = np.array([180, 255, 255])
    kernel_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
    kernel_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    rate = rospy.Rate(30)
    
    while not rospy.is_shutdown():
        # 【核心修改点】从全局变量获取最新帧，替代 ret, frame = cap.read()
        global current_frame
        if current_frame is None:
            rate.sleep()
            continue
            
        frame = current_frame.copy()
        
        # ----------- 以下为你原封不动的图像处理逻辑 -----------
        frame_blur = cv2.bilateralFilter(frame, d=9, sigmaColor=75, sigmaSpace=75)
        frame_enhanced = cv2.convertScaleAbs(frame_blur, alpha=1.2, beta=30)
        hsv = cv2.cvtColor(frame_enhanced, cv2.COLOR_BGR2HSV)
        h, s, v = cv2.split(hsv)
        
        # 自适应直方图均衡化，提升暗处细节，避免过曝
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8,8))
        v_eq = clahe.apply(v)
        hsv_eq = cv2.merge((h, s, v_eq))  # 合并增强后的亮度通道
        
        mask1 = cv2.inRange(hsv_eq, lower_red, upper_red)
        mask2 = cv2.inRange(hsv_eq, lower_red2, upper_red2)
        mask = cv2.bitwise_or(mask1, mask2)
        mask = cv2.medianBlur(mask, 5)
        mask = cv2.GaussianBlur(mask, (5,5), 0)
        _, mask = cv2.threshold(mask, 127, 255, cv2.THRESH_BINARY)
        
        kernel_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel_open, iterations=1)
        kernel_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel_close, iterations=2)
        contours, hierarchy = cv2.findContours(mask, cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5,5)), iterations=1)
        valid_contours = []
        for cnt in contours:
            area = cv2.contourArea(cnt)
            # 面积过滤
            if not (MIN_AREA < area < MAX_AREA):
                continue
            (x, y), radius = cv2.minEnclosingCircle(cnt)
            circle_area = np.pi * (radius ** 2)
            if circle_area == 0:
                continue
            circularity_ratio = area / circle_area  
            if circularity_ratio < 0.5:  
                continue
            valid_contours.append(cnt)     
            
        if len(valid_contours) > 0:
            largest_cnt = max(valid_contours, key=cv2.contourArea)
            (cx, cy), radius = cv2.minEnclosingCircle(largest_cnt)
            center = (int(cx), int(cy))
            radius = int(radius)
            point_msg = PointStamped()
            point_msg.header.stamp = rospy.Time.now()
            point_msg.header.frame_id = "camera_link"
            #误差的符号和相机安装有关
            error_x = cx - larser_pixel_x
            error_y = cy - larser_pixel_y
            if abs(error_x)<deadzone:
                error_x = 0
            if abs(error_y)<deadzone:
                error_y = 0
            point_msg.point.x = -error_x
            point_msg.point.y = -error_y

            target_pub.publish(point_msg)
            cv2.drawMarker(frame, (int(larser_pixel_x),int(larser_pixel_y)), (255, 0,0),markerType=cv2.MARKER_CROSS, markerSize=20, thickness=2)
            
        try :
            # 【注意】之前代码里画标记用的是原始img，现统一用处理后的frame变量输出结果
            img_msg = bridge.cv2_to_imgmsg(frame, "bgr8")
            img_msg.header.stamp = rospy.Time.now()
            image_pub.publish(img_msg)    
        except Exception as e:
            rospy.logerr(f"CV Bridge conversion failed: {e}")
            
        rate.sleep()    
        
if __name__ == '__main__':
    main()