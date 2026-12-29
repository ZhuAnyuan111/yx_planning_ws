#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rospy
import math
import numpy as np
from std_msgs.msg import Header
from base_imu_transfer_mode1.msg import imu_syd

class ImuSinGenerator:
    def __init__(self):
        rospy.init_node('imu_sin_generator', log_level=rospy.INFO)
        
        # 从参数服务器获取配置
        self.frequency = rospy.get_param("~frequency", 50.0)  # 默认50Hz
        self.frame_id = rospy.get_param("~frame_id", "imu_link")
        
        # 正弦波参数配置
        self.roll = {
            'amplitude': rospy.get_param("~roll/amplitude", 0.3),  # rad
            'frequency': rospy.get_param("~roll/frequency", 0.5)   # Hz
        }
        
        self.pitch = {
            'amplitude': rospy.get_param("~pitch/amplitude", 0.5), # rad
            'frequency': rospy.get_param("~pitch/frequency", 0.8)  # Hz
        }
        
        self.lin_acc_x = {
            'amplitude': rospy.get_param("~lin_acc_x/amplitude", 2.0), # m/s²
            'frequency': rospy.get_param("~lin_acc_x/frequency", 1.2)  # Hz
        }

        # 初始化发布器
        self.pub = rospy.Publisher('/imu_topic_vehicle', imu_syd, queue_size=10)
        self.rate = rospy.Rate(self.frequency)
        
        # 时间追踪变量
        self.start_time = rospy.Time.now().to_sec()
        self.seq = 0

        rospy.loginfo(f"IMU正弦信号发生器启动，频率: {self.frequency}Hz")

    def generate_signal(self, params):
        """生成带噪声的正弦波信号"""
        t = rospy.Time.now().to_sec() - self.start_time
        base = params['amplitude'] * math.sin(2 * math.pi * params['frequency'] * t)
        noise = np.random.normal(0, params.get('noise', 0.1))  # 默认添加10%噪声
        return base + noise

    def generate_imu_msg(self):
        """构造IMU消息"""
        msg = imu_syd()
        msg.header = Header(
            seq=self.seq,
            stamp=rospy.Time.now(),
            frame_id=self.frame_id
        )

        # 生成滚动角正弦信号
        msg.roll = self.generate_signal(self.roll)
        
        # 生成俯仰角正弦信号
        msg.pitch = self.generate_signal(self.pitch)
        
        # 固定偏航角（可配置为动态）
        msg.yaw = 0.0  
        
        # 生成线加速度X轴正弦信号
        msg.lin_acc_x = self.generate_signal(self.lin_acc_x)
        
        # Y/Z轴添加随机噪声
        msg.lin_acc_y = np.random.normal(0, 0.1)
        msg.lin_acc_z = 9.81 + np.random.normal(0, 0.05)  # 重力基准
        
        # 角速度配置（可选添加正弦）
        msg.ang_x = np.random.normal(0, 0.05)
        msg.ang_y = np.random.normal(0, 0.1)
        msg.ang_z = np.random.normal(0, 0.08)
        
        self.seq += 1
        return msg

    def run(self):
        """主循环"""
        while not rospy.is_shutdown():
            try:
                imu_data = self.generate_imu_msg()
                self.pub.publish(imu_data)
                self.rate.sleep()
            except rospy.ROSInterruptException:
                break

if __name__ == '__main__':
    try:
        generator = ImuSinGenerator()
        generator.run()
    except rospy.ROSException as e:
        rospy.logerr("IMU发生器错误: %s", str(e))