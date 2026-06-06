#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
ROS节点：反转cmd_vel速度命令
订阅: /cmd_vel (geometry_msgs/Twist)
发布: /cmd_vel_-1 (geometry_msgs/Twist)
功能: 将线速度和角速度反向，用于轮子接反的机器人
"""

import rospy
from geometry_msgs.msg import Twist

class CmdVelInverter:
    def __init__(self):
        # 初始化节点
        rospy.init_node('cmd_vel_inverter', anonymous=True)
        
        # 创建发布者
        self.pub = rospy.Publisher('cmd_vel_-1', Twist, queue_size=10)
        
        # 创建订阅者
        self.sub = rospy.Subscriber('cmd_vel', Twist, self.callback)
        
        rospy.loginfo("cmd_vel反转节点已启动")
        rospy.loginfo("订阅: /cmd_vel")
        rospy.loginfo("发布: /cmd_vel_-1")
    
    def callback(self, msg):
        """
        回调函数：接收cmd_vel消息，反转方向后发布
        """
        # 创建新的Twist消息
        inverted_msg = Twist()
        
        # 反转线速度
        inverted_msg.linear.x = -msg.linear.x
        inverted_msg.linear.y = -msg.linear.y
        inverted_msg.linear.z = -msg.linear.z
        
        # 反转角速度
        inverted_msg.angular.x = -msg.angular.x
        inverted_msg.angular.y = -msg.angular.y
        inverted_msg.angular.z = -msg.angular.z
        
        # 发布反转后的消息
        self.pub.publish(inverted_msg)
    
    def run(self):
        """
        保持节点运行
        """
        rospy.spin()

if __name__ == '__main__':
    try:
        inverter = CmdVelInverter()
        inverter.run()
    except rospy.ROSInterruptException:
        pass