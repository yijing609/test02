#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
导航系统测试脚本
Navigation System Test Script

用于测试完整导航流程：发送目标点并监控导航状态
"""

import rospy
import actionlib
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path, Odometry
from std_msgs.msg import Header
from autonomous_navigation.msg import StanleyStatus, PlannerStatus
from autonomous_navigation.srv import SetGoal, SetGoalRequest
import tf.transformations as tft
import math
import sys


class NavigationTester:
    """导航测试类"""
    
    def __init__(self):
        rospy.init_node('navigation_tester')
        
        # 发布者
        self.goal_pub = rospy.Publisher('/move_base_simple/goal', 
                                        PoseStamped, queue_size=1)
        
        # 订阅者
        rospy.Subscriber('/global_path', Path, self.path_callback)
        rospy.Subscriber('/stanley_status', StanleyStatus, self.stanley_callback)
        rospy.Subscriber('/odom', Odometry, self.odom_callback)
        
        # 状态变量
        self.current_path = None
        self.stanley_status = None
        self.current_pose = None
        self.goal_reached = False
        
        rospy.loginfo("Navigation Tester initialized")
    
    def path_callback(self, msg):
        """路径回调"""
        self.current_path = msg
        rospy.loginfo("Received path with {} waypoints".format(len(msg.poses)))
    
    def stanley_callback(self, msg):
        """Stanley状态回调"""
        self.stanley_status = msg
        if msg.status == StanleyStatus.STATUS_GOAL_REACHED:
            self.goal_reached = True
            rospy.loginfo("Goal reached!")
    
    def odom_callback(self, msg):
        """里程计回调"""
        self.current_pose = msg.pose.pose
    
    def send_goal(self, x, y, yaw=0.0):
        """发送导航目标"""
        goal = PoseStamped()
        goal.header.stamp = rospy.Time.now()
        goal.header.frame_id = "map"
        
        goal.pose.position.x = x
        goal.pose.position.y = y
        goal.pose.position.z = 0.0
        
        q = tft.quaternion_from_euler(0, 0, yaw)
        goal.pose.orientation.x = q[0]
        goal.pose.orientation.y = q[1]
        goal.pose.orientation.z = q[2]
        goal.pose.orientation.w = q[3]
        
        self.goal_reached = False
        self.goal_pub.publish(goal)
        
        rospy.loginfo("Sent goal: ({:.2f}, {:.2f}, {:.2f})".format(x, y, yaw))
    
    def wait_for_goal(self, timeout=60.0):
        """等待到达目标"""
        rate = rospy.Rate(10)
        start_time = rospy.Time.now()
        
        while not rospy.is_shutdown():
            if self.goal_reached:
                return True
            
            elapsed = (rospy.Time.now() - start_time).to_sec()
            if elapsed > timeout:
                rospy.logwarn("Timeout waiting for goal")
                return False
            
            # 打印状态
            if self.stanley_status is not None:
                rospy.loginfo_throttle(2.0, 
                    "CTE: {:.3f}m, Heading: {:.3f}rad, Progress: {:.1f}%".format(
                        self.stanley_status.cross_track_error,
                        self.stanley_status.heading_error,
                        self.stanley_status.progress_percentage))
            
            rate.sleep()
        
        return False
    
    def run_test_sequence(self):
        """运行测试序列"""
        rospy.loginfo("Starting navigation test sequence")
        
        # 等待系统启动
        rospy.sleep(2.0)
        
        # 测试目标点
        test_goals = [
            (3.0, 0.0, 0.0),
            (3.0, 3.0, math.pi/2),
            (0.0, 3.0, math.pi),
            (0.0, 0.0, 0.0),
        ]
        
        for i, (x, y, yaw) in enumerate(test_goals):
            rospy.loginfo("=== Test {} ===".format(i + 1))
            self.send_goal(x, y, yaw)
            
            if self.wait_for_goal(timeout=30.0):
                rospy.loginfo("Test {} PASSED".format(i + 1))
            else:
                rospy.logwarn("Test {} FAILED".format(i + 1))
            
            rospy.sleep(1.0)
        
        rospy.loginfo("Test sequence completed")


def main():
    try:
        tester = NavigationTester()
        
        if len(sys.argv) > 3:
            # 单个目标点测试
            x = float(sys.argv[1])
            y = float(sys.argv[2])
            yaw = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
            
            tester.send_goal(x, y, yaw)
            tester.wait_for_goal()
        else:
            # 运行完整测试序列
            tester.run_test_sequence()
    
    except rospy.ROSInterruptException:
        pass


if __name__ == '__main__':
    main()
