#!/usr/bin/env python

import argparse
import atexit
import logging
import os
import sys
sys.path.append("/home/tmp/ros/lib/python2.7/dist-packages/")

import rospy
from gflags import FLAGS

from modules.perception.proto import perception_obstacle_pb2

class PerceptionObstaclePublisher(object):
    def __init__(self):
    	self.obs = perception_obstacle_pb2.PerceptionObstacles()
	self.obs_pub = rospy.Publisher('/jmc_auto/perception/obstacles', perception_obstacle_pb2.PerceptionObstacles, queue_size=1)
    def obs_callback(self):
        obs = perception_obstacle_pb2.PerceptionObstacles()
        now = rospy.get_time()
	obs.header.timestamp_sec = now
	ob1 = obs.perception_obstacle.add()
        ob1.id = 1
        ob1.position.x = 389073.7
        ob1.position.y = 3155572.2
        ob1.position.z = 0
        ob1.theta = 0
        ob1.velocity.x = 0
        ob1.velocity.y = 0
        ob1.velocity.z = 0
        ob1.length = 4.5
        ob1.width = 1.9
        ob1.height = 1.6
	ob1.type = 5
	rospy.loginfo("%s"%obs)
	self.obs_pub.publish(obs)

def main():
    """
    Main rosnode
    """
    rospy.init_node('odom_publisher', anonymous=True)
    obs=PerceptionObstaclePublisher()
    # rospy.Subscriber('/jmc_auto/localization/pose', localization_pb2.LocalizationEstimate, Localization.localization_callback)
    rate = rospy.Rate(100)
    while not rospy.is_shutdown():
        obs.obs_callback()
        rate.sleep()


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
