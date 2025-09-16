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
        #complete block straight forward lane
        """
        ob1 = obs.perception_obstacle.add()
        ob1.id = 101
        ob1.position.x = 389058.7
        ob1.position.y = 3155573.0
        ob1.position.z = 0
        ob1.theta = 0
        ob1.velocity.x = 0
        ob1.velocity.y = 0
        ob1.velocity.z = 0
        ob1.length = 4.5
        ob1.width = 1.9
        ob1.height = 1.6
        ob1.type = 5
        """
        #partial block straight forward lane
        """
        ob5 = obs.perception_obstacle.add()
        ob5.id = 105
        ob5.position.x = 389058.7
        ob5.position.y = 3155572.0
        ob5.position.z = 0
        ob5.theta = 0
        ob5.velocity.x = 0
        ob5.velocity.y = 0
        ob5.velocity.z = 0
        ob5.length = 4.5
        ob5.width = 1.9
        ob5.height = 1.6
        ob5.type = 5
        """
        #partial block straight reverse lane
        """
        ob6 = obs.perception_obstacle.add()
        ob6.id = 106
        ob6.position.x = 389058.7
        ob6.position.y = 3155575.2
        ob6.position.z = 0
        ob6.theta = 0
        ob6.velocity.x = 0
        ob6.velocity.y = 0
        ob6.velocity.z = 0
        ob6.length = 4.5
        ob6.width = 1.9
        ob6.height = 1.6
        ob6.type = 5
        """
        #out of straight forward lane
        """
        ob7 = obs.perception_obstacle.add()
        ob7.id = 107
        ob7.position.x = 389058.7
        ob7.position.y = 3155570.7
        ob7.position.z = 0
        ob7.theta = 0
        ob7.velocity.x = 0
        ob7.velocity.y = 0
        ob7.velocity.z = 0
        ob7.length = 4.5
        ob7.width = 1.9
        ob7.height = 1.6
        ob7.type = 5
        """
        #complete block straight reverse lane
        """
        ob8 = obs.perception_obstacle.add()
        ob8.id = 108
        ob8.position.x = 389058.7
        ob8.position.y = 3155576.2
        ob8.position.z = 0
        ob8.theta = 0
        ob8.velocity.x = 0
        ob8.velocity.y = 0
        ob8.velocity.z = 0
        ob8.length = 4.5
        ob8.width = 1.9
        ob8.height = 1.6
        ob8.type = 5
        """
        #complete block curve lane
        """
        ob9 = obs.perception_obstacle.add()
        ob9.id = 109
        ob9.position.x = 389106.2
        ob9.position.y = 3155556.5
        ob9.position.z = 0
        ob9.theta = 0.65
        ob9.velocity.x = 0
        ob9.velocity.y = 0
        ob9.velocity.z = 0
        ob9.length = 4.5
        ob9.width = 1.9
        ob9.height = 1.6
        ob9.type = 5
        """
        #complete block curve reverse lane
        """
        ob10 = obs.perception_obstacle.add()
        ob10.id = 110
        ob10.position.x = 389104.0
        ob10.position.y = 3155558.8
        ob10.position.z = 0
        ob10.theta = 0.65
        ob10.velocity.x = 0
        ob10.velocity.y = 0
        ob10.velocity.z = 0
        ob10.length = 4.5
        ob10.width = 1.9
        ob10.height = 1.6
        ob10.type = 5
        """
        #partial block curve forward lane
        """
        ob11 = obs.perception_obstacle.add()
        ob11.id = 111
        ob11.position.x = 389107.5
        ob11.position.y = 3155554.3
        ob11.position.z = 0
        ob11.theta = 0.6
        ob11.velocity.x = 0
        ob11.velocity.y = 0
        ob11.velocity.z = 0
        ob11.length = 4.5
        ob11.width = 1.9
        ob11.height = 1.6
        ob11.type = 5
        """
        #complete block straight forward lane(far from vehicle)
        """
        ob2 = obs.perception_obstacle.add()
        ob2.id = 102
        ob2.position.x = 389059.0
        ob2.position.y = 3155594.6
        ob2.position.z = 0
        ob2.theta = 3.14
        ob2.velocity.x = 0
        ob2.velocity.y = 0
        ob2.velocity.z = 0
        ob2.length = 4.5
        ob2.width = 1.9
        ob2.height = 1.6
        ob2.type = 5
        """
        #near curve lane
        """
        ob3 = obs.perception_obstacle.add()
        ob3.id = 103
        ob3.position.x = 389027.5
        ob3.position.y = 3155567.3
        ob3.position.z = 0
        ob3.theta = 1.57
        ob3.velocity.x = 0
        ob3.velocity.y = 0
        ob3.velocity.z = 0
        ob3.length = 4.5
        ob3.width = 1.9
        ob3.height = 1.6
        ob3.type = 5
	    """
        #complete block curve forward lane
        """
        ob4 = obs.perception_obstacle.add()
        ob4.id = 104
        ob4.position.x = 389029.0
        ob4.position.y = 3155571.0
        ob4.position.z = 0
        ob4.theta = 0.7
        ob4.velocity.x = 0
        ob4.velocity.y = 0
        ob4.velocity.z = 0
        ob4.length = 4.5
        ob4.width = 1.9
        ob4.height = 1.6
        ob4.type = 5
        """
        #complete block curve forward lane (up left reverse)
        
        ob12 = obs.perception_obstacle.add()
        ob12.id = 112
        ob12.position.x = 389028.0
        ob12.position.y = 3155588.6
        ob12.position.z = 0
        ob12.theta = 0.82
        ob12.velocity.x = 0
        ob12.velocity.y = 0
        ob12.velocity.z = 0
        ob12.length = 4.5
        ob12.width = 1.9
        ob12.height = 1.6
        ob12.type = 5
        
        #complete block curve forward lane (up left)
        """
        ob12_1 = obs.perception_obstacle.add()
        ob12_1.id = 1121
        #ob12_1.position.x = 389025.4
        #ob12_1.position.y = 3155591.6
        ob12_1.position.x = 389024.8
        ob12_1.position.y = 3155592.4
        ob12_1.position.z = 0
        ob12_1.theta = 0.82
        ob12_1.velocity.x = 0
        ob12_1.velocity.y = 0
        ob12_1.velocity.z = 0
        ob12_1.length = 4.5
        ob12_1.width = 1.9
        ob12_1.height = 1.6
        ob12_1.type = 5
        """
        #complete block curve forward lane (down left tilt)
        """
        ob13 = obs.perception_obstacle.add()
        ob13.id = 113
        ob13.position.x = 389028.9
        ob13.position.y = 3155569.5
        ob13.position.z = 0
        ob13.theta = 0.82
        ob13.velocity.x = 0
        ob13.velocity.y = 0
        ob13.velocity.z = 0
        ob13.length = 4.5
        ob13.width = 1.9
        ob13.height = 1.6
        ob13.type = 5
        """
        #complete block curve lane (right middle)
        
        ob14 = obs.perception_obstacle.add()
        ob14.id = 114
        ob14.position.x = 389106.6
        ob14.position.y = 3155576.5
        ob14.position.z = 0
        ob14.theta = 0.70
        ob14.velocity.x = 0
        ob14.velocity.y = 0
        ob14.velocity.z = 0
        ob14.length = 4.5
        ob14.width = 1.9
        ob14.height = 1.6
        ob14.type = 5
        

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
