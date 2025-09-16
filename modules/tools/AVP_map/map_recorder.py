#!/usr/bin/env python

###############################################################################
# Copyright 2017 The JmcAuto Authors. All Rights Reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
###############################################################################
"""
Record GPS and IMU data
"""

from pickle import FALSE, TRUE
import sys
sys.path.append("/home/tmp/ros/lib/python2.7/dist-packages/")
import atexit
import logging
import math
import os
import sys

import rospy
from gflags import FLAGS

from logger import Logger
from modules.canbus.proto import chassis_pb2
from modules.localization.proto import localization_pb2
from modules.perception.proto import slotcheck_Info_pb2
import threading

lock_localization = threading.Lock()
lock_parking = threading.Lock()
class RtkRecord(object):
    """
    rtk recording class
    """

    def write(self, data):
        """wrap file write function to flush data to disk"""
        self.file_handler.write(data)
        self.file_handler.flush()

    def __init__(self, record_file):
        self.firstvalid = False
        self.logger = Logger.get_logger("RtkRecord")
        self.record_file = record_file
        self.logger.info("Record file to: " + record_file)
        #foward-true,else false
        self.TCUGear=True;
        try:
            self.file_handler = open(record_file, 'w')
        except:
            self.logger.error("open file %s failed" % (record_file))
            self.file_handler.close()
            sys.exit()

        self.write("x,y,z,speed,acceleration,curvature,"\
                        "curvature_change_rate,time,theta,gear,s,throttle,brake,steering\n")

        self.localization = localization_pb2.LocalizationEstimate()
        self.chassis = chassis_pb2.Chassis()
        self.parkings=slotcheck_Info_pb2.MulvalidSlot()
        self.valid_parking=[]
        self.chassis_received = False

        self.cars = 0.0
        self.startmoving = False

        self.terminating = False
        self.carcurvature = 0.0

        self.prev_carspeed = 0.0

    def chassis_callback(self, data):
        """
        New message received
        """
        if self.terminating == True:
            self.logger.info("terminating when receive chassis msg")
            return

        self.chassis.CopyFrom(data)
        if self.chassis.gear_location!=self.chassis.GEAR_DRIVE:
            self.TCUGear=False
        #self.chassis = data
        if math.isnan(self.chassis.speed_mps):
            self.logger.warning("find nan speed_mps: %s" % str(self.chassis))
        if math.isnan(self.chassis.steering_percentage):
            self.logger.warning(
                "find nan steering_percentage: %s" % str(self.chassis))
        self.chassis_received = True

    def localization_callback(self, data):
        """
        New message received
        """
        if self.terminating == True:
            self.logger.info("terminating when receive localization msg")
            return

        if not self.chassis_received:
            self.logger.info(
                "chassis not received when localization is received")
            return

        self.localization.CopyFrom(data)
        #self.localization = data
        carx = self.localization.pose.position.x
        cary = self.localization.pose.position.y
        carz = self.localization.pose.position.z
        cartheta = self.localization.pose.heading
        if math.isnan(self.chassis.speed_mps):
            self.logger.warning("find nan speed_mps: %s" % str(self.chassis))
            return
        if math.isnan(self.chassis.steering_percentage):
            self.logger.warning(
                "find nan steering_percentage: %s" % str(self.chassis))
            return
        carspeed = self.chassis.speed_mps
        caracceleration = self.localization.pose.linear_acceleration_vrf.y

        speed_epsilon = 1e-9
        if abs(self.prev_carspeed) < speed_epsilon \
            and abs(carspeed) < speed_epsilon:
            caracceleration = 0.0

        carsteer = self.chassis.steering_percentage
        """curvature = math.tan(math.radians(carsteer / 100 * 470) / 16) / 2.85"""
        curvature = math.tan(math.radians(carsteer) / 16) / 2.85
        if abs(carspeed) >= speed_epsilon:
            carcurvature_change_rate = (curvature - self.carcurvature) / (
                carspeed * 0.01)
        else:
            carcurvature_change_rate = 0.0
        self.carcurvature = curvature
        cartime = self.localization.header.timestamp_sec
        cargear = self.chassis.gear_location

        if abs(carspeed) >= speed_epsilon:
            if self.startmoving == False:
                self.logger.info(
                    "carspeed !=0 and startmoving is False, Start Recording")
            self.startmoving = True

        if self.startmoving:
            self.cars = self.cars + carspeed * 0.01
            # if self.TCUGear==True:
            lock_localization.acquire()
            self.write(
                    "%s, %s, %s, %s, %s, %s, %s, %.4f, %s, %s, %s, %s, %s, %s\n" %
                    (carx, cary, carz, carspeed, caracceleration, self.carcurvature,
                    carcurvature_change_rate, cartime, cartheta, cargear,
                    self.cars, self.chassis.throttle_percentage,
                    self.chassis.brake_percentage,
                    self.chassis.steering_percentage))
            lock_localization.release()
            self.logger.debug(
                "started moving and write data at time %s" % cartime)
        else:
            self.logger.debug("not start moving, do not write data to file")

        self.prev_carspeed = carspeed
    def parking_callback(self, data):
        """
        New message received
        """
        if self.terminating == True:
            self.logger.info("terminating when receive parking msg")
            return

        self.parkings.CopyFrom(data)
        #self.chassis = data
        # if math.isnan(self.parkings):
        #     self.logger.warning("find nan SlotSum: %s" % str(self.parkings))

        if len(self.valid_parking)==0:
            for park in self.parkings.SlotSum:
                self.valid_parking.append(park) 
                return
     
        for park in self.parkings.SlotSum:
            for valid_park in self.valid_parking:
                if park.id_v.id==valid_park.id_v.id:
                    break
                if valid_park==self.valid_parking[-1]:
                    self.valid_parking.append(park)
                    lock_parking.acquire()
                    self.write(
                    "%s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s\n" %
                    ("parking", park.id_v.id, park.polygon_v.point[0].x, park.polygon_v.point[0].y, park.polygon_v.point[0].z, park.polygon_v.point[1].x,
                    park.polygon_v.point[1].y, park.polygon_v.point[1].z, park.polygon_v.point[2].x, park.polygon_v.point[2].y,
                    park.polygon_v.point[2].z, park.polygon_v.point[3].x,park.polygon_v.point[3].y,park.polygon_v.point[3].z,
                    park.slottype))
                    lock_parking.release()
            print("park.id_v.id '%s' new_parking_id: %s" % (park.id_v.id, self.valid_parking[-1].id_v.id))

            


    def shutdown(self):
        """
        shutdown rosnode
        """
        # write parking
        # for park in self.valid_parking:
        #      self.write(
        #         "%s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s\n" %
        #         ("parking", park.id_v.id, park.polygon_v.point[0].x, park.polygon_v.point[0].y, park.polygon_v.point[0].z, park.polygon_v.point[1].x,
        #          park.polygon_v.point[1].y, park.polygon_v.point[1].z, park.polygon_v.point[2].x, park.polygon_v.point[2].y,
        #          park.polygon_v.point[2].z, park.polygon_v.point[3].x,park.polygon_v.point[3].y,park.polygon_v.point[3].z,
        #          park.slottype))

        self.terminating = True
        self.logger.info("Shutting Down...")
        self.logger.info("file is written into %s" % self.record_file)
        self.file_handler.close()
        rospy.sleep(0.1)

    
def main(argv):
    """
    Main rosnode
    """
    rospy.init_node('rtk_recorder', anonymous=True)

    argv = FLAGS(argv)
    log_dir = os.path.dirname(os.path.abspath(__file__)) + "/../../../modules/map/data/avp_test"
    if not os.path.exists(log_dir):
        os.makedirs(log_dir)
    Logger.config(
        log_file=log_dir + "rtk_recorder.log",
        use_stdout=True,
        log_level=logging.DEBUG)
    print("runtime log is in %s%s" % (log_dir, "rtk_recorder.log"))
    record_file = log_dir + "/garage.csv"
    recorder = RtkRecord(record_file)
    atexit.register(recorder.shutdown)
    rospy.Subscriber('/jmc_auto/canbus/chassis', chassis_pb2.Chassis,
                     recorder.chassis_callback)

    rospy.Subscriber('/jmc_auto/localization/pose',
                     localization_pb2.LocalizationEstimate,
                     recorder.localization_callback)
    rospy.Subscriber('/jmc_auto/slotcheck',
                     slotcheck_Info_pb2.MulvalidSlot,
                     recorder.parking_callback)
    

    rospy.spin()


if __name__ == '__main__':
    main(sys.argv)
