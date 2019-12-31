/******************************************************************************
 * Copyright 2017 The jmc_auto Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/

#include "modules/common/adapters/adapter_gflags.h"

DEFINE_string(adapter_config_path, "", "the file path of adapter config file");

DEFINE_bool(enable_adapter_dump, false,
            "Whether enable dumping the messages to "
            "/tmp/adapters/<topic_name>/<seq_num>.txt for debugging "
            "purposes.");
//DEFINE_string(gps_topic, "/jmc_auto/sensor/gnss/odometry", "GPS topic name");
//DEFINE_string(imu_topic, "/jmc_auto/sensor/gnss/corrected_imu", "IMU topic name");
DEFINE_string(chassis_topic, "/jmc_auto/canbus/chassis",
              "chassis topic name");
DEFINE_string(chassis_detail_topic, "/jmc_auto/canbus/chassis_detail",
              "chassis detail topic name");
DEFINE_string(localization_topic, "/jmc_auto/localization/pose",
              "localization topic name");
DEFINE_string(planning_trajectory_topic, "/jmc_auto/planning",
              "planning trajectory topic name");
DEFINE_string(monitor_topic, "/jmc_auto/monitor", "ROS topic for monitor");
DEFINE_string(pad_topic, "/jmc_auto/control/pad", "control pad message topic name");
DEFINE_string(control_command_topic, "/jmc_auto/control",
              "control command topic name");
DEFINE_string(prediction_topic, "/jmc_auto/prediction", "prediction topic name");
DEFINE_string(perception_obstacle_topic, "/jmc_auto/perception/obstacles",
              "perception obstacle topic name");
DEFINE_string(traffic_light_detection_topic,
              "/jmc_auto/perception/traffic_light",
              "traffic light detection topic name");
DEFINE_string(decision_topic, "/jmc_auto/decision", "decision topic name");

DEFINE_string(odometry_topic, "/jmc_auto/sensor/gnss/odometry", "GPS topic name");
DEFINE_string(raw_imu_topic, "/jmc_auto/sensor/gnss/raw_imu", "RAWIMU topic name");


