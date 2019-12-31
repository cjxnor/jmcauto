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

#ifndef MODULES_ADAPTERS_MESSAGE_ADAPTERS_H_
#define MODULES_ADAPTERS_MESSAGE_ADAPTERS_H_

#include "modules/canbus/proto/chassis.pb.h"
#include "modules/canbus/proto/chassis_detail.pb.h"
#include "modules/common/adapters/adapter.h"
#include "modules/common/monitor/proto/monitor.pb.h"
#include "modules/control/proto/control_cmd.pb.h"
#include "modules/control/proto/pad_msg.pb.h"
//#include "modules/decision/proto/decision.pb.h"
//#include "modules/localization/proto/camera.pb.h"
#include "modules/localization/proto/gps.pb.h"
#include "modules/localization/proto/imu.pb.h"
#include "modules/localization/proto/localization.pb.h"
//#include "modules/perception/proto/perception_obstacle.pb.h"
//#include "modules/perception/proto/traffic_light_detection.pb.h"
#include "modules/planning/proto/planning.pb.h"
//#include "modules/prediction/proto/prediction_obstacle.pb.h"


/**
 * @file message_adapters.h
 * @namespace jmc_auto::common::adapter
 * @brief This is an agglomeration of all the message adapters supported that
 * specializes the adapter template.
 */
namespace jmc_auto {
namespace common {
namespace adapter {

using ChassisAdapter = Adapter<::jmc_auto::canbus::Chassis>;
using ChassisDetailAdapter = Adapter<::jmc_auto::canbus::ChassisDetail>;
using ControlCommandAdapter = Adapter<::jmc_auto::control::ControlCommand>;
//using DecisionAdapter = Adapter<::jmc_auto::decision::DecisionResult>;
using GpsAdapter = Adapter<jmc_auto::localization::Gps>;
using ImuAdapter = Adapter<::jmc_auto::localization::Imu>;
//using CameraAdapter = Adapter<::jmc_auto::localization::Camera>;
using LocalizationAdapter = Adapter<jmc_auto::localization::LocalizationEstimate>;
using MonitorAdapter = Adapter<jmc_auto::common::monitor::MonitorMessage>;
using PadAdapter = Adapter<::jmc_auto::control::PadMessage>;
//using PerceptionObstaclesAdapter =
   // Adapter<::jmc_auto::perception::PerceptionObstacles>;
using PlanningTrajectoryAdapter = Adapter<::jmc_auto::planning::ADCTrajectory>;
//using PredictionAdapter = Adapter<::jmc_auto::prediction::PredictionObstacles>;
//using TrafficLightDetectionAdapter =
    //Adapter<::jmc_auto::perception::TrafficLightDetection>;
    

}  // namespace adapter
}  // namespace common
}  // namespace jmc_auto

#endif  // MODULES_ADAPTERS_MESSAGE_ADAPTERS_H_
