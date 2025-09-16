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

#include "modules/planning/planner/public_road/public_road_planner.h"

#include "modules/planning/common/planning_gflags.h"

namespace jmc_auto {
namespace planning {

using jmc_auto::common::Status;
using jmc_auto::common::TrajectoryPoint;

Status PublicRoadPlanner::Init(const PlanningConfig& config) {//config 来自onlaneplanning.cc  "modules/planning/conf/planning_config.pb.txt"
  config_ = config;
  scenario_manager_.Init();//ScenarioManager::Init(),注册场景：LANE_FOLLOW，VALET_PARKING，初始化LaneFollowScenario或ValetParkingScenario
  return Status::OK();
}

Status PublicRoadPlanner::Plan(const TrajectoryPoint& planning_start_point,   //在planning/on_lane_planning.cc/Plan()中被调用
                               Frame* frame,
                               ADCTrajectory* ptr_computed_trajectory) {    //传过来的ptr_computed_trajectory没有给到下面的task？ ADCTrajectory在on_lane_planning.cc:923行被赋值
  scenario_manager_.Update(planning_start_point, *frame);
  scenario_ = scenario_manager_.mutable_scenario();//获取当前scenario，LaneFollowScenario或ValetParkingScenario
  auto result = scenario_->Process(planning_start_point, frame);  //调用planning/scenarios/scenario.cc/Process()

  if (FLAGS_enable_record_debug) {  //--enable_record_debug=false
    auto scenario_debug = ptr_computed_trajectory->mutable_debug()
                              ->mutable_planning_data()
                              ->mutable_scenario();
    scenario_debug->set_scenario_type(scenario_->scenario_type());
    scenario_debug->set_stage_type(scenario_->GetStage());
    scenario_debug->set_msg(scenario_->GetMsg());
  }

  if (result == scenario::Scenario::STATUS_DONE) {
    // only updates scenario manager when previous scenario's status is
    // STATUS_DONE
    scenario_manager_.Update(planning_start_point, *frame);
  } else if (result == scenario::Scenario::STATUS_UNKNOWN) {
    return Status(common::PLANNING_ERROR, "scenario returned unknown");
  }
  return Status::OK();
}

}  // namespace planning
}  // namespace jmc_auto
