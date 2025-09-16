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

/**
 * @file
 **/

#include "modules/planning/tasks/deciders/path_decider/path_decider.h"

#include "modules/common/configs/vehicle_config_helper.h"
#include "modules/common/util/util.h"
#include "modules/planning/common/planning_context.h"
#include "modules/planning/common/planning_gflags.h"
#include "modules/planning/proto/decision.pb.h"

namespace jmc_auto {
namespace planning {

using jmc_auto::common::ErrorCode;
using jmc_auto::common::Status;
using jmc_auto::common::VehicleConfigHelper;

PathDecider::PathDecider(const TaskConfig &config) : Task(config) {}

Status PathDecider::Execute(Frame *frame,
                            ReferenceLineInfo *reference_line_info) {
  Task::Execute(frame, reference_line_info);
  return Process(reference_line_info, reference_line_info->path_data(),
                 reference_line_info->path_decision());
}

//上一个task获得了最优路径，该task作用是根据静态障碍物做出自车的决策，对于前方的障碍物是忽略，stop还是nudge
Status PathDecider::Process(const ReferenceLineInfo *reference_line_info,
                            const PathData &path_data,  //前一个是path_assessment_decider，后一个是ST_BOUNDS_DECIDER
                            PathDecision *const path_decision) {
  // skip path_decider if reused path   enable_skip_path_tasks, false
  if (FLAGS_enable_skip_path_tasks && reference_line_info->path_reusable()) {   //path_reuse_decider.cc中设为false
    return Status::OK();
  }


  std::string blocking_obstacle_id;
  if (reference_line_info->GetBlockingObstacle() != nullptr) {  //blocking obstacle为空，不进入if内部，SetBlockingObstacle在path_assessment_decider.cc/156行被调用
    blocking_obstacle_id = reference_line_info->GetBlockingObstacle()->Id();
  }
  if (!MakeObjectDecision(path_data, blocking_obstacle_id, path_decision)) {
    AERROR << "Failed to make decision based on tunnel";
    return Status(ErrorCode::PLANNING_ERROR, "dp_road_graph decision ");
  }
  return Status::OK();
}

bool PathDecider::MakeObjectDecision(const PathData &path_data,
                                     const std::string &blocking_obstacle_id,
                                     PathDecision *const path_decision) {
  if (!MakeStaticObstacleDecision(path_data, blocking_obstacle_id,
                                  path_decision)) {
    AERROR << "Failed to make decisions for static obstacles";
    return false;
  }
  return true;
}

// TODO(jiacheng): eventually this entire "path_decider" should be retired.
// Before it gets retired, its logics are slightly modified so that everything
// still works well for now.
bool PathDecider::MakeStaticObstacleDecision(
    const PathData &path_data, const std::string &blocking_obstacle_id,
    PathDecision *const path_decision) {      //主要作用是添加障碍物信息？
  // Sanity checks and get important values.
  ACHECK(path_decision);
  const auto &frenet_path = path_data.frenet_frame_path();
  if (frenet_path.empty()) {
    AERROR << "Path is empty.";
    return false;
  }
  const double half_width =   //0.965
      common::VehicleConfigHelper::GetConfig().vehicle_param().width() / 2.0;   //width: 1.930
  const double lateral_radius = half_width + FLAGS_lateral_ignore_buffer;   //lateral_ignore_buffer, 3.0

  // Go through every obstacle and make decisions.
  int count = 0;
  for (const auto *obstacle : path_decision->obstacles().Items()) {  //path_decision->obstacles().Items()返回std::vector<const Obstacle*>类型
    const std::string &obstacle_id = obstacle->Id();
    const std::string obstacle_type_name =  //UNKNOWN,PEDESTRIAN,BICYCLE,VEHICLE...
        PerceptionObstacle_Type_Name(obstacle->Perception().type());  //perception/proto/perception_obstacle.proto/type
    ADEBUG << "obstacle_id[<< " << obstacle_id << "] type["   //终点有障碍物 obstale_id:DEST  type:UNKNOWN_UNMOVABLE
           << obstacle_type_name << "]";
    if(obstacle->IsVirtual()){  //终点障碍物是virtual，所以if后面也不会被执行了
      continue;
    }
    count++;
    if (!obstacle->IsStatic()) {    //这里是针对动态障碍物决策？这是JMC后面加上的，处理动态障碍物时应该要把它去掉
      //NEW ADD
      if(obstacle->speed() >= 0.11){
      const auto& adc_sl = reference_line_info_->AdcSlBoundary();   //计算车辆Box在reference line上的sl范围
      double dis = obstacle->PerceptionSLBoundary().start_s() - adc_sl.end_s();   //end_s是车辆Box在参考线上投影s的最大值，dis表示车头距离障碍物的距离
      ADEBUG << "dis:" << dis << " obs_sl:" << obstacle->PerceptionSLBoundary().start_l() << " adc_sl:" << adc_sl.start_l(); 
      if(dis <= 6 && dis >= -0.3){
        if(!(obstacle->PerceptionSLBoundary().start_l() > adc_sl.end_l() || obstacle->PerceptionSLBoundary().end_l() < adc_sl.start_l())){  //表示l方向上车辆和障碍物有重叠
        ObjectDecisionType object_decision;   //定义在planning/proto/decision.proto中
        ObjectStop object_stop;   //定义在planning/proto/decision.proto中
        object_stop.set_reason_code(StopReasonCode::STOP_REASON_OBSTACLE);
        object_stop.set_distance_s(-dis);

        const double stop_ref_s =
        obstacle->PerceptionSLBoundary().start_s() - dis + 0.1;
        const auto stop_ref_point =
        reference_line_info_->reference_line().GetReferencePoint(stop_ref_s);
        object_stop.mutable_stop_point()->set_x(stop_ref_point.x());
        object_stop.mutable_stop_point()->set_y(stop_ref_point.y());
        object_stop.set_stop_heading(stop_ref_point.heading());
        *object_decision.mutable_stop() = object_stop;
        path_decision->AddLongitudinalDecision("PathDecider/dynamic_obstacle too close",
                                             obstacle->Id(), object_decision);
        }
      }
      continue;
      }
    }
    // - skip decision making for obstacles with IGNORE/STOP decisions already.
    if (obstacle->HasLongitudinalDecision() &&
        obstacle->LongitudinalDecision().has_ignore() &&
        obstacle->HasLateralDecision() &&
        obstacle->LateralDecision().has_ignore()) {
      continue;
    }
    if (obstacle->HasLongitudinalDecision() &&
        obstacle->LongitudinalDecision().has_stop()) {
      // STOP decision
      continue;
    }
    // - add STOP decision for blocking obstacles.
    // if (obstacle->Id() == blocking_obstacle_id &&
    //     !PlanningContext::Instance()
    //          ->planning_status()
    //          .path_decider()
    //          .is_in_path_lane_borrow_scenario()) {
    //   // Add stop decision
    //   ADEBUG << "Blocking obstacle = " << blocking_obstacle_id;
    //   ObjectDecisionType object_decision;
    //   *object_decision.mutable_stop() = GenerateObjectStopDecision(*obstacle);
    //   path_decision->AddLongitudinalDecision("PathDecider/blocking_obstacle",
    //                                          obstacle->Id(), object_decision);
    //   continue;
    // }
    // - skip decision making for clear-zone obstacles.
    if (obstacle->reference_line_st_boundary().boundary_type() ==
        STBoundary::BoundaryType::KEEP_CLEAR) {
      continue;
    }

    // 0. IGNORE by default and if obstacle is not in path s at all.
    ObjectDecisionType object_decision;
    object_decision.mutable_ignore();
    const auto &sl_boundary = obstacle->PerceptionSLBoundary();   //返回SLBoundary类型


    if (sl_boundary.end_s() < frenet_path.front().s() ||  //障碍物不在路线上
        sl_boundary.start_s() > frenet_path.back().s()) {
      path_decision->AddLongitudinalDecision("PathDecider/not-in-s",
                                             obstacle->Id(), object_decision);
      path_decision->AddLateralDecision("PathDecider/not-in-s", obstacle->Id(),
                                        object_decision);
      continue;
    }

    const auto frenet_point = frenet_path.GetNearestPoint(sl_boundary); //返回的是路径上的点，路径path_data与障碍物在l方向上的距离最小的点，有碰撞则返回障碍物s_start处的点
    const double curr_l = frenet_point.l();
    ADEBUG << "ObstaclePlan path nearest curr_l = " << curr_l << " obs_end_l = " << sl_boundary.end_l() << " diff = " << curr_l - sl_boundary.end_l();
    double min_nudge_l =  //0.965 + 0.15 = 1.115
        half_width +    //车辆半宽 0.965
        config_.path_decider_config().static_obstacle_buffer() / 2.0;   //static_obstacle_buffer: 0.3   表示绕障时，车辆边缘与障碍物边缘最小距离是0.3/2
    //end_l  <-----L direction---- start_l
    if (curr_l - lateral_radius > sl_boundary.end_l() ||  //lateral_radius = half_width + FLAGS_lateral_ignore_buffer = 1.93/2 + 3.0 = 3.965
        curr_l + lateral_radius < sl_boundary.start_l()) {  //路径在l方向距离障碍物足够远，ignore决策
      // 1. IGNORE if laterally too far away.
      path_decision->AddLateralDecision("PathDecider/not-in-l", obstacle->Id(),
                                        object_decision);   //ignore
      continue;
    } 
    else if (sl_boundary.end_l() >= curr_l - min_nudge_l &&     //意思是路径到障碍物最短的l，应该要比半个车宽+buf大，因为路径点是在车辆的中心，所以是半个车宽
               sl_boundary.start_l() <= curr_l + min_nudge_l) {   //停车决策
      // 2. STOP if laterally too overlapping.
       ADEBUG << "ObstaclePlan nearest stop end_l: " << sl_boundary.end_l() << " buf: " << curr_l - min_nudge_l << " curr_l: " << curr_l << " min_nudge_l: " << min_nudge_l;
       *object_decision.mutable_stop() = GenerateObjectStopDecision(*obstacle);

       if (path_decision->MergeWithMainStop(
               object_decision.stop(), obstacle->Id(),
               reference_line_info_->reference_line(),
               reference_line_info_->AdcSlBoundary())) {
         path_decision->AddLongitudinalDecision("PathDecider/nearest-stop",
                                                obstacle->Id(), object_decision);
       } else {
         ObjectDecisionType object_decision;
         object_decision.mutable_ignore();
         path_decision->AddLongitudinalDecision("PathDecider/not-nearest-stop",
                                                obstacle->Id(), object_decision);
       }
    } 
    else {    //nudge决策，横向决策
      // 3. NUDGE if laterally very close.
      if (sl_boundary.end_l() < curr_l - min_nudge_l) {  // &&    //意思是路径到障碍物最短的l，比半个车宽+buf大，但是比半个车宽+buf+0.3小，可以绕行，但是距离很近
        // sl_boundary.end_l() > curr_l - min_nudge_l - 0.3) {    //左nudge
        // LEFT_NUDGE
        ObjectNudge *object_nudge_ptr = object_decision.mutable_nudge();
        object_nudge_ptr->set_type(ObjectNudge::LEFT_NUDGE);
        object_nudge_ptr->set_distance_l(
            config_.path_decider_config().static_obstacle_buffer());    //static_obstacle_buffer: 0.3
        path_decision->AddLateralDecision("PathDecider/left-nudge",         //做出了这些决策后，在哪里执行？？
                                          obstacle->Id(), object_decision);
        //continue;
      } else if (sl_boundary.start_l() > curr_l + min_nudge_l) {  // &&
        // sl_boundary.start_l() < curr_l + min_nudge_l + 0.3) {    //右nudge
        //                        
        ObjectNudge *object_nudge_ptr = object_decision.mutable_nudge();
        object_nudge_ptr->set_type(ObjectNudge::RIGHT_NUDGE);
        object_nudge_ptr->set_distance_l(
            -config_.path_decider_config().static_obstacle_buffer());
        path_decision->AddLateralDecision("PathDecider/right-nudge",
                                          obstacle->Id(), object_decision);
       //continue;
      }
    }
     /* 	//CJX add
      const auto& adc_sl = reference_line_info_->AdcSlBoundary();
      double dis = obstacle->PerceptionSLBoundary().start_s() - adc_sl.end_s();   //车头到障碍物的距离
      //double overlap_distance = obstacle->PerceptionSLBoundary().end_s() - obstacle->PerceptionSLBoundary().start_s();
      ADEBUG << "dis:" << dis << " obs_sl:" << obstacle->PerceptionSLBoundary().start_l() << " adc_sl:" << adc_sl.start_l(); 
     if(dis <= 9 && dis >= -0.5){
        if(obstacle_type_name == "PEDESTRIAN" && dis > 6){
          ADEBUG << "PEDESTRIAN too far";
          continue;
        }
        if(!(obstacle->PerceptionSLBoundary().start_l() > adc_sl.end_l() ||   //l方向上车辆和障碍物有重叠
            obstacle->PerceptionSLBoundary().end_l() < adc_sl.start_l())){    //行车场景下有障碍物停车的逻辑应该是在这里
        ObjectDecisionType object_decision;
        ObjectStop object_stop;
        object_stop.set_reason_code(StopReasonCode::STOP_REASON_OBSTACLE);
        object_stop.set_distance_s(-dis);

        const double stop_ref_s = adc_sl.end_s() + 0.01;
//        obstacle->PerceptionSLBoundary().start_s() - 4;
        const auto stop_ref_point =
        reference_line_info_->reference_line().GetReferencePoint(stop_ref_s);
        object_stop.mutable_stop_point()->set_x(stop_ref_point.x());
        object_stop.mutable_stop_point()->set_y(stop_ref_point.y());
        object_stop.set_stop_heading(stop_ref_point.heading());
        *object_decision.mutable_stop() = object_stop;
        path_decision->AddLongitudinalDecision("PathDecider/obstacle too close",
                                             obstacle->Id(), object_decision);
        }
      }
      *///CJX add

      // else if(dis >= -overlap_distance && dis < 0){
      //   if(!(obstacle->PerceptionSLBoundary().start_l()-0.2 > adc_sl.end_l() ||
      //        obstacle->PerceptionSLBoundary().end_l()+0.2 < adc_sl.start_l())){
      //     ObjectDecisionType object_decision;
      //   ObjectStop object_stop;
      //   object_stop.set_reason_code(StopReasonCode::STOP_REASON_OBSTACLE);
      //   object_stop.set_distance_s(-dis);

      //   const double stop_ref_s =
      //   obstacle->PerceptionSLBoundary().start_s() - dis + 0.5;
      //   const auto stop_ref_point =
      //   reference_line_info_->reference_line().GetReferencePoint(stop_ref_s);
      //   object_stop.mutable_stop_point()->set_x(stop_ref_point.x());
      //   object_stop.mutable_stop_point()->set_y(stop_ref_point.y());
      //   object_stop.set_stop_heading(stop_ref_point.heading());
      //   *object_decision.mutable_stop() = object_stop;
      //   path_decision->AddLongitudinalDecision("PathDecider/obstacle lateral too close",
      //                                        obstacle->Id(), object_decision);
      //   }
      // }
  }
  ADEBUG << "Obstacles nums:" << count;

  return true;
}

ObjectStop PathDecider::GenerateObjectStopDecision(   //对blocking的障碍物做出的stop决策
    const Obstacle &obstacle) const {
  ObjectStop object_stop;

  double stop_distance = obstacle.MinRadiusStopDistance(
      VehicleConfigHelper::GetConfig().vehicle_param());
  ADEBUG << "ObstaclePlan stop distance = " << stop_distance;
  object_stop.set_reason_code(StopReasonCode::STOP_REASON_OBSTACLE);
  object_stop.set_distance_s(-stop_distance);

  const double stop_ref_s =
      obstacle.PerceptionSLBoundary().start_s() - stop_distance;
  const auto stop_ref_point =
      reference_line_info_->reference_line().GetReferencePoint(stop_ref_s);
  object_stop.mutable_stop_point()->set_x(stop_ref_point.x());
  object_stop.mutable_stop_point()->set_y(stop_ref_point.y());
  object_stop.set_stop_heading(stop_ref_point.heading());
  return object_stop;
}

}  // namespace planning
}  // namespace jmc_auto
