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
 * @brief Implementation of the class ReferenceLineProvider.
 */

#include "modules/planning/reference_line/reference_line_provider.h"

#include <algorithm>
#include <limits>
#include <utility>

//#include "cyber/common/file.h"
#include "modules/common/util/file.h"
//#include "cyber/task/task.h"
#include "modules/common/configs/vehicle_config_helper.h"
#include "modules/common/math/math_utils.h"
#include "modules/common/time/time.h"
#include "modules/common/util/point_factory.h"
#include "modules/common/vehicle_state/vehicle_state_provider.h"
#include "modules/map/hdmap/hdmap_util.h"
#include "modules/map/pnc_map/path.h"
#include "modules/planning/common/planning_context.h"
#include "modules/planning/common/planning_gflags.h"
#include "modules/routing/common/routing_gflags.h"

/**
 * @namespace jmc_auto::planning
 * @brief jmc_auto::planning
 */
namespace jmc_auto {
namespace planning {

using jmc_auto::common::VehicleConfigHelper;
using jmc_auto::common::VehicleState;
using jmc_auto::common::math::AngleDiff;
using jmc_auto::common::math::Vec2d;
using jmc_auto::common::time::Clock;
using jmc_auto::hdmap::HDMapUtil;
using jmc_auto::hdmap::LaneWaypoint;
using jmc_auto::hdmap::MapPathPoint;
using jmc_auto::hdmap::PncMap;
using jmc_auto::hdmap::RouteSegments;

ReferenceLineProvider::~ReferenceLineProvider() {
  if (thread_ && thread_->joinable()) {
    thread_->join();
  }
}

ReferenceLineProvider::ReferenceLineProvider(   //在on_lane_planning.cc/113行被调用
    const hdmap::HDMap *base_map,   //base_map = HDMapUtil::BaseMapPtr()
    const std::shared_ptr<relative_map::MapMsg> &relative_map) {
  if (!FLAGS_use_navigation_mode) {   //false
    pnc_map_ = std::make_unique<hdmap::PncMap>(base_map);
    relative_map_ = nullptr;
  } else {
    pnc_map_ = nullptr;
    relative_map_ = relative_map;
  }

  //--smoother_config_filename=/jmcauto/modules/planning/conf/discrete_points_smoother_config.pb.txt
  ACHECK(jmc_auto::common::util::GetProtoFromFile(FLAGS_smoother_config_filename, //"modules/planning/conf/qp_spline_smoother_config.pb.txt"
                                         &smoother_config_))
      << "Failed to load smoother config file "
      << FLAGS_smoother_config_filename;
  if (smoother_config_.has_qp_spline()) {
    //应该是采用样条曲线描述参考线，然后进行优化，参考论文：optimal trajectory generation for autonomous vehicles under centripetal acceleration constraints...
    //这篇论文里的参考线用螺旋曲线描述。
    smoother_.reset(new QpSplineReferenceLineSmoother(smoother_config_));
  // } else if (smoother_config_.has_spiral()) {
  //   smoother_.reset(new SpiralReferenceLineSmoother(smoother_config_));
  } else if (smoother_config_.has_discrete_points()) {    //现在用的是这个
    smoother_.reset(new DiscretePointsReferenceLineSmoother(smoother_config_));
  } else {
    ACHECK(false) << "unknown smoother config "
                  << smoother_config_.DebugString();
  }
  is_initialized_ = true;
}

bool ReferenceLineProvider::UpdateRoutingResponse(  //在on_lane_planning.cc/325行被调用
    const routing::RoutingResponse &routing) {
  std::lock_guard<std::mutex> routing_lock(routing_mutex_);
  routing_ = routing;
  has_routing_ = true;
  return true;
}

std::vector<routing::LaneWaypoint>
ReferenceLineProvider::FutureRouteWaypoints() {
  if (!FLAGS_use_navigation_mode) {   //use_navigation_mode = false
    std::lock_guard<std::mutex> lock(pnc_map_mutex_);
    return pnc_map_->FutureRouteWaypoints();  //返回的是未来将要经过的waypoint
  }

  // return an empty routing::LaneWaypoint vector in Navigation mode.
  return std::vector<routing::LaneWaypoint>();
}

void ReferenceLineProvider::UpdateVehicleState(
    const VehicleState &vehicle_state) {
  std::lock_guard<std::mutex> lock(vehicle_state_mutex_);
  vehicle_state_ = vehicle_state;
}

bool ReferenceLineProvider::Start() {   //在OnLanePlanning::Init()中被调用
  if (FLAGS_use_navigation_mode) {    //false
    return true;
  }
  if (!is_initialized_) { //初始化smoother用，QpSplineReferenceLineSmoother
    AERROR << "ReferenceLineProvider has NOT been initiated.";
    return false;
  }

  if (FLAGS_enable_reference_line_provider_thread) {    //enable_reference_line_provider_thread : true
    thread_.reset(
      new std::thread(&ReferenceLineProvider::GenerateThread, this));
    //task_future_ = cyber::Async(&ReferenceLineProvider::GenerateThread, this);
  }
  return true;
}

void ReferenceLineProvider::Stop() {    //在OnLanePlanning::~OnLanePlanning()中被调用
  is_stop_ = true;
  if (FLAGS_enable_reference_line_provider_thread && thread_ &&
      thread_->joinable()) {
    thread_->join();
  }
  // if (FLAGS_enable_reference_line_provider_thread) {
  //   task_future_.get();
  // }
}

void ReferenceLineProvider::UpdateReferenceLine(
    const std::list<ReferenceLine> &reference_lines,
    const std::list<hdmap::RouteSegments> &route_segments) {
  if (reference_lines.size() != route_segments.size()) {
    AERROR << "The calculated reference line size(" << reference_lines.size()
           << ") and route_segments size(" << route_segments.size()
           << ") are different";
    return;
  }
  std::lock_guard<std::mutex> lock(reference_lines_mutex_);
  if (reference_lines_.size() != reference_lines.size()) {
    reference_lines_ = reference_lines;   //reference_line有变化后，保存变化前的reference_line
    route_segments_ = route_segments;

  } else {
    auto segment_iter = route_segments.begin();
    auto internal_iter = reference_lines_.begin();
    auto internal_segment_iter = route_segments_.begin();
    for (auto iter = reference_lines.begin();
         iter != reference_lines.end() &&
         segment_iter != route_segments.end() &&
         internal_iter != reference_lines_.end() &&
         internal_segment_iter != route_segments_.end();
         ++iter, ++segment_iter, ++internal_iter, ++internal_segment_iter) {
      if (iter->reference_points().empty()) {
        *internal_iter = *iter;
        *internal_segment_iter = *segment_iter;
        continue;
      }
      if (common::util::SamePointXY(
              iter->reference_points().front(),
              internal_iter->reference_points().front()) &&
          common::util::SamePointXY(iter->reference_points().back(),
                                    internal_iter->reference_points().back()) &&
          std::fabs(iter->Length() - internal_iter->Length()) <
              common::math::kMathEpsilon) {
        continue;
      }
      *internal_iter = *iter;
      *internal_segment_iter = *segment_iter;
    }
  }
  // update history
  //解决行车突然停车问题,可能会有一点安全隐患
  if(reference_lines_.empty()){
    ADEBUG << "reference_lines_ is empty, so not update";
    return;
  }

  reference_line_history_.push(reference_lines_);
  route_segments_history_.push(route_segments_);
  static constexpr int kMaxHistoryNum = 3;
  if (reference_line_history_.size() > kMaxHistoryNum) {
    reference_line_history_.pop();
    route_segments_history_.pop();
  }
}

void ReferenceLineProvider::GenerateThread() {  //新线程
  while (!is_stop_) {   //初始值：false ，在void ReferenceLineProvider::Stop()中被赋值为true
    static constexpr int32_t kSleepTime = 100;  // milliseconds
    std::this_thread::yield();
    std::this_thread::sleep_for(
        std::chrono::duration<double, std::milli>(kSleepTime));//该线程100ms运行一次
    //cyber::SleepFor(std::chrono::milliseconds(kSleepTime));
    const double start_time = Clock::NowInSeconds();
    if (!has_routing_) {    //has_routing_在UpdateRoutingResponse中被赋值，UpdateRoutingResponse在on_lane_planning.cc的IsDifferentRouting()为true时被调用，设为true后不会被设为false
      AERROR << "Routing is not ready.";
      continue;
    }
    std::list<ReferenceLine> reference_lines;   //有点的信息，没有起止信息
    std::list<hdmap::RouteSegments> segments;   //有起止信息，没有点的信息
    if (!CreateReferenceLine(&reference_lines, &segments)) {
      is_reference_line_updated_ = false;
      AERROR << "Fail to get reference line";
      continue;
    }
    UpdateReferenceLine(reference_lines, segments); //更新reference line provider的私有变量
    const double end_time = Clock::NowInSeconds();
    std::lock_guard<std::mutex> lock(reference_lines_mutex_);
    last_calculation_time_ = end_time - start_time;
  }
}

double ReferenceLineProvider::LastTimeDelay() {
  if (FLAGS_enable_reference_line_provider_thread &&
      !FLAGS_use_navigation_mode) {
    std::lock_guard<std::mutex> lock(reference_lines_mutex_);
    return last_calculation_time_;
  } else {
    return last_calculation_time_;
  }
}

bool ReferenceLineProvider::GetReferenceLines(
    std::list<ReferenceLine> *reference_lines,
    std::list<hdmap::RouteSegments> *segments) {
  CHECK_NOTNULL(reference_lines);
  CHECK_NOTNULL(segments);

  if (FLAGS_use_navigation_mode) {
    double start_time = Clock::NowInSeconds();
    bool result = GetReferenceLinesFromRelativeMap(reference_lines, segments);
    if (!result) {
      AERROR << "Failed to get reference line from relative map";
    }
    double end_time = Clock::NowInSeconds();
    last_calculation_time_ = end_time - start_time;
    return result;
  }

  if (FLAGS_enable_reference_line_provider_thread) {
    std::lock_guard<std::mutex> lock(reference_lines_mutex_);
    if (!reference_lines_.empty()) {
      reference_lines->assign(reference_lines_.begin(), reference_lines_.end());
      segments->assign(route_segments_.begin(), route_segments_.end());
      return true;
    }
  } else {
    double start_time = Clock::NowInSeconds();
    if (CreateReferenceLine(reference_lines, segments)) {
      UpdateReferenceLine(*reference_lines, *segments);
      double end_time = Clock::NowInSeconds();
      last_calculation_time_ = end_time - start_time;
      return true;
    }
  }

  AWARN << "Reference line is NOT ready.";
  if (reference_line_history_.empty()) {
    AERROR << "Failed to use reference line latest history";
    return false;
  }

  reference_lines->assign(reference_line_history_.back().begin(),
                          reference_line_history_.back().end());
  segments->assign(route_segments_history_.back().begin(),
                   route_segments_history_.back().end());
  AWARN << "Use reference line from history!";
  return true;
}

void ReferenceLineProvider::PrioritzeChangeLane(  //把要变道的RouteSegments放在最前面，变道优先
    std::list<hdmap::RouteSegments> *route_segments) {
  CHECK_NOTNULL(route_segments);
  auto iter = route_segments->begin();
  while (iter != route_segments->end()) {
    if (!iter->IsOnSegment()) { //应该是车辆当前所在的segment返回true，SetIsOnSegment()在pnc_map.cc/551行被赋值
      route_segments->splice(route_segments->begin(), *route_segments, iter); //list.splice()，将route_segments的iter处的元素插入到route_segments->begin()之前
      break;  //处理完后车辆所在的route_segment在后面
    }
    ++iter;
  }
}

bool ReferenceLineProvider::GetReferenceLinesFromRelativeMap(
    std::list<ReferenceLine> *reference_lines,
    std::list<hdmap::RouteSegments> *segments) {
  CHECK_GE(relative_map_->navigation_path_size(), 0);
  CHECK_NOTNULL(reference_lines);
  CHECK_NOTNULL(segments);

  if (relative_map_->navigation_path().empty()) {
    AERROR << "There isn't any navigation path in current relative map.";
    return false;
  }

  auto *hdmap = HDMapUtil::BaseMapPtr(*relative_map_);
  if (!hdmap) {
    AERROR << "hdmap is null";
    return false;
  }

  // 1.get adc current lane info ,such as lane_id,lane_priority,neighbor lanes
  std::unordered_set<std::string> navigation_lane_ids;
  for (const auto &path_pair : relative_map_->navigation_path()) {
    const auto lane_id = path_pair.first;
    navigation_lane_ids.insert(lane_id);
  }
  if (navigation_lane_ids.empty()) {
    AERROR << "navigation path ids is empty";
    return false;
  }
  // get current adc lane info by vehicle state
  common::VehicleState vehicle_state =
      common::VehicleStateProvider::instance()->vehicle_state();
  hdmap::LaneWaypoint adc_lane_way_point;
  if (!GetNearestWayPointFromNavigationPath(vehicle_state, navigation_lane_ids,
                                            &adc_lane_way_point)) {
    return false;
  }
  const std::string adc_lane_id = adc_lane_way_point.lane->id().id();
  auto *adc_navigation_path = jmc_auto::common::util::FindOrNull(
      relative_map_->navigation_path(), adc_lane_id);
  if (adc_navigation_path == nullptr) {
    AERROR << "adc lane cannot be found in relative_map_->navigation_path";
    return false;
  }
  const uint32_t adc_lane_priority = adc_navigation_path->path_priority();
  // get adc left neighbor lanes
  std::vector<std::string> left_neighbor_lane_ids;
  auto left_lane_ptr = adc_lane_way_point.lane;
  while (left_lane_ptr != nullptr &&
         left_lane_ptr->lane().left_neighbor_forward_lane_id_size() > 0) {
    auto neighbor_lane_id =
        left_lane_ptr->lane().left_neighbor_forward_lane_id(0);
    left_neighbor_lane_ids.emplace_back(neighbor_lane_id.id());
    left_lane_ptr = hdmap->GetLaneById(neighbor_lane_id);
  }
  ADEBUG << adc_lane_id
         << " left neighbor size : " << left_neighbor_lane_ids.size();
  for (const auto &neighbor : left_neighbor_lane_ids) {
    ADEBUG << adc_lane_id << " left neighbor : " << neighbor;
  }
  // get adc right neighbor lanes
  std::vector<std::string> right_neighbor_lane_ids;
  auto right_lane_ptr = adc_lane_way_point.lane;
  while (right_lane_ptr != nullptr &&
         right_lane_ptr->lane().right_neighbor_forward_lane_id_size() > 0) {
    auto neighbor_lane_id =
        right_lane_ptr->lane().right_neighbor_forward_lane_id(0);
    right_neighbor_lane_ids.emplace_back(neighbor_lane_id.id());
    right_lane_ptr = hdmap->GetLaneById(neighbor_lane_id);
  }
  ADEBUG << adc_lane_id
         << " right neighbor size : " << right_neighbor_lane_ids.size();
  for (const auto &neighbor : right_neighbor_lane_ids) {
    ADEBUG << adc_lane_id << " right neighbor : " << neighbor;
  }
  // 2.get the higher priority lane info list which priority higher
  // than current lane and get the highest one as the target lane
  using LaneIdPair = std::pair<std::string, uint32_t>;
  std::vector<LaneIdPair> high_priority_lane_pairs;
  ADEBUG << "relative_map_->navigation_path_size = "
         << relative_map_->navigation_path_size();
  for (const auto &path_pair : relative_map_->navigation_path()) {
    const auto lane_id = path_pair.first;
    const uint32_t priority = path_pair.second.path_priority();
    ADEBUG << "lane_id = " << lane_id << " priority = " << priority
           << " adc_lane_id = " << adc_lane_id
           << " adc_lane_priority = " << adc_lane_priority;
    // the smaller the number, the higher the priority
    if (adc_lane_id != lane_id && priority < adc_lane_priority) {
      high_priority_lane_pairs.emplace_back(lane_id, priority);
    }
  }
  // get the target lane
  bool is_lane_change_needed = false;
  LaneIdPair target_lane_pair;
  if (!high_priority_lane_pairs.empty()) {
    std::sort(high_priority_lane_pairs.begin(), high_priority_lane_pairs.end(),
              [](const LaneIdPair &left, const LaneIdPair &right) {
                return left.second < right.second;
              });
    ADEBUG << "need to change lane";
    // the highest priority lane as the target navigation lane
    target_lane_pair = high_priority_lane_pairs.front();
    is_lane_change_needed = true;
  }
  // 3.get current lane's the nearest neighbor lane to the target lane
  // and make sure it position is left or right on the current lane
  routing::ChangeLaneType lane_change_type = routing::FORWARD;
  std::string nearest_neighbor_lane_id;
  if (is_lane_change_needed) {
    // target on the left of adc
    if (left_neighbor_lane_ids.end() !=
        std::find(left_neighbor_lane_ids.begin(), left_neighbor_lane_ids.end(),
                  target_lane_pair.first)) {
      // take the id of the first adjacent lane on the left of adc as
      // the nearest_neighbor_lane_id
      lane_change_type = routing::LEFT;
      nearest_neighbor_lane_id =
          adc_lane_way_point.lane->lane().left_neighbor_forward_lane_id(0).id();
    } else if (right_neighbor_lane_ids.end() !=
               std::find(right_neighbor_lane_ids.begin(),
                         right_neighbor_lane_ids.end(),
                         target_lane_pair.first)) {
      // target lane on the right of adc
      // take the id  of the first adjacent lane on the right of adc as
      // the nearest_neighbor_lane_id
      lane_change_type = routing::RIGHT;
      nearest_neighbor_lane_id = adc_lane_way_point.lane->lane()
                                     .right_neighbor_forward_lane_id(0)
                                     .id();
    }
  }

  for (const auto &path_pair : relative_map_->navigation_path()) {
    const auto &lane_id = path_pair.first;
    const auto &path_points = path_pair.second.path().path_point();
    auto lane_ptr = hdmap->GetLaneById(hdmap::MakeMapId(lane_id));
    RouteSegments segment;
    segment.emplace_back(lane_ptr, 0.0, lane_ptr->total_length());
    segment.SetCanExit(true);
    segment.SetId(lane_id);
    segment.SetNextAction(routing::FORWARD);
    segment.SetStopForDestination(false);
    segment.SetPreviousAction(routing::FORWARD);

    if (is_lane_change_needed) {
      if (lane_id == nearest_neighbor_lane_id) {
        ADEBUG << "adc lane_id = " << adc_lane_id
               << " nearest_neighbor_lane_id = " << lane_id;
        segment.SetIsNeighborSegment(true);
        segment.SetPreviousAction(lane_change_type);
      } else if (lane_id == adc_lane_id) {
        segment.SetIsOnSegment(true);
        segment.SetNextAction(lane_change_type);
      }
    }

    segments->emplace_back(segment);
    std::vector<ReferencePoint> ref_points;
    for (const auto &path_point : path_points) {
      ref_points.emplace_back(
          MapPathPoint{Vec2d{path_point.x(), path_point.y()},
                       path_point.theta(),
                       LaneWaypoint(lane_ptr, path_point.s())},
          path_point.kappa(), path_point.dkappa());
    }
    reference_lines->emplace_back(ref_points.begin(), ref_points.end());
    reference_lines->back().SetPriority(path_pair.second.path_priority());
  }
  return !segments->empty();
}

bool ReferenceLineProvider::GetNearestWayPointFromNavigationPath(
    const common::VehicleState &state,
    const std::unordered_set<std::string> &navigation_lane_ids,
    hdmap::LaneWaypoint *waypoint) {
  const double kMaxDistance = 10.0;
  waypoint->lane = nullptr;
  std::vector<hdmap::LaneInfoConstPtr> lanes;
  auto point = common::util::PointFactory::ToPointENU(state);
  if (std::isnan(point.x()) || std::isnan(point.y())) {
    AERROR << "vehicle state is invalid";
    return false;
  }
  auto *hdmap = HDMapUtil::BaseMapPtr();
  if (!hdmap) {
    AERROR << "hdmap is null";
    return false;
  }

  // get all adc direction lanes from map in kMaxDistance range
  // by vehicle point in map
  const int status = hdmap->GetLanesWithHeading(
      point, kMaxDistance, state.heading(), M_PI / 2.0, &lanes);
  if (status < 0) {
    AERROR << "failed to get lane from point " << point.ShortDebugString();
    return false;
  }

  // get lanes that exist in both map and navigation paths as valid lanes
  std::vector<hdmap::LaneInfoConstPtr> valid_lanes;
  std::copy_if(lanes.begin(), lanes.end(), std::back_inserter(valid_lanes),
               [&](hdmap::LaneInfoConstPtr ptr) {
                 return navigation_lane_ids.count(ptr->lane().id().id()) > 0;
               });
  if (valid_lanes.empty()) {
    AERROR << "no valid lane found within " << kMaxDistance
           << " meters with heading " << state.heading();
    return false;
  }

  // get nearest lane waypoints for current adc position
  double min_distance = std::numeric_limits<double>::infinity();
  for (const auto &lane : valid_lanes) {
    // project adc point to lane to check if it is out of lane range
    double s = 0.0;
    double l = 0.0;
    if (!lane->GetProjection({point.x(), point.y()}, &s, &l)) {
      continue;
    }
    static constexpr double kEpsilon = 1e-6;
    if (s > (lane->total_length() + kEpsilon) || (s + kEpsilon) < 0.0) {
      continue;
    }

    // get the nearest distance between adc point and lane
    double distance = 0.0;
    common::PointENU map_point =
        lane->GetNearestPoint({point.x(), point.y()}, &distance);
    // record the near distance lane
    if (distance < min_distance) {
      double s = 0.0;
      double l = 0.0;
      if (!lane->GetProjection({map_point.x(), map_point.y()}, &s, &l)) {
        AERROR << "failed to get projection for map_point "
               << map_point.DebugString();
        continue;
      }
      min_distance = distance;
      waypoint->lane = lane;
      waypoint->s = s;
    }
  }

  if (waypoint->lane == nullptr) {
    AERROR << "failed to find nearest point " << point.ShortDebugString();
  }
  return waypoint->lane != nullptr;
}

bool ReferenceLineProvider::CreateRouteSegments(
    const common::VehicleState &vehicle_state,
    std::list<hdmap::RouteSegments> *segments) {  //RouteSegments对应routing::passage
  {
    std::lock_guard<std::mutex> lock(pnc_map_mutex_);
    //RouteSegments继承自vector<LaneSegment>，获取车辆当前位置周边的RouteSegment，如果routing结果需要变道，则segments会是多个，否则是一个（直行情况），
    //再根据segment生成ReferenceLine，两者数量是对应的，并且，ReferenceLine将从RouteSegment里获取到道路点的信息
    if (!pnc_map_->GetRouteSegments(vehicle_state, segments)) {   //把后向延伸+前向延伸涉及到的LaneSegment都添加到RouteSegments中，向前向后如果长度不够的话就获取前置或后置Lane
      AERROR << "Failed to extract segments from routing";
      return false;
    }
  }

  if (FLAGS_prioritize_change_lane) { //false
    PrioritzeChangeLane(segments);
  }
  return !segments->empty();
}

bool ReferenceLineProvider::CreateReferenceLine(
    std::list<ReferenceLine> *reference_lines,  //ReferenceLine只包含一些点的信息，没有起止信息
    std::list<hdmap::RouteSegments> *segments) {  //RouteSegments 继承自 vector<LaneSegment>，RouteSegments有起止信息，但是没有点的信息
  CHECK_NOTNULL(reference_lines);
  CHECK_NOTNULL(segments);

  common::VehicleState vehicle_state;
  {
    std::lock_guard<std::mutex> lock(vehicle_state_mutex_);
    vehicle_state = vehicle_state_;
  }

  routing::RoutingResponse routing;
  {
    std::lock_guard<std::mutex> lock(routing_mutex_);
    routing = routing_;
  }
  bool is_new_routing = false;
  {
    // Update routing in pnc_map
    std::lock_guard<std::mutex> lock(pnc_map_mutex_);
    if (pnc_map_->IsNewRouting(routing)) {  //判断上一时刻的routing和当前routing是否不同
      is_new_routing = true;
      ADEBUG << "routing is NEW";
      if (!pnc_map_->UpdateRoutingResponse(routing)) {  //std::unique_ptr<hdmap::PncMap> pnc_map_;
        AERROR << "Failed to update routing in pnc map";
        return false;
      }
      //NEW ADD
     //is_reference_line_updated_ = true;
      //vehicle_state = common::VehicleStateProvider::instance()->vehicle_state();
    }
  }
  vehicle_state = common::VehicleStateProvider::instance()->vehicle_state();

  //segments会随着车辆运动向前搜索RouteSegment，向后删除RouteSegment，保证车前70米，车后10米
  if (!CreateRouteSegments(vehicle_state, segments)) {  //如果routing结果需要变道，则segments会是多个，否则是一个（直行情况）
    AERROR << "Failed to create reference line from routing";
    return false;
  }
  if (is_new_routing || !FLAGS_enable_reference_line_stitching) { //enable_reference_line_stitching = true
    for (auto iter = segments->begin(); iter != segments->end();) {   //平滑segments中的每一个元素
      reference_lines->emplace_back();  //segments中的每一个元素对应reference_lines中的一个元素
      if (!SmoothRouteSegment(*iter, &reference_lines->back())) { //输入RouteSegments，输出ReferenceLine
        AERROR << "Failed to create reference line from route segments";
        reference_lines->pop_back();
        iter = segments->erase(iter);
      } else {
        common::SLPoint sl;
        if (!reference_lines->back().XYToSL(vehicle_state, &sl)) {  //将车辆位置投影到参考线上
          AWARN << "Failed to project point: {" << vehicle_state.x() << ","
                << vehicle_state.y() << "} to stitched reference line";
        }
        Shrink(sl, &reference_lines->back(), &(*iter));   //收缩参考线，*iter是hdmap::RouteSegments类型
        ++iter;
      }
    }
    is_reference_line_updated_ = true;  //在on_lane_planning.cc/334行被调用
    return true;
  } else {  // stitching reference line 允许参考线拼接
    for (auto iter = segments->begin(); iter != segments->end();) {
      reference_lines->emplace_back();
      if (!ExtendReferenceLine(vehicle_state, &(*iter),
                               &reference_lines->back())) {
        AERROR << "Failed to extend reference line";
        reference_lines->pop_back();
        iter = segments->erase(iter);
      } else {
        ++iter;
      }
    }
  }
  return true;
}

bool ReferenceLineProvider::ExtendReferenceLine(const VehicleState &state,  //参考https://blog.csdn.net/qq_21933647/article/details/104837892
                                                RouteSegments *segments,
                                                ReferenceLine *reference_line) {
  RouteSegments segment_properties;
  segment_properties.SetProperties(*segments);
  auto prev_segment = route_segments_.begin();  //std::list<hdmap::RouteSegments> route_segments_;  route_segments_记录的是reference_line变化前的route_segment
  auto prev_ref = reference_lines_.begin(); //reference_lines_记录的是reference_line变化前的reference_line
  while (prev_segment != route_segments_.end()) {
    if (prev_segment->IsConnectedSegment(*segments)) {  //segments是新的，prev_segment是历史数据
      break;
    }
    ++prev_segment;
    ++prev_ref;
  }
  if (prev_segment == route_segments_.end()) {  //表示新的RouteSegments不在历史RouteSegments上，直接平滑
    if (!route_segments_.empty() && segments->IsOnSegment()) {
      AWARN << "Current route segment is not connected with previous route "
               "segment";
    }
    return SmoothRouteSegment(*segments, reference_line); //根据历史缓存信息，查询当前RouteSegments是否在某条（smoothed）ReferenceLine上，如果不是就直接进行平滑参考线操作
  }
  common::SLPoint sl_point;
  Vec2d vec2d(state.x(), state.y());
  LaneWaypoint waypoint;
  if (!prev_segment->GetProjection(vec2d, &sl_point, &waypoint)) {  //计算车辆当前位置在历史平滑参考线上的位置
    AWARN << "Vehicle current point: " << vec2d.DebugString()
          << " not on previous reference line";
    return SmoothRouteSegment(*segments, reference_line);
  }
  const double prev_segment_length = RouteSegments::Length(*prev_segment);  //历史平滑参考线总长度
  const double remain_s = prev_segment_length - sl_point.s();   //历史平滑参考线前方剩下的距离
  const double look_forward_required_distance =     //前向查询距离，70米
      PncMap::LookForwardDistance(state.linear_velocity());
  if (remain_s > look_forward_required_distance) {    //如果剩下的距离足够长，那么直接复用这条历史平滑参考线
    *segments = *prev_segment;
    segments->SetProperties(segment_properties);
    *reference_line = *prev_ref;
    ADEBUG << "Reference line remain " << remain_s
           << ", which is more than required " << look_forward_required_distance
           << " and no need to extend";
    return true;
  }
  //接下来的情况就是历史参考线遗留长度不够
  double future_start_s =
      std::max(sl_point.s(), prev_segment_length -  //segment的长度减去一个拼接重叠的长度
                                 FLAGS_reference_line_stitch_overlap_distance); // 10，应该是新旧参考线需要重叠的长度
  double future_end_s =   //end_s是segment的长度加一个需要扩张的长度
      prev_segment_length + FLAGS_look_forward_extend_distance; //look_forward_extend_distance = 20
  RouteSegments shifted_segments;
  std::unique_lock<std::mutex> lock(pnc_map_mutex_);
  if (!pnc_map_->ExtendSegments(*prev_segment, future_start_s, future_end_s,  //对RouteSegments进行扩展
                                &shifted_segments)) {
    lock.unlock();
    AERROR << "Failed to shift route segments forward";
    return SmoothRouteSegment(*segments, reference_line); //扩展失败，直接进行平滑操作
  }
  lock.unlock();
  if (prev_segment->IsWaypointOnSegment(shifted_segments.LastWaypoint())) {
    *segments = *prev_segment;      //扩展操作成功，但是扩展以后的长度没有太大变化，死路，直接使用历史平滑参考线
    segments->SetProperties(segment_properties);
    *reference_line = *prev_ref;
    ADEBUG << "Could not further extend reference line";
    return true;
  }
  //扩展成功，且额外增加了一定长度，得到了新的Path（即新的RouteSegments），接下来对新的路径进行平滑然后与历史平滑参考线进行拼接，就可以得到一条更长的平滑参考线
  hdmap::Path path(shifted_segments);
  ReferenceLine new_ref(path);
  if (!SmoothPrefixedReferenceLine(*prev_ref, new_ref, reference_line)) { //SmoothPrefixedReferenceLine过程和普通的拼接起始没有多大差异
    AWARN << "Failed to smooth forward shifted reference line";
    return SmoothRouteSegment(*segments, reference_line);
  }
  if (!reference_line->Stitch(*prev_ref)) { //两条平滑参考线拼接
    AWARN << "Failed to stitch reference line";
    return SmoothRouteSegment(*segments, reference_line);
  }
  if (!shifted_segments.Stitch(*prev_segment)) {  //两条平滑参考线对应的RouteSegments拼接
    AWARN << "Failed to stitch route segments";
    return SmoothRouteSegment(*segments, reference_line);
  }
  //完成参考线拼接后，就可以得到一条更长的参考线，前向查询距离经过限制不会超出要求，但是随着车辆的前进，车后的参考线的长度会变得很大，
  //所以最后一步就是对车后的参考线进行收缩，保证前后都有合理的长度的参考线
  *segments = shifted_segments;
  segments->SetProperties(segment_properties);
  common::SLPoint sl;
  if (!reference_line->XYToSL(vec2d, &sl)) {
    AWARN << "Failed to project point: " << vec2d.DebugString()
          << " to stitched reference line";
  }
  return Shrink(sl, reference_line, segments);
}

bool ReferenceLineProvider::Shrink(const common::SLPoint &sl,  //sl是车辆当前位置的sl
                                   ReferenceLine *reference_line,  //收缩参考线，车后部分不至于太长，车前部分航向不至于太大
                                   RouteSegments *segments) {
  static constexpr double kMaxHeadingDiff = M_PI * 5.0 / 6.0;   //150°
  // shrink reference line，收缩参考线的操作就是删除查询距离1.5倍之后的ReferencePoint即可
  double new_backward_distance = sl.s();  //参考线上车辆当前位置之前的长度，10.0左右
  double new_forward_distance = reference_line->Length() - sl.s();  //参考线上车辆当前位置之后的长度，70.0左右
  bool need_shrink = false;
  if (sl.s() > FLAGS_look_backward_distance * 1.5) {  //look_backward_distance = 10，定义在pnc_map.cc中
    ADEBUG << "reference line back side is " << sl.s()
           << ", shrink reference line: origin length: "
           << reference_line->Length();
    new_backward_distance = FLAGS_look_backward_distance;
    need_shrink = true;
  }
  // check heading  为什么要限制参考线终点的heading不能太大？把heading限制去掉后，服务器仿真也没出问题
  const auto index = reference_line->GetNearestReferenceIndex(sl.s());  //返回size_t类型
  const auto &ref_points = reference_line->reference_points();  //返回std::vector<ReferencePoint>& 类型，是大地坐标系下的点
  const double cur_heading = ref_points[index].heading();  //当前车辆所在点的heading 
  auto last_index = index;
  while (last_index < ref_points.size() &&    //确定要收缩的终点，找到第一个航向与车辆当前航向大于150°的点，所以有时候参考线终点在弯道附近
         AngleDiff(cur_heading, ref_points[last_index].heading()) <
             kMaxHeadingDiff) {   //150°
    ++last_index;
  }
  --last_index;
  if (last_index != ref_points.size() - 1) {
    need_shrink = true;
    common::SLPoint forward_sl;
    reference_line->XYToSL(ref_points[last_index], &forward_sl);  //将大地坐标系下的点转换到SL坐标系下
    new_forward_distance = forward_sl.s() - sl.s();   //将参考线截取到第一个航向与车辆当前航向大于150°的点的位置处
  }
  if (need_shrink) {
    if (!reference_line->Segment(sl.s(), new_backward_distance,
                                 new_forward_distance)) {
      AWARN << "Failed to shrink reference line";
    }
    if (!segments->Shrink(sl.s(), new_backward_distance,
                          new_forward_distance)) {
      AWARN << "Failed to shrink route segment";
    }
  }
  return true;
}

bool ReferenceLineProvider::IsReferenceLineSmoothValid(
    const ReferenceLine &raw, const ReferenceLine &smoothed) const {
  static constexpr double kReferenceLineDiffCheckStep = 10.0;
  for (double s = 0.0; s < smoothed.Length();
       s += kReferenceLineDiffCheckStep) {
    auto xy_new = smoothed.GetReferencePoint(s);

    common::SLPoint sl_new;
    if (!raw.XYToSL(xy_new, &sl_new)) {
      AERROR << "Fail to change xy point on smoothed reference line to sl "
                "point respect to raw reference line.";
      return false;
    }

    const double diff = std::fabs(sl_new.l());
    if (diff > FLAGS_smoothed_reference_line_max_diff) {  //smoothed_reference_line_max_diff, 5.0
      AERROR << "Fail to provide reference line because too large diff "
                "between smoothed and raw reference lines. diff: "
             << diff;
      return false;
    }
  }
  return true;
}

AnchorPoint ReferenceLineProvider::GetAnchorPoint(
    const ReferenceLine &reference_line, double s) const {  //s 是点在reference line上的累加距离，从0到length()
  AnchorPoint anchor;
  anchor.longitudinal_bound = smoother_config_.longitudinal_boundary_bound(); //longitudinal_boundary_bound : 2.5
  auto ref_point = reference_line.GetReferencePoint(s); //返回ReferencePoint类型
  if (ref_point.lane_waypoints().empty()) {   //LaneWaypoint包含Lane中每个点（从地图中读取）的LaneConstPtr,s信息
    anchor.path_point = ref_point.ToPathPoint(s);
    anchor.lateral_bound = smoother_config_.max_lateral_boundary_bound(); //max_lateral_boundary_bound : 0.3
    return anchor;
  }
  //轨迹点坐标矫正，当参考线中的点RightBoundaryType/LeftBoundaryType是LaneBoundaryType::CURB时，点的位置要相应移动
  const double adc_width =
      VehicleConfigHelper::GetConfig().vehicle_param().width();   //width: 1.930
  const Vec2d left_vec =
      Vec2d::CreateUnitVec2d(ref_point.heading() + M_PI / 2.0); //指向左侧？
  auto waypoint = ref_point.lane_waypoints().front(); //返回LaneWaypoint类型，定义在path.h中，一个MapPathPoint应该只有一个LaneWaypoint，见MapPathPoint::GetPointsFromLane()
  double left_width = 0.0;    //车道距离左边界距离
  double right_width = 0.0;    //车道距离右边界距离
  waypoint.lane->GetWidth(waypoint.s, &left_width, &right_width); //根据s按比例计算Lane的左右width,不包括对向Lane的宽度
  const double kEpislon = 1e-8;
  double effective_width = 0.0;

  // shrink width by vehicle width, curb
  double safe_lane_width = left_width + right_width;  //当前位置车道总宽度，不包括对向Lane的宽度
  safe_lane_width -= adc_width;
  bool is_lane_width_safe = true;

  if (safe_lane_width < kEpislon) {
    ADEBUG << "lane width [" << left_width + right_width << "] "
           << "is smaller than adc width [" << adc_width << "]";
    effective_width = kEpislon;
    is_lane_width_safe = false;
  }

  /*道路左边界
    |           ┋            ┇
    |         ┎┅┅┅┒        ┎───┒
    |         ┇ ┋ ┇   ←―   │ ┆ │
    |         ┇ ┋ ┇   ←―   | ┆ │
    |         ┕┅┅┅┙        ┕━━━┙
    |           ┋←――――――――――→┇
    |                    lane center
    |____________________________
  */
  double center_shift = 0.0;
  if (hdmap::RightBoundaryType(waypoint) == hdmap::LaneBoundaryType::CURB) {  //地图中似乎没有CURB类型
    safe_lane_width -= smoother_config_.curb_shift();   //curb_shift : 0.2，道路边界的缓冲距离
    if (safe_lane_width < kEpislon) {
      ADEBUG << "lane width smaller than adc width and right curb shift";
      effective_width = kEpislon;
      is_lane_width_safe = false;
    } else {
      center_shift += 0.5 * smoother_config_.curb_shift();  //如果车道左边界是道路边界线，那么center_shift需要加上一个边界缓冲距离curb_shift
    }
  }
  if (hdmap::LeftBoundaryType(waypoint) == hdmap::LaneBoundaryType::CURB) {
    safe_lane_width -= smoother_config_.curb_shift();
    if (safe_lane_width < kEpislon) {
      ADEBUG << "lane width smaller than adc width and left curb shift";
      effective_width = kEpislon;
      is_lane_width_safe = false;
    } else {
      center_shift -= 0.5 * smoother_config_.curb_shift();  //如果车道右边界是道路边界线，那么center_shift需要减去一个边界缓冲距离curb_shift
    }
  }

  //  apply buffer if possible
  const double buffered_width =
      safe_lane_width - 2.0 * smoother_config_.lateral_buffer();  //lateral_buffer : 0.2
  safe_lane_width =
      buffered_width < kEpislon ? safe_lane_width : buffered_width;

  // shift center depending on the road width
  if (is_lane_width_safe) {
    effective_width = 0.5 * safe_lane_width;
  }

  ref_point += left_vec * center_shift;   //center_shift只在LaneBoundaryType::CURB时才不为0
  anchor.path_point = ref_point.ToPathPoint(s);   //ReferencePoint.ToPathPoint()
  anchor.lateral_bound = common::math::Clamp(   //将effective_width在两个bound之间限幅，由于两个bound相等，所以lateral_boundary = 0.3
      effective_width, smoother_config_.min_lateral_boundary_bound(), //min_lateral_boundary_bound : 0.3
      smoother_config_.max_lateral_boundary_bound());   //max_lateral_boundary_bound : 0.3
  return anchor;
}

void ReferenceLineProvider::GetAnchorPoints(  //对路径做一个离散点采样，为什么不用已知的path_points_或sample_points_
    const ReferenceLine &reference_line,
    std::vector<AnchorPoint> *anchor_points) const {
  CHECK_NOTNULL(anchor_points);
  const double interval = smoother_config_.max_constraint_interval(); //max_constraint_interval : 0.25，采样间隔，即路径累计距离0.25m采样一个点
  int num_of_anchors =  //路径采样点数量计算
      std::max(2, static_cast<int>(reference_line.Length() / interval + 0.5));
  std::vector<double> anchor_s;
  common::util::uniform_slice(0.0, reference_line.Length(), num_of_anchors - 1,//将reference line平均分成num - 1份，等间隔采样，每个点距离length/(num - 1)
                              &anchor_s);   //anchor_s记录从0.0到Length()的坐标
  for (const double s : anchor_s) { // 根据每个采样点的累计距离s，以及Path的lane_segments_to_next_point_进行平滑插值，得到累积距离为s的采样点的坐标(x,y)，并进行轨迹点矫正
    AnchorPoint anchor = GetAnchorPoint(reference_line, s);
    anchor_points->emplace_back(anchor);
  }
  anchor_points->front().longitudinal_bound = 1e-6;   //表示起始点和终止点不能偏离原始位置
  anchor_points->front().lateral_bound = 1e-6;
  anchor_points->front().enforced = true;   //表示该点是否为强约束
  anchor_points->back().longitudinal_bound = 1e-6;
  anchor_points->back().lateral_bound = 1e-6;
  anchor_points->back().enforced = true;
}

bool ReferenceLineProvider::SmoothRouteSegment(const RouteSegments &segments,
                                               ReferenceLine *reference_line) {
  hdmap::Path path(segments);   //使用RouteSegments（只有lane id,start_s,end_s等信息）初始化Path（包括Lane点的坐标，heading,点组成的segment,road width等信息）
  //ReferenceLine(path)的运行用path中的MapPathPoint初始化了ReferencePoint，kappa和dkappa设为0.0
  //Path是路径的离散形式表示，我们需要参考线的连续表示法，接下来就是根据这些离散点拟合一个合理的连续函数
  return SmoothReferenceLine(ReferenceLine(path), reference_line);//根据原始reference line生成平滑后的reference line
}

bool ReferenceLineProvider::SmoothPrefixedReferenceLine(  //将历史参考线的点固定住，只平滑拼接的点
    const ReferenceLine &prefix_ref, const ReferenceLine &raw_ref,  //prefix_ref:旧的平滑了的参考线，raw_ref:新的未平滑，与旧参考线有一定重叠
    ReferenceLine *reference_line) {
  if (!FLAGS_enable_smooth_reference_line) {
    *reference_line = raw_ref;
    return true;
  }
  // generate anchor points:
  std::vector<AnchorPoint> anchor_points;
  GetAnchorPoints(raw_ref, &anchor_points);
  // modify anchor points based on prefix_ref
  for (auto &point : anchor_points) {
    common::SLPoint sl_point;
    if (!prefix_ref.XYToSL(point.path_point, &sl_point)) {
      continue;
    }
    if (sl_point.s() < 0 || sl_point.s() > prefix_ref.Length()) {
      continue;
    }
    auto prefix_ref_point = prefix_ref.GetNearestReferencePoint(sl_point.s());
    point.path_point.set_x(prefix_ref_point.x());
    point.path_point.set_y(prefix_ref_point.y());
    point.path_point.set_z(0.0);
    point.path_point.set_theta(prefix_ref_point.heading());
    point.longitudinal_bound = 1e-6;  //这应该是把历史参考线的点的约束设的很小，就可以只平滑拼接的点
    point.lateral_bound = 1e-6;
    point.enforced = true;
    break;
  }

  smoother_->SetAnchorPoints(anchor_points);
  if (!smoother_->Smooth(raw_ref, reference_line)) {
    AERROR << "Failed to smooth prefixed reference line with anchor points";
    return false;
  }
  if (!IsReferenceLineSmoothValid(raw_ref, *reference_line)) {
    AERROR << "The smoothed reference line error is too large";
    return false;
  }
  return true;
}

bool ReferenceLineProvider::SmoothReferenceLine(  //原始的由RouteSegments生成的ReferenceLine不是平滑的
    const ReferenceLine &raw_reference_line, ReferenceLine *reference_line) {
  if (!FLAGS_enable_smooth_reference_line) {  //enable_smooth_reference_line, true
    *reference_line = raw_reference_line;
    return true;
  }
  // generate anchor points:
  std::vector<AnchorPoint> anchor_points;   //AnchorPoint定义在reference_line_smoother.h中
  GetAnchorPoints(raw_reference_line, &anchor_points);//经过路径点采样和轨迹点矫正，得到这条路径的anchorpoint集合，但还是离散形式
  smoother_->SetAnchorPoints(anchor_points);
  if (!smoother_->Smooth(raw_reference_line, reference_line)) { //对离散轨迹点进行多项式拟合，new DiscretePointsReferenceLineSmoother
    AERROR << "Failed to smooth reference line with anchor points";
    return false;
  }
  if (!IsReferenceLineSmoothValid(raw_reference_line, *reference_line)) {
    AERROR << "The smoothed reference line error is too large";
    return false;
  }
  return true;
}
}  // namespace planning
}  // namespace jmc_auto
