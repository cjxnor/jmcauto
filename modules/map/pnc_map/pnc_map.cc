/******************************************************************************
 * Copyright 2017 The JmcAuto Authors. All Rights Reserved.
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
 * @file:
 **/

#include "modules/map/pnc_map/pnc_map.h"

#include <algorithm>
#include <fstream>
#include <limits>
#include <unordered_set>
#include <utility>
#include <vector>

#include "google/protobuf/text_format.h"

#include "modules/map/proto/map_id.pb.h"

#include "modules/common/log.h"
#include "modules/common/util/string_util.h"
#include "modules/common/util/util.h"
#include "modules/map/hdmap/hdmap_util.h"
#include "modules/map/pnc_map/path.h"
#include "modules/planning/common/planning_gflags.h"
#include "modules/routing/common/routing_gflags.h"


DEFINE_double(
    look_backward_distance, 10,
    "look backward this distance when creating reference line from routing");

DEFINE_double(look_forward_short_distance, 70,
              "short look forward this distance when creating reference line "
              "from routing when ADC is slow");
DEFINE_double(
    look_forward_long_distance, 70,
    "look forward this distance when creating reference line from routing");



namespace jmc_auto {
namespace hdmap {

using jmc_auto::common::PointENU;
using jmc_auto::common::VehicleState;
using jmc_auto::common::math::Vec2d;
using jmc_auto::routing::RoutingResponse;
using common::util::MakePointENU;

namespace {

// Minimum distance to remove duplicated points.
const double kDuplicatedPointsEpsilon = 1e-7;

// Maximum lateral error used in trajectory approximation.
const double kTrajectoryApproximationMaxError = 2.0;

void RemoveDuplicates(std::vector<MapPathPoint> *points) {
  CHECK_NOTNULL(points);
  int count = 0;
  const double limit = kDuplicatedPointsEpsilon * kDuplicatedPointsEpsilon;
  for (size_t i = 0; i < points->size(); ++i) {
    if (count == 0 ||
        (*points)[i].DistanceSquareTo((*points)[count - 1]) > limit) {
      (*points)[count++] = (*points)[i];
    } else {
      (*points)[count - 1].add_lane_waypoints((*points)[i].lane_waypoints());
    }
  }
  points->resize(count);
}

}  // namespace

PncMap::PncMap(const HDMap *hdmap) : hdmap_(hdmap) {}   //在reference_line_provider.cc/70行被调用

const hdmap::HDMap *PncMap::hdmap() const { return hdmap_; }

double PncMap::LookForwardDistance(double velocity) {
  auto forward_distance = velocity * FLAGS_look_forward_time_sec;   //FLAGS_look_forward_time_sec = 8.0
  auto forward_distance = velocity * FLAGS_look_forward_time_sec;

  return forward_distance > FLAGS_look_forward_short_distance //look_forward_short_distance = 70
             ? FLAGS_look_forward_long_distance   //look_forward_long_distance = 70
             : FLAGS_look_forward_short_distance;
}

LaneWaypoint PncMap::ToLaneWaypoint(//将routing::LaneWayPoint转化为hdmap::LaneWayPoint
    const routing::LaneWaypoint &waypoint) const {
  auto lane = hdmap_->GetLaneById(hdmap::MakeMapId(waypoint.id()));
  CHECK(lane) << "invalid lane id: " << waypoint.id();
  return LaneWaypoint(lane, waypoint.s());
}

//将routing::LaneSegment转化为hdmap::LaneSegment
LaneSegment PncMap::ToLaneSegment(const routing::LaneSegment &segment) const {
  auto lane = hdmap_->GetLaneById(hdmap::MakeMapId(segment.id()));
  CHECK(lane) << "invalid lane id: " << segment.id();
  return LaneSegment(lane, segment.start_s(), segment.end_s());
}

//计算next_routing_waypoint_index_，即下一个waypoint在routing_waypoint_index_中的索引
void PncMap::UpdateNextRoutingWaypointIndex(int cur_index) {  //cur_index是当前车辆位置在route_indices_中的序号
  if (cur_index < 0) {
    next_routing_waypoint_index_ = 0; //next_routing_waypoint_index_的默认值是0
    return;
  }
  if (cur_index >= static_cast<int>(route_indices_.size())) {
    next_routing_waypoint_index_ = routing_waypoint_index_.size() - 1;  //routing_waypoint_index_存储RequestRequest的每个Waypoint信息{waypoint, waypoint在route_indices_中的索引}
    return;   //next_routing_waypoint_index_是下一个waypoint在routing_waypoint_index_中的索引
  }
  // search backwards when the car is driven backward on the route.车辆倒车，向后查找
  while (next_routing_waypoint_index_ != 0 &&   //next_routing_waypoint_index_初始值为0
         next_routing_waypoint_index_ < routing_waypoint_index_.size() &&
         routing_waypoint_index_[next_routing_waypoint_index_].index >  //即下一个waypoint在route_indices_中的索引要比cur_index(即当前车辆在route_indices_中的索引)大
             cur_index) {
    --next_routing_waypoint_index_;
  }
  while (next_routing_waypoint_index_ != 0 &&
         next_routing_waypoint_index_ < routing_waypoint_index_.size() &&
         routing_waypoint_index_[next_routing_waypoint_index_].index ==
             cur_index &&
         adc_waypoint_.s <  //LaneWaypoint adc_waypoint_;   车辆在对应车道上的投影点
             routing_waypoint_index_[next_routing_waypoint_index_].waypoint.s) {
    --next_routing_waypoint_index_;
  }
  // search forwards  车辆前进，向前查找
  while (next_routing_waypoint_index_ < routing_waypoint_index_.size() &&
         routing_waypoint_index_[next_routing_waypoint_index_].index <
             cur_index) {
    ++next_routing_waypoint_index_;
  }
  while (next_routing_waypoint_index_ < routing_waypoint_index_.size() && //
         cur_index ==
             routing_waypoint_index_[next_routing_waypoint_index_].index &&
         adc_waypoint_.s >=
             routing_waypoint_index_[next_routing_waypoint_index_].waypoint.s) {
    ++next_routing_waypoint_index_;
  }
  if (next_routing_waypoint_index_ >= routing_waypoint_index_.size()) {
    next_routing_waypoint_index_ = routing_waypoint_index_.size() - 1;
  }
}

std::vector<routing::LaneWaypoint> PncMap::FutureRouteWaypoints() const {
  const auto &waypoints = routing_.routing_request().waypoint();  //repeated LaneWaypoint
  ADEBUG << "FutureRouteWaypoints : waypoints size : " << waypoints.size() << " next_routing_waypoint_index_ : " << next_routing_waypoint_index_;
  return std::vector<routing::LaneWaypoint>(    //返回的是未来将要经过的waypoint
      waypoints.begin() + next_routing_waypoint_index_, waypoints.end());
}

//根据车辆的位置adc_index更新range_start_,range_end_,range_lane_ids_
void PncMap::UpdateRoutingRange(int adc_index) {//adc_index = -1
  // track routing range.
  ADEBUG << "UpdateRoutingRange : ";
  if (range_start_ > adc_index || range_end_ < adc_index) {//range_start = 0, range_end = 0
    range_lane_ids_.clear();
    range_start_ = std::max(0, adc_index - 1);//max(0, -2)
    range_end_ = range_start_;
  }
                                              //range_start_        adc_index
                                              //0,                   2
                                              //1,                   3
                                              //2,                   4
  while (range_start_ + 1 < adc_index) {  //保证range_start - 1 = adc_index
    range_lane_ids_.erase(route_indices_[range_start_].segment.lane->id().id());  //把在range_start_之前的segment（对应的id）都删除
    ++range_start_;
  }
    //route_indices_在273行被赋值
  while (range_end_ < static_cast<int>(route_indices_.size())) {//0 <     把rout_indices_中所有不同的id都加入range_lane_ids_中
    const auto &lane_id = route_indices_[range_end_].segment.lane->id().id();
    if (range_lane_ids_.count(lane_id) == 0) {
      range_lane_ids_.insert(lane_id);  //range_lane_ids_应该是车辆能够走的id集合，就在这里赋值
    } else {
      break;
    }
    ++range_end_;
  }
}

bool PncMap::UpdateVehicleState(const VehicleState &vehicle_state) {  //每周期都会被调用
  if (!ValidateRouting(routing_)) {
    AERROR << "The routing is invalid when updatting vehicle state";
    return false;
  }
  if (!adc_state_.has_x() ||  //应该是adc_state_没赋值前进入，adc_state_保存的是上一帧的车辆状态？
      common::util::DistanceXY(adc_state_, vehicle_state) > //勾股定理求距离
          FLAGS_replan_lateral_distance_threshold +   //replan_lateral_distance_threshold = 0.5
              FLAGS_replan_longitudinal_distance_threshold) { //replan_longitudinal_distance_threshold = 2.0
    // position is reset, but not replan
    next_routing_waypoint_index_ = 0;
    adc_route_index_ = -1;
    stop_for_destination_ = false;
  }

  adc_state_ = vehicle_state;                   //LaneWaypoint adc_waypoint_;
  if (!GetNearestPointFromRouting(vehicle_state, &adc_waypoint_)) {//根据车辆当前位置，在可行驶车道中找出距离车辆最近的一条车道，并给出车道上距离车辆最近的点，封装成LaneWaypoint
    AERROR << "Failed to get waypoint from routing with point: "
           << "(" << vehicle_state.x() << ", " << vehicle_state.y() << ", "
           << vehicle_state.z() << ")";
    return false;
  }
  int route_index = GetWaypointIndex(adc_waypoint_);  //adc_waypoint_在route_indices_中的索引
  ADEBUG << "GetWaypointIndex = " << route_index;
  if (route_index < 0 ||
      route_index >= static_cast<int>(route_indices_.size())) {   //正常route_index最大值是route_indices_.size() - 1
    AERROR<<"route_index "<<route_index;
    AERROR<<"static_cast<int>(route_indices_.size()) "<<static_cast<int>(route_indices_.size());
    AERROR << "Could not find waypoint " << adc_waypoint_.DebugString();
    return false;
  }

  // track how many routing request waypoints the adc have passed.
  UpdateNextRoutingWaypointIndex(route_index);  //查询下一个waypoint在routing_waypoint_index_中的索引，routing_waypoint_index_存储RequestRequest的每个Waypoint信息{waypoint, waypoint在route_indices_中的索引}
  adc_route_index_ = route_index;//车辆投影点所在LaneSegment在route_indices_中的索引
  UpdateRoutingRange(adc_route_index_);//根据车辆的位置adc_route_index_更新range_start_,range_end_,range_lane_ids_

  if (routing_waypoint_index_.empty()) {
    AERROR << "No routing waypoint index";
    return false;
  }
  //next_routing_waypoint_index_ : 下一个最近查询点在routing_waypoint_index_中的索引
  int last_index = GetWaypointIndex(routing_waypoint_index_.back().waypoint); //RoutingRequest中最后一个waypoint在route_indices_中的索引
  if (next_routing_waypoint_index_ == routing_waypoint_index_.size() - 1 ||
      (!stop_for_destination_ &&
       last_index == routing_waypoint_index_.back().index)) {
    stop_for_destination_ = true;   //到达目的地标志，在frame.cc/CreateReferenceLineInfo()中被使用
    ADEBUG << "next_routing_waypoint_index : " << next_routing_waypoint_index_;
  }
  return true;
}

bool PncMap::IsNewRouting(const routing::RoutingResponse &routing) const {
  return IsNewRouting(routing_, routing);
}

bool PncMap::IsNewRouting(const routing::RoutingResponse &prev,
                          const routing::RoutingResponse &routing) {
  if (!ValidateRouting(routing)) {
    ADEBUG << "The provided routing is invalid";
    return false;
  }
  return !common::util::IsProtoEqual(prev, routing);
}

//更新路由信息，只在reference_line_provider.cc/CreateReferenceLine()/595行被调用，有新routing时调用
//更新了route_indices_，all_lane_ids_，range_start_，range_end_，routing_waypoint_index_等信息，车辆位置adc_route_index_好像不是在这里更新
bool PncMap::UpdateRoutingResponse(const routing::RoutingResponse &routing) {   //RoutingResponse定义在/routing/proto/routing.proto中
  range_lane_ids_.clear();  //range_lane_ids_应该是车辆当前位置到终点的id集合
  route_indices_.clear();//RoutingResponse中所有LaneSegment及其对应的road,passage,segment编号，在没有再次routing前，它的值不会变化
  all_lane_ids_.clear();//RoutingResponse中所有Lane的id
  for (int road_index = 0; road_index < routing.road_size(); ++road_index) {//road--passage--segment
    const auto &road_segment = routing.road(road_index);
    for (int passage_index = 0; passage_index < road_segment.passage_size();
         ++passage_index) {
      const auto &passage = road_segment.passage(passage_index);
      for (int lane_index = 0; lane_index < passage.segment_size();
           ++lane_index) {
            all_lane_ids_.insert(passage.segment(lane_index).id());
            route_indices_.emplace_back();    //std::vector<RouteIndex>类型，保存LaneSegment及其对应的road_passage_lane序号
            route_indices_.back().segment =
                ToLaneSegment(passage.segment(lane_index));   //segnent --> LaneSegment，应该是将routing::LaneSegment转换为map::LaneSegment
        if (route_indices_.back().segment.lane == nullptr) {
          AERROR << "Fail to get lane segment from passage.";
          return false;
        }
        route_indices_.back().index = {road_index, passage_index, lane_index};
      }
    }
  }

  range_start_ = 0;   //应该是车辆能够走的路径范围的起点，在route_indices_(vector)中的序号
  range_end_ = 0;     //应该是车辆能够走的路径范围的终点，在route_indices_中的序号
  adc_route_index_ = -1;  //应该是车辆当前所在位置在route_indices_中的序号
  next_routing_waypoint_index_ = 0;
    ADEBUG << "next_routing_waypoint_index : " << next_routing_waypoint_index_;
  UpdateRoutingRange(adc_route_index_);//更新还未走过的Lane id，更新range_start_和range_end_，adc_route_index_在UpdateVehicleState()中更新

  routing_waypoint_index_.clear();//routing_waypoint_index_用于保存RequestRequest的waypoint信息（lane, s），以及对应在route_indices_中的index
  int i = 0;
  const auto &request_waypoints = routing.routing_request().waypoint();//取出RequestRequest中的waypoint，返回vector<LaneWaypoint>
  if (request_waypoints.empty()) {
    AERROR << "Invalid routing: no request waypoints";
    return false;
  }
  for (std::size_t j = 0; j < route_indices_.size(); ++j) {
    while (i < request_waypoints.size() &&
           RouteSegments::WithinLaneSegment(route_indices_[j].segment,//根据lane id 和 s 判读waypoint在哪一个LaneSegment中
                                            request_waypoints.Get(i))) {  //判断每一个waypoint在哪个LaneSegment中
      routing_waypoint_index_.emplace_back(   //存储RequestRequest的每个Waypoint信息{waypoint, waypoint在route_indices_中的索引}
          LaneWaypoint(route_indices_[j].segment.lane,//添加waypoint信息
                       request_waypoints.Get(i).s()),
          j);
      ++i;
    }
  }
  routing_ = routing;
  adc_waypoint_ = LaneWaypoint();//LaneWaypoint()默认构造函数
  stop_for_destination_ = false;
  return true;
}

const routing::RoutingResponse &PncMap::routing_response() const {
  return routing_;
}

bool PncMap::ValidateRouting(const RoutingResponse &routing) {
  const int num_road = routing.road_size();
  if (num_road == 0) {
    AERROR << "Route is empty.";
    return false;
  }
  if (!routing.has_routing_request() ||
      routing.routing_request().waypoint_size() < 2) {
    AERROR << "Rotuing does not have request";
    return false;
  }
  for (const auto &waypoint : routing.routing_request().waypoint()) {
    if (!waypoint.has_id() || !waypoint.has_s()) {
      AERROR << "Routing waypoint has no lane_id or s";
      return false;
    }
  }
  return true;
}

int PncMap::SearchForwardWaypointIndex(int start,
                                       const LaneWaypoint &waypoint) const {
  int i = std::max(start, 0);
  while (
      i < static_cast<int>(route_indices_.size()) &&
      !RouteSegments::WithinLaneSegment(route_indices_[i].segment, waypoint)) {
    ++i;
  }
  return i;
}

int PncMap::SearchBackwardWaypointIndex(int start,
                                        const LaneWaypoint &waypoint) const {
  int i = std::min(static_cast<int>(route_indices_.size() - 1), start);
  while (
      i >= 0 &&
      !RouteSegments::WithinLaneSegment(route_indices_[i].segment, waypoint)) {
    --i;
  }
  return i;
}

int PncMap::NextWaypointIndex(int index) const {
  if (index >= static_cast<int>(route_indices_.size() - 1)) {
    return route_indices_.size() - 1;
  } else if (index < 0) {
    return 0;
  } else {
    return index + 1;
  }
}

//根据adc_waypoint_的车道id和累积距离前向或后向的查询route_indices_
int PncMap::GetWaypointIndex(const LaneWaypoint &waypoint) const {
  ADEBUG << "GetWaypointIndex : ";              //adc_route_index_应该是车辆当前所在位置在route_indices_中的序号
  int forward_index = SearchForwardWaypointIndex(adc_route_index_, waypoint);//从adc_route_index_开始向前搜索，并返回waypoint在route_indices_中序号
  ADEBUG << "forward_index = " << forward_index;
  if (forward_index >= static_cast<int>(route_indices_.size())) {
    return SearchBackwardWaypointIndex(adc_route_index_, waypoint); //从adc_route_index_开始向后搜索，并返回waypoint在route_indices_中index
  } else {
    if (forward_index == adc_route_index_ ||
        forward_index == adc_route_index_ + 1) {  //adc_route_index_初始值-1
      return forward_index;
    }
    auto backward_index =
        SearchBackwardWaypointIndex(adc_route_index_, waypoint);
    if (backward_index < 0) {
      return forward_index;
    }
    if (backward_index + 1 == adc_route_index_) {
      return backward_index;
    } else {
      return forward_index;
    }
  }
}

bool PncMap::PassageToSegments(routing::Passage passage,
                               RouteSegments *segments) const {
  CHECK_NOTNULL(segments);
  segments->clear();
  for (const auto &lane : passage.segment()) {  //返回routing::LaneSegment类型
    auto lane_ptr = hdmap_->GetLaneById(hdmap::MakeMapId(lane.id()));
    if (!lane_ptr) {
      AERROR << "Failed to find lane : " << lane.id();
      return false;
    }
    segments->emplace_back(lane_ptr, std::max(0.0, lane.start_s()),   //保存了lane id, start_s, end_s
                           std::min(lane_ptr->total_length(), lane.end_s()));
  }
  return !segments->empty();
}
//需要变道的情况，返回的是road中当前的passage的索引，和变道的passage的索引
std::vector<int> PncMap::GetNeighborPassages(const routing::RoadSegment &road,  //查询车辆当前位置下，附近的passage
                                             int start_passage) const {
  CHECK_GE(start_passage, 0);
  CHECK_LE(start_passage, road.passage_size());
  std::vector<int> result;
  const auto &source_passage = road.passage(start_passage);   //返回routing::Passage类型，当前passage
  result.emplace_back(start_passage);   //change_lane_type在map/pnc_map/route_segments.h中有些介绍，change_lane_type是在Routing模块中设置的？
  if (source_passage.change_lane_type() == routing::FORWARD) {  //直行道，无法变道，id:987/986（直道），1007/991/1016（弯道）等有对向车道的Lane的change_lane_type是Forward
    return result;
  }
  //can_exit是在Routing模块中设置的，根据日志，需要变道的场景最后一个passage是true，前面的passage都是false
  if (source_passage.can_exit()) {  // no need to change lane 当前passage已准备退出，id:987/986（直道），1007/991/1016（弯道）等有对向车道的Lane的can_exit是true
    return result;
  }
  RouteSegments source_segments;
  if (!PassageToSegments(source_passage, &source_segments)) {   //将routing::Passage类型转为hdmap::RouteSegments类型
    AERROR << "failed to convert passage to segments";
    return result;
  }
  //next_routing_waypoint_index_，即下一个waypoint在routing_waypoint_index_中的索引，routing_waypoint_index_存储RequestRequest的每个Waypoint信息{waypoint, waypoint在route_indices_中的索引}
  if (next_routing_waypoint_index_ < routing_waypoint_index_.size() &&    //下一个必经waypoint在当前passage中
      source_segments.IsWaypointOnSegment(
          routing_waypoint_index_[next_routing_waypoint_index_].waypoint)) {
    ADEBUG << "need to pass next waypoint[" << next_routing_waypoint_index_
           << "] before change lane";
    return result;
  }
  std::unordered_set<std::string> neighbor_lanes;   //车辆在左转或者右转车道上（应该不是在左转或右转，而是需要变道）
  if (source_passage.change_lane_type() == routing::LEFT) { //LEFT可能是属于需要左变道的情况，change_lane_type在modules\routing\core\result_generator.cc赋值
    for (const auto &segment : source_segments) { //segment 是 LaneSegment类型
      for (const auto &left_id :
           segment.lane->lane().left_neighbor_forward_lane_id()) {
        neighbor_lanes.insert(left_id.id());
      }
    }
  } else if (source_passage.change_lane_type() == routing::RIGHT) {
    for (const auto &segment : source_segments) {
      for (const auto &right_id :
           segment.lane->lane().right_neighbor_forward_lane_id()) {
        neighbor_lanes.insert(right_id.id());
      }
    }
  }

  for (int i = 0; i < road.passage_size(); ++i) {   //为什么要在同一个road里？source_segments的left或right可能添加不是一个road的lane
    if (i == start_passage) {
      continue;
    }
    const auto &target_passage = road.passage(i);
    for (const auto &segment : target_passage.segment()) {
      if (neighbor_lanes.count(segment.id())) {
        result.emplace_back(i);
        break;
      }
    }
  }
  return result;
}

bool PncMap::GetRouteSegments(const VehicleState &vehicle_state,  //在reference_line_provider.cc/CreateRouteSegments()/559行被调用
                              std::list<RouteSegments> *const route_segments) {
  ADEBUG << "GetRouteSegments1 : ";
  double look_forward_distance =                //70
      LookForwardDistance(vehicle_state.linear_velocity());
  double look_backward_distance = FLAGS_look_backward_distance; //  10
  return GetRouteSegments(vehicle_state, look_backward_distance,
                          look_forward_distance, route_segments);
}

//生成连接起来的可通行passage，为生成参考线做准备
bool PncMap::GetRouteSegments(const VehicleState &vehicle_state,
                              const double backward_length,
                              const double forward_length,
                              std::list<RouteSegments> *const route_segments) { //list<RouteSegments>的元素最多为2个，GetNeighborPassages()返回几个就有几个
  if (!UpdateVehicleState(vehicle_state)) {//更新车辆状态，确定车辆在route_indices_中的位置
    AERROR << "Failed to update vehicle state in pnc_map";
    return false;
  }
  // vehicle has to be this close to lane center before considering change
  // lane
  if (!adc_waypoint_.lane || adc_route_index_ < 0 ||  //adc_waypoint_在UpdateVehicleState()中被赋值，是车辆距离可行驶车道最近的点
      adc_route_index_ >= static_cast<int>(route_indices_.size())) {  //adc_route_index_是车辆当前位置在route_indices_中的索引
    AERROR << "Invalid vehicle state in pnc_map, update vehicle state first";
    return false;
  }
  const auto &route_index = route_indices_[adc_route_index_].index; //返回array<int, 3>类型，包括{road,passage,segment}索引
  const int road_index = route_index[0];  //应该是获取车辆当前所在road index
  const int passage_index = route_index[1]; //获取passage index
  const auto &road = routing_.road(road_index);   //返回RoadSegment类型
  // raw filter to find all neighboring passages
  auto drive_passages = GetNeighborPassages(road, passage_index);//查询车辆相邻可驶入的passage，返回std::vector<int>类型，int是passage在road中的索引
  for (const int index : drive_passages) {  //返回的drive_passages包括当前passage，要变道的话会有多个元素
    const auto &passage = road.passage(index);  //获取该road的对应的passage
    RouteSegments segments;   //定义在route_segments.h中，class RouteSegments : public std::vector<LaneSegment>
    if (!PassageToSegments(passage, &segments)) { //将routing::Passage类型转为hdmap::RouteSegments类型
      ADEBUG << "Failed to convert passage to lane segments.";
      continue;
    }
    PointENU nearest_point =
        MakePointENU(adc_state_.x(), adc_state_.y(), adc_state_.z());   //adc_state_即车辆的位置
    if (index == passage_index) { //即当前passage，而不是要变道的passage
      nearest_point = adc_waypoint_.lane->GetSmoothPoint(adc_waypoint_.s);
    }
    common::SLPoint sl;
    LaneWaypoint segment_waypoint;  //定义在path.h中
    if (!segments.GetProjection(nearest_point, &sl, &segment_waypoint)) {//将当前车辆坐标投影到passage，s的起点是该RouteSegments的起点
      ADEBUG << "Failed to get projection from point: "
             << nearest_point.ShortDebugString();
      continue;
    }
    if (index != passage_index) { //变道的passage, 检查passage是否可驶入
      if (!segments.CanDriveFrom(adc_waypoint_)) {
        ADEBUG << "You cannot drive from current waypoint to passage: "
               << index;
        continue;
      }
    }
    route_segments->emplace_back();   //drive_passages有几条，route_segments就有几个元素
    const auto last_waypoint = segments.LastWaypoint(); //返回segments的最后一个LaneSegment的LaneWaypoint
    if (!ExtendSegments(segments, sl.s() - backward_length, //sl.s()是投影点在passage段起点的累计距离，非整个Road的累计距离
                        sl.s() + forward_length, &route_segments->back())) {  //向前、向后获取足够的LaneSegment，满足backward_length和forward_length要求
      AERROR << "Failed to extend segments with s=" << sl.s()
             << ", backward: " << backward_length
             << ", forward: " << forward_length;
      return false;
    }
    if (route_segments->back().IsWaypointOnSegment(last_waypoint)) {
      route_segments->back().SetRouteEndWaypoint(last_waypoint);
    }
    route_segments->back().SetCanExit(passage.can_exit());
    route_segments->back().SetNextAction(passage.change_lane_type());
    std::string route_segment_id =
        std::to_string(road_index) + "_" + std::to_string(index);
    route_segments->back().SetId(route_segment_id);
    route_segments->back().SetStopForDestination(stop_for_destination_);  //保存到达终点标志，在frame.cc/CreateReferenceLineInfo()中被使用
    if (index == passage_index) {
      route_segments->back().SetIsOnSegment(true);
      route_segments->back().SetPreviousAction(routing::FORWARD);
    } else if (sl.l() > 0) {
      route_segments->back().SetPreviousAction(routing::RIGHT);
    } else {
      route_segments->back().SetPreviousAction(routing::LEFT);
    }
  }
  return !route_segments->empty();
}

//从车辆将要经过的lane中，找出距离车辆最近的点，并封装成LaneWaypoint
bool PncMap::GetNearestPointFromRouting(const VehicleState &state,
                                        LaneWaypoint *waypoint) const {
  const double kMaxDistance = 10.0;  // meters.
  const double kHeadingBuffer = M_PI / 10;
  waypoint->lane = nullptr;
  std::vector<LaneInfoConstPtr> lanes;
  auto point = common::util::MakePointENU(state.x(), state.y(), state.z());//当前车辆所在点
  const int status = hdmap_->GetLanesWithHeading(
      point, kMaxDistance, state.heading(), M_PI / 2.0 + kHeadingBuffer, &lanes); //大约是90+18°
  if (status < 0) {
    AERROR << "failed to get lane from point " << point.ShortDebugString();
    return false;
  }
  if (lanes.empty()) {
    AERROR << "No valid lane found within " << kMaxDistance
           << " meters with heading " << state.heading();
    return false;
  }
  std::vector<LaneInfoConstPtr> valid_lanes;  //用于保存在point附近的且在range_lane_ids_中的Lane
  std::copy_if(lanes.begin(), lanes.end(), std::back_inserter(valid_lanes), //将lanes中且存在于range_lane_ids_的Lane放入valid_lanes中
               [&](LaneInfoConstPtr ptr) {
                 return range_lane_ids_.count(ptr->lane().id().id()) > 0;   //range_lane_ids_应该是车辆能够走的id集合，在186行赋值
               });
  if (valid_lanes.empty()) {    //如果上一步处理完valid_lanes是空，则将range_lane_ids_换成all_lane_ids_再做一遍
    std::copy_if(lanes.begin(), lanes.end(), std::back_inserter(valid_lanes),
                 [&](LaneInfoConstPtr ptr) {
                   return all_lane_ids_.count(ptr->lane().id().id()) > 0;
                 });
  }

  // get nearest_wayponints for current position
  double min_distance = std::numeric_limits<double>::infinity();
  for (const auto &lane : valid_lanes) {//从valid_lanes中找一条离车辆当前位置最近的Lane
    if (range_lane_ids_.count(lane->id().id()) == 0) {
      continue;
    }
    {
      double s = 0.0;
      double l = 0.0;
      if (!lane->GetProjection({point.x(), point.y()}, &s, &l)) {//将车辆所在点投影到lane上
        return false;
      }
      constexpr double kEpsilon = 0.5;
      if (s > (lane->total_length() + kEpsilon) || (s + kEpsilon) < 0.0) {  //满足该条件是否说明车辆的投影点不在Lane上
        continue;
      }
    }
    double distance = 0.0;
    common::PointENU map_point =
        lane->GetNearestPoint({point.x(), point.y()}, &distance);
    if (distance < min_distance) {
      min_distance = distance;
      double s = 0.0;
      double l = 0.0;
      if (!lane->GetProjection({map_point.x(), map_point.y()}, &s, &l)) {
        AERROR << "Failed to get projection for map_point "
               << map_point.DebugString();
        return false;
      }
      waypoint->lane = lane;
      waypoint->s = s;
    }
  }
  if (waypoint->lane == nullptr) {
    AERROR << "failed to find nearest point " << point.ShortDebugString();
    return false;
  }
  return true;
  //return waypoint->lane != nullptr;
}

LaneInfoConstPtr PncMap::GetRouteSuccessor(LaneInfoConstPtr lane) const {
  if (lane->lane().successor_id_size() == 0) {
    return nullptr;
  }
  hdmap::Id preferred_id = lane->lane().successor_id(0);
  for (const auto &lane_id : lane->lane().successor_id()) {
    if (range_lane_ids_.count(lane_id.id()) != 0) {
      preferred_id = lane_id;
      break;
    }
  }
  return hdmap_->GetLaneById(preferred_id);
}

LaneInfoConstPtr PncMap::GetRoutePredecessor(LaneInfoConstPtr lane) const {
  if (lane->lane().predecessor_id_size() == 0) {
    return nullptr;
  }
  hdmap::Id preferred_id = lane->lane().predecessor_id(0);
  for (const auto &lane_id : lane->lane().predecessor_id()) {
    if (range_lane_ids_.count(lane_id.id()) != 0) {
      preferred_id = lane_id;
      break;
    }
  }
  return hdmap_->GetLaneById(preferred_id);
}

bool PncMap::ExtendSegments(const RouteSegments &segments,
                            const common::PointENU &point, double look_backward,
                            double look_forward,
                            RouteSegments *extended_segments) {
  common::SLPoint sl;
  LaneWaypoint waypoint;
  if (!segments.GetProjection(point, &sl, &waypoint)) {
    AERROR << "point: " << point.ShortDebugString() << " is not on segment";
    return false;
  }
  return ExtendSegments(segments, sl.s() - look_backward, sl.s() + look_forward,
                        extended_segments);
}

//由于start_s是车辆当前的s-look_backward，end_s是车辆当前s+look_forward，所以随着车辆向前走，车辆的s在增加，start_s和end_s也在增加
bool PncMap::ExtendSegments(const RouteSegments &segments, double start_s,  //segments里设置了由passage得到的每个LaneSegment, LaneSegment包含lane id, start_s, end_s
                            double end_s,     //形参里的start_s, end_s是有车辆当前点的s减去向后/加上向前的延伸距离，后得到的，start_s可能<0
                            RouteSegments *const truncated_segments) const {  //truncated:截断的，参数里的segments应该是完整的
  if (segments.empty()) {
    AERROR << "The input segments is empty";
    return false;
  }
  CHECK_NOTNULL(truncated_segments);
  truncated_segments->SetProperties(segments);

  if (start_s >= end_s) {
    AERROR << "start_s(" << start_s << " >= end_s(" << end_s << ")";
    return false;
  }
  const double kRouteEpsilon = 1e-3;
  // Extend the trajectory towards the start of the trajectory.
  if (start_s < 0) {  //说明需要搜寻前继车道
    const auto &first_segment = *segments.begin();  //返回LaneSegment类型
    auto lane = first_segment.lane;
    double s = first_segment.start_s;
    double extend_s = -start_s;   //前置lane应该截取的s长度
    std::vector<LaneSegment> extended_lane_segments;
    while (extend_s > kRouteEpsilon) {
      if (s <= kRouteEpsilon) {   //s一般应该是0，那么就要获取前置lane，假如s大于0，当前lane还能截取一部分
        lane = GetRoutePredecessor(lane);   //如果前置lane的total_length()还不够减，就要用到前前置lane
        if (lane == nullptr) {
          break;
        }
        s = lane->total_length();
      } else {
        const double length = std::min(s, extend_s);
        extended_lane_segments.emplace_back(lane, s - length, s); //添加前置lane的lane, start_s, end_s
        extend_s -= length;
        s -= length;
      }
    }
    truncated_segments->insert(truncated_segments->begin(),     //从向后延伸的最后的LaneSegment开始添加
                               extended_lane_segments.rbegin(),
                               extended_lane_segments.rend());
  }
  double router_s = 0;
  //start_s<0时，处理前置车道，到这里已经处理完了前置车道，开始处理当前车道，根据start_s和end_s从segments中截取
  for (const auto &lane_segment : segments) {
    //有前置车道时，adjusted_start_s取当前车道lane_segment的star_s，没有时，adjusted_start_s根据lane_segment的长度递增
    const double adjusted_start_s = std::max(
        start_s - router_s + lane_segment.start_s, lane_segment.start_s); //确定起点，假如需要用到前继车道，那么就从0开始，如果不要用到前继车道，那么从start_s - router_s + lane_segment.start_s开始
    const double adjusted_end_s =
        std::min(end_s - router_s + lane_segment.start_s, lane_segment.end_s);  //确定终点，不够长的话就要用到后置Lane，如果够长，那么结束于end_s - router_s + lane_segment.start_s，如果不够长，那么结束于lane_segment.end_s
    if (adjusted_start_s < adjusted_end_s) {
      if (!truncated_segments->empty() &&
          truncated_segments->back().lane->id().id() ==
              lane_segment.lane->id().id()) {
        truncated_segments->back().end_s = adjusted_end_s;
      } else {
        truncated_segments->emplace_back(lane_segment.lane, adjusted_start_s,
                                         adjusted_end_s);
      }
    }
    router_s += (lane_segment.end_s - lane_segment.start_s);  //router_s用于记录遍历过的lane_segment的总长度
    if (router_s > end_s) {
      break;
    }
  }
  // Extend the trajectory towards the end of the trajectory. 进入这里说明当前车道不够长？
  if (router_s < end_s && !truncated_segments->empty()) {   //router_s < end_s表示当前车道不够长
    auto &back = truncated_segments->back();
    if (back.lane->total_length() > back.end_s) { //代表什么意思？说明当前车道还没截取完，还有剩余？
      double origin_end_s = back.end_s;
      back.end_s =
          std::min(back.end_s + end_s - router_s, back.lane->total_length());
      router_s += back.end_s - origin_end_s;
    }
  }
  if (router_s < end_s) {
    auto last_lane = GetRouteSuccessor(segments.back().lane);   //获取后继车道信息
    double last_s = 0.0;
    while (router_s < end_s - kRouteEpsilon) {  //const double kRouteEpsilon = 1e-3;
      if (last_lane == nullptr) {
        break;
      }
      if (last_s >= last_lane->total_length() - kRouteEpsilon) {
        last_lane = GetRouteSuccessor(last_lane);
        last_s = 0.0;
      } else {
        const double length =
            std::min(end_s - router_s, last_lane->total_length() - last_s);
        truncated_segments->emplace_back(last_lane, last_s, last_s + length);
        router_s += length;
        last_s += length;
      }
    }
  }
  return true;
}

void PncMap::AppendLaneToPoints(LaneInfoConstPtr lane, const double start_s,  //将RouteSegments离散化为MapPathiPoint
                                const double end_s,
                                std::vector<MapPathPoint> *const points) {
  if (points == nullptr || start_s >= end_s) {
    return;
  }
  double accumulate_s = 0.0;
  for (size_t i = 0; i < lane->points().size(); ++i) {
    if (accumulate_s >= start_s && accumulate_s <= end_s) {
      points->emplace_back(lane->points()[i], lane->headings()[i],
                           LaneWaypoint(lane, accumulate_s));
    }
    if (i < lane->segments().size()) {//lane->segments()返回  vector<jmc_auto::common::math::LineSegment2d>
      const auto &segment = lane->segments()[i];
      const double next_accumulate_s = accumulate_s + segment.length();
      if (start_s > accumulate_s && start_s < next_accumulate_s) {
        points->emplace_back(         //加入段起点
            segment.start() +
                segment.unit_direction() * (start_s - accumulate_s),
            lane->headings()[i], LaneWaypoint(lane, start_s));
      }
      if (end_s > accumulate_s && end_s < next_accumulate_s) {
        points->emplace_back(       //加入段终点
            segment.start() + segment.unit_direction() * (end_s - accumulate_s),
            lane->headings()[i], LaneWaypoint(lane, end_s));
      }
      accumulate_s = next_accumulate_s;
    }
    if (accumulate_s > end_s) {
      break;
    }
  }
}

bool PncMap::CreatePathFromLaneSegments(const RouteSegments &segments,
                                        Path *const path) {
  std::vector<MapPathPoint> points;
  for (const auto &segment : segments) {
    AppendLaneToPoints(segment.lane, segment.start_s, segment.end_s, &points);
  }
  RemoveDuplicates(&points);  //去除冗余点

  if (points.size() < 2) {
    AWARN << "Cannot create path from " << points.size()
          << " points. Expecting more than 2.";
    return false;
  }
  //将MapPathPoint两两组合成一个个新的LaneSegment2d，函数在path.cc中
  *path = Path(points, segments, kTrajectoryApproximationMaxError);//kTrajectoryApproximationMaxError = 2.0;
  return true;
}

}  // namespace hdmap
}  // namespace jmc_auto
