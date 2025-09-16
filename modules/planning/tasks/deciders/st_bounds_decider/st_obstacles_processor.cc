/******************************************************************************
 * Copyright 2019 The jmc_auto Authors. All Rights Reserved.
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

#include "modules/planning/tasks/deciders/st_bounds_decider/st_obstacles_processor.h"

#include <algorithm>
#include <unordered_set>

#include "modules/common/proto/pnc_point.pb.h"
#include "modules/planning/proto/decision.pb.h"

//#include "cyber/common/log.h"
#include "modules/common/log.h"
#include "modules/common/configs/vehicle_config_helper.h"
#include "modules/common/math/line_segment2d.h"
#include "modules/common/math/vec2d.h"
#include "modules/common/util/util.h"
#include "modules/planning/common/planning_gflags.h"

namespace jmc_auto {
namespace planning {

using jmc_auto::common::ErrorCode;
using jmc_auto::common::PathPoint;
using jmc_auto::common::Status;
using jmc_auto::common::math::Box2d;
using jmc_auto::common::math::LineSegment2d;
using jmc_auto::common::math::Vec2d;

namespace {
// ObsTEdge contains: (is_starting_t, t, s_min, s_max, obs_id).
using ObsTEdge = std::tuple<int, double, double, double, std::string>;
}  // namespace

void STObstaclesProcessor::Init(const double planning_distance,
                                const double planning_time,   //8.0
                                const PathData& path_data,
                                PathDecision* const path_decision) {  //顶层指针，指针指向不能改变
  planning_time_ = planning_time;
  planning_distance_ = planning_distance;
  path_data_ = path_data;
  vehicle_param_ = common::VehicleConfigHelper::GetConfig().vehicle_param();
  adc_path_init_s_ = path_data_.discretized_path().front().s();   //第一个s是0.0，见path_data.cc/SLToXY()
  path_decision_ = path_decision;

  obs_t_edges_.clear();
  obs_t_edges_idx_ = 0;

  obs_id_to_st_boundary_.clear();
  obs_id_to_decision_.clear();
  candidate_clear_zones_.clear();
  obs_id_to_alternative_st_boundary_.clear();
}

//保存不可忽略的障碍物的ST图信息，并将ST图进行排序
Status STObstaclesProcessor::MapObstaclesToSTBoundaries(  //在STBoundsDecider::InitSTBoundsDecider()/94行被调用
    PathDecision* const path_decision) {
  // Sanity checks.
  if (path_decision == nullptr) {
    const std::string msg = "path_decision is nullptr";
    return Status(ErrorCode::PLANNING_ERROR, msg);
  }
  if (planning_time_ < 0.0) {   //8.0  在Init()中赋值
    const std::string msg = "Negative planning time.";
    return Status(ErrorCode::PLANNING_ERROR, msg);
  }
  if (planning_distance_ < 0.0) { //在Init()中赋值
    const std::string msg = "Negative planning distance.";
    return Status(ErrorCode::PLANNING_ERROR, msg);
  }
  if (path_data_.discretized_path().size() <= 1) {
    const std::string msg = "Number of path points is too few.";
    return Status(ErrorCode::PLANNING_ERROR, msg);
  }
  obs_id_to_st_boundary_.clear();   //std::unordered_map<std::string, STBoundary> obs_id_to_st_boundary_;

  // Some preprocessing to save the adc_low_road_right segments.  更新低路权区域
  bool is_adc_low_road_right_beginning = true;  //path_point_decision_guide()在path_assessment_decider.cc/SetPathInfo()/420行中被赋值，但是当前程序不会运行到那，所以为空
  for (const auto& path_pt_info : path_data_.path_point_decision_guide()) {  //std::vector<std::tuple<double, PathPointType, double>>类型，即(s, PathPointType, distance to closest obstacle).
    double path_pt_s = 0.0;
    PathData::PathPointType path_pt_type;
    std::tie(path_pt_s, path_pt_type, std::ignore) = path_pt_info;  //std::tie用于创建一个tuple
    if (path_pt_type == PathData::PathPointType::OUT_ON_FORWARD_LANE ||   //表示在换道/借道过程中，且是同向车道
        path_pt_type == PathData::PathPointType::OUT_ON_REVERSE_LANE) {   //表示在借道过程中，且借用的是反向车道
      if (is_adc_low_road_right_beginning) {
        adc_low_road_right_segments_.emplace_back(path_pt_s, path_pt_s);  //应该是保存了换道/借道过程中，起始s和终止s，怎么判断处于借道/换道过程中在path_assessment_decider.cc/SetPathPointType()中判断
        is_adc_low_road_right_beginning = false;
      } else {
        adc_low_road_right_segments_.back().second = path_pt_s;   //最终将adc_low_road_right_segments_.back().second调整为PathPointType不为OUT_ON_FORWARD_LANE或OUT_ON_REVERSE_LANE的s，即结束换道/借道的s
      }
    } else if (path_pt_type == PathData::PathPointType::IN_LANE) {
      if (!is_adc_low_road_right_beginning) {
        is_adc_low_road_right_beginning = true;
      }
    }
  }

  // Map obstacles into ST-graph.
  // Go through every obstacle and plot them in ST-graph.
  std::unordered_set<std::string> non_ignore_obstacles;
  std::tuple<std::string, STBoundary, Obstacle*> closest_stop_obstacle;
  std::get<0>(closest_stop_obstacle) = "NULL";
  //遍历每一个障碍物，计算其st_boundary，该模块计算出的lower_points和upper_points分辨率较粗，碰撞校验不精确
  for (const auto* obs_item_ptr : path_decision->obstacles().Items()) {   //有终点障碍物，id:DEST
    // Sanity checks.
    Obstacle* obs_ptr = path_decision->Find(obs_item_ptr->Id());
    if (obs_ptr == nullptr) {
      const std::string msg = "Null obstacle pointer.";
      return Status(ErrorCode::PLANNING_ERROR, msg);
    }

    // Draw the obstacle's st-boundary.
    std::vector<STPoint> lower_points;  //lower_points是ST图中平行四边形下边的点，表示车头刚开始与障碍物碰撞
    std::vector<STPoint> upper_points;  //upper_points是ST图中平行四边形上边的点，表示车尾刚要离开障碍物，不再发生碰撞
    bool is_caution_obstacle = false;   //静态障碍物为true，或者与障碍物碰撞时在low road right segment
    double obs_caution_end_t = 0.0; //caution结束的时间
    if (!ComputeObstacleSTBoundary(*obs_ptr, &lower_points, &upper_points,  //终点障碍物情况下ComputeObstacleSTBoundary()返回false
                                   &is_caution_obstacle, &obs_caution_end_t)) {   //对于静态障碍物，lower_points和upper_points分别包含起始和终止的两个点，对于动态障碍物，是一连串的点
      // Obstacle doesn't appear on ST-Graph.
      continue;
    }
    auto boundary =   //返回STBoundary类型
        STBoundary::CreateInstanceAccurate(lower_points, upper_points); //对上下边界点不做删减，保留原始数据
    boundary.set_id(obs_ptr->Id());   //表示是这个id的障碍物生成的ST图
    if (is_caution_obstacle) {    //静态障碍物为true，或者与障碍物碰撞时在low road right segment
      boundary.set_obstacle_road_right_ending_t(obs_caution_end_t);
    }
    // Update the trimmed obstacle into alternative st-bound storage
    // for later uses.      将时间超过非低路权区域的上下边界删除
    while (lower_points.size() > 2 &&
           lower_points.back().t() > obs_caution_end_t) {
      lower_points.pop_back();
    }
    while (upper_points.size() > 2 &&
           upper_points.back().t() > obs_caution_end_t) {
      upper_points.pop_back();
    }
    auto alternative_boundary =   //经过删减后的STBoundary
        STBoundary::CreateInstanceAccurate(lower_points, upper_points);
    alternative_boundary.set_id(obs_ptr->Id());
    obs_id_to_alternative_st_boundary_[obs_ptr->Id()] = alternative_boundary;   //std::unordered_map<std::string, STBoundary>类型
    ADEBUG << "Obstacle " << obs_ptr->Id()
           << " has an alternative st-boundary with "
           << lower_points.size() + upper_points.size() << " points.";

    // Store all Keep-Clear zone together.
    if (obs_item_ptr->Id().find("KC") != std::string::npos) {   //keep clear zone也对应一个障碍物？KC障碍物应该是在/planning/traffic_rules/keep_clear.cc/ApplyRule()/53行被创建的
      candidate_clear_zones_.push_back(
          make_tuple(obs_ptr->Id(), boundary, obs_ptr));
      continue;
    }

    // Process all other obstacles than Keep-Clear zone.
    if (obs_ptr->Trajectory().trajectory_point().empty()) {
      // Obstacle is static.    静态障碍物
      if (std::get<0>(closest_stop_obstacle) == "NULL" || //找出最近的静态障碍物
          std::get<1>(closest_stop_obstacle).bottom_left_point().s() >  //说明当前boundary的bottom_left_point的s小于closest_stop_obstacle对应的s，即当前障碍物更靠近车辆
              boundary.bottom_left_point().s()) {   //bottom_left_point应该是车头第一次与障碍物接触时的s，每个障碍物都执行一次，得到距离车辆最近的障碍物
        // If this static obstacle is closer for ADC to stop, record it.
        closest_stop_obstacle =   //更新距离车辆最近的静态障碍物
            std::make_tuple(obs_ptr->Id(), boundary, obs_ptr);
      }
    } else {
      // Obstacle is dynamic.
      if (boundary.bottom_left_point().s() - adc_path_init_s_ <   //bottom_left_point表示障碍物第一次与轨迹有接触的时候，adc_path_init_s_是轨迹第一个点的s，表示该障碍物的起点在车后方？
              kSIgnoreThreshold &&    //constexpr double kSIgnoreThreshold = 0.01;
          boundary.bottom_left_point().t() > kTIgnoreThreshold) {   //constexpr double kTIgnoreThreshold = 0.1;
        // Ignore obstacles that are behind.
        // TODO(jiacheng): don't ignore if ADC is in dangerous segments.
        continue;
      }
      obs_id_to_st_boundary_[obs_ptr->Id()] = boundary; //保存动态障碍物id对应的ST图
      obs_ptr->set_path_st_boundary(boundary);
      non_ignore_obstacles.insert(obs_ptr->Id());   //不能被忽略的动态障碍物，即在车辆的起始点的前方的障碍物
      ADEBUG << "Adding " << obs_ptr->Id() << " into the ST-graph.";
    }
  }
  // For static obstacles, only retain the closest one (also considers
  // Keep-Clear zone here).     假如有KC zone比closest_stop_obstacle更靠近车辆，那么将closest_stop_obstacle更新为该KC zone
  // Note: We only need to check the overlapping between the closest obstacle
  //       and all the Keep-Clear zones. Because if there is another obstacle
  //       overlapping with a Keep-Clear zone, which results in an even closer
  //       stop fence, then that very Keep-Clear zone must also overlap with  这里静态障碍物的STBoundary在ST图中设置为[0,planning_time_]，应该是不能被超越的，在ComputeObstacleSTBoundary()中被设置
  //       the closest obstacle. (Proof omitted here)
  if (std::get<0>(closest_stop_obstacle) != "NULL") {   //closest_stop_obstacle是距离车辆最近的静态障碍物
    std::string closest_stop_obs_id;
    STBoundary closest_stop_obs_boundary;
    Obstacle* closest_stop_obs_ptr;
    std::tie(closest_stop_obs_id, closest_stop_obs_boundary,
             closest_stop_obs_ptr) = closest_stop_obstacle;   //离车辆最近的静态障碍物
    ADEBUG << "Closest obstacle ID = " << closest_stop_obs_id;
    // Go through all Keep-Clear zones, and see if there is an even closer
    // stop fence due to them.
    if (!closest_stop_obs_ptr->IsVirtual()) {
      for (const auto& clear_zone : candidate_clear_zones_) {   //keep clear zone，在164行被赋值
        const auto& clear_zone_boundary = std::get<1>(clear_zone);
        if (closest_stop_obs_boundary.min_s() >= clear_zone_boundary.min_s() &&   //表示closet obs与clear zone有重叠？
            closest_stop_obs_boundary.min_s() <= clear_zone_boundary.max_s()) {
          std::tie(closest_stop_obs_id, closest_stop_obs_boundary,
                   closest_stop_obs_ptr) = clear_zone;
          ADEBUG << "Clear zone " << closest_stop_obs_id << " is closer.";
          break;
        }
      }
    }
    obs_id_to_st_boundary_[closest_stop_obs_id] = closest_stop_obs_boundary;
    closest_stop_obs_ptr->set_path_st_boundary(closest_stop_obs_boundary);
    non_ignore_obstacles.insert(closest_stop_obs_id);   //保存了最近的静态障碍物或者KC Zone？
    ADEBUG << "Adding " << closest_stop_obs_ptr->Id() << " into the ST-graph.";
    ADEBUG << "min_s = " << closest_stop_obs_boundary.min_s();
  }

  // Set IGNORE decision for those that are not in ST-graph:  给障碍物打标签
  for (const auto* obs_item_ptr : path_decision->obstacles().Items()) {   //终点障碍物id:DEST，遍历每一个障碍物
    Obstacle* obs_ptr = path_decision->Find(obs_item_ptr->Id());
    if (non_ignore_obstacles.count(obs_ptr->Id()) == 0) {   //non_ignore_obstacles应该是保存了车辆前方的动态障碍物、最近的静态障碍或者KC Zone
      ObjectDecisionType ignore_decision;
      ignore_decision.mutable_ignore();       
      if (!obs_ptr->HasLongitudinalDecision()) {  //有终点障碍物时，HasLongitudianlDecision()一直为true
        obs_ptr->AddLongitudinalDecision("st_obstacle_processor",
                                         ignore_decision);
      }
      if (!obs_ptr->HasLateralDecision()) {   //有终点障碍物时，HasLateralDecision()先为true，后为false
        obs_ptr->AddLateralDecision("st_obstacle_processor", ignore_decision);
      }
    }
  }

  // Preprocess the obstacles for sweep-line algorithms.
  // Fetch every obstacle's beginning end ending t-edges only.  obs_id_to_st_boundary_应该是保存了车辆前方的动态障碍物、最近的静态障碍或者KC Zone的STBoundary
  for (const auto& it : obs_id_to_st_boundary_) {   //只有终点障碍物时为空，不进入for，std::unordered_map<std::string, STBoundary>类型，obs_id_to_st_boundary_保存了所有的不能忽略的动态障碍物及其STBoundary类型
    obs_t_edges_.emplace_back(true, it.second.min_t(),  //true表示ST图上的起始那条边，std::vector<std::tuple<int, double, double, double, std::string>>
                              it.second.bottom_left_point().s(),
                              it.second.upper_left_point().s(), it.first);
    obs_t_edges_.emplace_back(false, it.second.max_t(),   //false表示ST图上的结束那条边
                              it.second.bottom_right_point().s(),
                              it.second.upper_right_point().s(), it.first);
  }
  // Sort the edges.    先按时间t升序排列，若t相同，则左边排在右边前
  std::sort(obs_t_edges_.begin(), obs_t_edges_.end(),
            [](const ObsTEdge& lhs, const ObsTEdge& rhs) {  // ObsTEdge contains: (is_starting_t, t, s_min, s_max, obs_id).
              if (std::get<1>(lhs) != std::get<1>(rhs)) {
                return std::get<1>(lhs) < std::get<1>(rhs);   //get<1>是t
              } else {
                return std::get<0>(lhs) > std::get<0>(rhs);
              }
            });

  return Status::OK();
}

std::unordered_map<std::string, STBoundary>
STObstaclesProcessor::GetAllSTBoundaries() {
  return obs_id_to_st_boundary_;
}

bool STObstaclesProcessor::GetLimitingSpeedInfo(
    double t, std::pair<double, double>* const limiting_speed_info) {
  if (obs_id_to_decision_.empty()) {
    // If no obstacle, then no speed limits.
    return false;
  }

  double s_min = 0.0;
  double s_max = planning_distance_;
  for (auto it : obs_id_to_decision_) {   //对应obs id及其决策
    auto obs_id = it.first;
    auto obs_decision = it.second;
    auto obs_st_boundary = obs_id_to_st_boundary_[obs_id];  //对应obs id的STBoundary
    double obs_s_min = 0.0;
    double obs_s_max = 0.0;
    obs_st_boundary.GetBoundarySRange(t, &obs_s_max, &obs_s_min);
    double obs_ds_lower = 0.0;
    double obs_ds_upper = 0.0;
    obs_st_boundary.GetBoundarySlopes(t, &obs_ds_upper, &obs_ds_lower);   //求斜率即速度
    if (obs_decision.has_yield() || obs_decision.has_stop()) {
      if (obs_s_min <= s_max) {
        s_max = obs_s_min;
        limiting_speed_info->second = obs_ds_lower;   //速度最大取障碍物的速度
      }
    } else if (it.second.has_overtake()) {
      if (obs_s_max >= s_min) {
        s_min = obs_s_max;
        limiting_speed_info->first = obs_ds_upper;
      }
    }
  }
  return s_min <= s_max;
}

bool STObstaclesProcessor::GetSBoundsFromDecisions(  //在st_bounds_decider.cc/GenerateRegularSTBound()/241行被调用
    double t, std::vector<std::pair<double, double>>* const available_s_bounds,
    std::vector<std::vector<std::pair<std::string, ObjectDecisionType>>>* const
        available_obs_decisions) {
  // Sanity checks.
  available_s_bounds->clear();
  available_obs_decisions->clear();

  // Gather any possible change in st-boundary situations.
  ADEBUG << "There are " << obs_t_edges_.size() << " t-edges.";   //只有终点障碍物时为0，obs_t_edges_是成对出现，在MapObstaclesToSTBoundaries()中被赋值
  std::vector<ObsTEdge> new_t_edges;  //new_t_edges应该就是保存t之前的ST图边
  while (obs_t_edges_idx_ < static_cast<int>(obs_t_edges_.size()) &&  //obs_t_edges_idx_ = 0
         std::get<1>(obs_t_edges_[obs_t_edges_idx_]) <= t) {  //obs_t_edges_ contains (is_starting_t, t, s_min, s_max, obs_id)
    if (std::get<0>(obs_t_edges_[obs_t_edges_idx_]) == 0 &&   //get<0>==0表示障碍物ST图结束的那条边
        std::get<1>(obs_t_edges_[obs_t_edges_idx_]) == t) {   //这个if用于判断当前t时刻在障碍物ST图的结束位置？t的分辨率是0.1，obs_t_edges_[obs_t_edges_idx_]的分辨率不一定是0.1吧？
      break;
    }
    ADEBUG << "Seeing a new t-edge at t = "     //这里应该是障碍物ST图的开始
           << std::get<1>(obs_t_edges_[obs_t_edges_idx_]);
    new_t_edges.push_back(obs_t_edges_[obs_t_edges_idx_]);  //保存了小于t时刻所有的障碍物ST图的两条边  std::vector<std::tuple<int, double, double, double, std::string>>
    ++obs_t_edges_idx_;
  }

  // For st-boundaries that disappeared before t, remove them.
  for (const auto& obs_t_edge : new_t_edges) {  //只有终点障碍物时为空
    if (std::get<0>(obs_t_edge) == 0) {  //get<0>==0表示是一个障碍物ST的结束
      ADEBUG << "Obstacle id: " << std::get<4>(obs_t_edge)
             << " is leaving st-graph.";
      if (obs_id_to_decision_.count(std::get<4>(obs_t_edge)) != 0) {
        obs_id_to_decision_.erase(std::get<4>(obs_t_edge));
      }
    }
  }

  // For overtaken obstacles, remove them if we are after
  // their high right-of-road ending time (with a margin).
  std::vector<std::string> obs_id_to_remove;
  for (const auto& obs_id_to_decision_pair : obs_id_to_decision_) {   //std::unordered_map<std::string, ObjectDecisionType>类型
    auto obs_id = obs_id_to_decision_pair.first;  //string类型
    auto obs_decision = obs_id_to_decision_pair.second;   //ObjectDecisionType类型
    auto obs_st_boundary = obs_id_to_st_boundary_[obs_id];  //obs_id_to_st_boundary_在本文件MapObstaclesToSTBoundaries()被赋值，返回STBoundary类型
    if (obs_decision.has_overtake() &&
        obs_st_boundary.min_t() <= t - kOvertakenObsCautionTime &&   //kOvertakenObsCautionTime = 0.5; min_t < t表示当前t已经超过该障碍物了
        obs_st_boundary.obstacle_road_right_ending_t() <=
            t - kOvertakenObsCautionTime) {
      obs_id_to_remove.push_back(obs_id_to_decision_pair.first);
    }
  }
  for (const auto& obs_id : obs_id_to_remove) {
    obs_id_to_decision_.erase(obs_id);
    // Change the displayed st-boundary to the alternative one:
    if (obs_id_to_alternative_st_boundary_.count(obs_id) > 0) {
      Obstacle* obs_ptr = path_decision_->Find(obs_id);
      obs_id_to_st_boundary_[obs_id] =
          obs_id_to_alternative_st_boundary_[obs_id];
      obs_id_to_st_boundary_[obs_id].SetBoundaryType(
          STBoundary::BoundaryType::OVERTAKE);
      obs_ptr->set_path_st_boundary(obs_id_to_alternative_st_boundary_[obs_id]);
    }
  }

  // Based on existing decisions, get the s-boundary.
  double s_min = 0.0;
  double s_max = planning_distance_;
  for (auto it : obs_id_to_decision_) {   //std::unordered_map<std::string, ObjectDecisionType>类型
    auto obs_id = it.first;
    auto obs_decision = it.second;
    auto obs_st_boundary = obs_id_to_st_boundary_[obs_id];  //返回STBoundary类型
    double obs_s_min = 0.0;
    double obs_s_max = 0.0;
    obs_st_boundary.GetBoundarySRange(t, &obs_s_max, &obs_s_min); //返回ST图中t时刻s的最大最小值
    if (obs_decision.has_yield() || obs_decision.has_stop()) {
      s_max = std::fmin(s_max, obs_s_min);  //yield或stop表示车辆在障碍物后面，则s的最大值取障碍物s的最小值，障碍物的决策decision在哪里做出的？
    } else if (it.second.has_overtake()) {
      s_min = std::fmax(s_min, obs_s_max);  //overtake表示车辆超过障碍物，则s的最小值取障碍物s的最大值
    }
  }
  if (s_min > s_max) {
    return false;
  }
  ADEBUG << "S-boundary based on existing decisions = (" << s_min << ", "
         << s_max << ")";

  // For newly entering st_boundaries, determine possible new-boundaries.
  // For apparent ones, make decisions directly.
  std::vector<ObsTEdge> ambiguous_t_edges;  //ambiguous ：模棱两可、有歧义的
  for (auto obs_t_edge : new_t_edges) {   //(is_starting_t, t, s_min, s_max, obs_id)
    ADEBUG << "For obstacle id: " << std::get<4>(obs_t_edge)    //obs_id
           << ", its s-range = [" << std::get<2>(obs_t_edge) << ", "    //s_min
           << std::get<3>(obs_t_edge) << "]";   //s_max
    if (std::get<0>(obs_t_edge) == 1) {   //1表示是ST图开始的那条边
      if (std::get<2>(obs_t_edge) >= s_max) {   //障碍物ST图开始的边的obs_s_min >= s_max，说明车辆在该障碍物后面通过
        ADEBUG << "  Apparently, it should be yielded.";
        obs_id_to_decision_[std::get<4>(obs_t_edge)] =    //get<4>是obs_id
            DetermineObstacleDecision(std::get<2>(obs_t_edge),  //get<2>:s_min，get<3>:s_max
                                      std::get<3>(obs_t_edge), s_max);  //跟随决策
        obs_id_to_st_boundary_[std::get<4>(obs_t_edge)].SetBoundaryType(
            STBoundary::BoundaryType::YIELD);
      } else if (std::get<3>(obs_t_edge) <= s_min) {  //障碍物ST图开始的边的obs_s_max <= s_min，说明车辆在该障碍物前面通过
        ADEBUG << "  Apparently, it should be overtaken.";  //超车决策
        obs_id_to_decision_[std::get<4>(obs_t_edge)] =
            DetermineObstacleDecision(std::get<2>(obs_t_edge),
                                      std::get<3>(obs_t_edge), s_min);  //超车决策
        obs_id_to_st_boundary_[std::get<4>(obs_t_edge)].SetBoundaryType(
            STBoundary::BoundaryType::OVERTAKE);
      } else {    //表示障碍物ST图开始边的obs_s_min和obs_s_max在上面定义的s_min和s_max之间，则目前还不能做出决策
        ADEBUG << "  It should be further analyzed.";
        ambiguous_t_edges.push_back(obs_t_edge);  //不明确的决策，表示不能明确判定是超车还是让行的障碍物的edges
      }
    }
  }
  // For ambiguous ones, enumerate all decisions and corresponding bounds.
  auto s_gaps = FindSGaps(ambiguous_t_edges, s_min, s_max);   //ambiguous_t_edges保存的是ST图中起始的边
  if (s_gaps.empty()) {
    return false;
  }
  for (auto s_gap : s_gaps) { //假如返回的是 [s_min,obs_s_min], [obs_s_max,obs_s_min], ... , [obs_s_max,s_max]
    available_s_bounds->push_back(s_gap);
    std::vector<std::pair<std::string, ObjectDecisionType>> obs_decisions;
    for (auto obs_t_edge : ambiguous_t_edges) { //(is_starting_t, t, s_min, s_max, obs_id)
      std::string obs_id = std::get<4>(obs_t_edge);
      double obs_s_min = std::get<2>(obs_t_edge);   //障碍物ST图起始边的s_min
      double obs_s_max = std::get<3>(obs_t_edge);   //障碍物ST图起始边的s_max
      obs_decisions.emplace_back(
          obs_id,
          DetermineObstacleDecision(obs_s_min, obs_s_max,
                                    (s_gap.first + s_gap.second) / 2.0));   //对每一个gap每一个障碍物都执行一次决策，同一个障碍物可能会有多个决策
    }
    available_obs_decisions->push_back(obs_decisions);
  }

  return true;
}

void STObstaclesProcessor::SetObstacleDecision(
    const std::string& obs_id, const ObjectDecisionType& obs_decision) {
  obs_id_to_decision_[obs_id] = obs_decision;
  ObjectStatus object_status;
  object_status.mutable_motion_type()->mutable_dynamic();
  if (obs_decision.has_yield() || obs_decision.has_stop()) {
    obs_id_to_st_boundary_[obs_id].SetBoundaryType(
        STBoundary::BoundaryType::YIELD);
    object_status.mutable_decision_type()->mutable_yield();
  } else if (obs_decision.has_overtake()) {
    obs_id_to_st_boundary_[obs_id].SetBoundaryType(
        STBoundary::BoundaryType::OVERTAKE);
    object_status.mutable_decision_type()->mutable_overtake();
  }
  history_->mutable_history_status()->SetObjectStatus(obs_id, object_status);
}

void STObstaclesProcessor::SetObstacleDecision(   //在st_bounds_decider.cc中被调用
    const std::vector<std::pair<std::string, ObjectDecisionType>>&
        obstacle_decisions) {
  for (auto obs_decision : obstacle_decisions) {
    SetObstacleDecision(obs_decision.first, obs_decision.second);   //{std::string, ObjectDecisionType}
  }
}

///////////////////////////////////////////////////////////////////////////////
// Private helper functions.

bool STObstaclesProcessor::ComputeObstacleSTBoundary(   //对每一个障碍物执行
    const Obstacle& obstacle, std::vector<STPoint>* const lower_points,
    std::vector<STPoint>* const upper_points, bool* const is_caution_obstacle,
    double* const obs_caution_end_t) {
  lower_points->clear();
  upper_points->clear();
  *is_caution_obstacle = false;
  const auto& adc_path_points = path_data_.discretized_path();  //返回DiscretizedPath类型，路径点是大地坐标系下的点，已经在在piecewise_jerk_park_optimizer.cc/155行执行了从Frenet坐标系到大地坐标系下的转换
  const auto& obs_trajectory = obstacle.Trajectory(); //返回prediction::Trajectory& 类型，终点障碍物id:DEST，static:true，virtual:true，trajectory()为空

  if (obs_trajectory.trajectory_point().empty()) {    //trajectory_point()为空表示是静态障碍物？也就是说，速度规划也考虑了静态障碍物？
    // Processing a static obstacle.
    // Sanity checks.
    if (!obstacle.IsStatic()) {
      AWARN << "Non-static obstacle[" << obstacle.Id()
            << "] has NO prediction trajectory."
            << obstacle.Perception().ShortDebugString();
    }
    // Get the overlapping s between ADC path and obstacle's perception box.
    const Box2d& obs_box = obstacle.PerceptionBoundingBox();
    std::pair<double, double> overlapping_s;
    if (GetOverlappingS(adc_path_points, obs_box, kADCSafetyLBuffer,  //constexpr double kADCSafetyLBuffer = 0.1;  GetOverlappingS直接返回了false
                        &overlapping_s)) {  //overlapping_s用于保存车头首次与障碍物有碰撞时的s，和车位最后一次与障碍物有碰撞时的s
      lower_points->emplace_back(overlapping_s.first, 0.0);   //时间设置为0.0和planning_time_不会有问题？   表示静态障碍物堵路了，无法超车？
      lower_points->emplace_back(overlapping_s.first, planning_time_);  //planning_time_ 8.0
      upper_points->emplace_back(overlapping_s.second, 0.0);
      upper_points->emplace_back(overlapping_s.second, planning_time_);
    }
    *is_caution_obstacle = true;  //静态障碍物，is_caution_obstacle返回true
    *obs_caution_end_t = planning_time_;  //8.0
  } else {    //动态障碍物
    // Processing a dynamic obstacle.
    // Go through every occurrence of the obstacle at all timesteps, and
    // figure out the overlapping s-max and s-min one by one.
    bool is_obs_first_traj_pt = true;
    for (const auto& obs_traj_pt : obs_trajectory.trajectory_point()) {   //对障碍物的每个轨迹点
      // TODO(jiacheng): Currently, if the obstacle overlaps with ADC at
      // disjoint segments (happens very rarely), we merge them into one.       disjoint : 脱节
      // In the future, this could be considered in greater details rather
      // than being approximated.
      const Box2d& obs_box = obstacle.GetBoundingBox(obs_traj_pt);    //根据点的位置创建一个Obstacle Box
      ADEBUG << obs_box.DebugString();
      std::pair<double, double> overlapping_s;
      if (GetOverlappingS(adc_path_points, obs_box, kADCSafetyLBuffer,
                          &overlapping_s)) {  //有碰撞进入if
        ADEBUG << "Obstacle instance is overlapping with ADC path.";
        lower_points->emplace_back(overlapping_s.first,       //对障碍物的每个轨迹点执行，一个轨迹点确定了一对lower_points和upper_points，一串轨迹点就确定了ST图上的一块障碍物区域
                                   obs_traj_pt.relative_time());
        upper_points->emplace_back(overlapping_s.second,
                                   obs_traj_pt.relative_time());
        if (is_obs_first_traj_pt) {
          if (IsSWithinADCLowRoadRightSegment(overlapping_s.first) ||   //表示碰撞的位置在借道/换道过程中？
              IsSWithinADCLowRoadRightSegment(overlapping_s.second)) {  //判断与障碍物碰撞的位置是否在low road right segment
            *is_caution_obstacle = true;
          }
        }
        if ((*is_caution_obstacle)) {
          if (IsSWithinADCLowRoadRightSegment(overlapping_s.first) ||
              IsSWithinADCLowRoadRightSegment(overlapping_s.second)) {
            *obs_caution_end_t = obs_traj_pt.relative_time();   //表示在借道/换道过程中最后碰撞的时间？
          }
        }
      }
      is_obs_first_traj_pt = false;
    }
    if (lower_points->size() == 1) {
      lower_points->emplace_back(lower_points->front().s(),
                                 lower_points->front().t() + 0.1);
      upper_points->emplace_back(upper_points->front().s(),
                                 upper_points->front().t() + 0.1);
    }
  }

  return (!lower_points->empty() && !upper_points->empty());  //lower_points和upper_points应该都是空
}

//该函数静态/动态障碍物都调用
bool STObstaclesProcessor::GetOverlappingS(   //对每一个障碍物进行  返回true表示车辆与该障碍物有碰撞，返回false表示车辆与该障碍物无碰撞
    const std::vector<PathPoint>& adc_path_points,  //adc_path_points就是路径规划的路径点
    const Box2d& obstacle_instance, const double adc_l_buffer,  //adc_l_buffer : 0.1
    std::pair<double, double>* const overlapping_s) {   //overlapping_s用于保存车头首次与障碍物有碰撞时的s，和车位最后一次与障碍物有碰撞时的s
  // Locate the possible range to search in details.  粗略的搜索可能存在碰撞的区域
  int pt_before_idx = GetSBoundingPathPointIndex(   //车辆在障碍物后方，不与障碍物发生碰撞的点在path_point中的索引
      adc_path_points, obstacle_instance, vehicle_param_.front_edge_to_center(),  //front_edge_to_center: 3.886
      true, 0, static_cast<int>(adc_path_points.size()) - 2);   //true表示车头到后轴中心
  ADEBUG << "The index before is " << pt_before_idx;
  int pt_after_idx = GetSBoundingPathPointIndex(    //车辆在障碍物前方，不与障碍物发生碰撞的点在path_point中的索引
      adc_path_points, obstacle_instance, vehicle_param_.back_edge_to_center(),
      false, 0, static_cast<int>(adc_path_points.size()) - 2);
  ADEBUG << "The index after is " << pt_after_idx;
  if (pt_before_idx == static_cast<int>(adc_path_points.size()) - 2) {    //表示在路径末端与障碍物碰撞？
    return false;
  }
  if (pt_after_idx == 0) {    //表示在路径开始车尾就与障碍物碰撞，即车辆经过了障碍物
    return false;
  }

  if (pt_before_idx == -1) {
    pt_before_idx = 0;
  }
  if (pt_after_idx == -1) {
    pt_after_idx = static_cast<int>(adc_path_points.size()) - 2;
  }
  if (pt_before_idx >= pt_after_idx) {  //正常情况是pt_before_idx < pt_after_idx
    return false;
  }

  // Detailed searching.
  bool has_overlapping = false; //pt_before_idx ~ pt_after_idx之间就是可能发生碰撞的区域
  for (int i = pt_before_idx; i <= pt_after_idx; ++i) {   //先找出可能有碰撞的区域，再从前向后逐点分析是否有碰撞，找到第一个有碰撞的点就结束
    ADEBUG << "At ADC path index = " << i << " :";
    //new add     //考虑动态障碍物时，下面注释部分需要打开
    // if (IsADCOverlappingWithObstacle(adc_path_points[i], obstacle_instance,    //对每一个path_point，判断车辆与障碍物是否有碰撞
    //                                  adc_l_buffer)) {
    //   overlapping_s->first = adc_path_points[std::max(i - 1, 0)].s();    //保存车头首次与该障碍物有碰撞时的s
    //   has_overlapping = true;
    //   ADEBUG << "There is overlapping.";
    //   break;
    // }
  }
  if (!has_overlapping) {
    return false;   //到这里直接返回了
  }
  for (int i = pt_after_idx; i >= pt_before_idx; --i) {   //从后往前逐点分析是否有碰撞，找到第一个有碰撞的点就结束
    ADEBUG << "At ADC path index = " << i << " :";
    if (IsADCOverlappingWithObstacle(adc_path_points[i], obstacle_instance,
                                     adc_l_buffer)) {
      overlapping_s->second = adc_path_points[i + 1].s();   //保存车尾首次与该障碍物有碰撞时的s，注意由于是从后往前搜索，可以理解为车尾最后一次与障碍物有碰撞时的s
     ADEBUG << "  is overlapping.";
      break;
    }
  }
  return true;
}

//假如障碍物与路径有多次碰撞怎么处理？    粗略的搜索出障碍物在车前、车后的路径点索引
int STObstaclesProcessor::GetSBoundingPathPointIndex(   //不断迭代，找出车头/车尾与障碍物碰撞的点在path_point中的索引
    const std::vector<PathPoint>& adc_path_points,
    const Box2d& obstacle_instance, const double s_thresh, const bool is_before,  //s_thresh:车头或车位到后轴中心的距离   is_before:true
    const int start_idx, const int end_idx) {   //start_idx:0，end_idx : size() - 2，从自车轨迹的第一个点（start_idx）开始，到倒数第二点（end_idx）结束
  if (start_idx == end_idx) {
    if (IsPathPointAwayFromObstacle(adc_path_points[start_idx], //根据障碍物角点在车辆前进方向上与车辆的距离来判断
                                    adc_path_points[start_idx + 1],
                                    obstacle_instance, s_thresh, is_before)) {
      return start_idx;
    } else {
      return -1;
    }
  }

  if (is_before) {
    int mid_idx = (start_idx + end_idx - 1) / 2 + 1;
    if (IsPathPointAwayFromObstacle(adc_path_points[mid_idx],   //车头与障碍物的某个点碰撞了，则返回false
                                    adc_path_points[mid_idx + 1],
                                    obstacle_instance, s_thresh, is_before)) {
      return GetSBoundingPathPointIndex(adc_path_points, obstacle_instance,   //递归调用
                                        s_thresh, is_before, mid_idx, end_idx); //障碍物的点投影到mid_idx点位置时，障碍物与点的距离大于车头到后轴中心的距离，于是将搜索范围缩小到mid_idx->end_idx
    } else {
      return GetSBoundingPathPointIndex(adc_path_points, obstacle_instance,
                                        s_thresh, is_before, start_idx,
                                        mid_idx - 1);
    }
  } else {
    int mid_idx = (start_idx + end_idx) / 2;
    if (IsPathPointAwayFromObstacle(adc_path_points[mid_idx],   //车尾与障碍物的某个点碰撞了，则返回false
                                    adc_path_points[mid_idx + 1],
                                    obstacle_instance, s_thresh, is_before)) {
      return GetSBoundingPathPointIndex(adc_path_points, obstacle_instance,
                                        s_thresh, is_before, start_idx,
                                        mid_idx);
    } else {
      return GetSBoundingPathPointIndex(adc_path_points, obstacle_instance,
                                        s_thresh, is_before, mid_idx + 1,
                                        end_idx);
    }
  }
}

//参考：https://blog.csdn.net/xl_courage/article/details/121652943?spm=1001.2014.3001.5502
bool STObstaclesProcessor::IsPathPointAwayFromObstacle(   //返回false：车辆车头或车尾在s方向上与障碍物有重叠，true：车辆与障碍物无重叠
    const PathPoint& path_point, const PathPoint& direction_point,  //direction_point是path_point的后一个点，用来计算方向
    const Box2d& obs_box, const double s_thresh, const bool is_before) {  //s_thresh:车头或车位到后轴中心的距离
  Vec2d path_pt(path_point.x(), path_point.y());
  Vec2d dir_pt(direction_point.x(), direction_point.y());
  LineSegment2d path_dir_lineseg(path_pt, dir_pt);
  LineSegment2d normal_line_seg(path_pt, path_dir_lineseg.rotate(M_PI_2));  //返回与path_dir_lineseg垂直的linesegment

  auto corner_points = obs_box.GetAllCorners();
  for (const auto& corner_pt : corner_points) {
    Vec2d normal_line_ft_pt;
    normal_line_seg.GetPerpendicularFoot(corner_pt, &normal_line_ft_pt);  //障碍物的一个角点在轨迹垂直方向上投影点
    Vec2d path_dir_unit_vec = path_dir_lineseg.unit_direction();
    Vec2d perpendicular_vec = corner_pt - normal_line_ft_pt;    //障碍物的一个角点在轨迹方向上到车辆后轴中心最近距离的向量
    double corner_pt_s_dist = path_dir_unit_vec.InnerProd(perpendicular_vec);   //应该是障碍物的一个角点在轨迹方向上到车辆后轴中心的最近距离
    if (is_before && corner_pt_s_dist < s_thresh) {   //判断车头是否与障碍物碰撞
      return false;
    }
    if (!is_before && corner_pt_s_dist > -s_thresh) {   //判断车尾是否与障碍物碰撞
      return false;
    }
  }
  return true;
}

bool STObstaclesProcessor::IsADCOverlappingWithObstacle(
    const PathPoint& adc_path_point, const Box2d& obs_box,
    const double l_buffer) const {    //l_buffer : 0.1
  // Convert reference point from center of rear axis to center of ADC.
  Vec2d ego_center_map_frame((vehicle_param_.front_edge_to_center() -
                              vehicle_param_.back_edge_to_center()) *
                                 0.5,
                             (vehicle_param_.left_edge_to_center() -
                              vehicle_param_.right_edge_to_center()) *
                                 0.5);
  ego_center_map_frame.SelfRotate(adc_path_point.theta());  //向量旋转
  ego_center_map_frame.set_x(ego_center_map_frame.x() + adc_path_point.x());  //将后轴中心点转换到车辆中心
  ego_center_map_frame.set_y(ego_center_map_frame.y() + adc_path_point.y());

  // Compute the ADC bounding box.
  Box2d adc_box(ego_center_map_frame, adc_path_point.theta(),   //ego_center_map_frame是车辆的中心点在大地坐标系下的坐标
                vehicle_param_.length(), vehicle_param_.width() + l_buffer * 2);

  ADEBUG << "    ADC box is: " << adc_box.DebugString();
  ADEBUG << "    Obs box is: " << obs_box.DebugString();

  // Check whether ADC bounding box overlaps with obstacle bounding box.
  return obs_box.HasOverlap(adc_box);   //判断车辆与障碍物是否有重叠
}

std::vector<std::pair<double, double>> STObstaclesProcessor::FindSGaps(  //gap就是障碍物与障碍物之间或障碍物与s_min/s_max之间s方向上的距离
    const std::vector<ObsTEdge>& obstacle_t_edges, double s_min, double s_max) {//ambiguous_t_edges是障碍物ST图起始边，s_min和s_max是时刻t s的上下限
  std::vector<std::pair<double, int>> obs_s_edges;
  for (auto obs_t_edge : obstacle_t_edges) {  //保存障碍物的obs_s_min和obs_s_max  (is_starting_t, t, s_min, s_max, obs_id)
    obs_s_edges.emplace_back(std::get<2>(obs_t_edge), 1);   //get<2>是s_min
    obs_s_edges.emplace_back(std::get<3>(obs_t_edge), 0);   //get<2>是s_max
  }
  // obs_s_edges.emplace_back(std::numeric_limits<double>::lowest(), 1);
  obs_s_edges.emplace_back(s_min, 0);   //保存边界s_min和s_max  ，这里是s_min 0, s_max 1，和上面不一样
  obs_s_edges.emplace_back(s_max, 1);
  // obs_s_edges.emplace_back(std::numeric_limits<double>::max(), 0);
  std::sort(
      obs_s_edges.begin(), obs_s_edges.end(),
      [](const std::pair<double, int>& lhs, const std::pair<double, int>& rhs) {
        if (lhs.first != rhs.first) {   //第一个s不相等就按s由小到大排序
          return lhs.first < rhs.first;
        } else {    //s相等就按照第二个参数int由大到小排序，即s_max在前
          return lhs.second > rhs.second;
        }
      });   //排序完成后的结果应该是：s_min, obs_s_min, ..., obs_s_max, s_max

  std::vector<std::pair<double, double>> s_gaps;  //gap就是障碍物与障碍物之间或障碍物与s_min/s_max之间s方向上的距离
  int num_st_obs = 1;
  double prev_open_s = 0.0;
  for (auto obs_s_edge : obs_s_edges) {   //这里是保存了每个障碍物之间在s方向上有多少gap（间隔），s_gaps.first是gap的s下限，second是gap的s上限
    if (obs_s_edge.second == 1) { //对于障碍物的edge，表示是s_min，而对于s的上下限，表示的是s_max
      num_st_obs++;
      if (num_st_obs == 1) {
        s_gaps.emplace_back(prev_open_s, obs_s_edge.first);
      }
    } else {
      num_st_obs--;
      if (num_st_obs == 0) {
        prev_open_s = obs_s_edge.first;
      }
    }
  }   //运行完后，s_gaps应该保存的是：[s_min,obs_s_min],[obs_s_max,obs_s_min],...,[obs_s_max,s_max]

  return s_gaps;
}

ObjectDecisionType STObstaclesProcessor::DetermineObstacleDecision(
    const double obs_s_min, const double obs_s_max, const double s) const {
  ObjectDecisionType decision;
  if (s <= obs_s_min) {   //obs_s_min是障碍物t时刻最小的s，车辆的s比obs_s_min还小，说明是跟随
    decision.mutable_yield()->set_distance_s(0.0);
  } else if (s >= obs_s_max) {  //超车
    decision.mutable_overtake()->set_distance_s(0.0);
  }
  return decision;
}

bool STObstaclesProcessor::IsSWithinADCLowRoadRightSegment(
    const double s) const {
  for (const auto& seg : adc_low_road_right_segments_) {
    if (s >= seg.first && s <= seg.second) {
      return true;
    }
  }
  return false;
}

}  // namespace planning
}  // namespace jmc_auto
