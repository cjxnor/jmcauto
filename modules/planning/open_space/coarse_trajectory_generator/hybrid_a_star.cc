/******************************************************************************
 * Copyright 2018 The jmc_auto Authors. All Rights Reserved.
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

/*
 * @file
 */

#include "modules/planning/open_space/coarse_trajectory_generator/hybrid_a_star.h"

#include "modules/planning/math/piecewise_jerk/piecewise_jerk_speed_problem.h"
#include "modules/planning/math/discrete_points_math.h"

namespace jmc_auto {
namespace planning {

using jmc_auto::common::math::Box2d;
using jmc_auto::common::math::Vec2d;
using jmc_auto::common::time::Clock;

HybridAStar::HybridAStar(const PlannerOpenSpaceConfig& open_space_conf) {
  //open_space_conf配置文件应该是planning/conf/planning_config.pb.txt
  planner_open_space_config_.CopyFrom(open_space_conf); //在open_space_trajectory_optimizer.cc/OpenSpaceTrajectoryOptimizer()中初始化
  reed_shepp_generator_ =
      std::make_unique<ReedShepp>(vehicle_param_, planner_open_space_config_);
  grid_a_star_heuristic_generator_ =
      std::make_unique<GridSearch>(planner_open_space_config_);
  next_node_num_ =
      planner_open_space_config_.warm_start_config().next_node_num(); //next_node_num: 20
  max_steer_angle_ =
      vehicle_param_.max_steer_angle() / vehicle_param_.steer_ratio() - 0.02;  //max_steer_angle: 8.2 / steer_ratio: 15.9 = 0.5157 弧度？最大车轮转角？
  step_size_ = planner_open_space_config_.warm_start_config().step_size();  //step_size: 0.25
  xy_grid_resolution_ =
      planner_open_space_config_.warm_start_config().xy_grid_resolution();  //xy_grid_resolution: 0.3
  delta_t_ = planner_open_space_config_.delta_t();  //经服务器测试delta_t = 0.5
  traj_forward_penalty_ =
      planner_open_space_config_.warm_start_config().traj_forward_penalty();  //traj_forward_penalty: 1.0
  traj_back_penalty_ =
      planner_open_space_config_.warm_start_config().traj_back_penalty();   //traj_back_penalty: 1.0
  traj_gear_switch_penalty_ =
      planner_open_space_config_.warm_start_config().traj_gear_switch_penalty();  //traj_gear_switch_penalty: 10.0
  traj_steer_penalty_ =
      planner_open_space_config_.warm_start_config().traj_steer_penalty();    //traj_steer_penalty: 0.0
  traj_steer_change_penalty_ = planner_open_space_config_.warm_start_config()
                                   .traj_steer_change_penalty();    //traj_steer_change_penalty: 0.0
}

//是对搜索的加速，应该是借鉴了《Path Planning for Autonomous Vehicles in Unknown Semi-Structured Environments》中的技巧。参考知乎用户：慢慢悠悠小马车
//一旦ReedShepp曲线段连接了当前节点和终点，并且通过了安全检测，本轮次的规划结束。
bool HybridAStar::AnalyticExpansion(std::shared_ptr<Node3d> current_node, const bool gear) {
  std::shared_ptr<ReedSheppPath> reeds_shepp_to_check =
      std::make_shared<ReedSheppPath>();
  //ReedShepp曲线都是从当前点到终点的
  if (!reed_shepp_generator_->ShortestRSP(current_node, end_node_,  //std::unique_ptr<ReedShepp> reed_shepp_generator_;
                                          reeds_shepp_to_check, gear)) {
    ADEBUG << "ShortestRSP failed";
    return false;
  }
  //ReedShepp曲线段的碰撞检测和越界检测
  if (!RSPCheck(reeds_shepp_to_check)) {
    return false;
  }

  ADEBUG << "Reach the end configuration with Reed Sharp";
  
  //cjx 计算current_node到上边界的距离
  /*Box2d bounding_box = Node3d::GetBoundingBox(vehicle_param_, current_node->GetX(), current_node->GetY(), current_node->GetPhi());
  double min_dis0 = std::numeric_limits<double>::infinity();
  double min_dis1 = std::numeric_limits<double>::infinity();
  for(const auto& obstacle_linesegments : obstacles_linesegments_vec_){
    for(const common::math::LineSegment2d& linesegment : obstacle_linesegments){
      double dis0 = linesegment.DistanceTo(bounding_box.GetAllCorners().at(0));
      double dis1 = linesegment.DistanceTo(bounding_box.GetAllCorners().at(1));

      if(dis0 < min_dis0){
        min_dis0 = dis0;
      }
      if(dis1 < min_dis1){
        min_dis1 = dis1;
      }
    }
  }*/
  
  // load the whole RSP as nodes and add to the close set
  //将连接到目标点的一段ReedShepp曲线封装成node，放入Hybrid A*集合中
  final_node_ = LoadRSPinCS(reeds_shepp_to_check, current_node);
  ADEBUG << "pre_final node x:" << current_node->GetX() << " y:" << current_node->GetY() << " phi:" << current_node->GetPhi();
  //ADEBUG << "min dis0 = " << min_dis0 << " min dis1 = " << min_dis1;
  return true;
}

bool HybridAStar::RSPCheck(
    const std::shared_ptr<ReedSheppPath> reeds_shepp_to_end) {
  std::shared_ptr<Node3d> node = std::shared_ptr<Node3d>(new Node3d(
      reeds_shepp_to_end->x, reeds_shepp_to_end->y, reeds_shepp_to_end->phi,
      XYbounds_, planner_open_space_config_));
  return ValidityCheck(node);
}

//负责碰撞检测，输入参数节点所连接的、在同一grid内的其他路径点也一起检测了。
bool HybridAStar::ValidityCheck(std::shared_ptr<Node3d> node) {
  CHECK_NOTNULL(node);
  CHECK_GT(node->GetStepSize(), 0);

  if (obstacles_linesegments_vec_.empty()) {
    return true;
  }

  size_t node_step_size = node->GetStepSize();  //等于Node3d构造函数初始化时traversed_x的size大小，当Node是起始点或者终止点时就是1
  const auto& traversed_x = node->GetXs();  //等于Node3d构造函数初始化时的traversed_x，当Node是起始点或者终止点时就只有一个点
  const auto& traversed_y = node->GetYs();
  const auto& traversed_phi = node->GetPhis();

  // The first {x, y, phi} is collision free unless they are start and end
  // configuration of search problem
  size_t check_start_index = 0;
  if (node_step_size == 1) {
    check_start_index = 0;
  } else {
    check_start_index = 1;  //node_step_size > 1时，第0个点在上一个node被检测了？
  }

  for (size_t i = check_start_index; i < node_step_size; ++i) { //start_node和end_node只执行一次循环
    if (traversed_x[i] > XYbounds_[1] || traversed_x[i] < XYbounds_[0] || // XYbounds in xmin, xmax, ymin, ymax
        traversed_y[i] > XYbounds_[3] || traversed_y[i] < XYbounds_[2]) {
      return false;
    }
    Box2d bounding_box = Node3d::GetBoundingBox(
        vehicle_param_, traversed_x[i], traversed_y[i], traversed_phi[i]);
    //ADEBUG << std::setprecision(9) << "ego collision: bounding_box point0 { " << bounding_box.GetAllCorners()[0].x() << "," << bounding_box.GetAllCorners()[0].y() << " }";
    //ADEBUG << std::setprecision(9) << "ego collision: bounding_box point1 { " << bounding_box.GetAllCorners()[1].x() << "," << bounding_box.GetAllCorners()[1].y() << " }";
    //ADEBUG << std::setprecision(9) << "ego collision: bounding_box point2 { " << bounding_box.GetAllCorners()[2].x() << "," << bounding_box.GetAllCorners()[2].y() << " }";
    //ADEBUG << std::setprecision(9) << "ego collision: bounding_box point3 { " << bounding_box.GetAllCorners()[3].x() << "," << bounding_box.GetAllCorners()[3].y() << " }";
    for (const auto& obstacle_linesegments : obstacles_linesegments_vec_) {   //std::vector<std::vector<common::math::LineSegment2d>>
      for (const common::math::LineSegment2d& linesegment :
           obstacle_linesegments) {
        if (bounding_box.HasOverlap(linesegment)) {
          //ADEBUG << "collision start at x: " << linesegment.start().x();
          //ADEBUG << "collision start at y: " << linesegment.start().y();
          //ADEBUG << "collision end at x: " << linesegment.end().x();
          //ADEBUG << "collision end at y: " << linesegment.end().y();
          return false;
        }
      }
    }
  }
  return true;
}

std::shared_ptr<Node3d> HybridAStar::LoadRSPinCS(
    const std::shared_ptr<ReedSheppPath> reeds_shepp_to_end,
    std::shared_ptr<Node3d> current_node) {
  std::shared_ptr<Node3d> end_node = std::shared_ptr<Node3d>(new Node3d(
      reeds_shepp_to_end->x, reeds_shepp_to_end->y, reeds_shepp_to_end->phi,  //reeds_shepp_to_end->x返回std::vector<double> x类型
      XYbounds_, planner_open_space_config_));
  end_node->SetPre(current_node);
  close_set_.emplace(end_node->GetIndex(), end_node);
  return end_node;
}

//扩展节点，扩展一个node就是扩展一个grid，但是会产生多个在同一个grid内的路径点
//扩展节点的重点在于把车辆运动学模型的约束考虑进去，根据限定的steering angle 去搜索相邻的grid。
std::shared_ptr<Node3d> HybridAStar::Next_node_generator(
    std::shared_ptr<Node3d> current_node, size_t next_node_index, const bool gear) {
  double steering = 0.0;
  double traveled_distance = 0.0;
  if (next_node_index < static_cast<double>(next_node_num_) / 2) {  //next_node_num_ : 20，取一半前进的（0-9），一半后退的（10-19）
//    if(gear){
//      return nullptr;
//    }
    steering =    //steer取值是[-max_steer_angle_,max_steer_angle]，将这个区间分成(next_node_num_/2)-1份
        -max_steer_angle_ +
        (2 * max_steer_angle_ / (static_cast<double>(next_node_num_) / 2 - 1)) *
            static_cast<double>(next_node_index);
    traveled_distance = step_size_;   //step_size: 0.25   前进
  } else {  //10-19倒退的
//    if(!gear){
//      return nullptr;
//    }
    size_t index = next_node_index - next_node_num_ / 2;    //转化为0-9
    steering =
        -max_steer_angle_ +
        (2 * max_steer_angle_ / (static_cast<double>(next_node_num_) / 2 - 1)) *
            static_cast<double>(index);
    traveled_distance = -step_size_;    //倒退
  }
  // take above motion primitive to generate a curve driving the car to a
  // different grid
  double arc = std::sqrt(2) * xy_grid_resolution_;  //xy_grid_resolution: 0.3，一个grid的对角线长度
  std::vector<double> intermediate_x;
  std::vector<double> intermediate_y;
  std::vector<double> intermediate_phi;
  double last_x = current_node->GetX();   //node中一串点的最后一个点的x
  double last_y = current_node->GetY();
  double last_phi = current_node->GetPhi();
  intermediate_x.push_back(last_x);
  intermediate_y.push_back(last_y);
  intermediate_phi.push_back(last_phi);
  for (size_t i = 0; i < arc / step_size_; ++i) {   //计算一个Node包含的一串点的x,y,phi，取arc/step_size个点，由于arc是一个grid对角线的长度，这样能保证终点落在另一个grid内
    const double next_x = last_x + traveled_distance * std::cos(last_phi);
    const double next_y = last_y + traveled_distance * std::sin(last_phi);
    const double next_phi = common::math::NormalizeAngle(
        last_phi +
        traveled_distance / vehicle_param_.wheel_base() * std::tan(steering));
    intermediate_x.push_back(next_x);
    intermediate_y.push_back(next_y);
    intermediate_phi.push_back(next_phi);
    last_x = next_x;
    last_y = next_y;
    last_phi = next_phi;
  }
  // check if the vehicle runs outside of XY boundary
  if (intermediate_x.back() > XYbounds_[1] ||
      intermediate_x.back() < XYbounds_[0] ||
      intermediate_y.back() > XYbounds_[3] ||
      intermediate_y.back() < XYbounds_[2]) {
    return nullptr;
  }
  std::shared_ptr<Node3d> next_node = std::shared_ptr<Node3d>(
      new Node3d(intermediate_x, intermediate_y, intermediate_phi, XYbounds_,
                 planner_open_space_config_));
  next_node->SetPre(current_node);
  next_node->SetDirec(traveled_distance > 0.0); // true for moving forward and false for moving backward
  next_node->SetSteer(steering);
  return next_node;
}

//分别计算路径代价和启发代价，就是A*中的G和H。这里计算启发代价的方法很巧妙，用了DP，请参看 grid_a_star_heuristic_generator_->GenerateDpMap() 处的注释。
void HybridAStar::CalculateNodeCost(std::shared_ptr<Node3d> current_node,
                                    std::shared_ptr<Node3d> next_node) {
  next_node->SetTrajCost(current_node->GetTrajCost() +  //第一个node的TrajCost是0.0   TrajCost是当前点到下一个点的cost
                         TrajCost(current_node, next_node));  //节点搜索的代价值
  // evaluate heuristic cost
  double optimal_path_cost = 0.0;
  optimal_path_cost += HoloObstacleHeuristic(next_node);  //栅格搜索的代价值，启发代价是在grid_search.cc/GenerateDpMap中用A*算法计算的
  next_node->SetHeuCost(optimal_path_cost);   //HeuCost是下一个点到终点的Cost
}

double HybridAStar::TrajCost(std::shared_ptr<Node3d> current_node,
                             std::shared_ptr<Node3d> next_node) { //包括前进、后退、切换、方向盘转动、方向盘变化率惩罚
  // evaluate cost on the trajectory and add current cost
  double piecewise_cost = 0.0;
  if (next_node->GetDirec()) {  //direction : true for moving forward and false for moving backward
    piecewise_cost += static_cast<double>(next_node->GetStepSize() - 1) * //step_size_是一段路径包含的点数
                      step_size_ * traj_forward_penalty_; //step_size: 0.25   //traj_forward_penalty: 1.0
  } else {
    piecewise_cost += static_cast<double>(next_node->GetStepSize() - 1) *
                      step_size_ * traj_back_penalty_;    //traj_back_penalty: 1.0
  }
  if (current_node->GetDirec() != next_node->GetDirec()) {  //两个node方向不同
    piecewise_cost += traj_gear_switch_penalty_;    //traj_gear_switch_penalty: 10.0
  }
  piecewise_cost += traj_steer_penalty_ * std::abs(next_node->GetSteer());  //方向盘转动
  piecewise_cost += traj_steer_change_penalty_ *    //方向盘转动变化
                    std::abs(next_node->GetSteer() - current_node->GetSteer());
  return piecewise_cost;
}

double HybridAStar::HoloObstacleHeuristic(std::shared_ptr<Node3d> next_node) {
  return grid_a_star_heuristic_generator_->CheckDpMap(next_node->GetX(),  //DP的Heu是该点到终点的cost
                                                      next_node->GetY());
}

//初步路径的每个node都指向上一个node，HybridAStar::GetResult() 在把这些node反向后（由当前node指向终点node），得到了顺序正确的node集合。
//注意，此时形成了一个挨一个的node，还不是一个挨一个的轨迹点。因此，要调用 GetTemporalProfile(result) 来完成大部分的后处理，得到最终结果。
bool HybridAStar::GetResult(HybridAStartResult* result) {
  std::shared_ptr<Node3d> current_node = final_node_;
  std::vector<double> hybrid_a_x;
  std::vector<double> hybrid_a_y;
  std::vector<double> hybrid_a_phi;
  while (current_node->GetPreNode() != nullptr) {
    std::vector<double> x = current_node->GetXs();
    std::vector<double> y = current_node->GetYs();
    std::vector<double> phi = current_node->GetPhis();
    if (x.empty() || y.empty() || phi.empty()) {
      AERROR << "result size check failed";
      return false;
    }
    if (x.size() != y.size() || x.size() != phi.size()) {   //服务器测试发现，第一个node的size是22，其他后续node的size是3
      AERROR << "states sizes are not equal";
      return false;
    }
    std::reverse(x.begin(), x.end());
    std::reverse(y.begin(), y.end());
    std::reverse(phi.begin(), phi.end());
    x.pop_back();   //删除了原来的第一个元素
    y.pop_back();
    phi.pop_back();
    hybrid_a_x.insert(hybrid_a_x.end(), x.begin(), x.end());
    hybrid_a_y.insert(hybrid_a_y.end(), y.begin(), y.end());
    hybrid_a_phi.insert(hybrid_a_phi.end(), phi.begin(), phi.end());
    current_node = current_node->GetPreNode();
  }
  hybrid_a_x.push_back(current_node->GetX());   //GetX()返回的是一串点的最后一个点的X
  hybrid_a_y.push_back(current_node->GetY());
  hybrid_a_phi.push_back(current_node->GetPhi());
  std::reverse(hybrid_a_x.begin(), hybrid_a_x.end()); //将从终点开始的点转为从起点开始
  std::reverse(hybrid_a_y.begin(), hybrid_a_y.end());
  std::reverse(hybrid_a_phi.begin(), hybrid_a_phi.end());

  //cjx New add 移动end node后补全轨迹
  if(need_change_end_node_){
    double last_x = hybrid_a_x.back();
    double last_y = hybrid_a_y.back();
    Vec2d last_point(last_x, last_y);
    Vec2d last_last_point(hybrid_a_x.at(hybrid_a_x.size() - 2), hybrid_a_y.at(hybrid_a_y.size() -2));
    double last_point_dis = last_point.DistanceTo(last_last_point);
    double last_phi = hybrid_a_phi.back();
    double traveled_distance = step_size_;
    ADEBUG << "change end node trajectory stitching.. last x:" << last_x << " last y:" << last_y << " last phi:" << last_phi;
    
    size_t points_count = 0;
    double remain_distance = FLAGS_vertical_type_change_end_node_distance;  //需要补全的轨迹长度
    if((traveled_distance > last_point_dis) && (last_point_dis > 1e-4)){  //表示原始轨迹的最后一个点到倒数第二个点的距离小于0.25大于0，说明要补一段使长度等于0.25，同时删掉原始轨迹的最后一个点
      double last_point_append_dis = traveled_distance - last_point_dis;  //需要补的轨迹的长度
      remain_distance = FLAGS_vertical_type_change_end_node_distance - last_point_append_dis; //补了一段轨迹，计算还需要补的轨迹长度
      
      const double next_x = last_x - last_point_append_dis * std::cos(last_phi);  //根据补的轨迹长度计算x,y
      const double next_y = last_y - last_point_append_dis * std::sin(last_phi);

      //pop back
      hybrid_a_x.pop_back();  //删掉中间点
      hybrid_a_y.pop_back();
      hybrid_a_phi.pop_back();

      hybrid_a_x.push_back(next_x);
      hybrid_a_y.push_back(next_y);
      hybrid_a_phi.push_back(last_phi);

      last_x = next_x;
      last_y = next_y;

      ++points_count;
    }

    size_t traj_nums = remain_distance / traveled_distance;   //剩余需要补的点数
    for(size_t i = 0; i < traj_nums; ++i){
      const double next_x = last_x - traveled_distance * std::cos(last_phi);
      const double next_y = last_y - traveled_distance * std::sin(last_phi);
      hybrid_a_x.push_back(next_x);
      hybrid_a_y.push_back(next_y);
      hybrid_a_phi.push_back(last_phi);

      last_x = next_x;
      last_y = next_y;

      ++points_count;
    }
    remain_distance -= traveled_distance * traj_nums;   //最后还剩的轨迹长度

    if(remain_distance > 1e-4){   //如果长度大于0，那么继续补上
      hybrid_a_x.push_back(last_x - remain_distance * std::cos(last_phi));
      hybrid_a_y.push_back(last_y - remain_distance * std::sin(last_phi));
      hybrid_a_phi.push_back(last_phi);

      ++points_count;
    }
    ADEBUG << std::setprecision(9) << "change end node end x= " << hybrid_a_x.back() << " y= " << hybrid_a_y.back() << " phi= " << hybrid_a_phi.back() << " add " << points_count << " points.";
  }

  (*result).x = hybrid_a_x;
  (*result).y = hybrid_a_y;
  (*result).phi = hybrid_a_phi;

  if (!GetTemporalProfile(result)) {  //得到的result没有分段，包含x,y,phi,v,a,steer等信息
    AERROR << "GetSpeedProfile from Hybrid Astar path fails";
    return false;
  }

  if (result->x.size() != result->y.size() ||
      result->x.size() != result->v.size() ||
      result->x.size() != result->phi.size()) {
    AERROR << "state sizes not equal, "
           << "result->x.size(): " << result->x.size() << "result->y.size()"
           << result->y.size() << "result->phi.size()" << result->phi.size()
           << "result->v.size()" << result->v.size();
    return false;
  }
  if (result->a.size() != result->steer.size() ||
      result->x.size() - result->a.size() != 1) {
    AERROR << "control sizes not equal or not right";
    AERROR << " acceleration size: " << result->a.size();
    AERROR << " steer size: " << result->steer.size();
    AERROR << " x size: " << result->x.size();
    return false;
  }
  return true;
}

//求动态信息的第二种方式：根据前后相邻点的静态信息朴素地计算速度、加速度等动态信息。增加了v, a, steer信息
bool HybridAStar::GenerateSpeedAcceleration(HybridAStartResult* result) {
  // Sanity Check
  if (result->x.size() < 2 || result->y.size() < 2 || result->phi.size() < 2) {
    AERROR << "result size check when generating speed and acceleration fail";
    return false;
  }
  const size_t x_size = result->x.size();

  // load velocity from position
  // initial and end speed are set to be zeros
  result->v.push_back(0.0);
  for (size_t i = 1; i + 1 < x_size; ++i) {
    double discrete_v = (((result->x[i + 1] - result->x[i]) / delta_t_) *   //delta_t_ : 0.5
                             std::cos(result->phi[i]) +
                         ((result->x[i] - result->x[i - 1]) / delta_t_) *   //用i-1,i,i+1三个点算两个速度值并取平均
                             std::cos(result->phi[i])) /
                            2.0 +
                        (((result->y[i + 1] - result->y[i]) / delta_t_) *
                             std::sin(result->phi[i]) +
                         ((result->y[i] - result->y[i - 1]) / delta_t_) *
                             std::sin(result->phi[i])) /
                            2.0;
    result->v.push_back(discrete_v);
  }
  result->v.push_back(0.0);

  // load acceleration from velocity
  for (size_t i = 0; i + 1 < x_size; ++i) {
    const double discrete_a = (result->v[i + 1] - result->v[i]) / delta_t_;
    result->a.push_back(discrete_a);
  }

//  std::vector<std::pair<double, double>> xy_points;
//  for (size_t i = 0; i < x_size; ++i) {
//    std::pair<double, double> xy(result->x[i], result->y[i]);
//    xy_points.push_back(xy);
//  }

  // Compute path profile
//  std::vector<double> headings;
//  std::vector<double> kappas;
//  std::vector<double> dkappas;
//  std::vector<double> accumulated_s;
//  if (DiscretePointsMath::ComputePathProfile(
//          xy_points, &headings, &accumulated_s, &kappas, &dkappas)) {
//    for (size_t i = 0; i < kappas.size() - 1; ++i) {
//      result->steer.push_back(kappas[i * 1.4]);
//      ADEBUG << "KAPPA: " << kappas[i];
//    }
//    return true;
//  }

  // load steering from phi
  for (size_t i = 0; i + 1 < x_size; ++i) {
    double discrete_steer = (result->phi[i + 1] - result->phi[i]) *
                            vehicle_param_.wheel_base() / step_size_;   //step_size: 0.25
    if (result->v[i] > 0.0) {
      discrete_steer = std::atan(discrete_steer);
    } else {
      discrete_steer = std::atan(-discrete_steer);  //当v = 0时，steer计算加了负号？第一个点和最后一个点v=0，不知道会不会有问题
    }
    result->steer.push_back(discrete_steer);
    ADEBUG << "I: " << i << " STEER: " << discrete_steer;   //discrete_steer计算的是前轮转角
  }
  return true;
}

//在该函数调用前，result只赋值了x, y, phi，还有accumulated_s，
//求动态信息的第一种方式：QP优化，与参考线平滑是一个道理。
bool HybridAStar::GenerateSCurveSpeedAcceleration(HybridAStartResult* result) { //result是分段后的每一段，计算v,a,steer
  // sanity check   合理性检验
  CHECK_NOTNULL(result);
  if (result->x.size() < 2 || result->y.size() < 2 || result->phi.size() < 2) {
    AERROR << "result size check when generating speed and acceleration fail";
    return false;
  }
  if (result->x.size() != result->y.size() ||
      result->x.size() != result->phi.size()) {
    AERROR << "result sizes not equal";
    return false;
  }

  // get gear info
  double init_heading = result->phi.front();
  const Vec2d init_tracking_vector(result->x[1] - result->x[0],
                                   result->y[1] - result->y[0]);
  const double gear =   //1表示前进，0表示倒车
      std::abs(common::math::NormalizeAngle(
          init_heading - init_tracking_vector.Angle())) < M_PI_2;

  // get path lengh
  size_t path_points_size = result->x.size();

  double accumulated_s = 0.0;
  result->accumulated_s.clear();
  auto last_x = result->x.front();
  auto last_y = result->y.front();
  //accumulated_s赋值，每一段从0开始
  for (size_t i = 0; i < path_points_size; ++i) {
    double x_diff = result->x[i] - last_x;
    double y_diff = result->y[i] - last_y;
    accumulated_s += std::sqrt(x_diff * x_diff + y_diff * y_diff);
    result->accumulated_s.push_back(accumulated_s);
    last_x = result->x[i];
    last_y = result->y[i];
  }
  // assume static initial state
  const double init_v = 0.0;
  const double init_a = 0.0;

  // minimum time speed optimization
  // TODO(Jinyun): move to confs
  const double max_forward_v = 1.0;
  const double max_reverse_v = 0.8;
  const double max_forward_acc = 1.0;
  const double max_reverse_acc = 0.8;
  const double max_acc_jerk = 0.5;
  const double delta_t = 0.1;

  SpeedData speed_data;   //class SpeedData : public std::vector<common::SpeedPoint>  SpeedPoint在modules/common/proto/pnc_point.proto中

  // TODO(Jinyun): explore better time horizon heuristic
  const double path_length = result->accumulated_s.back();  //最后一个点的accumulated_s，即该分段的长度
  const double total_t = std::max(gear ? 1.5 *    //这应该是估算总时间？  gear为1表示前进，0表示倒车
                                             (max_forward_v * max_forward_v +   //怎么算出来的？
                                              path_length * max_forward_acc) /
                                             (max_forward_acc * max_forward_v)
                                       : 1.5 *
                                             (max_reverse_v * max_reverse_v +
                                              path_length * max_reverse_acc) /
                                             (max_reverse_acc * max_reverse_v),
                                  10.0);    //时间最小限制为10.0

  const size_t num_of_knots = static_cast<size_t>(total_t / delta_t) + 1;

  PiecewiseJerkSpeedProblem piecewise_jerk_problem(
      num_of_knots, delta_t, {0.0, std::abs(init_v), std::abs(init_a)});  //{路径，速度，加速度}

  // set end constraints
  std::vector<std::pair<double, double>> x_bounds(num_of_knots,   //构建num_of_knots个相同的元素
                                                  {0.0, path_length});  //路径约束

  const double max_v = gear ? max_forward_v : max_reverse_v;
  const double max_acc = gear ? max_forward_acc : max_reverse_acc;

  const auto upper_dx = std::fmax(max_v, std::abs(init_v));
  std::vector<std::pair<double, double>> dx_bounds(num_of_knots,  //速度约束
                                                   {0.0, upper_dx});  //倒车速度不带负号
  std::vector<std::pair<double, double>> ddx_bounds(num_of_knots,   //加速度约束
                                                    {-max_acc, max_acc});

  x_bounds[num_of_knots - 1] = std::make_pair(path_length, path_length);  //最后一个点的约束条件
  dx_bounds[num_of_knots - 1] = std::make_pair(0.0, 0.0);
  ddx_bounds[num_of_knots - 1] = std::make_pair(0.0, 0.0);

  // TODO(Jinyun): move to confs
  std::vector<double> x_ref(num_of_knots, path_length);
  piecewise_jerk_problem.set_x_ref(10000.0, x_ref);
  piecewise_jerk_problem.set_weight_ddx(10.0);
  piecewise_jerk_problem.set_weight_dddx(10.0);
  piecewise_jerk_problem.set_x_bounds(std::move(x_bounds));
  piecewise_jerk_problem.set_dx_bounds(std::move(dx_bounds));
  piecewise_jerk_problem.set_ddx_bounds(std::move(ddx_bounds));
  piecewise_jerk_problem.set_dddx_bound(max_acc_jerk);

  // solve the problem
  if (!piecewise_jerk_problem.Optimize()) {
    AERROR << "Piecewise jerk speed optimizer failed!";
    return false;
  }

  // extract output
  const std::vector<double>& s = piecewise_jerk_problem.opt_x();  //s
  const std::vector<double>& ds = piecewise_jerk_problem.opt_dx();  //v
  const std::vector<double>& dds = piecewise_jerk_problem.opt_ddx();  //a

  // assign speed point by gear
  speed_data.AppendSpeedPoint(s[0], 0.0, ds[0], dds[0], 0.0);   //分别是s, time, v, a, da
  const double kEpislon = 1.0e-6;
  const double sEpislon = 1.0e-6;
  for (size_t i = 1; i < num_of_knots; ++i) {
    if (s[i - 1] - s[i] > kEpislon) {   //表示轨迹递减了
      ADEBUG << "unexpected decreasing s in speed smoothing at time "
             << static_cast<double>(i) * delta_t << "with total time "
             << total_t;
      break;
    }
    ADEBUG << "s:" << s[i] << " v:" << ds[i];
    speed_data.AppendSpeedPoint(s[i], delta_t * static_cast<double>(i), ds[i],
                                dds[i], (dds[i] - dds[i - 1]) / delta_t);
    // cut the speed data when it is about to meet end condition
    if (path_length - s[i] < sEpislon) {
      break;
    }
  }

  // combine speed and path profile，将speed和path整合起来
  DiscretizedPath path_data;    //class DiscretizedPath : public std::vector<common::PathPoint> PathPoint定义在modeles/common/proto/pnc_point.proto中
  for (size_t i = 0; i < path_points_size; ++i) {   //一段泊车轨迹中点的数量
    common::PathPoint path_point;
    path_point.set_x(result->x[i]);
    path_point.set_y(result->y[i]);
    path_point.set_theta(result->phi[i]);
    path_point.set_s(result->accumulated_s[i]);
    path_data.push_back(std::move(path_point));
  }

  HybridAStartResult combined_result;

  // TODO(Jinyun): move to confs
  const double kDenseTimeResoltuion = 0.1;//NEW ADD 0.5
  const double time_horizon =
      speed_data.TotalTime() + kDenseTimeResoltuion * 1.0e-6; //TotalTime = back().t() - front().t()
  if (path_data.empty()) {
    AERROR << "path data is empty";
    return false;
  }
  for (double cur_rel_time = 0.0; cur_rel_time < time_horizon;
       cur_rel_time += kDenseTimeResoltuion) {
    common::SpeedPoint speed_point;
    if (!speed_data.EvaluateByTime(cur_rel_time, &speed_point)) {   //根据给定的cur_rel_time，插值确定SpeedPoint，同样是0.1s一个点，上面平滑时也是0.1s一个点
      AERROR << "Fail to get speed point with relative time " << cur_rel_time;
      return false;
    }

    if (speed_point.s() > path_data.Length()) {
      break;
    }

    common::PathPoint path_point = path_data.Evaluate(speed_point.s()); //根据s，插值确定PathPoint

    combined_result.x.push_back(path_point.x());
    combined_result.y.push_back(path_point.y());
    combined_result.phi.push_back(path_point.theta());
    combined_result.accumulated_s.push_back(path_point.s());
    ADEBUG << "speed_point.v:" << speed_point.v();
    if (!gear) {  //true表示前进，false表示倒退
      combined_result.v.push_back(-speed_point.v());
      combined_result.a.push_back(-speed_point.a());
    } else {
      combined_result.v.push_back(speed_point.v());
      combined_result.a.push_back(speed_point.a());
    }
  }

  combined_result.a.pop_back();   //a的元素少了一个？

  // recalc step size
  path_points_size = combined_result.x.size();

  // load steering from phi
  for (size_t i = 0; i + 1 < path_points_size; ++i) {
    double discrete_steer =   //这里计算的应该是曲率
        (combined_result.phi[i + 1] - combined_result.phi[i]) *
        vehicle_param_.wheel_base() /
        (combined_result.accumulated_s[i + 1] -
         combined_result.accumulated_s[i]);
    discrete_steer =    //应该是前轮转角
        gear ? std::atan(discrete_steer) : std::atan(-discrete_steer);
    combined_result.steer.push_back(discrete_steer);
    ADEBUG << "i: " << i << " STEER:" << discrete_steer;
  }

  *result = combined_result;
  return true;
}

//TrajectoryPartition()将Hybrid A*计算的轨迹结果，按照行驶的正反方向切换，分割为数段，并为每段添加轨迹的v,a,steer等信息。
bool HybridAStar::TrajectoryPartition(
    const HybridAStartResult& result,
    std::vector<HybridAStartResult>* partitioned_result) {
  const auto& x = result.x;
  const auto& y = result.y;
  const auto& phi = result.phi;
  if (x.size() != y.size() || x.size() != phi.size()) {
    AERROR << "states sizes are not equal when do trajectory partitioning of "
              "Hybrid A Star result";
    return false;
  }

  size_t horizon = x.size();
  partitioned_result->clear();
  partitioned_result->emplace_back();
  auto* current_traj = &(partitioned_result->back());
  double heading_angle = phi.front();
  const Vec2d init_tracking_vector(x[1] - x[0], y[1] - y[0]); //第二个点减去第一个点
  double tracking_angle = init_tracking_vector.Angle();
  bool current_gear =
      std::abs(common::math::NormalizeAngle(tracking_angle - heading_angle)) <
      (M_PI_2);
  for (size_t i = 0; i < horizon - 1; ++i) {
    heading_angle = phi[i];
    const Vec2d tracking_vector(x[i + 1] - x[i], y[i + 1] - y[i]);
    tracking_angle = tracking_vector.Angle();   //下一个点减当前点构成向量的角度
    bool gear =
        std::abs(common::math::NormalizeAngle(tracking_angle - heading_angle)) <  //小于90°说明是前进，大于90°说明是后退？
        (M_PI_2);
    if (gear != current_gear) {   //说明档位发生了变化，轨迹需要分段
      current_traj->x.push_back(x[i]);
      current_traj->y.push_back(y[i]);
      current_traj->phi.push_back(phi[i]);
      partitioned_result->emplace_back();
      current_traj = &(partitioned_result->back());   //在vector中增加一个元素
      current_gear = gear;
    }
    current_traj->x.push_back(x[i]);
    current_traj->y.push_back(y[i]);
    current_traj->phi.push_back(phi[i]);
  }
  current_traj->x.push_back(x.back());
  current_traj->y.push_back(y.back());
  current_traj->phi.push_back(phi.back());

  const auto start_timestamp = std::chrono::system_clock::now();

  // Retrieve v, a and steer from path, 现在partitioned_result只赋值了x, y, phi
  for (auto& result : *partitioned_result) {  //partitioned_result有几个元素说明分了泊车几段
    //2种不同的方式获取轨迹动态信息，v,a,steer。区别: 前者用数值优化的方法，
    //后者用相邻点静态信息
    if (FLAGS_use_s_curve_speed_smooth) {   //--nouse_s_curve_speed_smooth
      if (!GenerateSCurveSpeedAcceleration(&result)) {  //使用QP进行速度平滑
        AERROR << "GenerateSCurveSpeedAcceleration fail";
        return false;
      }
    } else {
      if (!GenerateSpeedAcceleration(&result)) {    //当前代码用的是这个
        AERROR << "GenerateSpeedAcceleration fail";
        return false;
      }
    }
  }

  const auto end_timestamp = std::chrono::system_clock::now();
  std::chrono::duration<double> diff = end_timestamp - start_timestamp;
  ADEBUG << "speed profile total time: " << diff.count() * 1000.0 << " ms.";
  return true;
}

bool HybridAStar::GetTemporalProfile(HybridAStartResult* result) {  // result包含x, y, phi信息
  std::vector<HybridAStartResult> partitioned_results;
  if (!TrajectoryPartition(*result, &partitioned_results)) {  //轨迹分段，并为每段添加轨迹的v,a,steer等信息
    AERROR << "TrajectoryPartition fail";
    return false;
  }
  HybridAStartResult stitched_result;
  for (const auto& result : partitioned_results) {  //将分段后的轨迹拼接起来
    std::copy(result.x.begin(), result.x.end() - 1,
              std::back_inserter(stitched_result.x));
    std::copy(result.y.begin(), result.y.end() - 1,
              std::back_inserter(stitched_result.y));
    std::copy(result.phi.begin(), result.phi.end() - 1,
              std::back_inserter(stitched_result.phi));
    std::copy(result.v.begin(), result.v.end() - 1,
              std::back_inserter(stitched_result.v));
    std::copy(result.a.begin(), result.a.end(),
              std::back_inserter(stitched_result.a));
    std::copy(result.steer.begin(), result.steer.end(),
              std::back_inserter(stitched_result.steer));
  }
  stitched_result.x.push_back(partitioned_results.back().x.back());
  stitched_result.y.push_back(partitioned_results.back().y.back());
  stitched_result.phi.push_back(partitioned_results.back().phi.back());
  stitched_result.v.push_back(partitioned_results.back().v.back());
  *result = stitched_result;
  return true;
}

//apllo有两个地方用到了A*，一个在这里，另一个在routing/strategy/a_star_strtegy.cc/Search()
bool HybridAStar::Plan(   //在open_space_trajectory_optimizer.cc/Plan()中被调用
    //形参：车辆当前位置（相对坐标）start_x、start_y、start_heading，end_pose_x、end_pose_y、end_pose_heading
    double sx, double sy, double sphi, double ex, double ey, double ephi,
    const std::vector<double>& XYbounds,  //gear : (frame_->local_view().pad_msg->appmode() == 4)是否是泊出模式
    const std::vector<std::vector<common::math::Vec2d>>& obstacles_vertices_vec, const bool gear,
    HybridAStartResult* result) {
  // clear containers
  open_set_.clear();    //std::unordered_map<std::string, std::shared_ptr<Node3d>>
  close_set_.clear();   //std::unordered_map<std::string, std::shared_ptr<Node3d>>
  //std::priority_queue<std::pair<std::string, double>,std::vector<std::pair<std::string, double>>, cmp> open_pq_;
  open_pq_ = decltype(open_pq_)();
  final_node_ = nullptr;    //std::shared_ptr<Node3d> final_node_;

  std::vector<std::vector<common::math::LineSegment2d>>
      obstacles_linesegments_vec;
  //构造障碍物轮廓线段
  for (const auto& obstacle_vertices : obstacles_vertices_vec) {
    size_t vertices_num = obstacle_vertices.size();
    std::vector<common::math::LineSegment2d> obstacle_linesegments;
    for (size_t i = 0; i < vertices_num - 1; ++i) {
      common::math::LineSegment2d line_segment = common::math::LineSegment2d(
          obstacle_vertices[i], obstacle_vertices[i + 1]);
      obstacle_linesegments.emplace_back(line_segment);
    }
    obstacles_linesegments_vec.emplace_back(obstacle_linesegments);
  }
  obstacles_linesegments_vec_ = std::move(obstacles_linesegments_vec);  //std::vector<std::vector<common::math::LineSegment2d>>

  // load XYbounds
  XYbounds_ = XYbounds;
  // load nodes and obstacles  构造规划的起点和终点，并检查其有效性
  start_node_.reset(    //std::shared_ptr<Node3d> start_node_;
      new Node3d({sx}, {sy}, {sphi}, XYbounds_, planner_open_space_config_));//open_space_conf配置文件应该是planning/conf/planning_config.pb.txt

  //cjx New add 垂直车位移动end node的y坐标
  if(need_change_end_node_){
    if(ephi > 0){
      end_node_.reset(      //std::shared_ptr<Node3d> end_node_;
          new Node3d({ex}, {ey + FLAGS_vertical_type_change_end_node_distance}, {ephi}, XYbounds_, planner_open_space_config_));
      ADEBUG << "change end node after: ex= " << ex << " ey= " << ey << " + " << FLAGS_vertical_type_change_end_node_distance << " = " << ey + FLAGS_vertical_type_change_end_node_distance << " ephi= " << ephi;
    }else{
      end_node_.reset(
          new Node3d({ex}, {ey - FLAGS_vertical_type_change_end_node_distance}, {ephi}, XYbounds_, planner_open_space_config_));
      ADEBUG << "change end node after: ex= " << ex << " ey= " << ey << " - " << FLAGS_vertical_type_change_end_node_distance << " = " << ey - FLAGS_vertical_type_change_end_node_distance << " ephi= " << ephi;
    }
  }else{
    end_node_.reset(
        new Node3d({ex}, {ey}, {ephi}, XYbounds_, planner_open_space_config_));
    ADEBUG << "change end node no: ex= " << ex << " ey= " << ey << " ephi= " << ephi;
  }

//  start_node_collision_ = false;
  if (!ValidityCheck(start_node_)) {  //碰撞检测
//    start_node_collision_ = true;`
    ADEBUG << "start_node in collision with obstacles";
    return false;
  }
  if (!ValidityCheck(end_node_)) {
    ADEBUG << "end_node in collision with obstacles";
    return false;
  }
  double map_time = Clock::NowInSeconds();
  //用动态规划来计算目标点到某点的启发代价（以目标点为DP的起点），即A*中的H，std::unique_ptr<GridSearch> grid_a_star_heuristic_generator_;
  //生成graph的同时，获得了目标点到图中任何一点的cost，作为缓存，这就是DPMap的用处
  grid_a_star_heuristic_generator_->GenerateDpMap(ex, ey, XYbounds_,  //graph和cost信息保存在了GridSearch/dp_map_中
                                                  obstacles_linesegments_vec_);
  ADEBUG << "map time " << Clock::NowInSeconds() - map_time;
  // load open set, pq
  open_set_.emplace(start_node_->GetIndex(), start_node_);  //这里从start开始，DPMap从end开始，set用于查找
  open_pq_.emplace(start_node_->GetIndex(), start_node_->GetCost());  //初始cost为0，pq用于获得cost最小的node

  // Hybrid A* begins
  size_t explored_node_num = 0;
  double astar_start_time = Clock::NowInSeconds();
  double heuristic_time = 0.0;
  double rs_time = 0.0;
  while (!open_pq_.empty()) {
    // take out the lowest cost neighboring node
    const std::string current_id = open_pq_.top().first;  //选出代价最小的node
    open_pq_.pop();
    std::shared_ptr<Node3d> current_node = open_set_[current_id];
    // check if an analystic curve could be connected from current
    // configuration to the end configuration without collision. if so, search
    // ends.
    const double rs_start_time = Clock::NowInSeconds();
    //true:如果生成了一条从当前点到目标点的ReedShepp曲线，就找到了最短路径
    //false:否则，继续Hybrid A*扩展节点
    if (AnalyticExpansion(current_node, gear)) {  //gear : (frame_->local_view().pad_msg->appmode() == 4)是否是泊出模式
      break;
    }
    const double rs_end_time = Clock::NowInSeconds();
    rs_time += rs_end_time - rs_start_time;
    close_set_.emplace(current_node->GetIndex(), current_node);

   //NEW ADD
   // if(the_first_){
   //   std::shared_ptr<Node3d> next_node = std::shared_ptr<Node3d>(
   //   new Node3d(2.279063, 1.01140, 1.1, XYbounds_,
  //               planner_open_space_config_));
  //    next_node->SetPre(current_node);
  //    next_node->SetDirec(false);
      //next_node->SetSteer(-300);
  //    open_set_.emplace(next_node->GetIndex(), next_node);
  //    open_pq_.emplace(next_node->GetIndex(), next_node->GetCost());
  //   the_first_ = false;
 //     continue;
  //  }

    for (size_t i = 0; i < next_node_num_; ++i) {   //next_node_num_ = 20，配置文件中设置
      //一个grid内的最后一个路径点角node，该grid内可以由多个路径点
      //该node的next_node一定在相邻的其他grid内
      std::shared_ptr<Node3d> next_node = Next_node_generator(current_node, i, gear);
      // boundary check failure handle
      if (next_node == nullptr) {
        continue;
      }
      // check if the node is already in the close set
      if (close_set_.find(next_node->GetIndex()) != close_set_.end()) {
        continue;
      }
      // collision check
      if (!ValidityCheck(next_node)) {
        continue;
      }
      if (open_set_.find(next_node->GetIndex()) == open_set_.end()) {
        explored_node_num++;
        const double start_time = Clock::NowInSeconds();
        CalculateNodeCost(current_node, next_node);   //计算next_node节点的代价，包括curr到next的代价和next到终点的代价
        const double end_time = Clock::NowInSeconds();
        heuristic_time += end_time - start_time;
        open_set_.emplace(next_node->GetIndex(), next_node);
        open_pq_.emplace(next_node->GetIndex(), next_node->GetCost());
      }
    }
  }
  if (final_node_ == nullptr) { //final_node_在AnalyticExpansion()中被赋值
    ADEBUG << "Hybrid A searching return null ptr(open_set ran out)";
    return false;
  }
  if (!GetResult(result)) {   //HybridAStartResult* result
    ADEBUG << "GetResult failed";
    return false;
  }
  ADEBUG << "explored node num is " << explored_node_num;
  ADEBUG << "heuristic time is " << heuristic_time;
  ADEBUG << "reed shepp time is " << rs_time;
  ADEBUG << "hybrid astar total time is "
         << Clock::NowInSeconds() - astar_start_time;
  return true;
}
}  // namespace planning
}  // namespace jmc_auto
