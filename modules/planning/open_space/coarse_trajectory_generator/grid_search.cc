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

/*
 * @file
 */

#include "modules/planning/open_space/coarse_trajectory_generator/grid_search.h"

namespace jmc_auto {
namespace planning {

//定义了2种搜索最短路径的方法，A*（对应GenerateAStarPath()）和Dynamic Programming（对应GenerateDpMap()），但是，A*方法并没有被调用。

GridSearch::GridSearch(const PlannerOpenSpaceConfig& open_space_conf) {
  xy_grid_resolution_ =
      open_space_conf.warm_start_config().grid_a_star_xy_resolution();  //0.3
  node_radius_ = open_space_conf.warm_start_config().node_radius();   //node_radius: 0.5
}

double GridSearch::EuclidDistance(const double x1, const double y1,
                                  const double x2, const double y2) {
  return std::sqrt((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2));
}

bool GridSearch::CheckConstraints(std::shared_ptr<Node2d> node) {
  const double node_grid_x = node->GetGridX();  //gridX是(current_node的x-xmin)/xresolution
  const double node_grid_y = node->GetGridY();
  if (node_grid_x > max_grid_x_ || node_grid_x < 0 || //max_grid_x_是(maxx-minx)/xresolution
      node_grid_y > max_grid_y_ || node_grid_y < 0) {
    return false;
  }
  if (obstacles_linesegments_vec_.empty()) {
    return true;
  }
  for (const auto& obstacle_linesegments : obstacles_linesegments_vec_) {
    for (const common::math::LineSegment2d& linesegment :
         obstacle_linesegments) {
      if (linesegment.DistanceTo({node->GetGridX(), node->GetGridY()}) <  //这里node的坐标是相对于xmin,ymin的坐标
          node_radius_) {   //node_radius: 0.5  0.5的含义？
        return false;
      }
    }
  }
  return true;
}

std::vector<std::shared_ptr<Node2d>> GridSearch::GenerateNextNodes(   //计算当前Node周围的8个Node，并计算其PathCost，PathCost就是与起点的距离
    std::shared_ptr<Node2d> current_node) {   //动态规划方法的第一个node是终点
  double current_node_x = current_node->GetGridX();   //gridX是(current_node的x-xmin)/xresolution
  double current_node_y = current_node->GetGridY();
  double current_node_path_cost = current_node->GetPathCost();  //初始点的cost是0.0，返回SetPathCost()设置的值
  
  double step_size = 1;   //这里的cost是归一化的，实际的cost还要乘以每个格子的大小，见本文件250行 CheckDpMap()
  double diagonal_distance = std::sqrt(2.0) * step_size;
  std::vector<std::shared_ptr<Node2d>> next_nodes;
  std::shared_ptr<Node2d> up =
      std::make_shared<Node2d>(current_node_x, current_node_y + step_size, XYbounds_);  //当前Node上面的Node
  up->SetPathCost(current_node_path_cost + step_size);
  std::shared_ptr<Node2d> up_right = std::make_shared<Node2d>(
      current_node_x + step_size, current_node_y + step_size, XYbounds_);
  up_right->SetPathCost(current_node_path_cost + diagonal_distance);
  std::shared_ptr<Node2d> right =
      std::make_shared<Node2d>(current_node_x + step_size, current_node_y, XYbounds_);
  right->SetPathCost(current_node_path_cost + step_size);
  std::shared_ptr<Node2d> down_right = std::make_shared<Node2d>(
      current_node_x + step_size, current_node_y - step_size, XYbounds_);
  down_right->SetPathCost(current_node_path_cost + diagonal_distance);
  std::shared_ptr<Node2d> down =
      std::make_shared<Node2d>(current_node_x, current_node_y - step_size, XYbounds_);
  down->SetPathCost(current_node_path_cost + step_size);
  std::shared_ptr<Node2d> down_left = std::make_shared<Node2d>(
      current_node_x - step_size, current_node_y - step_size, XYbounds_);
  down_left->SetPathCost(current_node_path_cost + diagonal_distance);
  std::shared_ptr<Node2d> left =
      std::make_shared<Node2d>(current_node_x - step_size, current_node_y, XYbounds_);
  left->SetPathCost(current_node_path_cost + step_size);
  std::shared_ptr<Node2d> up_left = std::make_shared<Node2d>(
      current_node_x - step_size, current_node_y + step_size, XYbounds_);
  up_left->SetPathCost(current_node_path_cost + diagonal_distance);
  //double diagonal_distance = std::sqrt(2.0);
  //std::vector<std::shared_ptr<Node2d>> next_nodes;
  //std::shared_ptr<Node2d> up =
  //    std::make_shared<Node2d>(current_node_x, current_node_y + 1.0, XYbounds_);
  //up->SetPathCost(current_node_path_cost + 1.0);
  //std::shared_ptr<Node2d> up_right = std::make_shared<Node2d>(
  //    current_node_x + 1.0, current_node_y + 1.0, XYbounds_);
  //up_right->SetPathCost(current_node_path_cost + diagonal_distance);
  //std::shared_ptr<Node2d> right =
  //    std::make_shared<Node2d>(current_node_x + 1.0, current_node_y, XYbounds_);
  //right->SetPathCost(current_node_path_cost + 1.0);
  //std::shared_ptr<Node2d> down_right = std::make_shared<Node2d>(
  //    current_node_x + 1.0, current_node_y - 1.0, XYbounds_);
  //down_right->SetPathCost(current_node_path_cost + diagonal_distance);
  //std::shared_ptr<Node2d> down =
  //    std::make_shared<Node2d>(current_node_x, current_node_y - 1.0, XYbounds_);
  //down->SetPathCost(current_node_path_cost + 1.0);
  //std::shared_ptr<Node2d> down_left = std::make_shared<Node2d>(
  //    current_node_x - 1.0, current_node_y - 1.0, XYbounds_);
  //down_left->SetPathCost(current_node_path_cost + diagonal_distance);
  //std::shared_ptr<Node2d> left =
  //    std::make_shared<Node2d>(current_node_x - 1.0, current_node_y, XYbounds_);
  //left->SetPathCost(current_node_path_cost + 1.0);
  //std::shared_ptr<Node2d> up_left = std::make_shared<Node2d>(
  //    current_node_x - 1.0, current_node_y + 1.0, XYbounds_);
  //up_left->SetPathCost(current_node_path_cost + diagonal_distance);

  next_nodes.emplace_back(up);
  next_nodes.emplace_back(up_right);
  next_nodes.emplace_back(right);
  next_nodes.emplace_back(down_right);
  next_nodes.emplace_back(down);
  next_nodes.emplace_back(down_left);
  next_nodes.emplace_back(left);
  next_nodes.emplace_back(up_left);
  return next_nodes;
}

//A*方法，没有被调用
bool GridSearch::GenerateAStarPath(
    const double sx, const double sy, const double ex, const double ey,
    const std::vector<double>& XYbounds,
    const std::vector<std::vector<common::math::LineSegment2d>>&
        obstacles_linesegments_vec,
    GridAStartResult* result) {
  std::priority_queue<std::pair<std::string, double>,
                      std::vector<std::pair<std::string, double>>, cmp>
      open_pq;
  std::unordered_map<std::string, std::shared_ptr<Node2d>> open_set;
  std::unordered_map<std::string, std::shared_ptr<Node2d>> close_set;
  XYbounds_ = XYbounds;
  std::shared_ptr<Node2d> start_node =
      std::make_shared<Node2d>(sx, sy, xy_grid_resolution_, XYbounds_);
  std::shared_ptr<Node2d> end_node =
      std::make_shared<Node2d>(ex, ey, xy_grid_resolution_, XYbounds_);
  std::shared_ptr<Node2d> final_node_ = nullptr;
  obstacles_linesegments_vec_ = obstacles_linesegments_vec;
  open_set.emplace(start_node->GetIndex(), start_node);
  open_pq.emplace(start_node->GetIndex(), start_node->GetCost());

  // Grid a star begins
  size_t explored_node_num = 0;
  while (!open_pq.empty()) {
    std::string current_id = open_pq.top().first;
    open_pq.pop();
    std::shared_ptr<Node2d> current_node = open_set[current_id];
    // Check destination
    if (*(current_node) == *(end_node)) {
      final_node_ = current_node;
      break;
    }
    close_set.emplace(current_node->GetIndex(), current_node);
    std::vector<std::shared_ptr<Node2d>> next_nodes =
        std::move(GenerateNextNodes(current_node));
    for (auto& next_node : next_nodes) {
      if (!CheckConstraints(next_node)) {
        continue;
      }
      if (close_set.find(next_node->GetIndex()) != close_set.end()) {
        continue;
      }
      if (open_set.find(next_node->GetIndex()) == open_set.end()) {
        ++explored_node_num;
        next_node->SetHeuristic(
            EuclidDistance(next_node->GetGridX(), next_node->GetGridY(),
                           end_node->GetGridX(), end_node->GetGridY()));
        next_node->SetPreNode(current_node);
        open_set.emplace(next_node->GetIndex(), next_node);
        open_pq.emplace(next_node->GetIndex(), next_node->GetCost());
      }
    }
  }

  if (final_node_ == nullptr) {
    AERROR << "Grid A searching return null ptr(open_set ran out)";
    return false;
  }
  LoadGridAStarResult(result);
  ADEBUG << "explored node num is " << explored_node_num;
  return true;
}

//动态规划方法
bool GridSearch::GenerateDpMap(   //在hybrid_a_star.cc/Plan()中被调用
    const double ex, const double ey, const std::vector<double>& XYbounds,  //ex, ey是终点的坐标
    const std::vector<std::vector<common::math::LineSegment2d>>&  // 该函数用于计算每个node到终点的Path_Cost（与终点的距离），应该是保存在dp_map_中
        obstacles_linesegments_vec) {
  std::priority_queue<std::pair<std::string, double>,   //第一个参数表示队列中元素类型，可以是基本数据类型、pair或自定义类型
                      std::vector<std::pair<std::string, double>>, cmp>   //第二个参数表示队列的容器类型，默认是vector，可以是deque，不可为list，
      open_pq;  //对于第三个参数，STL中提供了less（表示大的先出），greater（表示小的先出），根据cmp的定义，open_pq是cost小的先出
  std::unordered_map<std::string, std::shared_ptr<Node2d>> open_set;
  dp_map_ = decltype(dp_map_)();  //std::unordered_map<std::string, std::shared_ptr<Node2d>> dp_map_;
  XYbounds_ = XYbounds;   //在open_space_roi_decider.cc/GetParkingBoundary()中被赋值，表示{xmin,xmax,ymin,ymax}
  // XYbounds with xmin, xmax, ymin, ymax   xy_grid_resolution_=0.3
  max_grid_y_ = std::round((XYbounds_[3] - XYbounds_[2]) / xy_grid_resolution_);  //std::round表示四舍五入
  max_grid_x_ = std::round((XYbounds_[1] - XYbounds_[0]) / xy_grid_resolution_);
  std::shared_ptr<Node2d> end_node =  //Node2d定义在grid_search.h文件中
      std::make_shared<Node2d>(ex, ey, xy_grid_resolution_, XYbounds_);
  obstacles_linesegments_vec_ = obstacles_linesegments_vec;
  open_set.emplace(end_node->GetIndex(), end_node); //GetIndex()返回一个字符串，从xmin,ymin开始，按照分辨率计算的index组成的字符串
  open_pq.emplace(end_node->GetIndex(), end_node->GetCost());

  // Grid a star begins
  size_t explored_node_num = 0;
  while (!open_pq.empty()) {
    const std::string current_id = open_pq.top().first;   //获取队列中cost最小的元素的Index
    open_pq.pop();
    std::shared_ptr<Node2d> current_node = open_set[current_id];  //使用open_set获取Node
    //graph和cost信息保存在了dp_map_中
    dp_map_.emplace(current_node->GetIndex(), current_node);  //std::unordered_map<std::string, std::shared_ptr<Node2d>> dp_map_;
    std::vector<std::shared_ptr<Node2d>> next_nodes =
        std::move(GenerateNextNodes(current_node)); // current_node上下左右的8个node，并计算了node的path_cost（path_cost就是node之间的距离）
    for (auto& next_node : next_nodes) {
      if (!CheckConstraints(next_node)) { //next_node与边界或障碍物有碰撞则返回false
        continue;
      }
      if (dp_map_.find(next_node->GetIndex()) != dp_map_.end()) { // 表示这个node探索过
        continue;
      }
      if (open_set.find(next_node->GetIndex()) == open_set.end()) { //open_set中没有该node，就添加进去
        ++explored_node_num;
        next_node->SetPreNode(current_node);
        open_set.emplace(next_node->GetIndex(), next_node);
        open_pq.emplace(next_node->GetIndex(), next_node->GetCost());
      } else {
        if (open_set[next_node->GetIndex()]->GetCost() > next_node->GetCost()) {
          open_set[next_node->GetIndex()]->SetCost(next_node->GetCost());
          open_set[next_node->GetIndex()]->SetPreNode(current_node);
        }
      }
    }
  }
  ADEBUG << "explored node num is " << explored_node_num;
  return true;
}

double GridSearch::CheckDpMap(const double sx, const double sy) {
  std::string index = Node2d::CalcIndex(sx, sy, xy_grid_resolution_, XYbounds_);  //xy_grid_resolution_:0.3
  if (dp_map_.find(index) != dp_map_.end()) {
    return dp_map_[index]->GetCost() * xy_grid_resolution_; //dp_map_中的cost是归一化的，所以最终的代价要乘以系数，见本文件61行 GenerateNextNodes()
  } else {
    return std::numeric_limits<double>::infinity();
  }
}

void GridSearch::LoadGridAStarResult(GridAStartResult* result) {
  (*result).path_cost = final_node_->GetPathCost() * xy_grid_resolution_;
  std::shared_ptr<Node2d> current_node = final_node_;
  std::vector<double> grid_a_x;
  std::vector<double> grid_a_y;
  while (current_node->GetPreNode() != nullptr) {
    grid_a_x.push_back(current_node->GetGridX() * xy_grid_resolution_ +
                       XYbounds_[0]);
    grid_a_y.push_back(current_node->GetGridY() * xy_grid_resolution_ +
                       XYbounds_[2]);
    current_node = current_node->GetPreNode();
  }
  std::reverse(grid_a_x.begin(), grid_a_x.end());
  std::reverse(grid_a_y.begin(), grid_a_y.end());
  (*result).x = std::move(grid_a_x);
  (*result).y = std::move(grid_a_y);
}
}  // namespace planning
}  // namespace jmc_auto
