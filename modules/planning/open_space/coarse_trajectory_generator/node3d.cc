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

#include "modules/planning/open_space/coarse_trajectory_generator/node3d.h"

#include "absl/strings/str_cat.h"

namespace jmc_auto {
namespace planning {

using jmc_auto::common::math::Box2d;

Node3d::Node3d(double x, double y, double phi) {
  x_ = x;
  y_ = y;
  phi_ = phi;
}

Node3d::Node3d(double x, double y, double phi,
               const std::vector<double>& XYbounds,
               const PlannerOpenSpaceConfig& open_space_conf) { //modules\planning\conf\planning_config.pb.txt
  CHECK_EQ(XYbounds.size(), 4)
      << "XYbounds size is not 4, but" << XYbounds.size();

  x_ = x;   //x_,y_,phi_就是一串点的最后一个
  y_ = y;
  phi_ = phi;

  x_grid_ = static_cast<int>(       //int x_grid_ = 0;
      (x_ - XYbounds[0]) /
      open_space_conf.warm_start_config().xy_grid_resolution());    //网格的大小 0.3
  y_grid_ = static_cast<int>(
      (y_ - XYbounds[2]) /
      open_space_conf.warm_start_config().xy_grid_resolution());
  phi_grid_ = static_cast<int>(
      (phi_ - (-M_PI)) /
      open_space_conf.warm_start_config().phi_grid_resolution());   //phi_grid_resolution: 0.1

  traversed_x_.push_back(x);
  traversed_y_.push_back(y);
  traversed_phi_.push_back(phi);

  //ComputeStringIndex实现字符串拼接
  index_ = ComputeStringIndex(x_grid_, y_grid_, phi_grid_);   //Node3d::GetIndex()返回index_
}

//1个grid包换1个Node3d，1个Node3d包含了以(x_,y_,phi_)为终点，同在1个grid内、一串路径点的集合
Node3d::Node3d(const std::vector<double>& traversed_x,  //在hybrid_a_star.cc/Plan()823行等被调用，传入的x,y,phi都只有一个点
               const std::vector<double>& traversed_y,
               const std::vector<double>& traversed_phi,
               const std::vector<double>& XYbounds,
               const PlannerOpenSpaceConfig& open_space_conf) {
  CHECK_EQ(XYbounds.size(), 4)
      << "XYbounds size is not 4, but" << XYbounds.size();
  CHECK_EQ(traversed_x.size(), traversed_y.size());
  CHECK_EQ(traversed_x.size(), traversed_phi.size());

  x_ = traversed_x.back();      //(x_,y_,phi_)是一串点的最后一个，这些点都是在一个grid中的，1个grid包含一个node3d，1个node3d包含了以(x_,y_,phi_)为终点，同在1个grid内的，一串路径点的集合信息。
  y_ = traversed_y.back();
  phi_ = traversed_phi.back();

  // XYbounds in xmin, xmax, ymin, ymax
  x_grid_ = static_cast<int>(
      (x_ - XYbounds[0]) /  //XYbounds[0]是xmin
      open_space_conf.warm_start_config().xy_grid_resolution());  //xy_grid_resolution: 0.3
  y_grid_ = static_cast<int>(
      (y_ - XYbounds[2]) /  //XYbounds[2]是ymin
      open_space_conf.warm_start_config().xy_grid_resolution());
  phi_grid_ = static_cast<int>(
      (phi_ - (-M_PI)) /
      open_space_conf.warm_start_config().phi_grid_resolution());   //phi_grid_resolution: 0.1

  traversed_x_ = traversed_x;
  traversed_y_ = traversed_y;
  traversed_phi_ = traversed_phi;

  index_ = ComputeStringIndex(x_grid_, y_grid_, phi_grid_);     //用x_grid,y_grid_phi_grid拼接出来的一个字符串来代表一个Node
  step_size_ = traversed_x.size();
}

Box2d Node3d::GetBoundingBox(const common::VehicleParam& vehicle_param_,
                             const double x, const double y, const double phi) {
  double ego_length = vehicle_param_.length();
  double ego_width = vehicle_param_.width();
  double shift_distance =
      ego_length / 2.0 - vehicle_param_.back_edge_to_center();
  Box2d ego_box(
      {x + shift_distance * std::cos(phi), y + shift_distance * std::sin(phi)},
      phi, ego_length, ego_width);
  //ADEBUG << std::setprecision(9) << "ego collision: ego state { " << x << "," << y << " }";
  //ADEBUG << std::setprecision(9) << "ego collision: ego heading : " << phi;
  //ADEBUG << std::setprecision(9) << "ego collision: shift distance : " << shift_distance;
  return ego_box;
}

bool Node3d::operator==(const Node3d& right) const {
  return right.GetIndex() == index_;
}

std::string Node3d::ComputeStringIndex(int x_grid, int y_grid, int phi_grid) {
  //absl是谷歌开源出来的一个C++标准库的扩充
  //absl::StrCat实现字符串的拼接，性能比std::string::operator+性能高，特别是str1+str2+str3...这种连加场景
  return absl::StrCat(x_grid, "_", y_grid, "_", phi_grid);
}

}  // namespace planning
}  // namespace jmc_auto
