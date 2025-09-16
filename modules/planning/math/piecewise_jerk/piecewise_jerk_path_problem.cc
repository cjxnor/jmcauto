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

//#include "cyber/common/log.h"
#include "modules/common/log.h"

#include "modules/planning/common/planning_gflags.h"
#include "modules/planning/math/piecewise_jerk/piecewise_jerk_path_problem.h"

namespace jmc_auto {
namespace planning {

PiecewiseJerkPathProblem::PiecewiseJerkPathProblem(
    const size_t num_of_knots, const double delta_s,
    const std::array<double, 3>& x_init)
    : PiecewiseJerkProblem(num_of_knots, delta_s, x_init) {}

//用于构造代价函数即P矩阵，每个元素都*2，是为了和二次规划一般形式中的1/2抵消，参考知乎/steve/Apollo 6.0 QP（二次规划）算法解析
void PiecewiseJerkPathProblem::CalculateKernel(std::vector<c_float>* P_data,  //P_data,P_indices,P_indptr三个量用来构建CSC稀疏矩阵
                                               std::vector<c_int>* P_indices,   //该函数在piecewise_jerk_problem.cc/FormulateProblem()中被调用
                                               std::vector<c_int>* P_indptr) {
  const int n = static_cast<int>(num_of_knots_);  //n为path的离散点个数
  const int num_of_variables = 3 * n;   //优化变量是l,l',l''，所以是乘以3
  const int num_of_nonzeros = num_of_variables + (n - 1);   
  std::vector<std::vector<std::pair<c_int, c_float>>> columns(num_of_variables);
  int value_index = 0;

  // x(i)^2 * (w_x + w_x_ref)   [0,n-1]
  for (int i = 0; i < n - 1; ++i) {
    //weight_x_定义在piecewise_jerk_problem.h中，double weight_x_ = 0.0;
    //scale_factor定义在piecewise_jerk_path_optimizer.cc/OptimizePath()中，std::array<double, 3> scale_factor_ = {{1.0, 10.0, 100.0}};l,l',l''的数量级尺度不一样，通过scale_factor将其缩放到相同的数量级，利于优化问题收敛
    columns[i].emplace_back(    //weight_x_ref_ 在piecewise_jerk_path_optimizer.cc/OptimizePath()中被设为10.0，weight_x_ref_应该是默认值0.0
        i, (weight_x_ + weight_x_ref_) / (scale_factor_[0] * scale_factor_[0]));  //weight_x_ : 1000.0
    ++value_index;
  }
  // x(n-1)^2 * (w_x + w_x_ref + w_end_x)   n
  columns[n - 1].emplace_back(
    //weight_end_state_ 在 piecewise_jerk_path_optimizer.cc/OptimizePath() 中被设为 {1000.0, 0.0, 0.0}
      n - 1, (weight_x_ + weight_x_ref_ + weight_end_state_[0]) /
                 (scale_factor_[0] * scale_factor_[0]));
  ++value_index;

  // x(i)'^2 * w_dx   [n,2n-2]
  for (int i = 0; i < n - 1; ++i) {
    columns[n + i].emplace_back(
        n + i, weight_dx_ / (scale_factor_[1] * scale_factor_[1]));   //weight_dx_ : 20.0
    ++value_index;
  }
  // x(n-1)'^2 * (w_dx + w_end_dx)    2n-1
  columns[2 * n - 1].emplace_back(2 * n - 1,
                                  (weight_dx_ + weight_end_state_[1]) /
                                      (scale_factor_[1] * scale_factor_[1]));
  ++value_index;

  auto delta_s_square = delta_s_ * delta_s_;
  // x(i)''^2 * (w_ddx + 2 * w_dddx / delta_s^2)    2n
  columns[2 * n].emplace_back(2 * n,
                              (weight_ddx_ + weight_dddx_ / delta_s_square) /   //weight_ddx_ : 1000.0
                                  (scale_factor_[2] * scale_factor_[2]));
  ++value_index;
  for (int i = 1; i < n - 1; ++i) {     //[2n+1,3n-2]
    columns[2 * n + i].emplace_back(
        2 * n + i, (weight_ddx_ + 2.0 * weight_dddx_ / delta_s_square) /
                       (scale_factor_[2] * scale_factor_[2]));
    ++value_index;
  }
  columns[3 * n - 1].emplace_back(      //3n-1
      3 * n - 1,
      (weight_ddx_ + weight_dddx_ / delta_s_square + weight_end_state_[2]) /
          (scale_factor_[2] * scale_factor_[2]));
  ++value_index;

  // -2 * w_dddx / delta_s^2 * x(i)'' * x(i + 1)''    [2n,3n-2]
  for (int i = 0; i < n - 1; ++i) {
    columns[2 * n + i].emplace_back(2 * n + i + 1,    //columns[2n+1]现在应该有2个元素了
                                    (-2.0 * weight_dddx_ / delta_s_square) /
                                        (scale_factor_[2] * scale_factor_[2]));
    ++value_index;
  }

  CHECK_EQ(value_index, num_of_nonzeros);

  int ind_p = 0;
  for (int i = 0; i < num_of_variables; ++i) {
    P_indptr->push_back(ind_p);     //ind_p是指示矩阵P有多少个非零元素？
    for (const auto& row_data_pair : columns[i]) {  //columns[i]也是vector，i在[2n,3n-2]范围内有两个元素，其余只有一个元素
      P_data->push_back(row_data_pair.second * 2.0);  //P_data用于保存非零元素
      P_indices->push_back(row_data_pair.first);  //P_indices可能是表示column的非零元素的位置？
      ++ind_p;
    }
  }
  P_indptr->push_back(ind_p);
}

void PiecewiseJerkPathProblem::CalculateOffset(std::vector<c_float>* q) {   //由于代价函数中没有加入Maximal obstacle distance代价，所以代价函数的一次项为0，即q为0
  CHECK_NOTNULL(q);
  const int n = static_cast<int>(num_of_knots_);
  const int kNumParam = 3 * n;
  q->resize(kNumParam, 0.0);

  if (has_x_ref_) {
    for (int i = 0; i < n; ++i) {
      q->at(i) += -2.0 * weight_x_ref_ * x_ref_[i] / scale_factor_[0];
    }
  }

  if (has_end_state_ref_) {
    q->at(n - 1) +=
        -2.0 * weight_end_state_[0] * end_state_ref_[0] / scale_factor_[0];
    q->at(2 * n - 1) +=
        -2.0 * weight_end_state_[1] * end_state_ref_[1] / scale_factor_[1];
    q->at(3 * n - 1) +=
        -2.0 * weight_end_state_[2] * end_state_ref_[2] / scale_factor_[2];
  }
}

}  // namespace planning
}  // namespace jmc_auto
