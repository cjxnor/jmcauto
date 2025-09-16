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

#include "modules/planning/math/discretized_points_smoothing/fem_pos_deviation_smoother.h"

#include "IpIpoptApplication.hpp"
#include "IpSolveStatistics.hpp"

//#include "cyber/common/log.h"
#include "modules/common/log.h"
#include "modules/planning/math/discretized_points_smoothing/fem_pos_deviation_ipopt_interface.h"
#include "modules/planning/math/discretized_points_smoothing/fem_pos_deviation_osqp_interface.h"
#include "modules/planning/math/discretized_points_smoothing/fem_pos_deviation_sqp_osqp_interface.h"

namespace jmc_auto {
namespace planning {
FemPosDeviationSmoother::FemPosDeviationSmoother(
    const FemPosDeviationSmootherConfig& config)
    : config_(config) {}
//文献：Optimal Vehicle Path Planning Using Quadratic Optimization for Baidu Apollo Open Platform
bool FemPosDeviationSmoother::Solve(  //参考线平滑和泊车场景轨迹平滑都调用了，泊车场景轨迹平滑在iterative_anchoring_smoother.cc/SmoothPath()/467行被调用
    const std::vector<std::pair<double, double>>& raw_point2d,
    const std::vector<double>& bounds, std::vector<double>* opt_x,
    std::vector<double>* opt_y) {
  if (config_.apply_curvature_constraint()) { //参考线平滑apply_curvature_constraint: false，泊车场景轨迹平滑是true
    if (config_.use_sqp()) {  //配置文件中好像没有这一项，经测试参考线平滑和泊车场景轨迹平滑都是false
      return SqpWithOsqp(raw_point2d, bounds, opt_x, opt_y);  //考虑曲率约束，将曲率约束线性化，使用线性求解器求解，SQP（sequential quadratic programming序列二次规划）
    } else {
      return NlpWithIpopt(raw_point2d, bounds, opt_x, opt_y); //考虑曲率约束，由于曲率约束是非线性，这个是非线性求解器，NLP（Nonlinear programming），泊车场景轨迹平滑用的是这个
    }
  } else {
    return QpWithOsqp(raw_point2d, bounds, opt_x, opt_y);   //参考线平滑使用这个，不考虑曲率约束，至于为什么没用上面两种方法，在文献第三页末尾写了
  }
  return true;
}

bool FemPosDeviationSmoother::QpWithOsqp( //参考线平滑算法
    const std::vector<std::pair<double, double>>& raw_point2d,
    const std::vector<double>& bounds, std::vector<double>* opt_x,
    std::vector<double>* opt_y) {
  if (opt_x == nullptr || opt_y == nullptr) {
    AERROR << "opt_x or opt_y is nullptr";
    return false;
  }

  FemPosDeviationOsqpInterface solver;

  solver.set_weight_fem_pos_deviation(config_.weight_fem_pos_deviation());  //weight_fem_pos_deviation: 1e10，应该是平滑度代价
  solver.set_weight_path_length(config_.weight_path_length());  //weight_path_length: 1.0，长度代价
  solver.set_weight_ref_deviation(config_.weight_ref_deviation());  //weight_ref_deviation: 1.0，偏离原始点代价

  solver.set_max_iter(config_.max_iter());
  solver.set_time_limit(config_.time_limit());
  solver.set_verbose(config_.verbose());
  solver.set_scaled_termination(config_.scaled_termination());
  solver.set_warm_start(config_.warm_start());

  solver.set_ref_points(raw_point2d);
  solver.set_bounds_around_refs(bounds);

  if (!solver.Solve()) {
    return false;
  }

  *opt_x = solver.opt_x();
  *opt_y = solver.opt_y();
  return true;
}

bool FemPosDeviationSmoother::SqpWithOsqp(
    const std::vector<std::pair<double, double>>& raw_point2d,  //只优化x, y坐标
    const std::vector<double>& bounds, std::vector<double>* opt_x,  //bounds是针对优化变量x,y的活动限制
    std::vector<double>* opt_y) {
  if (opt_x == nullptr || opt_y == nullptr) {
    AERROR << "opt_x or opt_y is nullptr";
    return false;
  }

  FemPosDeviationSqpOsqpInterface solver;

  solver.set_weight_fem_pos_deviation(config_.weight_fem_pos_deviation());
  solver.set_weight_path_length(config_.weight_path_length());
  solver.set_weight_ref_deviation(config_.weight_ref_deviation());
  solver.set_weight_curvature_constraint_slack_var(
      config_.weight_curvature_constraint_slack_var());

  solver.set_curvature_constraint(config_.curvature_constraint());

  solver.set_sqp_sub_max_iter(config_.sqp_sub_max_iter());
  solver.set_sqp_ftol(config_.sqp_ftol());
  solver.set_sqp_pen_max_iter(config_.sqp_pen_max_iter());
  solver.set_sqp_ctol(config_.sqp_ctol());

  solver.set_max_iter(config_.max_iter());
  solver.set_time_limit(config_.time_limit());
  solver.set_verbose(config_.verbose());
  solver.set_scaled_termination(config_.scaled_termination());
  solver.set_warm_start(config_.warm_start());

  solver.set_ref_points(raw_point2d);
  solver.set_bounds_around_refs(bounds);

  if (!solver.Solve()) {
    return false;
  }

  std::vector<std::pair<double, double>> opt_xy = solver.opt_xy();

  // TODO(Jinyun): unify output data container
  opt_x->resize(opt_xy.size());
  opt_y->resize(opt_xy.size());
  for (size_t i = 0; i < opt_xy.size(); ++i) {
    (*opt_x)[i] = opt_xy[i].first;
    (*opt_y)[i] = opt_xy[i].second;
  }
  return true;
}

bool FemPosDeviationSmoother::NlpWithIpopt(
    const std::vector<std::pair<double, double>>& raw_point2d,
    const std::vector<double>& bounds, std::vector<double>* opt_x,
    std::vector<double>* opt_y) {
  if (opt_x == nullptr || opt_y == nullptr) {
    AERROR << "opt_x or opt_y is nullptr";
    return false;
  }

  FemPosDeviationIpoptInterface* smoother =
      new FemPosDeviationIpoptInterface(raw_point2d, bounds);

  smoother->set_weight_fem_pos_deviation(config_.weight_fem_pos_deviation());   //weight_fem_pos_deviation: 1e8
  smoother->set_weight_path_length(config_.weight_path_length());   //weight_path_length: 0.0
  smoother->set_weight_ref_deviation(config_.weight_ref_deviation());   //weight_ref_deviation: 1e5
  smoother->set_weight_curvature_constraint_slack_var(
      config_.weight_curvature_constraint_slack_var());   //weight_curvature_constraint_slack_var: 1e8
  smoother->set_curvature_constraint(config_.curvature_constraint()); //curvature_constraint: 0.18

  Ipopt::SmartPtr<Ipopt::TNLP> problem = smoother;

  // Create an instance of the IpoptApplication
  Ipopt::SmartPtr<Ipopt::IpoptApplication> app = IpoptApplicationFactory();

  app->Options()->SetIntegerValue("print_level",
                                  static_cast<int>(config_.print_level()));   //ipopt_print_level: 0
  app->Options()->SetIntegerValue(
      "max_iter", static_cast<int>(config_.max_num_of_iterations()));
  app->Options()->SetIntegerValue(
      "acceptable_iter",
      static_cast<int>(config_.acceptable_num_of_iterations()));
  app->Options()->SetNumericValue("tol", config_.tol());
  app->Options()->SetNumericValue("acceptable_tol", config_.acceptable_tol());

  Ipopt::ApplicationReturnStatus status = app->Initialize();
  if (status != Ipopt::Solve_Succeeded) {
    AERROR << "*** Error during initialization!";
    return false;
  }

  status = app->OptimizeTNLP(problem);

  if (status == Ipopt::Solve_Succeeded ||
      status == Ipopt::Solved_To_Acceptable_Level) {
    // Retrieve some statistics about the solve
    Ipopt::Index iter_count = app->Statistics()->IterationCount();
    ADEBUG << "*** The problem solved in " << iter_count << " iterations!";
  } else {
    AERROR << "Solver fails with return code: " << static_cast<int>(status);
    return false;
  }
  smoother->get_optimization_results(opt_x, opt_y);
  return true;
}

}  // namespace planning
}  // namespace jmc_auto
