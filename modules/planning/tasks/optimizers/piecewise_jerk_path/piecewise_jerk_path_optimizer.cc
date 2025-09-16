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
 * @file piecewise_jerk_path_optimizer.cc
 **/

#include "modules/planning/tasks/optimizers/piecewise_jerk_path/piecewise_jerk_path_optimizer.h"

#include <string>

#include "modules/planning/common/planning_context.h"
#include "modules/planning/common/planning_gflags.h"
#include "modules/planning/common/speed/speed_data.h"
#include "modules/planning/common/trajectory1d/piecewise_jerk_trajectory1d.h"
#include "modules/planning/math/piecewise_jerk/piecewise_jerk_path_problem.h"

namespace jmc_auto {
namespace planning {

using jmc_auto::common::ErrorCode;
using jmc_auto::common::Status;
using jmc_auto::common::VehicleConfigHelper;

PiecewiseJerkPathOptimizer::PiecewiseJerkPathOptimizer(const TaskConfig& config)
    : PathOptimizer(config) {
  ACHECK(config_.has_piecewise_jerk_path_config());
}

common::Status PiecewiseJerkPathOptimizer::Process(   //前一个是PATH_BOUNDS_DECIDER, 在path_optimizer.cc/Execute()中被调用，下一个是PATH_ASSESSMENT_DECIDER，在path_optimizer.cc/Execute()中被调用
    const SpeedData& speed_data, const ReferenceLine& reference_line, //这个task的输出保存在ReferenceLineInfo/SetCandidatePathData()中
    const common::TrajectoryPoint& init_point, const bool path_reusable,  //path_reusable:false
    PathData* const final_path_data) {  //查看path_optimizer.cc/Execute()发现，final_path_data也保存在ReferenceLineInfo/mutable_path_data()中
  // skip piecewise_jerk_path_optimizer if reused path
  if (FLAGS_enable_skip_path_tasks && path_reusable) {  //enable_skip_path_tasks, false
    return Status::OK();
  }
  ADEBUG << "Plan at the starting point: x = " << init_point.path_point().x()   //这个点随着车辆的行驶在不断变化
         << ", y = " << init_point.path_point().y()
         << ", and angle = " << init_point.path_point().theta();
  common::TrajectoryPoint planning_start_point = init_point;
  if (FLAGS_use_front_axe_center_in_path_planning) {  //use_front_axe_center_in_path_planning : false，使用前轴中心？
    planning_start_point =
        InferFrontAxeCenterFromRearAxeCenter(planning_start_point);
  }
  const auto init_frenet_state =    //返回std::pair<std::array<double, 3>, std::array<double, 3>>，应该是s, ds/dt, d2s/d2t 和l, dl/ds, d2l/d2s
      reference_line.ToFrenetFrame(planning_start_point);

  // Choose lane_change_path_config for lane-change cases
  // Otherwise, choose default_path_config for normal path planning   根据是否处于变道场景选择不同的配置
  const auto& piecewise_jerk_path_config =
      reference_line_info_->IsChangeLanePath()  //输出false
          ? config_.piecewise_jerk_path_config().lane_change_path_config()
          : config_.piecewise_jerk_path_config().default_path_config();

  std::array<double, 5> w = {
      piecewise_jerk_path_config.l_weight(),    //l_weight : 1000.0
      piecewise_jerk_path_config.dl_weight() *  //dl_weight: 20.0
          std::fmax(init_frenet_state.first[1] * init_frenet_state.first[1],  //是s'？
                    5.0),
      piecewise_jerk_path_config.ddl_weight(),  //ddl_weight : 1000.0
      piecewise_jerk_path_config.dddl_weight(), 0.0};   //dddl_weight : 50000.0

  const auto& path_boundaries =   //上一个task即path_bounds_decider的输出值
      reference_line_info_->GetCandidatePathBoundaries(); //返回类型：std::vector<PathBoundary>   class PathBoundary
  ADEBUG << "There are " << path_boundaries.size() << " path boundaries.";  //1

  std::vector<PathData> candidate_path_data;    //对每一个path_boundary都生成一条轨迹
  for (const auto& path_boundary : path_boundaries) { //path_boundaries 有几个元素？path_bounds_decider中只添加了一个元素，label是fallback，还可以有regular,pullover等label的元素
    // if the path_boundary is normal, it is possible to have less than 2 points
    // skip path boundary of this kind
    //path_boundary的默认值是“regular”，最后一个path_boundary的label在path_bounds_decider中被赋值为fallback
    if (path_boundary.label().find("regular") != std::string::npos && //npos usually used to indicate no matches.
        path_boundary.boundary().size() < 2) {
      continue;
    }

    int max_iter = 4000;
    // lower max_iter for regular/self/
    if (path_boundary.label().find("self") != std::string::npos) {
      max_iter = 4000;
    }

    CHECK_GT(path_boundary.boundary().size(), 1);

    std::vector<double> opt_l;
    std::vector<double> opt_dl;
    std::vector<double> opt_ddl;

    std::array<double, 3> end_state = {0.0, 0.0, 0.0};  //l,l',l'' ？

    //判断是否处于pullover场景，如果是，则调整end_state
    if (!FLAGS_enable_force_pull_over_open_space_parking_test) {  //enable_force_pull_over_open_space_parking_test : false
      // pull over scenario
      // set end lateral to be at the desired pull over destination
      const auto& pull_over_status =
          PlanningContext::Instance()->planning_status().pull_over();
      if (pull_over_status.has_position() &&  //position在哪里设置的？
          pull_over_status.position().has_x() &&
          pull_over_status.position().has_y() &&
          path_boundary.label().find("pullover") != std::string::npos) {  //这个if应该没有进入
        common::SLPoint pull_over_sl;
        reference_line.XYToSL(pull_over_status.position(), &pull_over_sl);
        end_state[0] = pull_over_sl.l();
      }
    }

    const auto& veh_param =
        common::VehicleConfigHelper::GetConfig().vehicle_param();
    const double lat_acc_bound =      //这里计算的是车辆最大的kappa：0.202
        std::tan(veh_param.max_steer_angle() / veh_param.steer_ratio()) /   //8.2 / 15.9 / 2.8  steer ratio : 转向比, 8.2/15.9是车辆最大转向角（弧度）
        veh_param.wheel_base();   //wheel base : 轴距
    std::vector<std::pair<double, double>> ddl_bounds;
    for (size_t i = 0; i < path_boundary.boundary().size(); ++i) {  //path_boundary.boundary()返回std::vector<std::pair<double, double>>&类型
      double s = static_cast<double>(i) * path_boundary.delta_s() +   //delta_s : 0.5
                 path_boundary.start_s();
      double kappa = reference_line.GetNearestReferencePoint(s).kappa();  //经过测试，kappa左转是正，右转是负
      ddl_bounds.emplace_back(-lat_acc_bound - kappa, lat_acc_bound - kappa);  //不同的path_boundary这个ddl_bounds是一样的
//      ADEBUG << "low s:" <<  path_boundary.boundary()[i].first << " high s: " << path_boundary.boundary()[i].second;
//      ADEBUG << "low kappa:" <<  -lat_acc_bound - kappa << " high kappa: " << lat_acc_bound - kappa; 
    // ddl_bounds.emplace_back(-0.5, 0.5);
    }

    bool res_opt =  //不同path_boundary的init_frenet_state是一样的
        OptimizePath(init_frenet_state.second, end_state,  //起始点信息：l, dl/ds ,d2l/d2s，end_state应该也是l,dl/ds,d2l/d2s
                     path_boundary.delta_s(), path_boundary.boundary(), //path_boundary由reference_line_info_->GetCandidatePathBoundaries()给出
                     ddl_bounds, w, &opt_l, &opt_dl, &opt_ddl, max_iter);

    if (res_opt) {
      for (size_t i = 0; i < path_boundary.boundary().size(); i += 4) {   //间隔几个点输出Path数据
        ADEBUG << "for s[" << static_cast<double>(i) * path_boundary.delta_s()  //delta_s:0.5
               << "], l = " << opt_l[i] << ", dl = " << opt_dl[i];
      }
      auto frenet_frame_path =          //返回 FrenetFramePath 类型 class FrenetFramePath : public std::vector<common::FrenetFramePoint>
          ToPiecewiseJerkPath(opt_l, opt_dl, opt_ddl, path_boundary.delta_s(),  //将s从0开始的点变为从start_s开始，并将间隔为0.5的点变为间隔为1.0的点
                              path_boundary.start_s()); //日志中path_data.cc/194行有打印点的信息，打印由path_data.SetFrenetPath()触发
      //在服务器上测试，这里的frenet_frame_path的长度与参考线的长度近似，68米左右
      // TODO(all): double-check this;
      // final_path_data might carry info from upper stream
      PathData path_data = *final_path_data;  //final_path_data保存在ReferenceLineInfo/mutable_path_data()中
      path_data.SetReferenceLine(&reference_line);  //求解失败就不会设置reference_line
      path_data.SetFrenetPath(std::move(frenet_frame_path));  //该函数内执行了由frenet坐标系转换到笛卡尔坐标系操作，虽然没有直接设置discretizedPath，但是该函数内也执行了discretizedPath的赋值操作
      if (FLAGS_use_front_axe_center_in_path_planning) {  //use_front_axe_center_in_path_planning : false
        auto discretized_path = DiscretizedPath(
            ConvertPathPointRefFromFrontAxeToRearAxe(path_data));
        path_data = *final_path_data;
        path_data.SetReferenceLine(&reference_line);
        path_data.SetDiscretizedPath(discretized_path);
      }
      path_data.set_path_label(path_boundary.label());  //label:fallback
      path_data.set_blocking_obstacle_id(path_boundary.blocking_obstacle_id()); //path_boundary.set_blocking_obstacle_id()在path_bound_decider.cc/246行中被调用，在path_assessment_decider.cc/157行被用到
      candidate_path_data.push_back(std::move(path_data));
    }
  }
  if (candidate_path_data.empty()) {
    return Status(ErrorCode::PLANNING_ERROR,
                  "Path Optimizer failed to generate path");
  }
  reference_line_info_->SetCandidatePathData(std::move(candidate_path_data)); //candidate_path_data是这个task的输出？
  return Status::OK();
}

common::TrajectoryPoint
PiecewiseJerkPathOptimizer::InferFrontAxeCenterFromRearAxeCenter(
    const common::TrajectoryPoint& traj_point) {
  double front_to_rear_axe_distance =
      VehicleConfigHelper::GetConfig().vehicle_param().wheel_base();
  common::TrajectoryPoint ret = traj_point;
  ret.mutable_path_point()->set_x(
      traj_point.path_point().x() +
      front_to_rear_axe_distance * std::cos(traj_point.path_point().theta()));
  ret.mutable_path_point()->set_y(
      traj_point.path_point().y() +
      front_to_rear_axe_distance * std::sin(traj_point.path_point().theta()));
  return ret;
}

std::vector<common::PathPoint>
PiecewiseJerkPathOptimizer::ConvertPathPointRefFromFrontAxeToRearAxe(
    const PathData& path_data) {
  std::vector<common::PathPoint> ret;
  double front_to_rear_axe_distance =
      VehicleConfigHelper::GetConfig().vehicle_param().wheel_base();
  for (auto path_point : path_data.discretized_path()) {
    common::PathPoint new_path_point = path_point;
    new_path_point.set_x(path_point.x() - front_to_rear_axe_distance *
                                              std::cos(path_point.theta()));
    new_path_point.set_y(path_point.y() - front_to_rear_axe_distance *
                                              std::sin(path_point.theta()));
    ret.push_back(new_path_point);
  }
  return ret;
}

bool PiecewiseJerkPathOptimizer::OptimizePath(
    const std::array<double, 3>& init_state,  //init_state是起始点的l,dl/ds,d2l/d2s
    const std::array<double, 3>& end_state, const double delta_s, //end_state:{0.0, 0.0, 0.0}   delta_s:0.5
    const std::vector<std::pair<double, double>>& lat_boundaries,
    const std::vector<std::pair<double, double>>& ddl_bounds,   //ddl_bounds:kappa上下限
    const std::array<double, 5>& w, std::vector<double>* x,
    std::vector<double>* dx, std::vector<double>* ddx, const int max_iter) {
  PiecewiseJerkPathProblem piecewise_jerk_problem(lat_boundaries.size(),  //PiecewiseJerkPathProblem继承自PiecewiseJerkProblem
                                                  delta_s, init_state);

  // TODO(Hongyi): update end_state settings
  piecewise_jerk_problem.set_end_state_ref({1000.0, 0.0, 0.0}, end_state);  //应该是end_state三个量的权重
  if (end_state[0] != 0) {    //代表靠边停车？
    std::vector<double> x_ref(lat_boundaries.size(), end_state[0]);
    const auto& pull_over_type = PlanningContext::Instance()
                                     ->planning_status()
                                     .pull_over()
                                     .pull_over_type();
    const double weight_x_ref =
        pull_over_type == PullOverStatus::EMERGENCY_PULL_OVER ? 200.0 : 10.0;
    piecewise_jerk_problem.set_x_ref(weight_x_ref, x_ref);
  }

  /*    //New add by cjx  实现车辆在靠近障碍物时，沿可行驶区域的中心线行驶功能。
  //要实现该功能，还要配合调节planning_config.pb.txt/default_task_config/piecewise_jerk_path_config/l_weight: 1000.0参数。
  //当前l_weight是1000，要调到100左右，不然l权重过大，轨迹在l方向上的移动也不会很大。
  if(reference_line_info_->near_obstacles()){
    const double weight_x_ref = 200.0;
    double bound_min_l = std::numeric_limits<double>::max();
    double bound_max_l = std::numeric_limits<double>::min();
    for(int i = 0; i < lat_boundaries.size(); ++i){ //计算可行驶边界的最大最小值
      if(lat_boundaries[i].first < bound_min_l){
        bound_min_l = lat_boundaries[i].first;
      }
      if(lat_boundaries[i].second > bound_max_l){
        bound_max_l = lat_boundaries[i].second;
      }
    }
    std::vector<double> x_ref(lat_boundaries.size(), (bound_max_l - bound_min_l) / 2.0);
    piecewise_jerk_problem.set_x_ref(weight_x_ref, x_ref);
  }*/

  piecewise_jerk_problem.set_weight_x(w[0]);  //即l的权重   该问题中的x指的是frenet坐标系中的l，frenet坐标系中的s在该问题中还是s
  piecewise_jerk_problem.set_weight_dx(w[1]); //dl/ds的权重
  piecewise_jerk_problem.set_weight_ddx(w[2]);  //d2l/d2s的权重
  piecewise_jerk_problem.set_weight_dddx(w[3]);

  piecewise_jerk_problem.set_scale_factor({1.0, 10.0, 100.0});  //作用？

  auto start_time = std::chrono::system_clock::now();

  piecewise_jerk_problem.set_x_bounds(lat_boundaries);  //道路边界
  piecewise_jerk_problem.set_dx_bounds(-FLAGS_lateral_derivative_bound_default, //lateral_derivative_bound_default : 2.0
                                       FLAGS_lateral_derivative_bound_default); //
  piecewise_jerk_problem.set_ddx_bounds(ddl_bounds);
  piecewise_jerk_problem.set_dddx_bound(FLAGS_lateral_jerk_bound);  //lateral_jerk_bound : 12.0

  // Estimate lat_acc and jerk boundary from vehicle_params
  const auto& veh_param =
      common::VehicleConfigHelper::GetConfig().vehicle_param();
  const double axis_distance = veh_param.wheel_base();  //wheel_base: 2.8
  const double max_yaw_rate = //0.2194
      veh_param.max_steer_angle_rate() / veh_param.steer_ratio() / 2.0; //max_steer_angle_rate:6.98   steer_ratio: 15.9
  const double jerk_bound = EstimateJerkBoundary(std::fmax(init_state[1], 1.0), //init_state[1]为dl/ds
                                                 axis_distance, max_yaw_rate);  //这个变量没用到  这个函数在github上被问到过，https://github.com/ApolloAuto/apollo/issues/13124
  //NEW ADD
  piecewise_jerk_problem.set_dddx_bound(8);

  bool success = piecewise_jerk_problem.Optimize(max_iter);

  auto end_time = std::chrono::system_clock::now();
  std::chrono::duration<double> diff = end_time - start_time;
  ADEBUG << "Path Optimizer used time: " << diff.count() * 1000 << " ms.";

  if (!success) {
    AERROR << "piecewise jerk path optimizer failed";
    return false;
  }

  *x = piecewise_jerk_problem.opt_x();
  *dx = piecewise_jerk_problem.opt_dx();
  *ddx = piecewise_jerk_problem.opt_ddx();

  return true;
}

FrenetFramePath PiecewiseJerkPathOptimizer::ToPiecewiseJerkPath(  //将s从0开始的点变为从start_s开始，并将间隔为0.5的点变为间隔为1.0的点
    const std::vector<double>& x, const std::vector<double>& dx,
    const std::vector<double>& ddx, const double delta_s,   //delta_s:0.5
    const double start_s) const {
  ACHECK(!x.empty());
  ACHECK(!dx.empty());
  ACHECK(!ddx.empty());

  PiecewiseJerkTrajectory1d piecewise_jerk_traj(x.front(), dx.front(),
                                                ddx.front());

  for (std::size_t i = 1; i < x.size(); ++i) {
    const auto dddl = (ddx[i] - ddx[i - 1]) / delta_s;
    piecewise_jerk_traj.AppendSegment(dddl, delta_s);
  }

  std::vector<common::FrenetFramePoint> frenet_frame_path;
  double accumulated_s = 0.0;
  while (accumulated_s < piecewise_jerk_traj.ParamLength()) {   //将间隔为0.5的点，转换为间隔为1.0的点？
    double l = piecewise_jerk_traj.Evaluate(0, accumulated_s);
    double dl = piecewise_jerk_traj.Evaluate(1, accumulated_s);
    double ddl = piecewise_jerk_traj.Evaluate(2, accumulated_s);

    common::FrenetFramePoint frenet_frame_point;
    frenet_frame_point.set_s(accumulated_s + start_s);
    frenet_frame_point.set_l(l);
    frenet_frame_point.set_dl(dl);
    frenet_frame_point.set_ddl(ddl);
    frenet_frame_path.push_back(std::move(frenet_frame_point));

    accumulated_s += FLAGS_trajectory_space_resolution;   //trajectory_space_resolution, 1.0
  }

  return FrenetFramePath(std::move(frenet_frame_path));
}

double PiecewiseJerkPathOptimizer::EstimateJerkBoundary(
    const double vehicle_speed, const double axis_distance,
    const double max_yaw_rate) const {
  return max_yaw_rate / axis_distance / vehicle_speed;
}

}  // namespace planning
}  // namespace jmc_auto
