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
#include "modules/planning/reference_line/qp_spline_reference_line_smoother.h"

#include <algorithm>
#include <utility>

#include "modules/common/proto/pnc_point.pb.h"

//#include "cyber/common/log.h"
#include "modules/common/log.h"
#include "modules/common/math/vec2d.h"
#include "modules/common/time/time.h"
#include "modules/common/util/util.h"
#include "modules/planning/common/planning_gflags.h"
#include "modules/planning/math/curve_math.h"
#include "modules/planning/math/smoothing_spline/active_set_spline_2d_solver.h"
#include "modules/planning/math/smoothing_spline/osqp_spline_2d_solver.h"

namespace jmc_auto {
namespace planning {

QpSplineReferenceLineSmoother::QpSplineReferenceLineSmoother(
    const ReferenceLineSmootherConfig& config)
    : ReferenceLineSmoother(config) {
  if (FLAGS_use_osqp_optimizer_for_reference_line) {  //true
    spline_solver_.reset(
        new OsqpSpline2dSolver(t_knots_, config.qp_spline().spline_order()));   //spline_order: 5
  } else {
    spline_solver_.reset(new ActiveSetSpline2dSolver(
        t_knots_, config.qp_spline().spline_order()));
  }
}

void QpSplineReferenceLineSmoother::Clear() { t_knots_.clear(); }

bool QpSplineReferenceLineSmoother::Smooth(
    const ReferenceLine& raw_reference_line,
    ReferenceLine* const smoothed_reference_line) {
  //smooth的目的是得到一条平滑的参考线，具体做法是使用knots分段和QP二次规划
  //将anchor points分成n组（t_knots_），每组用一个多项式函数去拟合，可以得到n个多项式
  //我们现在有anchor point中每个点的累计距离s，和世界坐标系(x, y)，想要拟合出曲线，只能是以s作为自变量，(x,y)作为因变量，分别对x和y用多项式进行拟合
  Clear();
  const double kEpsilon = 1e-6;
  if (!Sampling()) {
    AERROR << "Fail to sample reference line smoother points!";
    return false;
  }
  //调用OsqpSpline2dSolver->Reset()
  spline_solver_->Reset(t_knots_, config_.qp_spline().spline_order());//new OsqpSpline2dSolver，spline_order: 5，5阶多项式

  if (!AddConstraint()) {
    AERROR << "Add constraint for spline smoother failed";
    return false;
  }

  if (!AddKernel()) {
    AERROR << "Add kernel for spline smoother failed.";
    return false;
  }

  auto start = std::chrono::system_clock::now();
  if (!Solve()) {
    AERROR << "Solve spline smoother problem failed";
  }
  auto end = std::chrono::system_clock::now();

  std::chrono::duration<double> diff = end - start;
  ADEBUG << "QpSplineReferenceLineSmoother solve time is "
         << diff.count() * 1000.0 << " ms.";

  // mapping spline to reference line point
  const double start_t = t_knots_.front();
  const double end_t = t_knots_.back();

  const double resolution =
      (end_t - start_t) / (config_.num_of_total_points() - 1);
  double t = start_t;
  std::vector<ReferencePoint> ref_points;
  const auto& spline = spline_solver_->spline();
  for (std::uint32_t i = 0; i < config_.num_of_total_points() && t < end_t;
       ++i, t += resolution) {
    const double heading =
        std::atan2(spline.DerivativeY(t), spline.DerivativeX(t));
    const double kappa = CurveMath::ComputeCurvature(
        spline.DerivativeX(t), spline.SecondDerivativeX(t),
        spline.DerivativeY(t), spline.SecondDerivativeY(t));
    const double dkappa = CurveMath::ComputeCurvatureDerivative(
        spline.DerivativeX(t), spline.SecondDerivativeX(t),
        spline.ThirdDerivativeX(t), spline.DerivativeY(t),
        spline.SecondDerivativeY(t), spline.ThirdDerivativeY(t));

    std::pair<double, double> xy = spline(t);
    xy.first += ref_x_;
    xy.second += ref_y_;
    common::SLPoint ref_sl_point;
    if (!raw_reference_line.XYToSL({xy.first, xy.second}, &ref_sl_point)) {
      return false;
    }
    if (ref_sl_point.s() < -kEpsilon ||
        ref_sl_point.s() > raw_reference_line.Length()) {
      continue;
    }
    ref_sl_point.set_s(std::max(ref_sl_point.s(), 0.0));
    ReferencePoint rlp = raw_reference_line.GetReferencePoint(ref_sl_point.s());
    auto new_lane_waypoints = rlp.lane_waypoints();
    for (auto& lane_waypoint : new_lane_waypoints) {
      lane_waypoint.l = ref_sl_point.l();
    }
    ref_points.emplace_back(ReferencePoint(
        hdmap::MapPathPoint(common::math::Vec2d(xy.first, xy.second), heading,
                            new_lane_waypoints),
        kappa, dkappa));
  }

  ReferencePoint::RemoveDuplicates(&ref_points);
  if (ref_points.size() < 2) {
    AERROR << "Fail to generate smoothed reference line.";
    return false;
  }
  *smoothed_reference_line = ReferenceLine(ref_points);
  return true;
}

bool QpSplineReferenceLineSmoother::Sampling() {
  const double length = anchor_points_.back().path_point.s() -
                        anchor_points_.front().path_point.s();
  uint32_t num_spline =
      std::max(1u, static_cast<uint32_t>( //anchor point是对原始Path进行采样，采样间隔为5m一个，knots采样也类似，采样间隔为25m，1u表示无符号数1
                       length / config_.qp_spline().max_spline_length() + 0.5));//max_spline_length : 25.0
  for (std::uint32_t i = 0; i <= num_spline; ++i) {
    t_knots_.push_back(i * 1.0);    //std::vector<double> t_knots_;最后得到的knots节点有num_spline + 1个，所以就要拟合num_spline个段，每个段有x和y两个多项式函数
  }
  // normalize point xy
  ref_x_ = anchor_points_.front().path_point.x();
  ref_y_ = anchor_points_.front().path_point.y();
  return true;
}

bool QpSplineReferenceLineSmoother::AddConstraint() {
  // Add x, y boundary constraint
  std::vector<double> headings;
  std::vector<double> longitudinal_bound;
  std::vector<double> lateral_bound;
  std::vector<common::math::Vec2d> xy_points;
  for (const auto& point : anchor_points_) {
    const auto& path_point = point.path_point;
    headings.push_back(path_point.theta());
    longitudinal_bound.push_back(point.longitudinal_bound);
    lateral_bound.push_back(point.lateral_bound);
    //减去Path第一个点的世界坐标系坐标，坐标原点是Path的第一个点
    xy_points.emplace_back(path_point.x() - ref_x_, path_point.y() - ref_y_);//ref_x_ = anchor_points_.front().path_point.x();
  }
  //对anchor_points_的自变量s处理，本来s是从0到length_递增，将s从[0,length_]按比例映射到[0,num_spline]区间
  //将自变量s从[0,length_]区间按比例映射到[0,num_spline]区间，这样每个段内anchor point的s都属于[a,a+1]内，如果再减去knot[a]，那么所有自变量的取值范围就是[0,1]
  const double scale = (anchor_points_.back().path_point.s() -
                        anchor_points_.front().path_point.s()) /
                       (t_knots_.back() - t_knots_.front());
  std::vector<double> evaluated_t;
  for (const auto& point : anchor_points_) {
    evaluated_t.emplace_back(point.path_point.s() / scale);
  }

  auto* spline_constraint = spline_solver_->mutable_constraint();//返回Spline2dConstraint类型

  // all points (x, y) should not deviate anchor points by a bounding box 边界约束
  //拟合过程中要满足一些约束，包括等式约束和不等式约束
  //预测的x'和y'需要保证在真实x和y的L轴lateral_bound、F轴longitudinal_bound领域内
  //第一个anchor point的heading和函数的一阶导方向需要一致，大小可以不一致，但是方向必须一致
  //x和y的n段函数之间，两两接壤部分应该是平滑的，两个函数值（位置）、一阶导（速度）、二阶导（加速度）必须一致
  if (!spline_constraint->Add2dBoundary(evaluated_t, headings, xy_points,
                                        longitudinal_bound, lateral_bound)) {
    AERROR << "Add 2d boundary constraint failed.";
    return false;
  }

  // the heading of the first point should be identical to the anchor point. 方向约束

  if (FLAGS_enable_reference_line_stitching &&
      !spline_constraint->AddPointAngleConstraint(evaluated_t.front(),
                                                  headings.front())) {
    AERROR << "Add 2d point angle constraint failed.";
    return false;
  }

  // all spline should be connected smoothly to the second order derivative. 各函数接壤处平滑约束
  if (!spline_constraint->AddSecondDerivativeSmoothConstraint()) {
    AERROR << "Add jointness constraint failed.";
    return false;
  }

  return true;
}

bool QpSplineReferenceLineSmoother::AddKernel() {
  Spline2dKernel* kernel = spline_solver_->mutable_kernel();

  // add spline kernel
  if (config_.qp_spline().second_derivative_weight() > 0.0) {
    kernel->AddSecondOrderDerivativeMatrix(
        config_.qp_spline().second_derivative_weight());  //二阶导数权重：200.0
  }
  if (config_.qp_spline().third_derivative_weight() > 0.0) {
    kernel->AddThirdOrderDerivativeMatrix(
        config_.qp_spline().third_derivative_weight());   //三阶导数权重：1000。0
  }

  kernel->AddRegularization(config_.qp_spline().regularization_weight());
  return true;
}

bool QpSplineReferenceLineSmoother::Solve() { return spline_solver_->Solve(); }

void QpSplineReferenceLineSmoother::SetAnchorPoints(  //在reference_line_provider.cc/SmoothReferenceLine()/973行被调用
    const std::vector<AnchorPoint>& anchor_points) {
  CHECK_GE(anchor_points.size(), 2);
  anchor_points_ = anchor_points;
}

}  // namespace planning
}  // namespace jmc_auto
