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

#include "modules/planning/tasks/deciders/st_bounds_decider/st_driving_limits.h"

namespace jmc_auto {
namespace planning {

void STDrivingLimits::Init(const double max_acc, const double max_dec,  //在st_bounds_decider.cc/InitSTBoundersDecider()中被调用
                           const double max_v, double curr_v) {
  max_acc_ = max_acc;
  max_dec_ = max_dec;
  max_v_ = max_v;
  upper_t0_ = 0.0;
  upper_v0_ = curr_v;
  upper_s0_ = 0.0;
  lower_t0_ = 0.0;
  lower_v0_ = curr_v;
  lower_s0_ = 0.0;
}

//计算车辆从lower_s0_,lower_v0_开始，以max_dec，max_acc，能走过的s的上下限
std::pair<double, double> STDrivingLimits::GetVehicleDynamicsLimits(  //返回s_lower,s_upper
    const double t) const {   //t是0~8.0中的某个时间
  std::pair<double, double> dynamic_limits; //保存s_lower,s_upper
  // Process lower bound: (constant deceleration)
  double dec_time = lower_v0_ / max_dec_;   //lower_v0_在Init()中赋值为车辆当前速度，max_dec = 3.0，表示由当前速度降为0.0，需要的时间
  ADEBUG << "T: " << t << " lower-v: " << lower_v0_;
  if (t - lower_t0_ < dec_time) {
    dynamic_limits.first =    //以max_dec，从v0开始，经过(t-lower_t0_)时间，走过的距离
        lower_s0_ + (lower_v0_ - max_dec_ * (t - lower_t0_) + lower_v0_) *  //(2*v0 - a*t)*0.5*t，即：v0*t - 0.5*a*t^2，就是以max_dec，从v0开始，经过(t-t0)时间，走过的距离
                        (t - lower_t0_) * 0.5;
  } else {
    dynamic_limits.first = lower_s0_ + (lower_v0_ * dec_time) * 0.5;  //(v0*t - 0.5*a*t^2)将t=v0/a带入后结果，即从v0以max_dec减速到0走过的距离
  }

  // Process upper bound: (constant acceleration)
  ADEBUG << "max-v: " << max_v_ <<" upper-v: " << upper_v0_;  //max_v_ : 7.5
  double acc_time = (max_v_ - upper_v0_) / max_acc_;  //max_acc = 2.5，表示从当前速度，以最大加速度，加速到最大速度，需要的时间
  if (t - upper_t0_ < acc_time) {
    dynamic_limits.second =   //表示以max_acc加速(t-upper_t0_)时间后走过的距离
        upper_s0_ + (upper_v0_ + max_acc_ * (t - upper_t0_) + upper_v0_) *
                        (t - upper_t0_) * 0.5;
  } else {
    dynamic_limits.second = upper_s0_ + (upper_v0_ + max_v_) * acc_time * 0.5 + //表示以max_acc加速到max_v，经过(t - upper_t0_)时间后走过的距离
                            (t - upper_t0_ - acc_time) * max_v_;
  }

  return dynamic_limits;
}

void STDrivingLimits::UpdateBlockingInfo(const double t, const double lower_s,
                                         const double lower_v,
                                         const double upper_s,
                                         const double upper_v) {
  auto curr_bounds = GetVehicleDynamicsLimits(t);   //返回std::pair<double, double>  s_lower,s_upper
  if (curr_bounds.first < lower_s) {
    // lower_v0_ = std::fmax(lower_v, 0.0);
    lower_v0_ = std::fmax(0.0, lower_v0_ - max_dec_ * (t - lower_t0_));
    lower_t0_ = t;
    lower_s0_ = lower_s;
  }
  if (curr_bounds.second > upper_s) {
    // upper_v0_ = std::fmax(upper_v, 0.0);
    upper_v0_ = std::fmin(max_v_, upper_v0_ + max_acc_ * (t - upper_t0_));
    upper_t0_ = t;
    upper_s0_ = upper_s;
  }
}

}  // namespace planning
}  // namespace jmc_auto
