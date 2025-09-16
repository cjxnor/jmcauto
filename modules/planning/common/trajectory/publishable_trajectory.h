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
 * @file publishable_trajectory.h
 **/

#pragma once

#include "modules/planning/proto/planning.pb.h"

#include "modules/planning/common/trajectory/discretized_trajectory.h"

namespace jmc_auto {
namespace planning {

//PublishableTrajectory相较DiscretizedTrajectory，主要提供了PublishableTrajectory()方法，是将planning模块中的轨迹数据导出为可发布的状态
//PublishableTrajectory相比DiscretizedTrajectory，增加了header_time_
class PublishableTrajectory : public DiscretizedTrajectory {
 public:
  PublishableTrajectory() = default;

  PublishableTrajectory(const double header_time,
                        const DiscretizedTrajectory& discretized_trajectory);
  /**
   * Create a publishable trajectory based on a trajectory protobuf
   */
  explicit PublishableTrajectory(const ADCTrajectory& trajectory_pb); //ADCtrajectory是planning模块最终向外发送的数据结构，定义在modules/planning/proto/planning.proto中

  double header_time() const;

  void PopulateTrajectoryProtobuf(ADCTrajectory* trajectory_pb) const;

 private:
  double header_time_ = 0.0;  //是相对时间？
};

}  // namespace planning
}  // namespace jmc_auto
