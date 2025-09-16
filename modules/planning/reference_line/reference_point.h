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
 * @file reference_point.h
 **/

#pragma once

#include <string>
#include <vector>

#include "modules/common/proto/pnc_point.pb.h"

#include "modules/map/pnc_map/path.h"

namespace jmc_auto {
namespace planning {

class ReferencePoint : public hdmap::MapPathPoint {     //ReferencePoint描述参考线中的点
 public:
  ReferencePoint() = default;

  ReferencePoint(const MapPathPoint& map_path_point, const double kappa,
                 const double dkappa);

  common::PathPoint ToPathPoint(double s) const;

  double kappa() const;
  double dkappa() const;

  std::string DebugString() const;

  static void RemoveDuplicates(std::vector<ReferencePoint>* points);

 private:
  double kappa_ = 0.0;    //描述曲线的曲率，地图中的数据(base_map.txt)只记录xy坐标，并没有heading,kappa等数据，这些数据都是计算出来的，heading的计算在path.cc/InitPoints()中
  double dkappa_ = 0.0;   //描述曲率的导数
};

}  // namespace planning
}  // namespace jmc_auto
