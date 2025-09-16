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
 * @file frenet_frame_path.cc
 **/
#include "modules/planning/common/path/frenet_frame_path.h"

#include <algorithm>
#include <limits>

//#include "cyber/common/log.h"
#include "modules/common/log.h"
#include "modules/common/math/linear_interpolation.h"

namespace jmc_auto {
namespace planning {

using jmc_auto::common::FrenetFramePoint;

FrenetFramePath::FrenetFramePath(std::vector<FrenetFramePoint> points)
    : std::vector<FrenetFramePoint>(std::move(points)) {}

double FrenetFramePath::Length() const {
  if (empty()) {
    return 0.0;
  }
  return back().s() - front().s();
}

//从Path和障碍物在s方向有重叠的部分中，找出Path的l与障碍物的l距离最小的点（有碰撞则直接返回碰撞的点，没有碰撞就比较，然后返回l最小的点）
FrenetFramePoint FrenetFramePath::GetNearestPoint(const SLBoundary& sl) const { //在path_decider.cc/181行被调用，传入的sl是障碍物的SLBoundary
  auto it_lower =
      std::lower_bound(begin(), end(), sl.start_s(), LowerBoundComparator);   //begin()到end()中，返回第一个不满足 < sl.start_s()的迭代器
  if (it_lower == end()) {
    return back();
  }
  auto it_upper =
      std::upper_bound(it_lower, end(), sl.end_s(), UpperBoundComparator);    //it_lower到end()中，返回第一个满足 > sl.end_s()的迭代器
  double min_dist = std::numeric_limits<double>::max();
  auto min_it = it_upper;
  for (auto it = it_lower; it != it_upper; ++it) {  //it_lower到it_upper是Path和障碍物在s方向上有重叠的部分
    if (it->l() >= sl.start_l() && it->l() <= sl.end_l()) {   //it->l()是Path的l，说明路径与障碍物有重叠即碰撞，返回第一个迭代器
      ADEBUG << "ObstaclePlan path collision...";
      return *it;     //end_l  <-----L direction---- start_l
    } else if (it->l() > sl.end_l()) {    //Path的l比障碍物最大的l还要大，说明路径在障碍物的左侧
      double diff = it->l() - sl.end_l();
      if (diff < min_dist) {
        min_dist = diff;
        min_it = it;
      }
    } else {    //说明路径在障碍物的右侧
      double diff = sl.start_l() - it->l();
      if (diff < min_dist) {
        min_dist = diff;
        min_it = it;
      }
    }
  }
  ADEBUG << "ObstaclePlan path nearest dis = " << min_dist;
  return *min_it;
}

FrenetFramePoint FrenetFramePath::EvaluateByS(const double s) const {
  CHECK_GT(size(), 1);
  auto it_lower = std::lower_bound(begin(), end(), s, LowerBoundComparator);
  if (it_lower == begin()) {
    return front();
  } else if (it_lower == end()) {
    return back();
  }
  const auto& p0 = *(it_lower - 1);
  const auto s0 = p0.s();
  const auto& p1 = *it_lower;
  const auto s1 = p1.s();

  FrenetFramePoint p;
  p.set_s(s);
  p.set_l(common::math::lerp(p0.l(), s0, p1.l(), s1, s));
  p.set_dl(common::math::lerp(p0.dl(), s0, p1.dl(), s1, s));
  p.set_ddl(common::math::lerp(p0.ddl(), s0, p1.ddl(), s1, s));
  return p;
}

}  // namespace planning
}  // namespace jmc_auto
