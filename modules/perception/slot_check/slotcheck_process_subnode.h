/******************************************************************************
* Copyright 2017 The JmcAuto Authors. All Rights Reserved.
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

#ifndef MODULES_PERCEPTION_SLOT_CHECK_SLOTCHECK_PROCESS_SUBNODE_H_
#define MODULES_PERCEPTION_SLOT_CHECK_SLOTCHECK_PROCESS_SUBNODE_H_
#include <boost/circular_buffer.hpp>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include <queue> 

#include "Eigen/Core"
#include "Eigen/Geometry"

#include "modules/common/adapters/adapter_manager.h"
#include "modules/localization/proto/localization.pb.h"
#include "modules/perception/proto/slotcheck_Info.pb.h"
#include "modules/canbus/proto/chassis.pb.h"
#include "modules/map/hdmap/hdmap_util.h"
#include "modules/drivers/proto/tte_conti_radar.pb.h"
#include "modules/perception/onboard/subnode.h"
#include "modules/map/hdmap/hdmap_common.h"
#include "modules/perception/proto/slotcheck_Info.pb.h"
// #include "modules/common/math/quaternion.h"


namespace jmc_auto {
namespace perception {
class SlotCheckProcessSubnode : public Subnode 
{
 public:
 SlotCheckProcessSubnode() = default;
 ~SlotCheckProcessSubnode() = default;

 jmc_auto::common::Status ProcEvents() override 
  {return jmc_auto::common::Status::OK();}

 private:
 typedef std::pair<double, jmc_auto::localization::LocalizationEstimate>LocalizationPair;
 bool InitInternal() override;
 //void OnChassis(const jmc_auto::canbus::Chassis &chassis);
 jmc_auto::canbus::Chassis chassis_; //New variable for get lastest chassis steering angle value. 

 void OnTteContiRadar(const jmc_auto::drivers::TteContiRadar &tte);
 void OnLocalization(const jmc_auto::localization::LocalizationEstimate &localization);

 bool B=true; // Reset B and C while it is the initial time and update conditons fulfilled. 
 bool GetSlot(double steerangle,const jmc_auto::drivers::TteContiRadar &tte);//加入tte内debug信息说明, 
 void PublishValidSlot();

 jmc_auto::perception::ValidMapSlot slot;//在package jmc_auto::perception目录下，自动在proto内搜寻匹配的message名字
 MulvalidSlot mulvalidslot;
 std::queue<jmc_auto::perception::ValidMapSlot> q1;

 std::vector<std::string> s1;
 bool IsContainId(std::vector<std::string> &s1, std::string Id)
 {
     for (size_t i = 0; i < s1.size(); i++)
     {
         if (s1[i]==Id)
         {
           return true;
         }
     } 
     s1.push_back(Id);
     return false;
 }//用于判断之前队列内是否存在相同地图车位ID

 bool inited_ = false;
 common::ErrorCode error_code_ = common::OK;
 
 Eigen::Vector3d vehpose;
 jmc_auto::common::Quaternion quaternion;
 Eigen::Vector3d VehCoInvGeoCo(const jmc_auto::common::Quaternion &Quaternion, const Eigen::Vector3d &p, const Eigen::Vector3d &vehpose) 
  {
     Eigen::Quaternion<double> quaternion(Quaternion.qw(),Quaternion.qx(), Quaternion.qy(), Quaternion.qz());
     return quaternion.toRotationMatrix().inverse() * p + vehpose;
  } //车辆坐标系点直接转换成大地坐标系的坐标

//  const jmc_auto::hdmap::HDMap *hdmap_ = jmc_auto::hdmap::HDMapUtil::BaseMapPtr();
 const jmc_auto::hdmap::HDMap *hdmap_ = nullptr; 

 jmc_auto::hdmap::ParkingSpaceInfoConstPtr parking_spaces;

 int vpa_cout=0;//非地图车位的客泊车区域ID代号
 
 double bm1_x=1.0; //RRS sensor location set as the initial B point. 
 double bm1_y=-0.5; 
 double cm1_x=6.5;
 double cm1_y=-0.5;
 Eigen::Vector3d M1_0;
 Eigen::Vector3d M1_1;
};

REGISTER_SUBNODE(SlotCheckProcessSubnode);

} // namespace perception
} // namespace jmc_auto

#endif // MODULES_PERCEPTION_SLOT_CHECK_SLOTCHECK_PROCESS_SUBNODE_H_