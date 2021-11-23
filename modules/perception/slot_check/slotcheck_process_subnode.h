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
//210702-根据测试情况,将队列q1设置为Vector来进行编译说明。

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
#include "modules/control/proto/pad_msg.pb.h"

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
 void OnChassis(const jmc_auto::canbus::Chassis &chassis);
 jmc_auto::canbus::Chassis chassis_; 

 void OnTteContiRadar(const jmc_auto::drivers::TteContiRadar &tte);
 void OnLocalization(const jmc_auto::localization::LocalizationEstimate &localization);
 void OnPad(const jmc_auto::control::PadMessage &pad_msg);


 bool B=true; // Reset B and C while it is the initial time and update conditions are fulfilled. 
 bool GetSlot(double steerangle,const jmc_auto::drivers::TteContiRadar &tte);//加入tte内debug信息说明, 
 void PublishValidSlot();

//  MulvalidSlot mulvalidslot;
 jmc_auto::perception::ValidMapSlot slot;//在package jmc_auto::perception目录下，自动在proto内搜寻匹配的message名字
 std::vector<jmc_auto::perception::ValidMapSlot> q1;//将q1设置为Vector类型，而不是队列形式。


 bool inited_ = false;
 common::ErrorCode error_code_ = common::OK;
 
 Eigen::Vector3d vehpose;
 jmc_auto::common::Quaternion quaternion;
 Eigen::Vector3d VehCoInvGeoCo(const jmc_auto::common::Quaternion &Quaternion, const Eigen::Vector3d &p, const Eigen::Vector3d &vehpose) 
  {
     Eigen::Quaternion<double> quaternion(Quaternion.qw(),Quaternion.qx(), Quaternion.qy(), Quaternion.qz());
   //return quaternion.toRotationMatrix().inverse() * p + vehpose;
     return quaternion.toRotationMatrix() * p + vehpose;
  } //车辆坐标系点直接转换成大地坐标系的坐标

 const jmc_auto::hdmap::HDMap *hdmap_ = nullptr; 
 jmc_auto::hdmap::ParkingSpaceInfoConstPtr parking_spaces;

 int vpa_cout=0;//非地图车位的可泊车区域ID代号形式0_xx.
 double bm1_x=1.0; //以RRS传感器在车辆坐标系点作为初始可泊车区域的范围B点和C点起点。参考涉及RRS探测距离为5.5m。
 double bm1_y=-0.5; 
 double cm1_x=6.5;
 double cm1_y=-0.5;
 Eigen::Vector3d M1_0;
 Eigen::Vector3d M1_1;
 bool M = false; //true 说明存在M2有效地图车位压入vector数组内, 无需进行VPA存储。
 std::vector<std::string> OB_ID; //FRS检测障碍物落入地图车位ID合集
 double Pre_bm2_x=0;//记录前一帧右侧USS车位的B点车身坐标
 double Pre_bm2_y=0;
 Eigen::Vector3d BM22_0;//初始化B点大地坐标系
};

REGISTER_SUBNODE(SlotCheckProcessSubnode);

} // namespace perception
} // namespace jmc_auto

#endif // MODULES_PERCEPTION_SLOT_CHECK_SLOTCHECK_PROCESS_SUBNODE_H_
