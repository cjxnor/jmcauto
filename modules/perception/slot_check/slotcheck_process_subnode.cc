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
//0915-变更点1: 修改原来VPA内四个角点坐标跳变, 先固化出上一帧的大地坐标系，就不会产生变化。
//0915-变更点2: 滑窗距离设置缩短至4m, 保证M1车位及时输出。 
//0915-变更点3: 去掉M1车位检索的转角要求, 已匹配入弯车位的识别。

#include "modules/perception/slot_check/slotcheck_process_subnode.h"

#include <math.h>
#include <algorithm>
#include <string>
#include <unordered_map>
#include "Eigen/Core"
#include "ros/include/ros/ros.h"
#include "modules/common/log.h"
#include "modules/common/time/time_util.h"
#include "modules/common/time/timer.h"
#include "modules/perception/onboard/subnode_helper.h"

namespace jmc_auto
{
  namespace perception
  {
    using jmc_auto::common::adapter::AdapterManager;
    using std::string;
    using std::unordered_map;

    bool SlotCheckProcessSubnode::InitInternal()
    {
      // std::cout.setf(ios::fixed,ios::floatfield);
      ADEBUG << "slot_check_init";
      if (inited_)
      {
        return true;
      }
      ADEBUG << " Get hdmap";
      hdmap_ = jmc_auto::hdmap::HDMapUtil::BaseMapPtr();
      CHECK(hdmap_) << "Failed to load map file:" << jmc_auto::hdmap::BaseMapFile();

      ADEBUG << " GetTteContiRadar";
      CHECK(AdapterManager::GetTteContiRadar()) << "TTE Debug Information is not initialized.";
      AdapterManager::AddTteContiRadarCallback(&SlotCheckProcessSubnode::OnTteContiRadar, this);

      ADEBUG << " GetLocalization";
      CHECK(AdapterManager::GetLocalization()) << "Localiztion is not initialized.";
      AdapterManager::AddLocalizationCallback(&SlotCheckProcessSubnode::OnLocalization, this);

      ADEBUG << " GetChassis";
      CHECK(AdapterManager::GetChassis()) << "chassis is not initialized.";
      AdapterManager::AddChassisCallback(&SlotCheckProcessSubnode::OnChassis, this);

      ADEBUG << " GetPad";
      CHECK(AdapterManager::GetPad()) << "padmsg is not initialized.";
      AdapterManager::AddPadCallback(&SlotCheckProcessSubnode::OnPad, this);
      inited_ = true;

      return true;
      ADEBUG << "slot_check_init ok";
    }

    void SlotCheckProcessSubnode::OnChassis(const jmc_auto::canbus::Chassis &chassis)
    {
      chassis_ = chassis;
      ADEBUG << "start  chassis";
    }

    void SlotCheckProcessSubnode::OnLocalization(const jmc_auto::localization::LocalizationEstimate &localization)
    {
      double timestamp = localization.header().timestamp_sec();
      ADEBUG << "localization timestamp:" << GLOG_TIMESTAMP(timestamp);
      ADEBUG << "localization message" << localization.ShortDebugString();
      vehpose << (double)localization.pose().position().x(), (double)localization.pose().position().y(), (double)localization.pose().position().z();
      quaternion = localization.pose().orientation();
      ADEBUG << "start  Localization";
    }

  void SlotCheckProcessSubnode::OnPad(const jmc_auto::control::PadMessage &pad_msg){
    if(pad_msg.appmode() == jmc_auto::control::PARKING || pad_msg.appmode() == jmc_auto::control::PARKING_NOID){
     q1.clear();
     ADEBUG << "slots  is clear";
    }
    ADEBUG << "PAD START";
// local_view_.pad_msg_ = std::make_shared<control::PadMessage>(pad_msg);
  }

    void SlotCheckProcessSubnode::OnTteContiRadar(const jmc_auto::drivers::TteContiRadar &tte)
    {
      //RRS sensor detect object distance- M1
      tte.debug_apareardistanceinfo_457().aparrs_distance();

      //USS Right Slot Debug Information - M2
      tte.debug_rightusslot_ptab_467().rightusslot_pta_x();
      tte.debug_rightusslot_ptab_467().rightusslot_pta_y();
      tte.debug_rightusslot_ptab_467().rightusslot_ptb_x();
      tte.debug_rightusslot_ptab_467().rightusslot_ptb_y();

      //(VPL)Fusion Right Slot Debug Information -M3
      tte.debug_rightvplslot_ptab_463().rightvplslot_pta_x();
      tte.debug_rightvplslot_ptab_463().rightvplslot_pta_y();
      tte.debug_rightvplslot_ptab_463().rightvplslot_ptb_x();
      tte.debug_rightvplslot_ptab_463().rightvplslot_ptb_y();
      tte.debug_rightvplslot_ptcd_464().rightvplslot_ptc_x();
      tte.debug_rightvplslot_ptcd_464().rightvplslot_ptc_y();
      tte.debug_rightvplslot_ptcd_464().rightvplslot_ptd_x();
      tte.debug_rightvplslot_ptcd_464().rightvplslot_ptd_y();

      ADEBUG << "tte message" << tte.ShortDebugString();
      GetSlot(chassis_.steering_percentage(), tte); //主功能函数内加入chassis转角、tte debug信息变量。
      AINFO << "publish_tte_jhh steering_percentage" << chassis_.steering_percentage();
      PublishValidSlot();
      ADEBUG << "start  TteContiRadar and publish topic";
      return;
    }

    bool SlotCheckProcessSubnode::GetSlot(double steerangle, const jmc_auto::drivers::TteContiRadar &tte)
    {
      //RRS sensor detect object distance- M1
      double RRS_distance = tte.debug_apareardistanceinfo_457().aparrs_distance();
      double FRS_distance = tte.debug_apafrontdistanceinfo_458().apafrs_distance();

      //USS Right Slot Debug Information - M2
      double am2_x = tte.debug_rightusslot_ptab_467().rightusslot_pta_x();
      double am2_y = tte.debug_rightusslot_ptab_467().rightusslot_pta_y();
      double bm2_x = tte.debug_rightusslot_ptab_467().rightusslot_ptb_x();
      double bm2_y = tte.debug_rightusslot_ptab_467().rightusslot_ptb_y();

      //(VPL)Fusion Right Slot Debug Information -M3
      double am3_x = tte.debug_rightvplslot_ptab_463().rightvplslot_pta_x();
      double am3_y = tte.debug_rightvplslot_ptab_463().rightvplslot_pta_y();
      double bm3_x = tte.debug_rightvplslot_ptab_463().rightvplslot_ptb_x();
      double bm3_y = tte.debug_rightvplslot_ptab_463().rightvplslot_ptb_y();
      double cm3_x = tte.debug_rightvplslot_ptcd_464().rightvplslot_ptc_x();
      double cm3_y = tte.debug_rightvplslot_ptcd_464().rightvplslot_ptc_y();
      double dm3_x = tte.debug_rightvplslot_ptcd_464().rightvplslot_ptd_x();
      double dm3_y = tte.debug_rightvplslot_ptcd_464().rightvplslot_ptd_y();

      //M1- only using RRS sensor as input, which no obstacle means a valid parking space area.
      if (B) //初始化M1内B点和C点大地坐标
      {
        Eigen::Vector3d bm1(bm1_x, bm1_y, 0);
        M1_0 = VehCoInvGeoCo(quaternion, bm1, vehpose);
        Eigen::Vector3d cm1(cm1_x, cm1_y, 0);
        M1_1 = VehCoInvGeoCo(quaternion, cm1, vehpose);
        B = false;
      }

      double am1_x = 1.0;
      double am1_y = -0.5;
      double dm1_x = am1_x + 5.5;
      double dm1_y = am1_y;

      Eigen::Vector3d dm1(dm1_x, dm1_y, 0);
      Eigen::Vector3d M1_2;
      M1_2 = VehCoInvGeoCo(quaternion, dm1, vehpose);

      Eigen::Vector3d am1(am1_x, am1_y, 0);
      Eigen::Vector3d M1_3;
      M1_3 = VehCoInvGeoCo(quaternion, am1, vehpose);

      double AB_distance = sqrt((M1_0[0] - M1_3[0]) * (M1_0[0] - M1_3[0]) + (M1_0[1] - M1_3[1]) * (M1_0[1] - M1_3[1])); //Parking Space Area AB points distance
      ADEBUG << "AB_distance " << AB_distance;

      if (RRS_distance < 32)//变更点3-去掉转角限制
      {
        B = true; //重新计算B点和C点的大地坐标点
        ADEBUG << "M1-Ostable detected or no straight driving";
        if ((AB_distance > 3) && (AB_distance <= 5)) //无障碍物区域AB距离较小时,不采用滑窗机制来匹配地图车位。
        {
          ADEBUG << "M1-small trigger";
          Eigen::Vector3d M1; //创建AB中间直线点作为地图车位搜寻点。
          M1[0] = M1_0[0] + (M1_3[0] - M1_0[0]) / 2;
          M1[1] = M1_0[1] + (M1_3[1] - M1_0[1]) / 2;
          M1[2] = 0;

          jmc_auto::common::PointENU mpoint;
          mpoint.set_x(M1[0]);
          mpoint.set_y(M1[1]);
          mpoint.set_z(M1[2]);
          int l = 5; //地图搜寻半径为5m

          std::vector<jmc_auto::hdmap::ParkingSpaceInfoConstPtr> temp_parking_spaces;
          if (hdmap_->GetParkingSpaces(mpoint, l, &temp_parking_spaces) == 0)
          {
            ADEBUG << "M1-small Get ParkingSpaces ok";
            for (auto parking : temp_parking_spaces)
            {
              double x0 = parking->polygon().points()[0].x(); //提取地图车位0&3角点坐标
              double y0 = parking->polygon().points()[0].y();
              double x1 = parking->polygon().points()[1].x();
              double y1 = parking->polygon().points()[1].y();
              double x2 = parking->polygon().points()[2].x();
              double y2 = parking->polygon().points()[2].y();
              double x3 = parking->polygon().points()[3].x();
              double y3 = parking->polygon().points()[3].y();

              float k0_0, k0_1, k0_2, k0_3;
              k0_0 = (y0 - M1_3[1]) * (M1_0[0] - M1_3[0]) - (x0 - M1_3[0]) * (M1_0[1] - M1_3[1]); //K0>0 means the point is in ab left side, otherwise right side. Point 0
              k0_1 = (y0 - M1_0[1]) * (M1_1[0] - M1_0[0]) - (x0 - M1_0[0]) * (M1_1[1] - M1_0[1]);
              k0_2 = (y0 - M1_1[1]) * (M1_2[0] - M1_1[0]) - (x0 - M1_1[0]) * (M1_2[1] - M1_1[1]);
              k0_3 = (y0 - M1_2[1]) * (M1_3[0] - M1_2[0]) - (x0 - M1_2[0]) * (M1_3[1] - M1_2[1]); //K0~K3 only all value are more than 0, it is inside abcd parking space

              float k3_0, k3_1, k3_2, k3_3;
              k3_0 = (y3 - M1_3[1]) * (M1_0[0] - M1_3[0]) - (x3 - M1_3[0]) * (M1_0[1] - M1_3[1]); //K3>0 means the point is in ab left side, otherwise right side. Point 0
              k3_1 = (y3 - M1_0[1]) * (M1_1[0] - M1_0[0]) - (x3 - M1_0[0]) * (M1_1[1] - M1_0[1]);
              k3_2 = (y3 - M1_1[1]) * (M1_2[0] - M1_1[0]) - (x3 - M1_1[0]) * (M1_2[1] - M1_1[1]);
              k3_3 = (y3 - M1_2[1]) * (M1_3[0] - M1_2[0]) - (x3 - M1_2[0]) * (M1_3[1] - M1_2[1]);

              if (k0_0 >= 0 && k0_1 >= 0 && k0_2 >= 0 && k0_3 >= 0 && k3_0 >= 0 && k3_1 >= 0 && k3_2 >= 0 && k3_3 >= 0) // Means the map slot 0&3 point are inside parking space ABCD.
              {
                ADEBUG << "M1-small Point Inside Check OK";
                slot.clear_polygon_v(); //清除slot内polygon添加元素值, 以便新的数值添加

                slot.mutable_id_v()->set_id(parking->id().id());       //提取匹配地图车位到slot内
                auto *point10 = slot.mutable_polygon_v()->add_point(); //将地图车位角点坐标重新压入到slot polygon内
                point10->set_x(x0);
                point10->set_y(y0);
                auto *point11 = slot.mutable_polygon_v()->add_point();
                point11->set_x(x1);
                point11->set_y(y1);
                auto *point12 = slot.mutable_polygon_v()->add_point();
                point12->set_x(x2);
                point12->set_y(y2);
                auto *point13 = slot.mutable_polygon_v()->add_point();
                point13->set_x(x3);
                point13->set_y(y3);
                slot.set_slottype(ValidMapSlot::VSLOT); //车位类型 0-vertical slot; 1-horizontal slot;2-oblique slot; 3- Valid Parking Area.

                if (q1.size() == 0) //vector数组为0 需要size前面程序就进行压入设置
                {
                  q1.push_back(slot);
                  ADEBUG << "M1-small Intilize push Ok";
                  continue;
                }

                for (size_t i = 0; i < q1.size(); i++) //为防止存在检测出地图ID和原有q1内ID存在重复, 进行对比查看。
                {
                  if (q1[i].id_v().id() == parking->id().id())
                  {
                    break;
                  }
                  else if (i == q1.size() - 1)
                  {
                    ADEBUG << "M1-small push Ok";
                    q1.push_back(slot);
                    M = true; //true 说明存在有效地图车位压入vector数组内, 无需进行VPA存储。
                    if (q1.size() > 10)
                    {
                      q1.erase(q1.begin());
                    }
                  }
                }
              }
            }
          }
        }
      }
      else if (RRS_distance > 32 && AB_distance > 3) //变更点3-去掉转角限制
      {
        ADEBUG << "M1-Big Sliding Window trigger";
        if (AB_distance > 4) //变更点2- 缩短滑窗的距离判断,提升地图车位发出效率
        {
          double bm11_x = am1_x; //设置距离实时更新的AD的B1、C1点车辆坐标
          double bm11_y = am1_y - 5;
          double cm11_x = dm1_x;
          double cm11_y = dm1_y - 5;

          Eigen::Vector3d M11_0;
          Eigen::Vector3d M11_1;
          Eigen::Vector3d bm11(bm11_x, bm11_y, 0); //创建B1、C1点大地坐标系至M11备注
          M11_0 = VehCoInvGeoCo(quaternion, bm11, vehpose);

          Eigen::Vector3d cm11(cm11_x, cm11_y, 0);
          M11_1 = VehCoInvGeoCo(quaternion, cm11, vehpose);

          Eigen::Vector3d M11; //创建A、B1中间直线点作为地图车位搜寻点
          M11[0] = M11_0[0] + (M1_3[0] - M11_0[0]) / 2;
          M11[1] = M11_0[1] + (M1_3[1] - M11_0[1]) / 2;
          M11[2] = 0;

          jmc_auto::common::PointENU mpoint;
          mpoint.set_x(M11[0]);
          mpoint.set_y(M11[1]);
          mpoint.set_z(M11[2]);
          int l = 5;

          ADEBUG << "M1-sliding window mpoint X " << M11[0] << "M1-sliding window Y" << M11[1];

          std::vector<jmc_auto::hdmap::ParkingSpaceInfoConstPtr> temp_parking_spaces;
          //ADEBUG << "M1  GetParkingSpaces"<<hdmap_->GetParkingSpaces(mpoint, l, &temp_parking_spaces);
          ADEBUG << "M1-sliding window  Get ParkingSpaces";
          if (hdmap_->GetParkingSpaces(mpoint, l, &temp_parking_spaces) == 0)
          {
            ADEBUG << "M1-sliding window  Get ParkingSpaces ok";
            for (auto parking : temp_parking_spaces)
            {
              double x0 = parking->polygon().points()[0].x();
              double y0 = parking->polygon().points()[0].y();
              double x1 = parking->polygon().points()[1].x();
              double y1 = parking->polygon().points()[1].y();
              double x2 = parking->polygon().points()[2].x();
              double y2 = parking->polygon().points()[2].y();
              double x3 = parking->polygon().points()[3].x();
              double y3 = parking->polygon().points()[3].y();

              float k0_0, k0_1, k0_2, k0_3;
              k0_0 = (y0 - M1_3[1]) * (M11_0[0] - M1_3[0]) - (x0 - M1_3[0]) * (M11_0[1] - M1_3[1]); //K0>0 means the point is in ab left side, otherwise right side. Point 0
              k0_1 = (y0 - M11_0[1]) * (M11_1[0] - M11_0[0]) - (x0 - M11_0[0]) * (M11_1[1] - M11_0[1]);
              k0_2 = (y0 - M11_1[1]) * (M1_2[0] - M11_1[0]) - (x0 - M11_1[0]) * (M1_2[1] - M11_1[1]);
              k0_3 = (y0 - M1_2[1]) * (M1_3[0] - M1_2[0]) - (x0 - M1_2[0]) * (M1_3[1] - M1_2[1]); //K0~K3 only all value are more than 0, it is inside abcd parking space

              float k3_0, k3_1, k3_2, k3_3;
              k3_0 = (y3 - M1_3[1]) * (M11_0[0] - M1_3[0]) - (x3 - M1_3[0]) * (M11_0[1] - M1_3[1]); //K3>0 means the point is in ab left side, otherwise right side. Point 0
              k3_1 = (y3 - M11_0[1]) * (M11_1[0] - M11_0[0]) - (x3 - M11_0[0]) * (M11_1[1] - M11_0[1]);
              k3_2 = (y3 - M11_1[1]) * (M1_2[0] - M11_1[0]) - (x3 - M11_1[0]) * (M1_2[1] - M11_1[1]);
              k3_3 = (y3 - M1_2[1]) * (M1_3[0] - M1_2[0]) - (x3 - M1_2[0]) * (M1_3[1] - M1_2[1]);

              ADEBUG << "Get M1-sliding window Nearby Map Slot ID" << parking->id().id();
              ADEBUG << "M1-sliding window k0_0 " << k0_0;
              if (k0_0 >= 0 && k0_1 >= 0 && k0_2 >= 0 && k0_3 >= 0 && k3_0 >= 0 && k3_1 >= 0 && k3_2 >= 0 && k3_3 >= 0) // Means the map slot 0&3 point are inside parking space ABCD.
              {
                ADEBUG << "M1-sliding window Point Inside Check OK";
                slot.clear_polygon_v();

                slot.mutable_id_v()->set_id(parking->id().id());
                auto *point10 = slot.mutable_polygon_v()->add_point();
                point10->set_x(x0);
                point10->set_y(y0);
                auto *point11 = slot.mutable_polygon_v()->add_point();
                point11->set_x(x1);
                point11->set_y(y1);
                auto *point12 = slot.mutable_polygon_v()->add_point();
                point12->set_x(x2);
                point12->set_y(y2);
                auto *point13 = slot.mutable_polygon_v()->add_point();
                point13->set_x(x3);
                point13->set_y(y3);
                slot.set_slottype(ValidMapSlot::VSLOT); // the type of Map slots is the vertical slot type. 0-vertical slot; 1-horizontal slot;2-oblique slot; 3- Valid Parking Area.

                ADEBUG << "Get M1-sliding window  Valid Map Slot ID" << parking->id().id();
                ADEBUG << "q1.size " << q1.size();

                if (q1.size() == 0)
                {
                  q1.push_back(slot);
                  ADEBUG << "M1-sliding window Intilize push Ok";
                  continue;
                }

                for (size_t i = 0; i < q1.size(); i++)
                {
                  if (q1[i].id_v().id() == parking->id().id())
                  {
                    ADEBUG << "M1-sliding window  Repeat ID";
                    break;
                  }
                  else if (i == q1.size() - 1)
                  {
                    ADEBUG << "M1-sliding window  Push Map ID OK";
                    q1.push_back(slot);
                    M = true; //true 说明存在有效地图车位压入vector数组内, 无需进行VPA存储。
                    if (q1.size() > 10)
                    {
                      q1.erase(q1.begin());
                      ADEBUG << "M1-sliding window Larger than 10";
                    }
                  }
                }
              }
            }
          }
        }
      }

      //M2-使用TTE输出超声波内车位信息来进行地图车位匹配 & 非地图车位-在障碍物的隔壁存在可泊车车位(解决地图车位和真实车位匹配误差问题)

      double bm2_x0 = bm2_x - 1;             //缩短AB点靠近车身的距离, 提高地图匹配的鲁棒性
      Eigen::Vector3d bm2(bm2_x0, bm2_y, 0); //TTE ABCD match with map slot 0123 points. A-3, B-0, C-1, D-2
      Eigen::Vector3d M2_0;
      M2_0 = VehCoInvGeoCo(quaternion, bm2, vehpose);

      double am2_x0 = am2_x - 1;
      Eigen::Vector3d am2(am2_x0, am2_y, 0);
      Eigen::Vector3d M2_3;
      M2_3 = VehCoInvGeoCo(quaternion, am2, vehpose);

      double cm2_x = bm2_x + 5.5; //根据TTE给出AB点坐标点, 衍生换算CD坐标点.非地图车位也复用该CD点坐标点
      double cm2_y = bm2_y;
      double dm2_x = am2_x + 5.5;
      double dm2_y = am2_y;

      Eigen::Vector3d cm2(cm2_x, cm2_y, 0);
      Eigen::Vector3d M2_1;
      M2_1 = VehCoInvGeoCo(quaternion, cm2, vehpose);

      Eigen::Vector3d dm2(dm2_x, dm2_y, 0);
      Eigen::Vector3d M2_2;
      M2_2 = VehCoInvGeoCo(quaternion, dm2, vehpose);

      double AB_Distance = sqrt((M2_0[0] - M2_3[0]) * (M2_0[0] - M2_3[0]) + (M2_0[1] - M2_3[1]) * (M2_0[1] - M2_3[1]));

      Eigen::Vector3d M2;
      M2[0] = M2_0[0] + (M2_3[0] - M2_0[0]) / 2;
      M2[1] = M2_0[1] + (M2_3[1] - M2_0[1]) / 2;
      M2[2] = 0;

      if (am2_x + am2_y + bm2_x + bm2_y != 0) //当车位坐标点AB非0,意味着存在右侧超声波车位输出
      {
        ADEBUG << "M2 trigger Sucessfully";
        jmc_auto::common::PointENU mpoint;
        mpoint.set_x(M2[0]);
        mpoint.set_y(M2[1]);
        mpoint.set_z(M2[2]);
        int l = 5;
        std::vector<jmc_auto::hdmap::ParkingSpaceInfoConstPtr> temp_parking_spaces;
        if (hdmap_->GetParkingSpaces(mpoint, l, &temp_parking_spaces) == 0) //搜寻到附近地图车位
        {
          for (auto parking : temp_parking_spaces)
          {
            double x0 = parking->polygon().points()[0].x();
            double y0 = parking->polygon().points()[0].y();
            double x1 = parking->polygon().points()[1].x();
            double y1 = parking->polygon().points()[1].y();
            double x2 = parking->polygon().points()[2].x();
            double y2 = parking->polygon().points()[2].y();
            double x3 = parking->polygon().points()[3].x();
            double y3 = parking->polygon().points()[3].y();

            ADEBUG << "Get M2 Nearby Map Slot ID" << parking->id().id();

            float k0_0, k0_1, k0_2, k0_3;
            k0_0 = (y0 - M2_3[1]) * (M2_0[0] - M2_3[0]) - (x0 - M2_3[0]) * (M2_0[1] - M2_3[1]);
            k0_1 = (y0 - M2_0[1]) * (M2_1[0] - M2_0[0]) - (x0 - M2_0[0]) * (M2_1[1] - M2_0[1]);
            k0_2 = (y0 - M2_1[1]) * (M2_2[0] - M2_1[0]) - (x0 - M2_1[0]) * (M2_2[1] - M2_1[1]);
            k0_3 = (y0 - M2_2[1]) * (M2_3[0] - M2_2[0]) - (x0 - M2_2[0]) * (M2_3[1] - M2_2[1]);

            float k3_0, k3_1, k3_2, k3_3;
            k3_0 = (y3 - M2_3[1]) * (M2_0[0] - M2_3[0]) - (x3 - M2_3[0]) * (M2_0[1] - M2_3[1]);
            k3_1 = (y3 - M2_0[1]) * (M2_1[0] - M2_0[0]) - (x3 - M2_0[0]) * (M2_1[1] - M2_0[1]);
            k3_2 = (y3 - M2_1[1]) * (M2_2[0] - M2_1[0]) - (x3 - M2_1[0]) * (M2_2[1] - M2_1[1]);
            k3_3 = (y3 - M2_2[1]) * (M2_3[0] - M2_2[0]) - (x3 - M2_2[0]) * (M2_3[1] - M2_2[1]);

            if (k0_0 >= 0 && k0_1 >= 0 && k0_2 >= 0 && k0_3 >= 0 && k3_0 >= 0 && k3_1 >= 0 && k3_2 >= 0 && k3_3 >= 0)
            {
              ADEBUG << "M2 Point Inside Check OK";
              M = true; //说明M2匹配成功了地图车位
              slot.clear_polygon_v();
              slot.mutable_id_v()->set_id(parking->id().id());
              auto *point20 = slot.mutable_polygon_v()->add_point();
              point20->set_x(x0);
              point20->set_y(y0);
              auto *point21 = slot.mutable_polygon_v()->add_point();
              point21->set_x(x1);
              point21->set_y(y1);
              auto *point22 = slot.mutable_polygon_v()->add_point();
              point22->set_x(x2);
              point22->set_y(y2);
              auto *point23 = slot.mutable_polygon_v()->add_point();
              point23->set_x(x3);
              point23->set_y(y3);
              slot.set_slottype(ValidMapSlot::VSLOT);

              ADEBUG << "Get M2 Valid Map Slot ID" << parking->id().id();

              if (q1.size() == 0)
              {
                q1.push_back(slot);
                continue;
              }
              for (size_t i = 0; i < q1.size(); i++)
              {
                if (q1[i].id_v().id() == parking->id().id())
                {
                  ADEBUG << "M2- Repeat ID";
                  break;
                }
                else if (i == q1.size() - 1)
                {
                  q1.push_back(slot);
                  M = true;
                  ADEBUG << "M2- Push Map ID OK";
                  if (q1.size() > 10)
                  {
                    q1.erase(q1.begin());
                    ADEBUG << "M2-Map-Larger than 10";
                  }
                }
              }
            }
          }
        }
        /*Eigen::Vector3d bm22(bm2_x, bm2_y, 0); //计算非地图车位的坐标点, 以TTE原始输出AB点作为车位点,
        Eigen::Vector3d M22_0;
        M22_0 = VehCoInvGeoCo(quaternion, bm22, vehpose);

        double D1 = abs(M22_0[0] - BM22_0[0]); //用于判断B点是否移动变化, 得出是否为重复车位。

        Eigen::Vector3d am22(am2_x, am2_y, 0);
        Eigen::Vector3d M22_3;
        M22_3 = VehCoInvGeoCo(quaternion, am22, vehpose);

        double AB_Distance_1 = sqrt((M22_0[0] - M22_3[0]) * (M22_0[0] - M22_3[0]) + (M22_0[1] - M22_3[1]) * (M22_0[1] - M22_3[1]));

        if (M == false && D1 > 3 && AB_Distance_1 < 4.5) //M2超声波识别车位未能匹配地图车位,设置为VPA车位. 避免相同非地图车位重复输出。垂直车位
        {
          slot.clear_polygon_v();
          slot.mutable_id_v()->set_id("USS Slot"); //非地图车位ID编号USS Slot
          //vpa_cout++;
          auto *point20 = slot.mutable_polygon_v()->add_point(); //将超声波识别ABCD点世界坐标放入到输出车位中
          point20->set_x(M22_0[0]);
          point20->set_y(M22_0[1]);
          auto *point21 = slot.mutable_polygon_v()->add_point();
          point21->set_x(M2_1[0]);
          point21->set_y(M2_1[1]);
          auto *point22 = slot.mutable_polygon_v()->add_point();
          point22->set_x(M2_2[0]);
          point22->set_y(M2_2[1]);
          auto *point23 = slot.mutable_polygon_v()->add_point();
          point23->set_x(M22_3[0]);
          point23->set_y(M22_3[1]);
          slot.set_slottype(ValidMapSlot::VPA);
          q1.push_back(slot);
          ADEBUG << "M2 VPA OK";
          if (q1.size() > 10)
          {
            q1.erase(q1.begin());
            ADEBUG << "M2-VPA-Larger than 10";
          }
        }*/
      }
      /*Pre_bm2_x = bm2_x; //存储上一帧B点的USS车身坐标的
      Pre_bm2_y = bm2_y;
      Eigen::Vector3d BM22(Pre_bm2_x, Pre_bm2_y, 0); //变更点1: 计算出上一帧的B点世界坐标点
      Eigen::Vector3d BM22_0;
      BM22_0 = VehCoInvGeoCo(quaternion, BM22, vehpose);*/

      //M3-采用TTE输出TTE融合车位信息来进行地图车位匹配

      double bm3_x0 = bm3_x - 1; //同M2类似思考
      Eigen::Vector3d bm3(bm3_x0, bm3_y, 0);
      Eigen::Vector3d M3_0;
      M3_0 = VehCoInvGeoCo(quaternion, bm3, vehpose);

      double am3_x0 = am3_x - 1;
      Eigen::Vector3d am3(am3_x0, am3_y, 0);
      Eigen::Vector3d M3_3;
      M3_3 = VehCoInvGeoCo(quaternion, am3, vehpose);

      Eigen::Vector3d cm3(cm3_x, cm3_y, 0);
      Eigen::Vector3d M3_1;
      M3_1 = VehCoInvGeoCo(quaternion, cm3, vehpose);

      Eigen::Vector3d dm3(dm3_x, dm3_y, 0);
      Eigen::Vector3d M3_2;
      M3_2 = VehCoInvGeoCo(quaternion, dm3, vehpose);

      double AB_DIstance = sqrt((M3_0[0] - M3_3[0]) * (M3_0[0] - M3_3[0]) + (M3_0[1] - M3_3[1]) * (M3_0[1] - M3_3[1])); //Parking Space Area AB points distance

      Eigen::Vector3d M3;
      M3[0] = M3_0[0] + (M3_3[0] - M3_0[0]) / 2;
      M3[1] = M3_0(2) + (M3_3[1] - M3_0[1]) / 2;
      M3[2] = 0;

      if (am3_x + am3_y + bm3_x + bm3_y + cm3_x + cm3_y + dm3_x + dm3_y != 0) // It means USS right slot detected by ultrasonic sensor.
      {
        ADEBUG << "M3 trigger Sucessfully";
        jmc_auto::common::PointENU mpoint;
        mpoint.set_x(M3[0]);
        mpoint.set_y(M3[1]);
        mpoint.set_z(M3[2]);
        std::vector<jmc_auto::hdmap::ParkingSpaceInfoConstPtr> temp_parking_spaces;
        int l = 5;
        if (hdmap_->GetParkingSpaces(mpoint, l, &temp_parking_spaces) == 0)
        {
          for (auto parking : temp_parking_spaces)
          {
            double x0 = parking->polygon().points()[0].x(); //Extract the 0&3 point from the nearby map slot.
            double y0 = parking->polygon().points()[0].y();
            double x1 = parking->polygon().points()[1].x();
            double y1 = parking->polygon().points()[1].y();
            double x2 = parking->polygon().points()[2].x();
            double y2 = parking->polygon().points()[2].y();
            double x3 = parking->polygon().points()[3].x();
            double y3 = parking->polygon().points()[3].y();

            ADEBUG << "Get M3 Nearby Map Slot ID" << parking->id().id();

            float k0_0, k0_1, k0_2, k0_3;
            k0_0 = (y0 - M3_3[1]) * (M3_0[0] - M3_3[0]) - (x0 - M3_3[0]) * (M3_0[1] - M3_3[1]); //K0>0 means the point is in ab left side, otherwise right side. Point 0
            k0_1 = (y0 - M3_0[1]) * (M3_1[0] - M3_0[0]) - (x0 - M3_0[0]) * (M3_1[1] - M3_0[1]);
            k0_2 = (y0 - M3_1[1]) * (M3_2[0] - M3_1[0]) - (x0 - M3_1[0]) * (M3_2[1] - M3_1[1]);
            k0_3 = (y0 - M3_2[1]) * (M3_3[0] - M3_2[0]) - (x0 - M3_2[0]) * (M3_3[1] - M3_2[1]); //K0~K3 only all value are more than 0, it is inside abcd parking space

            float k3_0, k3_1, k3_2, k3_3;
            k3_0 = (y3 - M3_3[1]) * (M3_0[0] - M3_3[0]) - (x3 - M3_3[0]) * (M3_0[1] - M3_3[1]);
            k3_1 = (y3 - M3_0[1]) * (M3_1[0] - M3_0[0]) - (x3 - M3_0[0]) * (M3_1[1] - M3_0[1]);
            k3_2 = (y3 - M3_1[1]) * (M3_2[0] - M3_1[0]) - (x3 - M3_1[0]) * (M3_2[1] - M3_1[1]);
            k3_3 = (y3 - M3_2[1]) * (M3_3[0] - M3_2[0]) - (x3 - M3_2[0]) * (M3_3[1] - M3_2[1]);

            if (k0_0 >= 0 && k0_1 >= 0 && k0_2 >= 0 && k0_3 && k3_0 >= 0 && k3_1 >= 0 && k3_2 >= 0 && k3_3 >= 0) // Means the map slot 0&3 point inside parking space ABCD.
            {
              ADEBUG << "M3 Point Inside Check OK";
              slot.clear_polygon_v();

              slot.mutable_id_v()->set_id(parking->id().id()); //Extract valid map slot ID into slot check SW module.
              auto *point30 = slot.mutable_polygon_v()->add_point();
              point30->set_x(x0);
              point30->set_y(y0);
              auto *point31 = slot.mutable_polygon_v()->add_point();
              point31->set_x(x1);
              point31->set_y(y1);
              auto *point32 = slot.mutable_polygon_v()->add_point();
              point32->set_x(x2);
              point32->set_y(y2);
              auto *point33 = slot.mutable_polygon_v()->add_point();
              point33->set_x(x3);
              point33->set_y(y3);
              slot.set_slottype(ValidMapSlot::VSLOT);
              ADEBUG << "Get M3 Valid Map Slot ID" << parking->id().id();

              if (q1.size() == 0)
              {
                q1.push_back(slot);
                continue;
              }
              for (size_t i = 0; i < q1.size(); i++)
              {
                if (q1[i].id_v().id() == parking->id().id())
                {
                  break;
                }
                else if (i == q1.size() - 1)
                {
                  q1.push_back(slot);
                  M = true;
                  ADEBUG << "M3- Push Map ID OK";
                  if (q1.size() > 10)
                  {
                    q1.erase(q1.begin());
                    ADEBUG << "M3-Map-Larger than 10";
                  }
                }
              }
            }
          }
        }
      }

      //F1-车位有效性过滤算法- 加入FRS来剔除RRS未检测到障碍物的车位
      if (FRS_distance < 32 && abs(steerangle) < 90) //FRS探测到障碍物
      {
        double frs_y = 3.26; //设置FRS在车身位置作为障碍物车身坐标参考
        double frs_x = 1.0;
        double ob_x = frs_x + FRS_distance; //设置障碍物的车身坐标, 考虑到TTE信息迟滞和计算耗时等, 以水平来得出障碍物坐标
        double ob_y = frs_y;

        Eigen::Vector3d ob(ob_x, ob_y, 0);
        Eigen::Vector3d OB;
        OB = VehCoInvGeoCo(quaternion, ob, vehpose); //将障碍物简化为一个点

        jmc_auto::common::PointENU mpoint;
        mpoint.set_x(frs_x);
        mpoint.set_y(frs_y);
        mpoint.set_z(0);
        std::vector<jmc_auto::hdmap::ParkingSpaceInfoConstPtr> temp_parking_spaces;
        int l = 3; //以FRS作为车位搜寻点, 考虑FRS先探测到车位内障碍物, 可适当缩减搜寻半径
        if (hdmap_->GetParkingSpaces(mpoint, l, &temp_parking_spaces) == 0)
        {
          for (auto parking : temp_parking_spaces)
          {
            double x0 = parking->polygon().points()[0].x(); //提取附近地图车位四个角点坐标
            double y0 = parking->polygon().points()[0].y();
            double x1 = parking->polygon().points()[1].x();
            double y1 = parking->polygon().points()[1].y();
            double x2 = parking->polygon().points()[2].x();
            double y2 = parking->polygon().points()[2].y();
            double x3 = parking->polygon().points()[3].x();
            double y3 = parking->polygon().points()[3].y();

            float k0_0, k0_1, k0_2, k0_3;
            k0_0 = (ob_y - y3) * (x0 - x3) - (ob_x - x3) * (y0 - y3); //判断障碍物点是否有在地图车位内
            k0_1 = (ob_y - y0) * (x1 - x0) - (ob_x - x0) * (y1 - y0);
            k0_2 = (ob_y - y1) * (x2 - x1) - (ob_x - x1) * (y2 - y1);
            k0_3 = (ob_y - y2) * (x3 - x2) - (ob_x - x2) * (y3 - y2);

            if (k0_0 > 0 && k0_1 > 0 && k0_2 > 0 && k0_3 > 0) //障碍物点落在该地图车位内
            {
              ADEBUG << "F1- obstacle inside map slot";
              OB_ID.push_back(parking->id().id()); //单独存储FRS识别存在障碍物的地图车位
              if (OB_ID.size() > 10)
              {
                OB_ID.erase(OB_ID.begin());
                ADEBUG << "F1-Map-Larger than 10";
              }
            }
          }
        }
        for (size_t i = 0; i < q1.size(); i++) //存储RRS有效车位和存储FRS的障碍物车位进行ID比对
        {
          for (size_t j = 0; j < OB_ID.size(); j++)
          {
            if (q1[i].id_v().id() == OB_ID[j])
            {
              q1.erase(q1.begin() + i); //如存在相同的ID, 则删除该RRS有效车位ID
              break;
            }
          }
        }
      }
    }

    void SlotCheckProcessSubnode::PublishValidSlot()
    {
      MulvalidSlot mulvalidslot;
      ADEBUG << "public q1.size  " << q1.size();

      for (size_t i = 0; i < q1.size(); i++)
      {
        auto *a = mulvalidslot.add_slotsum();
        a->CopyFrom(q1[i]);
      }

      ADEBUG << "q1>0";

      ADEBUG << "PublishValidSlot";
      AdapterManager::FillValidSlotHeader("ValidSlot", &mulvalidslot);
      AdapterManager::PublishValidSlot(mulvalidslot);
    }

  } // namespace perception
} // namespace jmc_auto
