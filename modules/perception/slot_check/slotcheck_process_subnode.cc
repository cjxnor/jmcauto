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
      if (B)
      {
        //初始化M1内B点和C点大地坐标
        Eigen::Vector3d bm1(bm1_x, bm1_y, 0);
        M1_0 = VehCoInvGeoCo(quaternion, bm1, vehpose);
        Eigen::Vector3d cm1(cm1_x, cm1_y, 0);
        M1_1 = VehCoInvGeoCo(quaternion, cm1, vehpose);
        ADEBUG << "bm1_x "<<bm1_x<<" bm1_y"<<bm1_y;
        ADEBUG << "M1_0 0 "<<M1_0[0]<<" M1_0 1 "<<M1_0[1];
        ADEBUG << "cm1_x "<<cm1_x<<" cm1_y"<<cm1_y;
        ADEBUG << "M1_1 0 "<<M1_1[0]<<" M1_1 1 "<<M1_1[1];
        ADEBUG << "Initialize  B and C";

        B = false;
      }

      double am1_x = 1.0;
      double am1_y = -0.5;
      double dm1_x = am1_x + 5.5;
      double dm1_y = am1_y;

      Eigen::Vector3d dm1(dm1_x, dm1_y, 0);
      Eigen::Vector3d M1_2;
      M1_2 = VehCoInvGeoCo(quaternion, dm1, vehpose);

      Eigen::Vector3d am1(am1_x , am1_y, 0);
      Eigen::Vector3d M1_3;
      M1_3 = VehCoInvGeoCo(quaternion, am1, vehpose);
      ADEBUG << "M1  dm1 X"<<dm1_x<<"dm1 Y "<<dm1_y;
      ADEBUG << "M1  M1_2 X"<<M1_2[0]<<" Y "<<M1_2[1];


      double AB_distance = sqrt((M1_0[0] - M1_3[0]) * (M1_0[0] - M1_3[0]) + (M1_0[1] - M1_3[1]) * (M1_0[1] - M1_3[1])); //Parking Space Area AB points distance
      ADEBUG << "AB_distance "<<AB_distance;
      Eigen::Vector3d M1; // To create the center of AB  as nearby map slot sereach point.
      M1[0] = M1_0[0] + (M1_3[0]- M1_0[0])/2;
      M1[1] = M1_0[1] + (M1_3[1]- M1_0[1])/2;
      M1[2] = 0;

      if (RRS_distance <32 || abs(steerangle) > 180 || AB_distance > 10) // Three conditions --> abondon the parking space area counting.
      {
        B = true; //B&C update conditions are OK
        ADEBUG << "M1 trigger Sucessfully";

        jmc_auto::common::PointENU mpoint;
        mpoint.set_x(M1[0]);
        mpoint.set_y(M1[1]);
        mpoint.set_z(M1[2]);
        int l = 5; //Search radius 5m.

        ADEBUG << "M1 mpoint X "<<M1[0]<<" Y"<<M1[1];

        std::vector<jmc_auto::hdmap::ParkingSpaceInfoConstPtr> temp_parking_spaces;
        //ADEBUG << "M1  GetParkingSpaces"<<hdmap_->GetParkingSpaces(mpoint, l, &temp_parking_spaces);
        ADEBUG << "M1  Get ParkingSpaces";
        if (hdmap_->GetParkingSpaces(mpoint, l, &temp_parking_spaces) == 0)
        {
          ADEBUG << "M1  Get ParkingSpaces ok";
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
            ADEBUG << "x0 " << x0;
            ADEBUG << "y0 " << y0;
            ADEBUG << "y1 " << y1;
            ADEBUG << "y2 " << y2;
            ADEBUG << "y3 " << y3;
            ADEBUG << "M1_3 1" << M1_3[1];
            ADEBUG << "M1_0 1" << M1_0[1];
            ADEBUG << "M1_3 0" << M1_3[0];
            ADEBUG << "M1_0 0" << M1_0[0];

            float k0_0, k0_1, k0_2, k0_3;
            k0_0 = (y0 - M1_3[1]) * (M1_0[0]- M1_3[0]) - (x0 - M1_3[0]) * (M1_0[1] - M1_3[1]); //K0>0 means the point is in ab left side, otherwise right side. Point 0
            k0_1 = (y0 - M1_0[1]) * (M1_1[0]- M1_0[0]) - (x0 - M1_0[0]) * (M1_1[1] - M1_0[1]);
            k0_2 = (y0 - M1_1[1]) * (M1_2[0]- M1_1[0]) - (x0 - M1_1[0]) * (M1_2[1] - M1_1[1]);
            k0_3 = (y0 - M1_2[1]) * (M1_3[0]- M1_2[0]) - (x0 - M1_2[0]) * (M1_3[1] - M1_2[1]); //K0~K3 only all value are more than 0, it is inside abcd parking space

            float k3_0, k3_1, k3_2, k3_3;
            k3_0 = (y3 - M1_3[1]) * (M1_0[0] - M1_3[0]) - (x3 - M1_3[0]) * (M1_0[1] - M1_3[1]); //K3>0 means the point is in ab left side, otherwise right side. Point 0
            k3_1 = (y3 - M1_0[1]) * (M1_1[0] - M1_0[0]) - (x3 - M1_0[0]) * (M1_1[1] - M1_0[1]);
            k3_2 = (y3 - M1_1[1]) * (M1_2[0] - M1_1[0]) - (x3 - M1_1[0]) * (M1_2[1] - M1_1[1]);
            k3_3 = (y3 - M1_2[1]) * (M1_3[0] - M1_2[0]) - (x3 - M1_2[0]) * (M1_3[1] - M1_2[1]);

            ADEBUG << "Get M1 Nearby Map Slot ID" << parking->id().id();
            ADEBUG << "k0_0 " << k0_0;
            if (k0_0 >= 0 && k0_1 >= 0 && k0_2 >= 0 && k0_3>=0 && k3_0 >= 0 && k3_1 >= 0 && k3_2 >= 0 && k3_3 >= 0) // Means the map slot 0&3 point are inside parking space ABCD.
            {
              ADEBUG << "M1 Point Inside Check OK";
              slot.clear_polygon_v();

              slot.mutable_id_v()->set_id(parking->id().id());       //Extract valid map slot ID into slot check SW module.
              auto *point10 = slot.mutable_polygon_v()->add_point(); //参考之前更新代码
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

              ADEBUG << "Get M1 Valid Map Slot ID" << parking->id().id();

              ADEBUG << "q1.size " << q1.size();
              //为防止存在检测出地图ID和原有q1内ID存在重复, 进行对比查看。
              if (q1.size()==0)
              {
                q1.push_back(slot);
                continue;//vector数组为0 需要size前面就进行压入设置
              }
              for (size_t i = 0; i < q1.size(); i++)
              {
                if (q1[i].id_v().id() == parking->id().id())
                {
                  ADEBUG << "M1- Repeat ID";
                  break;
                }
                else if (i == q1.size()-1)
                {
                  ADEBUG << "M1- Push Map ID OK";
                  q1.push_back(slot);
                  M=true;//true 说明存在有效地图车位压入vector数组内, 无需进行VPA存储。
                  if (q1.size() > 10)
                  {
                    q1.erase(q1.begin());
                    ADEBUG << "M1- Larger than 10";
                  }
                }
              }
            }
          }
        }
        if ((AB_distance > 2.6) && (M = false)) //和附近搜寻车位比较后，无有效地图车位被发现后, 将可泊车区域纳入到VPA内。
        {
          slot.mutable_id_v()->set_id("0_" + vpa_cout); //Extract valid map slot ID into slot check SW module. 0-invalid map slot(->Parking area)
          vpa_cout++;
          slot.clear_polygon_v();

          auto *point10 = slot.mutable_polygon_v()->add_point();
          point10->set_x(M1_0[0]);
          point10->set_y(M1_0[1]);
          auto *point11 = slot.mutable_polygon_v()->add_point();
          point11->set_x(M1_1[0]);
          point11->set_y(M1_0[1]);
          auto *point12 = slot.mutable_polygon_v()->add_point();
          point12->set_x(M1_2[0]);
          point12->set_y(M1_2[1]);
          auto *point13 = slot.mutable_polygon_v()->add_point();
          point13->set_x(M1_3[0]);
          point13->set_y(M1_3[1]);
          slot.set_slottype(ValidMapSlot::VPA);
          q1.push_back(slot);

          ADEBUG << "M1- VPA OK";

          if (q1.size() > 10)
          {
            q1.erase(q1.begin());
          }
        }
        M=false; //还原M至false状态, 以便M2和M3内使用
      }

      //M2- only using Right USS Slot Debug information
      double bm2_x0=bm2_x-1;
      Eigen::Vector3d bm2(bm2_x0, bm2_y, 0); //TTE ABCD match with map slot 0123 points. A-3, B-0, C-1, D-2
      Eigen::Vector3d M2_0;
      M2_0 = VehCoInvGeoCo(quaternion, bm2, vehpose);
      ADEBUG << "vehpose "<<vehpose;
      ADEBUG << "quaternion "<<quaternion.DebugString();
      ADEBUG << "bm2_x0 "<<bm2_x0<<"bm2_y "<<bm2_y;
      

      double am2_x0=am2_x-1;
      Eigen::Vector3d am2(am2_x0, am2_y, 0);
      Eigen::Vector3d M2_3;
      M2_3 = VehCoInvGeoCo(quaternion, am2, vehpose);

      double cm2_x = bm2_x + 5.5; // Next Step: add the length and depth to creat C and D point.
      double cm2_y = bm2_y;
      double dm2_x = am2_x + 5.5;
      double dm2_y = am2_y;

      Eigen::Vector3d cm2(cm2_x, cm2_y, 0);
      Eigen::Vector3d M2_1;
      M2_1 = VehCoInvGeoCo(quaternion, cm2, vehpose);

      Eigen::Vector3d dm2(dm2_x, dm2_y, 0);
      Eigen::Vector3d M2_2;
      M2_2 = VehCoInvGeoCo(quaternion, dm2, vehpose);

      double AB_Distance = sqrt((M2_0[0] - M2_3[0]) * (M2_0[0] - M2_3[0]) + (M2_0[1] - M2_3[1]) * (M2_0[1] - M2_3[1])); //Parking Space Area AB points distance

      Eigen::Vector3d M2; // To create the center of AB  as the  nearby map slot sereach point.
      M2[0] = M2_0[0] + (M2_3[0] - M2_0[0])/2;
      M2[1] = M2_0[1] + (M2_3[1] - M2_0[1])/2;
      M2[2] = 0;
      ADEBUG << "M2 0 "<<M2[0]<<"M2 1"<<M2[1];
      ADEBUG << "M2_0[0] "<<M2_0[0]<<"M2_0[1]"<<M2_0[1];
      ADEBUG << "M2_0[0] "<<M2_0[0]<<"M2_0[1]"<<M2_0[1];
      ADEBUG << "dm2_x "<<dm2_x<<"dm2_y "<<dm2_y;

      if (am2_x + am2_y + bm2_x + bm2_y != 0) // It means USS right slot detected by ultrasonic sensor.
      {
        ADEBUG << "M2 trigger Sucessfully";
        jmc_auto::common::PointENU mpoint;
        mpoint.set_x(M2[0]);
        mpoint.set_y(M2[1]);
        mpoint.set_z(M2[2]);
        int l = 5;
        std::vector<jmc_auto::hdmap::ParkingSpaceInfoConstPtr> temp_parking_spaces;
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

            ADEBUG << "Get M2 Nearby Map Slot ID" << parking->id().id();

            float k0_0, k0_1, k0_2, k0_3;
            k0_0 = (y0 - M2_3[1]) * (M2_0[0]- M2_3[0]) - (x0 - M2_3[0]) * (M2_0[1] - M2_3[1]); //K0>0 means the point is in ab left side, otherwise right side. Point 0
            k0_1 = (y0 - M2_0[1]) * (M2_1[0]- M2_0[0]) - (x0 - M2_0[0]) * (M2_1[1] - M2_0[1]);
            k0_2 = (y0 - M2_1[1]) * (M2_2[0]- M2_1[0]) - (x0 - M2_1[0]) * (M2_2[1] - M2_1[1]);
            k0_3 = (y0 - M2_2[1]) * (M2_3[0]- M2_2[0]) - (x0 - M2_2[0]) * (M2_3[1] - M2_2[1]); //K0~K3 only all value are more than 0, it is inside abcd parking space

            float k3_0, k3_1, k3_2, k3_3;
            k3_0 = (y3 - M2_3[1]) * (M2_0[0] - M2_3[0]) - (x3 - M2_3[0]) * (M2_0[1] - M2_3[1]); 
            k3_1 = (y3 - M2_0[1]) * (M2_1[0] - M2_0[0]) - (x3 - M2_0[0]) * (M2_1[1] - M2_0[1]);
            k3_2 = (y3 - M2_1[1]) * (M2_2[0] - M2_1[0]) - (x3 - M2_1[0]) * (M2_2[1] - M2_1[1]);
            k3_3 = (y3 - M2_2[1]) * (M2_3[0] - M2_2[0]) - (x3 - M2_2[0]) * (M2_3[1] - M2_2[1]);

            if (k0_0 >= 0 && k0_1 >= 0 && k0_2 >= 0 && k0_3>=0 && k3_0 >= 0 && k3_1 >= 0 && k3_2 >= 0 && k3_3 >= 0) // Means the map slot 0&3 point inside parking space ABCD.
            {
              ADEBUG << "M2 Point Inside Check OK";
              slot.clear_polygon_v();
              slot.mutable_id_v()->set_id(parking->id().id()); //Extract valid map slot ID into slot check SW module.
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

              //为防止存在检测出地图ID和原有q1内ID存在重复, 进行对比查看。
               if (q1.size()==0)
              {
                q1.push_back(slot);
                continue;//vector数组为0 需要size前面就进行压入设置
              }
              for (size_t i = 0; i < q1.size(); i++)
              {
                if (q1[i].id_v().id() == parking->id().id())
                {
                  ADEBUG << "M2- Repeat ID";
                  break;
                }
                else if (i == q1.size()-1)
                {
                  q1.push_back(slot);
                  M=true; 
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
       /*if ((AB_Distance > 2.6) && (M == false)) //No valid map lot has been found, only valid parking space area available.
        {
          slot.mutable_id_v()->set_id("0_" + vpa_cout); //Extract valid map slot ID into slot check SW module. 0-invalid map slot(->Parking area)
          vpa_cout++;

          slot.clear_polygon_v();
          auto *point20 = slot.mutable_polygon_v()->add_point();
          point20->set_x(M2_0(1));
          point20->set_y(M2_0(2));
          auto *point21 = slot.mutable_polygon_v()->add_point();
          point21->set_x(M2_1(1));
          point21->set_y(M2_1(2));
          auto *point22 = slot.mutable_polygon_v()->add_point();
          point22->set_x(M2_2(1));
          point22->set_y(M2_2(2));
          auto *point23 = slot.mutable_polygon_v()->add_point();
          point23->set_x(M2_3(1));
          point23->set_y(M2_3(2));
          slot.set_slottype(ValidMapSlot::VPA);

          q1.push_back(slot);
          ADEBUG << "M2- Push VPA OK";

          if (q1.size() > 10)
          {
            q1.erase(q1.begin());
            ADEBUG << "M2- Larger than 10";
          }
        }
        M=false;*/
      }

      //M3- only using Right VPL Slot Debug information (VPL -> camera and USS fusion slot)
      Eigen::Vector3d bm3(bm3_x, bm3_y, 0); //TTE ABCD match with map slot 0123 points. A-3, B-0, C-1, D-2
      Eigen::Vector3d M3_0;
      M3_0 = VehCoInvGeoCo(quaternion, bm3, vehpose);

      Eigen::Vector3d am3(am3_x, am3_y, 0);
      Eigen::Vector3d M3_3;
      M3_3 = VehCoInvGeoCo(quaternion, am3, vehpose);

      Eigen::Vector3d cm3(cm3_x, cm3_y, 0);
      Eigen::Vector3d M3_1;
      M3_1 = VehCoInvGeoCo(quaternion, cm3, vehpose);

      Eigen::Vector3d dm3(dm3_x, dm3_y, 0);
      Eigen::Vector3d M3_2;
      M3_2 = VehCoInvGeoCo(quaternion, dm3, vehpose);

      double AB_DIstance = sqrt((M3_0[0] - M3_3[0])*(M3_0[0] - M3_3[0]) + (M3_0[1] - M3_3[1]) * (M3_0[1] - M3_3[1])); //Parking Space Area AB points distance

      Eigen::Vector3d M3; // To create the center of AB  as the  nearby map slot sereach point.
      M3[0] = M3_0[0] + (M3_3[0] - M3_0[0])/2;
      M3[1] = M3_0(2) + (M3_3[1] - M3_0[1])/2;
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
            k0_0 = (y0 - M3_3[1]) * (M3_0[0]- M3_3[0]) - (x0 - M3_3[0]) * (M3_0[1] - M3_3[1]); //K0>0 means the point is in ab left side, otherwise right side. Point 0
            k0_1 = (y0 - M3_0[1]) * (M3_1[0]- M3_0[0]) - (x0 - M3_0[0]) * (M3_1[1] - M3_0[1]);
            k0_2 = (y0 - M3_1[1]) * (M3_2[0]- M3_1[0]) - (x0 - M3_1[0]) * (M3_2[1] - M3_1[1]);
            k0_3 = (y0 - M3_2[1]) * (M3_3[0]- M3_2[0]) - (x0 - M3_2[0]) * (M3_3[1] - M3_2[1]); //K0~K3 only all value are more than 0, it is inside abcd parking space

            float k3_0, k3_1, k3_2, k3_3;
            k3_0 = (y3 - M3_3[1]) * (M3_0[0] - M3_3[0]) - (x3 - M3_3[0]) * (M3_0[1] - M3_3[1]); 
            k3_1 = (y3 - M3_0[1]) * (M3_1[0] - M3_0[0]) - (x3 - M3_0[0]) * (M3_1[1] - M3_0[1]);
            k3_2 = (y3 - M3_1[1]) * (M3_2[0] - M3_1[0]) - (x3 - M3_1[0]) * (M3_2[1] - M3_1[1]);
            k3_3 = (y3 - M3_2[1]) * (M3_3[0] - M3_2[0]) - (x3 - M3_2[0]) * (M3_3[1] - M3_2[1]);

            if (k0_0 > 0 && k0_1 > 0 && k0_2 > 0 && k0_3 && k3_0 > 0 && k3_1 > 0 && k3_2 > 0 && k3_3 > 0) // Means the map slot 0&3 point inside parking space ABCD.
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

                //为防止存在检测出地图ID和原有q1内ID存在重复, 进行对比查看。
                for (size_t i = 0; i < q1.size(); i++)
                {
                  if (q1[i].id_v().id() == parking->id().id())
                  {
                    break;
                  }
                  else if (i == q1.size()-1)
                  {
                    q1.push_back(slot);
                    M=true;
                    ADEBUG <<"M3- Push Map ID OK";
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
       /*if ((AB_DIstance > 2.6) && (M == false)) //No valid map lot has been found, only valid parking space area available.
        {
          slot.clear_polygon_v();

          slot.mutable_id_v()->set_id("0_" + vpa_cout); //Extract valid map slot ID into slot check SW module. 0-invalid map slot(->Parking area)
          vpa_cout++;

          auto *point30 = slot.mutable_polygon_v()->add_point();
          point30->set_x(M3_0(1));
          point30->set_y(M3_0(2));
          auto *point31 = slot.mutable_polygon_v()->add_point();
          point31->set_x(M3_1(1));
          point31->set_y(M3_1(2));
          auto *point32 = slot.mutable_polygon_v()->add_point();
          point32->set_x(M3_2(1));
          point32->set_y(M3_2(2));
          auto *point33 = slot.mutable_polygon_v()->add_point();
          point33->set_x(M3_3(1));
          point33->set_y(M3_3(2));
          slot.set_slottype(ValidMapSlot::VPA);
          ADEBUG << "M3- VPA OK";

          q1.push_back(slot);
          if (q1.size() > 10)
          {
            q1.erase(q1.begin());
            ADEBUG << "M3-VPA- Larger than 10";
          }
        }*/
      }
    }

   void SlotCheckProcessSubnode::PublishValidSlot()
    {
      MulvalidSlot mulvalidslot;
      ADEBUG << "public q1.size  "<<q1.size();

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
  }   // namespace jmc_auto
