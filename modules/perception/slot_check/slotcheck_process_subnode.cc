******************************************************************************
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

#include "modules/perception/obstacle/onboard/slotcheck_process_subnode.h"

#include <algorithm>
#include <string>
#include <unordered_map>
#include "Eigen/Core"
#include "eigen_conversions/eigen_msg.h"
#include "pcl_conversions/pcl_conversions.h"
#include "ros/include/ros/ros.h"

#include "modules/common/adapters/adapter_manager.h"
#include "modules/common/log.h"
#include "modules/common/time/time_util.h"
#include "modules/common/time/timer.h"
#include "modules/perception/common/perception_gflags.h"
#include "modules/perception/lib/config_manager/calibration_config_manager.h"
#include "modules/perception/obstacle/base/object.h"
#include "modules/perception/obstacle/radar/dummy/dummy_algorithms.h"
#include "modules/perception/onboard/subnode_helper.h"
#include "modules/perception/onboard/transform_input.h"


namespace jmc_auto {
namespace perception {

using jmc_auto::common::adapter::AdapterManager;
using Eigen::Affine3d;
using Eigen::Matrix4d;
using pcl_util::Point;
using pcl_util::PointD;
using std::string;
using std::unordered_map;



bool RadarProcessSubnode::InitInternal() {
if (inited_) {
return true;
}
hdmap_ = jmc_auto::hdmap::HDMapUtil::BaseMapPtr();
CHECK(hdmap_) << "Failed to load map file:" << jmc_auto::hdmap::BaseMapFile();
CHECK(AdapterManager::GetChassis()) << "chassis is not initialized.";
AdapterManager::AddChassisCallback(&RadarProcessSubnode::OnChassis, this);
CHECK(AdapterManager::GetLocalization()) << "Localiztion is not initialized.";
AdapterManager::AddLocalizationCallback(&RadarProcessSubnode::OnLocalization,
this);
inited_ = true;
return true;
}

void RadarProcessSubnode::OnChassis(const jmc_auto::canbus::Chassis &chassis)
{
double steerangle=chassis.sas_sensor_0x175_175().sas_steerwheelangle();

//RRS sensor detect object distance- M1
double RRS_distance=chassis.debug_apareardistanceinfo_457().aparrs_distance();

//USS Right Slot Debug Information - M2
double am2_x= chassis.debug_rightusslot_ptab_467().rightusslot_pta_x();
double am2_y= chassis.debug_rightusslot_ptab_467().rightusslot_pta_y();
double bm2_x= chassis.debug_rightusslot_ptab_467().rightusslot_ptb_x();
double bm2_y= chassis.debug_rightusslot_ptab_467().rightusslot_ptb_y();

//Fusion Right Slot Debug Information -M3 
double am3_x= chassis.debug_rightvplslot_ptab_463().rightvplslot_pta_x();
double am3_y= chassis.debug_rightvplslot_ptab_463().rightvplslot_pta_y();
double bm3_x= chassis.debug_rightvplslot_ptab_463().rightvplslot_ptb_x();
double bm3_y= chassis.debug_rightvplslot_ptab_463().rightvplslot_ptb_y();
double cm3_x= chassis.debug_rightvplslot_ptab_464().rightvplslot_ptc_x();
double cm3_y= chassis.debug_rightvplslot_ptab_464().rightvplslot_ptc_y();
double dm3_x= chassis.debug_rightvplslot_ptab_464().rightvplslot_ptd_x();
double dm3_y= chassis.debug_rightvplslot_ptab_464().rightvplslot_ptd_y();

//Main Logic function
GetSlot();
PublishValidSlot();
return;
}

void RadarProcessSubnode::OnLocalization(
const jmc_auto::localization::LocalizationEstimate &localization) 
{
double timestamp = localization.header().timestamp_sec();
ADEBUG << "localization timestamp:" << GLOG_TIMESTAMP(timestamp);
vehPose<<localization.pose().position().x(),localization.pose().position().y(),localization.pose().position().z();
quaternion=localization.pose().orientation();
}

bool RadarProcessSubnode::GetSlot() 
{
// Intialiaze the  
double steerangle=chassis.sas_sensor_0x175_175().sas_steerwheelangle();

//RRS sensor detect object distance- M1
double RRS_distance=chassis.debug_apareardistanceinfo_457().aparrs_distance();

//USS Right Slot Debug Information - M2
double am2_x= chassis.debug_rightusslot_ptab_467().rightusslot_pta_x();
double am2_y= chassis.debug_rightusslot_ptab_467().rightusslot_pta_y();
double bm2_x= chassis.debug_rightusslot_ptab_467().rightusslot_ptb_x();
double bm2_y= chassis.debug_rightusslot_ptab_467().rightusslot_ptb_y();

//Fusion Right Slot Debug Information -M3 
double am3_x= chassis.debug_rightvplslot_ptab_463().rightvplslot_pta_x();
double am3_y= chassis.debug_rightvplslot_ptab_463().rightvplslot_pta_y();
double bm3_x= chassis.debug_rightvplslot_ptab_463().rightvplslot_ptb_x();
double bm3_y= chassis.debug_rightvplslot_ptab_463().rightvplslot_ptb_y();
double cm3_x= chassis.debug_rightvplslot_ptab_464().rightvplslot_ptc_x();
double cm3_y= chassis.debug_rightvplslot_ptab_464().rightvplslot_ptc_y();
double dm3_x= chassis.debug_rightvplslot_ptab_464().rightvplslot_ptd_x();
double dm3_y= chassis.debug_rightvplslot_ptab_464().rightvplslot_ptd_y();


 //M1- only using RRS sensor as input, which no obstacle means parking space area. 
Eigen::Vector3d bm1(bm1_x,bm1_y,0);//TTE ABCD match with map slot 0123 points. A-3, B-0, C-1, D-2
Eigen::Vector3d M1_0;
  M1_0=VehCoInvGeoCo(VehCoInvGeoCo,bm1,vehpose);
Eigen::Vector3d cm1(cm1_x,bm1_y,0);
Eigen::Vector3d M1_1;
  M1_1=VehCoInvGeoCo(VehCoInvGeoCo,cm1,vehpose);

double am1_x=1.0;
double am_y=-0.5;
double dm_x=am1_x+5.5;
double dm_y=am1_y;
Eigen::Vector3d dm1(dm1_x,dm1_y,0);
Eigen::Vector3d M1_2;
  M1_2=VehCoInvGeoCo(VehCoInvGeoCo,dm1,vehpose);
Eigen::Vector3d am1(am1_x,am1_y,0);
Eigen::Vector3d M1_3;
  M1_3=VehCoInvGeoCo(VehCoInvGeoCo,am1,vehpose);

double AB_distance = sqrt((M1_1(1)-M1_3(1))*(M1_1(1)-M1_3(1))+(M1_1(2)-M1_3(2))*(M1_1(2)-M1_3(2));//Parking Space Area AB points distance

Eigen::Vector3d M1;// To create the center of AB  as nearby map slot sereach point.
double M1(1)= M1_0(1)+(M1_3(1)-M1_0(1))/2; 
double M1(2)= M1_0(2)+(M1_3(2)-M1_0(2))/2;
double M1(3)=0;


while (RRS_distance!=32.7670 || abs(steerangle)>20 || AB_distance>10) // Three conditons --> abondon the parking space area counting. 
  {
   int a=q1.size();
   double point().x=M1(1);
   double point().y=M1(2);
   double point().z=M1(3);
   int l=5;
   if (hdmap_->GetParkingSpaces(point,l,parking_spaces) == 0) 
    {
     ADEBUG << "getnearestlane error.";
     AERROR << "Failed to find nearest lane from map at position: "
     << point.DebugString();
     for (auto parking:parking_spaces)
      {
        double x0=parking.parking_space().polygon().point(0).x(); //Extract the 0&3 point from nearby map slot.
        double y0=parking.parking_space().polygon().point(0).y();
        double x1=parking.parking_space().polygon().point(1).x();
        double y1=parking.parking_space().polygon().point(1).y();
        double x2=parking.parking_space().polygon().point(2).x();
        double y2=parking.parking_space().polygon().point(2).y();
        double x3=parking.parking_space().polygon().point(3).x();
        double y3=parking.parking_space().polygon().point(3).y();

        float k0_0, k0_1, k0_2, k0_3;
        k0_0=(y0-M1_3(2))*(M1_0(1)-M3_3(1))-(x0-M1_3(1))*(M1_0(2)-M1_3(2));//K0>0 means the point is in ab left side, otherwise right side. Point 0
        k0_1=(y0-M1_0(2))*(M1_1(1)-M1_0(1))-(x0-M1_0(1))*(M1_1(2)-M1_0(2));
        k0_2=(y0-M1_1(2))*(M1_2(1)-M1_1(1))-(x0-M1_1(1))*(M1_2(2)-M1_1(2));
        k0_3=(y0-M1_2(2))*(M1_3(1)-M1_2(1))-(x0-M1_2(1))*(M1_3(2)-M1_2(2)); //K0~K3 only all value are more than 0, it is inside abcd parking space
         
        float k3_0, k3_1, k3_2, k3_3;
        k3_0=(y3-M1_3(2))*(M1_0(1)-M3_3(1))-(x3-M1_3(1))*(M1_0(2)-M1_3(2));//K3>0 means the point is in ab left side, otherwise right side. Point 0
        k3_1=(y3-M1_0(2))*(M1_1(1)-M1_0(1))-(x3-M1_0(1))*(M1_1(2)-M1_0(2));
        k3_2=(y3-M1_1(2))*(M1_2(1)-M1_1(1))-(x3-M1_1(1))*(M1_2(2)-M1_1(2));
        k3_3=(y3-M1_2(2))*(M1_3(1)-M1_2(1))-(x3-M1_2(1))*(M1_3(2)-M1_2(2));
        
        if (AB_distance>2.6 && k0_0>0 && k0_1>0 && k0_2>0 && k0_3 && k3_0>0 && k3_1>0 && k3_2>0 && k3_3)// Means the map slot 0&3 point inside parking space ABCD.
         {
          jmc_auto::perception::ValidMapSlt slot;
          slot.set_id_v(parking_space.->id().id());//Extract valid map slot ID into slot check SW module. 
          auto *point=slot.polygon().add_point();
          point->set_x(x0);
          point->set_y(y0);
          auto *point=slot.polygon().add_point();
          point->set_x(x1);
          point->set_y(y1);
          auto *point=slot.polygon().add_point();
          point->set_x(x2);
          point->set_y(y2);
          auto *point=slot.polygon().add_point();
          point->set_x(x3);
          point->set_y(y3);
          slot.set_slottype(1);// the type of Map slots is the vertical slot type. 0- invalid map slot; 1-vertical slot; 2-horizontal slot;3-oblique slot; 4- Other type(Parking space).
          
            //Loop Counting 
         for (size_t i = 0; i < q1.size(); i++)
         {
           if (q1(i).id_v().id()==parking_space.->id().id())
           {
             break;
           }
           else if (i==q1.size())
           {
             q1.push(slot);
            if(q1.size()>10)
              {q1.pop();}
          }
           }
           
           
         }
         

          else if (AB_distance>2.6)//No valid map lot has been found, only valid parking space area available.
          {
           jmc_auto::perception::ValidMapSlt slot;
           slot.set_id_v(parking_space.->id().id());//Extract valid map slot ID into slot check SW module. 
           auto *point=slot.polygon().add_point();
           point->set_x(M1_0(1));
           point->set_y(M1_0(2));
           auto *point=slot.polygon().add_point();
           point->set_x(M1_1(1));
           point->set_y(M1_1(2));
           auto *point=slot.polygon().add_point();
           point->set_x(M1_2(1));
           point->set_y(M1_2(2));
           auto *point=slot.polygon().add_point();
           point->set_x(M1_3(1));
           point->set_y(M1_3(2));
           slot.set_slottype(1);// the type of Map slots is the vertical slot type. 0- invalid map slot; 1-vertical slot; 2-horizontal slot;3-oblique slot; 4- Other type(Parking space).
           q1.push(slot);
           if(q1.size()>10)
             {q1.pop();}
          }
        } 
      }
     parking_spaces->parking_space()
    }

   


  }



 

if (hdmap_->GetParkingSpaces(point,l,parking_spaces) == 0) 
  {
   ADEBUG << "getnearestlane error.";
   AERROR << "Failed to find nearest lane from map at position: "
   << point.DebugString();
   for (auto parking:parking_spaces)
      {
        //loop
       parking.parking_space().polygon().point(0).x();
      }
parking_spaces->parking_space()
   }

void RadarProcessSubnode::PublishValidSlot() {
// set shared data
AdapterManager::FillValidSlotHeader("ValidSlot", &mulvalidslot);
AdapterManager::PublishValidSlot(mulvalidslot);

}

} // namespace perception
} // namespace jmc_auto

//*All setting SW strategies are based on the TTE release V5 SW(210513)*//
//*This file is using for slot check which map with map slot and avaliable parking zone*//

#include <slot_check.h>

void OnChassis(const std::shared_ptr<Chassis> &chassis) {
ADEBUG << "Received chassis data: run chassis callback.";
std::lock_guard<std::mutex> lock(mutex_);
latest_chassis_.CopyFrom(*chassis);
}

void OnLocalization(
const std::shared_ptr<LocalizationEstimate> &localization) {
ADEBUG << "Received control data: run localization message callback.";
std::lock_guard<std::mutex> lock(mutex_);
latest_localization_.CopyFrom(*localization);
}

//S1 - start slot check function.
if (slotstart_Flag=0) /*TTE output function failure - First Check OK*/
{
slot_output_final A[20];/*Struct for Planning module using */
} 
else 
{int i=0;
slot_output_final A[i];

//M1- Only use the USS obstacle to establish parking space abcd points coordinate.
double bm1_X; /*initialize parking space with vehicle cordinate-unit m*/
double bm1_Y;
double cm1_X; 
double cm1_Y;
double am1_X; 
double am1_Y;
double dm1_X; 
double dm1_Y; 
am1_X=bm1_X=1.0; /*Initialize abcd points*/
am1_Y=bm1_Y=-0.2; /*set offset of vehice rear axle center and RRS sensor.*/
dm1_X=cm1_X=6.5; /*RRS detect distance 5.5m + 1m half width of vehicle*/
dm1_Y=cm1_Y=-0.2;
Eigen::Vector3d am1(am1_X,am1_Y,0);
Eigen::Vector3d AM1;
AM1=VehCoInvGeoCo(VehCoInvGeoCo,am1,pose);

//abcd vehicle coordinate transfer to the geodetic cordinate

double ab_distance =sqrt((bm1_x-am1_x)*(bm1_x-am1_x)+(bm1_y-am1_y)*(bm1_y-am1_y)); //ab distance more easy for neary map slot match

//nearby_mapslot (j)=
// { ID; 1(x,y);2(x,y);3(x,y),4(x,y)} // vehicle nearby map slot - Radius 12m mapping with 10m abdistance

if (RRS_distance = 32.6770 && vehheading <10 && ab_distance < 10m) //no obsracle and driving straight - update ad points geodetic coordinate
{
am1_x=vehloc_x+1*offset; //offset - vehicle coordinate transfer to the geodetic cordinate 
am1_y=vehloc_y+offset; 
dm1_x=vehloc_x+6.5*offset; 
am1_y=vehloc_y+offset; //update ad point coordinate. 
}
else 
{ for (i;ab_distance>2.6;i++) /*valid slot condition-ab_distance >2.6m*/
{ x1=mapslotj_1_x;/*match with map slot- by using a b nearby map slot id with vehicle right rear area map slot*/
y1=mapslotj_1_y; 
x4=mapslotj_4_x;
y4=mapslotj_4_y;

float k1_0, k1_1, k1_2, k1_3;
k1_0=(y1-a_y)*(b_x-a_x)-(x1-a_x)*(b_y-a_y);//K0>0 means the point is in ab left side, otherwise right side. 1point judgement
k1_1=(y1-b_y)*(c_x-c_x)-(x1-b_x)*(c_y-b_y);
k1_2=(y1-c_y)*(d_x-c_x)-(x1-c_x)*(d_y-c_y);
k1_3=(y1-d_y)*(a_x-d_x)-(x1-d_x)*(a_y-d_y); //K0~K3 only all is more than 0, it is inside abcd parking space

k4_0=(y4-a_y)*(b_x-a_x)-(x4-a_x)*(b_y-a_y);//map slot 4 point inside judgement
k4_1=(y4-b_y)*(c_x-c_x)-(x4-b_x)*(c_y-b_y);
k4_2=(y4-c_y)*(d_x-c_x)-(x4-c_x)*(d_y-c_y);
k4_3=(y4-d_y)*(a_x-d_x)-(x4-d_x)*(a_y-d_y); 

if (k1_0>0 && k1_1>0 && k1_2>0 && k1_3>0 && k4_0>0 && k4_1>0 && k4_2>0 && k4_3>0)// 1&4 are inside abcd range, count as valid mapslot 
{slot_output_final A[i]=
1;
j;
mapslotj_1_x;
mapslotj_1_y;
mapslotj_2_x;
mapslotj_2_y;
mapslotj_3_x;
mapslotj_3_y;
mapslotj_4_x;
mapslotj_4_y;
}
else 
{slot_output_final A[i+1]=
4;
0;
am1_x;
am1_y;
bm1_x;
bm1_y;
cm1_x;
cm1_y;
dm1_x;
dm1_y;
} // Send out parking space area. 

}

}

//M2 - valid right USS slot. Disactive this algorithm due to M1 cover this. 
double am2_x=vehloc_x+RightUSSlot_PtA_X*offset; //offset - vehicle coordinate transfer to the geodetic cordinate 
double am2_y=vehloc_y+RightUSSlot_PtA_Y*offset;
double bm2_x=vehloc_x+RightUSSlot_PtB_X*offset;
double bm2_y=vehloc_x+RightUSSlot_PtB_Y*offset;

if (RightUSSlot_PtA_X+RightUSSlot_PtA_Y+RightUSSlot_PtB_X+RightUSSlot_PtB_Y !== 0.00 && ) // valid right USS slot 
{ 
RightUSSlot_C_X=5.5; //simplify the C and D points
RightUSSlot_C_Y=RightUSSlot_PtB_Y;
RightUSSlot_D_X=5.5;
RightUSSlot_D_Y=RightUSSlot_PtA_Y;
cm2_x=vehloc_x+RightUSSlot_C_X*offset;
cm2_y=vehloc_y+RightUSSlot_C_y*offset;
dm2_x=vehloc_x+RightUSSlot_D_X*offset;
dm2_y=vehloc_y+RightUSSlot_D_y*offset;

x1=mapslotj_1_x;/*match with invalid M1 map slot- by using a b nearby map slot id with vehicle right rear area map slot*/
y1=mapslotj_1_y; 
x4=mapslotj_1_x;
y4=mapslotj_1_y;

float k1_0, k1_1, k1_2, k1_3;
k1_0=(y1-am2_y)*(bm2_x-am2_x)-(x1-am2_x)*(bm2_y-am2_y);//K0>0 means the point is in ab left side, otherwise right side. 1point judgement
k1_1=(y1-bm2_y)*(cm2_x-cm2_x)-(x1-bm2_x)*(cm2_y-bm2_y);
k1_2=(y1-cm2_y)*(d_x-c_x)-(x1-c_x)*(d_y-c_y);
k1_3=(y1-d_y)*(a_x-d_x)-(x1-d_x)*(a_y-d_y); //K0~K3 only all is more than 0, it is inside abcd parking space

k4_0=(y4-a_y)*(b_x-a_x)-(x4-a_x)*(b_y-a_y);//map slot 4 point inside judgement
k4_1=(y4-b_y)*(c_x-c_x)-(x4-b_x)*(c_y-b_y);
k4_2=(y4-c_y)*(d_x-c_x)-(x4-c_x)*(d_y-c_y);
k4_3=(y4-d_y)*(a_x-d_x)-(x4-d_x)*(a_y-d_y); 

if (k1_0>0 && k1_1>0 && k1_2>0 && k1_3>0 && k4_0>0 && k4_1>0 && k4_2>0 && k4_3>0 && TBD )// 1&4 are inside abcd range, count as valid mapslot. am2 two frame less than 1m
{slot_output_final A[i+1]=
1;
j;
mapslotj_1_x;
mapslotj_1_y;
mapslotj_2_x;
mapslotj_2_y;
mapslotj_3_x;
mapslotj_3_y;
mapslotj_4_x;
mapslotj_4_y;
}
else 
{
slot_output_final A[i];
}
}
else 
{slot_output_final A[i];}

//M3 - valid right VPL slot. Deactive this algorithm due to M1 cover this. 
double am3_x=vehloc_x+RightVPLSlot_PtA_X*offset; //offset - vehicle coordinate transfer to the geodetic cordinate 
double am3_y=vehloc_y+RightVPLSlot_PtA_Y*offset;
double bm3_x=vehloc_x+RightVPLSlot_PtB_X*offset;
double bm3_y=vehloc_x+RightVPLSlot_PtB_Y*offset;
double cm3_x=vehloc_x+RightVPLSlot_PtC_X*offset; 
double cm3_y=vehloc_y+RightVPLSlot_PtC_Y*offset;
double dm3_x=vehloc_x+RightVPLSlot_PtD_X*offset;
double dm3_y=vehloc_x+RightVPLSlot_PtD_Y*offset;

if (RightVPLSlot_PtA_X+RightVPLSlot_PtA_Y+RightVPLSlot_PtB_X+RightVPLSlot_PtB_Y !== 0.00 && ) // valid right USS slot 
{ x1=mapslotj_1_x;/*match with invalid M1/M2 map slot- by using a b nearby map slot id with vehicle right rear area map slot*/
y1=mapslotj_1_y; 
x4=mapslotj_1_x;
y4=mapslotj_1_y;

float k1_0, k1_1, k1_2, k1_3;
k1_0=(y1-am3_y)*(bm3_x-am3_x)-(x1-am3_x)*(bm3_y-am3_y);//K0>0 means the point is in ab left side, otherwise right side. 1point judgement
k1_1=(y1-bm3_y)*(cm3_x-bm3_x)-(x1-bm3_x)*(cm3_y-bm3_y);
k1_2=(y1-cm3_y)*(dm3_x-cm3_x)-(x1-cm3_x)*(dm3_y-cm3_y);
k1_3=(y1-d_y)*(a_x-d_x)-(x1-d_x)*(a_y-d_y); //K0~K3 only all is more than 0, it is inside abcd parking space

k4_0=(y4-a_y)*(b_x-a_x)-(x4-a_x)*(b_y-a_y);//map slot 4 point inside judgement
k4_1=(y4-b_y)*(c_x-c_x)-(x4-b_x)*(c_y-b_y);
k4_2=(y4-c_y)*(d_x-c_x)-(x4-c_x)*(d_y-c_y);
k4_3=(y4-d_y)*(a_x-d_x)-(x4-d_x)*(a_y-d_y); 

if (k1_0>0 && k1_1>0 && k1_2>0 && k1_3>0 && k4_0>0 && k4_1>0 && k4_2>0 && k4_3>0 && TBD )// 1&4 are inside abcd range, count as valid mapslot. am2 two frame less than 1m
{slot_output_final A[i+1]=
1;
j;
mapslotj_1_x;
mapslotj_1_y;
mapslotj_2_x;
mapslotj_2_y;
mapslotj_3_x;
mapslotj_3_y;
mapslotj_4_x;
mapslotj_4_y;
}
else 
{
slot_output_final A[i];
}
}
else 
{slot_output_final A[i];}

q1.push(A);
if(q1.size()>20)
q1.pop();

