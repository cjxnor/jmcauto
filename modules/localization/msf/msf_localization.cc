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

#include "modules/localization/msf/msf_localization.h"

#include <yaml-cpp/yaml.h>
#include <list>
#include <fstream>
#include <iomanip>

#include "modules/drivers/gnss/proto/config.pb.h"

#include "modules/common/adapters/adapter_manager.h"
#include "modules/common/math/euler_angles_zxy.h"
#include "modules/common/math/math_utils.h"
#include "modules/common/math/quaternion.h"
#include "modules/common/time/time.h"
#include "modules/common/util/file.h"
#include "modules/common/util/string_tokenizer.h"  //目地是用标记符分割字符串
#include "modules/localization/common/localization_gflags.h"

namespace jmc_auto {
namespace localization {

using jmc_auto::common::Status;
using jmc_auto::common::adapter::AdapterManager;
using jmc_auto::common::adapter::ImuAdapter;
using jmc_auto::common::monitor::MonitorMessageItem;
using jmc_auto::common::time::Clock;
using ::Eigen::Vector3d;

namespace {
  
  std::string GetLogFileName(const std::string& filename) {
  time_t raw_time;
  char name_buffer[80];
  std::time(&raw_time);
  std::string catalog="data/localization/";
  std::string Refilename=catalog;
  Refilename.append(filename.substr(18));
  strftime(name_buffer, 80, std::strcat((char*)Refilename.c_str(),"%F_%H%M%S.csv"),
           localtime(&raw_time));
  return std::string(name_buffer);
}

void WriteHeaders(std::ofstream &file_stream) {
  file_stream << "timestamp_sec,"
              << "x,"
              << "y,"
              << "z," 
              << "yaw" <<std::endl;

}
}

MSFLocalization::MSFLocalization()
    : monitor_logger_(MonitorMessageItem::LOCALIZATION),
      localization_state_(msf::LocalizationMeasureState::OK),
      pcd_msg_index_(-1),
      latest_lidar_localization_status_(MeasureState::NOT_VALID),
      latest_gnss_localization_status_(MeasureState::NOT_VALID),
      latest_heading_localization_status_(MeasureState::NOT_VALID)
      {
        if (FLAGS_enable_csv_log) {
       msf_gnss_log_file_.open(GetLogFileName(FLAGS_localization_msf_gnss_filename));
       msf_gnss_log_file_ << std::setprecision(12);
       WriteHeaders(msf_gnss_log_file_);
       msf_lidar_log_file_.open(GetLogFileName(FLAGS_localization_msf_lidar_filename));
       msf_lidar_log_file_ << std::setprecision(12);
       WriteHeaders(msf_lidar_log_file_);
       pose_log_file_.open(GetLogFileName(FLAGS_localization_pose_filename));
       pose_log_file_ << std::setprecision(12);
       WriteHeaders(pose_log_file_);
       heading_log_file_.open(GetLogFileName(FLAGS_localization_heading_filename));
       heading_log_file_ << std::setprecision(16);
       WriteHeaders(heading_log_file_);

     }
    
    }

MSFLocalization::~MSFLocalization() { CloseLogFile(); }
// void MSFLocalization::SaveLocalizationFile(const std::string& filename, LocalizationEstimate &local_result)
// {  
//    //std::ofstream file(filename.c_str(),ofstream::out | ios_base::trunc);
//   time_t raw_time;
//   char name_buffer[80];
//   std::time(&raw_time);
//   strftime(name_buffer, 80, std::strcat((char*)filename.c_str(),"%F_%H%M%S.csv"),
//            localtime(&raw_time));
//   std::ofstream File(name_buffer);
//    if (File)
//   {
//     File << local_result.header().timestamp_sec() << "," << local_result.pose().position().x() << "," << local_result.pose().position().y() << "," << local_result.pose().position().z() << "\n";
//   }
//    File.close();
// }

Status MSFLocalization::Start() {
  AdapterManager::Init(FLAGS_msf_adapter_config_file);

  Status &&status = Init();
  if (!status.ok()) {
    return status;
  }

  common::monitor::MonitorLogBuffer buffer(&monitor_logger_);

  // Raw Imu
  if (!AdapterManager::GetRawImu()) {
    buffer.ERROR(
        "Raw IMU input not initialized. Check your adapter.conf file!");
    buffer.PrintLog();
    return Status(common::LOCALIZATION_ERROR_MSG, "no Raw IMU adapter");
  }
  AdapterManager::AddRawImuCallback(&MSFLocalization::OnRawImu, this);

  // Point Cloud
  if (FLAGS_enable_lidar_localization) {
    if (!AdapterManager::GetPointCloud()) {
      buffer.ERROR(
          "PointCloud input not initialized. Check your adapter.conf file!");
      buffer.PrintLog();
      return Status(common::LOCALIZATION_ERROR_MSG, "no PointCloud adapter");
    }
    AdapterManager::AddPointCloudCallback(&MSFLocalization::OnPointCloud, this);
  }

  if (FLAGS_enable_gps_heading) {
    if (!AdapterManager::GetGnssHeading()) {
      buffer.ERROR(
          "GnssHeading input not initialized. Check your adapter.conf file!");
      buffer.PrintLog();
      return Status(common::LOCALIZATION_ERROR_MSG, "no gnss heading adapter");
    }
    AdapterManager::AddGnssHeadingCallback(&MSFLocalization::OnGnssHeading,
      this);
  }

  if (FLAGS_gnss_mode == 1) {
    // Gnss Rtk Obs
    if (!AdapterManager::GetGnssRtkObs()) {
      buffer.ERROR(
          "GnssRtkObs input not initialized. Check your adapter.conf file!");
      buffer.PrintLog();
      return Status(common::LOCALIZATION_ERROR_MSG, "no GnssRtkObs adapter");
    }
    AdapterManager::AddGnssRtkObsCallback(&MSFLocalization::OnGnssRtkObs, this);

    // Gnss Rtk Eph
    if (!AdapterManager::GetGnssRtkEph()) {
      buffer.ERROR(
          "GnssRtkEph input not initialized. Check your adapter.conf file!");
      buffer.PrintLog();
      return Status(common::LOCALIZATION_ERROR_MSG, "no GnssRtkEph adapter");
    }
    AdapterManager::AddGnssRtkEphCallback(&MSFLocalization::OnGnssRtkEph, this);
  } else {
    // Gnss Best Pose
    if (!AdapterManager::GetGnssBestPose()) {
      buffer.ERROR(
          "GnssBestPose input not initialized. Check your adapter.conf file!");
      buffer.PrintLog();
      return Status(common::LOCALIZATION_ERROR_MSG, "no GnssBestPose adapter");
    }
    AdapterManager::AddGnssBestPoseCallback(&MSFLocalization::OnGnssBestPose,
                                            this);
  }

  tf2_broadcaster_.reset(new tf2_ros::TransformBroadcaster);

  return Status::OK();
}

Status MSFLocalization::Stop() { return Status::OK(); }

void MSFLocalization::CloseLogFile() {
  if (FLAGS_enable_csv_log && msf_gnss_log_file_.is_open()) 
  {
    msf_gnss_log_file_.close();
  }

  if (FLAGS_enable_csv_log && msf_lidar_log_file_.is_open()) 
  {
    msf_lidar_log_file_.close();
  }

  if (FLAGS_enable_csv_log && pose_log_file_.is_open()) 
  {
    pose_log_file_.close();
  }

  if (FLAGS_enable_csv_log && heading_log_file_.is_open()) 
  {
    heading_log_file_.close();
  }

}

Status MSFLocalization::Init() {
  InitParams();  //初始化，将各种外部参数导进去(加载定位地图、utm区域号、加载gnss双天线外参、imu车辆外参)

  return localization_integ_.Init(localizaiton_param_);
}

void MSFLocalization::InitParams() {
  // integration module
  localizaiton_param_.is_ins_can_self_align = FLAGS_integ_ins_can_self_align;
  localizaiton_param_.is_sins_align_with_vel = FLAGS_integ_sins_align_with_vel;
  localizaiton_param_.is_sins_state_check = FLAGS_integ_sins_state_check;
  localizaiton_param_.sins_state_span_time = FLAGS_integ_sins_state_span_time;
  localizaiton_param_.sins_state_pos_std = FLAGS_integ_sins_state_pos_std;
  localizaiton_param_.vel_threshold_get_yaw = FLAGS_vel_threshold_get_yaw;
  localizaiton_param_.integ_debug_log_flag = FLAGS_integ_debug_log_flag;
  localizaiton_param_.is_trans_gpstime_to_utctime =
      FLAGS_trans_gpstime_to_utctime;
  localizaiton_param_.gnss_mode = FLAGS_gnss_mode;
  localizaiton_param_.is_using_raw_gnsspos = true;

  // gnss module
  localizaiton_param_.enable_ins_aid_rtk = FLAGS_enable_ins_aid_rtk;

  // lidar module
  /*localizaiton_param_.map_path = FLAGS_map_dir + "/" + FLAGS_local_map_name;
  localizaiton_param_.lidar_extrinsic_file = FLAGS_lidar_extrinsics_file;
  localizaiton_param_.lidar_height_file = FLAGS_lidar_height_file;
  localizaiton_param_.lidar_height_default = FLAGS_lidar_height_default;
  localizaiton_param_.lidar_debug_log_flag = FLAGS_lidar_debug_log_flag;
  localizaiton_param_.localization_mode = FLAGS_lidar_localization_mode;
  localizaiton_param_.lidar_yaw_align_mode = FLAGS_lidar_yaw_align_mode;
  localizaiton_param_.lidar_filter_size = FLAGS_lidar_filter_size;
  localizaiton_param_.map_coverage_theshold = FLAGS_lidar_map_coverage_theshold;
  localizaiton_param_.imu_lidar_max_delay_time = FLAGS_lidar_imu_max_delay_time;

  AINFO << "map: " << localizaiton_param_.map_path;
  AINFO << "lidar_extrin: " << localizaiton_param_.lidar_extrinsic_file;
  AINFO << "lidar_height: " << localizaiton_param_.lidar_height_file; */

  localizaiton_param_.utm_zone_id = FLAGS_local_utm_zone_id;  //当前utm区域ID号
  // try load zone id from local_map folder  从点云地图文件中加载区域ID 
  if (FLAGS_if_utm_zone_id_from_folder) {
    bool success = LoadZoneIdFromFolder(localizaiton_param_.map_path,
                                        &localizaiton_param_.utm_zone_id);
    if (!success) {
      AWARN << "Can't load utm zone id from map folder, use default value.";
    }
  }
  AINFO << "utm zone id: " << localizaiton_param_.utm_zone_id;

  // vehicle imu extrinsic  加载imu车辆参数，完成车辆坐标到imu的旋转
  imu_vehicle_quat_.x() = FLAGS_imu_vehicle_qx;
  imu_vehicle_quat_.y() = FLAGS_imu_vehicle_qy;
  imu_vehicle_quat_.z() = FLAGS_imu_vehicle_qz;
  imu_vehicle_quat_.w() = FLAGS_imu_vehicle_qw;
  // try to load imu vehicle quat from file
  if (FLAGS_if_vehicle_imu_from_file) {
    double qx = 0.0;
    double qy = 0.0;
    double qz = 0.0;
    double qw = 0.0;
    double tx = 0.0;
    double ty = 0.0;
    double tz = 0.0;

    std::string vehicle_imu_file =
        common::util::TranslatePath(FLAGS_vehicle_imu_file);
    AINFO << "Vehile imu file: " << vehicle_imu_file;

    if (LoadImuVehicleExtrinsic(vehicle_imu_file, &qx, &qy, &qz, &qw,&tx,&ty,&tz)) {
      imu_vehicle_quat_.x() = qx;
      imu_vehicle_quat_.y() = qy;
      imu_vehicle_quat_.z() = qz;
      imu_vehicle_quat_.w() = qw;
      imu_vehicle_tr_.x()=tx;
      imu_vehicle_tr_.y()=ty;
      imu_vehicle_tr_.z()=tz;
    } else {
      AWARN << "Can't load imu vehicle quat from file, use default value.";
    }
  }
  AINFO << "imu_vehicle_quat: " << imu_vehicle_quat_.x() << " "
        << imu_vehicle_quat_.y() << " " << imu_vehicle_quat_.z() << " "
        << imu_vehicle_quat_.w();
  AINFO << "imu_vehicle_tr: " << imu_vehicle_tr_.x() << " "
        << imu_vehicle_tr_.y() << " " << imu_vehicle_tr_.z();
  // common
  localizaiton_param_.enable_lidar_localization =
      FLAGS_enable_lidar_localization;

  if (!FLAGS_if_imuant_from_file) {
    localizaiton_param_.imu_to_ant_offset.offset_x = FLAGS_imu_to_ant_offset_x;
    localizaiton_param_.imu_to_ant_offset.offset_y = FLAGS_imu_to_ant_offset_y;
    localizaiton_param_.imu_to_ant_offset.offset_z = FLAGS_imu_to_ant_offset_z;
    localizaiton_param_.imu_to_ant_offset.uncertainty_x =
        FLAGS_imu_to_ant_offset_ux;
    localizaiton_param_.imu_to_ant_offset.uncertainty_y =
        FLAGS_imu_to_ant_offset_uy;
    localizaiton_param_.imu_to_ant_offset.uncertainty_z =
        FLAGS_imu_to_ant_offset_uz;
  } else {
    double offset_x = 0.0;
    double offset_y = 0.0;
    double offset_z = 0.0;
    double uncertainty_x = 0.0;
    double uncertainty_y = 0.0;
    double uncertainty_z = 0.0;
    std::string ant_imu_leverarm_file =
        common::util::TranslatePath(FLAGS_ant_imu_leverarm_file);
    AERROR << "Ant imu lever arm file: " << ant_imu_leverarm_file;
    CHECK(LoadGnssAntennaExtrinsic(ant_imu_leverarm_file, &offset_x, &offset_y,
                                   &offset_z, &uncertainty_x, &uncertainty_y,
                                   &uncertainty_z));
    localizaiton_param_.ant_imu_leverarm_file = ant_imu_leverarm_file;
    localizaiton_param_.imu_to_ant_offset.offset_x = offset_x;
    localizaiton_param_.imu_to_ant_offset.offset_y = offset_y;
    localizaiton_param_.imu_to_ant_offset.offset_z = offset_z;
    localizaiton_param_.imu_to_ant_offset.uncertainty_x = uncertainty_x;
    localizaiton_param_.imu_to_ant_offset.uncertainty_y = uncertainty_y;
    localizaiton_param_.imu_to_ant_offset.uncertainty_z = uncertainty_z;

    AINFO << localizaiton_param_.imu_to_ant_offset.offset_x << " "
          << localizaiton_param_.imu_to_ant_offset.offset_y << " "
          << localizaiton_param_.imu_to_ant_offset.offset_z << " "
          << localizaiton_param_.imu_to_ant_offset.uncertainty_x << " "
          << localizaiton_param_.imu_to_ant_offset.uncertainty_y << " "
          << localizaiton_param_.imu_to_ant_offset.uncertainty_z;
  }
}

void MSFLocalization::OnPointCloud(const sensor_msgs::PointCloud2 &message) {
  
  ++pcd_msg_index_;
  if (pcd_msg_index_ % FLAGS_point_cloud_step != 0) {
    return;
  }
  localization_integ_.PcdProcess(message);   //得到解析并重新整理排列好的点云信息(里面含X、Y、Z、intensity值)

  if (FLAGS_lidar_debug_log_flag) {
    std::list<msf::LocalizationResult> lidar_localization_list;
    localization_integ_.GetLidarLocalizationList(&lidar_localization_list);   //得到激光雷达定位的结果

    for (auto itr = lidar_localization_list.begin();
         itr != lidar_localization_list.end(); ++itr) {
      latest_lidar_localization_status_ =
          static_cast<MeasureState>(itr->state());
    if (itr->state() == msf::LocalizationMeasureState::OK ||
          itr->state() == msf::LocalizationMeasureState::VALID){ 
        // publish lidar message to debug
        AdapterManager::PublishLocalizationMsfLidar(itr->localization());   //发布MsfLidar定位消息
        LocalizationEstimate local_result = itr->localization();
        Eigen::Quaterniond MsfLidar_quat(local_result.pose().orientation().qw(),
                               local_result.pose().orientation().qx(),
                               local_result.pose().orientation().qy(),
                               local_result.pose().orientation().qz());
        
        common::math::EulerAnglesZXYd lidar_euler(MsfLidar_quat.w(),
                                      MsfLidar_quat.x(),
                                      MsfLidar_quat.y(),
                                      MsfLidar_quat.z());

        if (FLAGS_enable_csv_log) {
        msf_lidar_log_file_ << local_result.header().timestamp_sec() << "," << local_result.pose().position().x() 
                            << "," << local_result.pose().position().y() << "," << local_result.pose().position().z()
                            << "," <<lidar_euler.yaw()*RAD_TO_DEG << "\n";
        
        //SaveLocalizationFile(FLAGS_localization_msf_lidar_filename, local_result);
        }
    // else
    // {
    //   AERROR <<"latest_lidar_localization_status is NOT_VALID or NOT_STABLE,"
    //          <<"latest_lidar_localization_status:" <<static_cast<int>(itr->state());
    // }
    }
  }
  }
  return;

}

void MSFLocalization::OnRawImu(const drivers::gnss::Imu &imu_msg) {
  
 // AINFO <<"MSF localization has received Imu msg:" <<imu_msg.DebugString();
  if (FLAGS_imu_coord_rfu) {
    localization_integ_.RawImuProcessRfu(imu_msg);  //将原始的imu数据值(坐标系为IMU坐标系)，转为右前上坐标系，然后放进imu_data队列中
  } else {
    localization_integ_.RawImuProcessFlu(imu_msg);  //同上，转为前左上
  }

  std::list<msf::LocalizationResult> integ_localization_list;
  localization_integ_.GetIntegLocalizationList(&integ_localization_list);  //得到integ_localization_list中的数据，放进定位结果(localizatonresult)中

  for (auto itr = integ_localization_list.begin();
       itr != integ_localization_list.end(); ++itr) {
    // compose localization status
    LocalizationStatus status;
    jmc_auto::common::Header *status_headerpb = status.mutable_header();
    status_headerpb->set_timestamp_sec(
        itr->localization().header().timestamp_sec());
    status.set_fusion_status(static_cast<MeasureState>(itr->state()));
    status.set_lidar_status(latest_lidar_localization_status_);
    status.set_gnss_status(latest_gnss_localization_status_);
    status.set_measurement_time(itr->localization().measurement_time());
    AdapterManager::PublishLocalizationMsfStatus(status);

    if (itr->state() == msf::LocalizationMeasureState::OK ||
        itr->state() == msf::LocalizationMeasureState::VALID) {
      // caculate orientation_vehicle_world  按照车辆坐标计算航向
      LocalizationEstimate local_result = itr->localization();
      LocalizationEstimate pose_result = itr->localization();
      jmc_auto::localization::Pose *posepb_loc = local_result.mutable_pose();
      jmc_auto::common::PointENU *position=posepb_loc->mutable_position();
      position->set_x(position->x()+imu_vehicle_tr_.x());
      position->set_y(position->y()+imu_vehicle_tr_.y());
      position->set_z(position->z()+imu_vehicle_tr_.z());
      const jmc_auto::common::Quaternion &orientation = posepb_loc->orientation();
      const Eigen::Quaternion<double> quaternion(
          orientation.qw(), orientation.qx(), orientation.qy(),
          orientation.qz());
      Eigen::Quaternion<double> quat_vehicle_world =
          quaternion * imu_vehicle_quat_;   

      // set heading according to rotation of vehicle   根据车辆旋转设置航向
      posepb_loc->set_heading(common::math::QuaternionToHeading(
          quat_vehicle_world.w(), quat_vehicle_world.x(),
          quat_vehicle_world.y(), quat_vehicle_world.z()));

      // set euler angles according to rotation of vehicle
      jmc_auto::common::Point3D *eulerangles = posepb_loc->mutable_euler_angles();
      common::math::EulerAnglesZXYd euler_angle(
          quat_vehicle_world.w(), quat_vehicle_world.x(),
          quat_vehicle_world.y(), quat_vehicle_world.z());
      eulerangles->set_x(euler_angle.pitch());
      eulerangles->set_y(euler_angle.roll());
      eulerangles->set_z(euler_angle.yaw());
      
      PublishPoseBroadcastTF(local_result);
      AdapterManager::PublishLocalization(local_result);   //发布最后融合sins的定位结果
      if (FLAGS_enable_csv_log) {
        pose_log_file_ << pose_result.header().timestamp_sec() << "," << pose_result.pose().position().x() 
                            << "," << pose_result.pose().position().y() << "," << pose_result.pose().position().z() 
                            << "," << pose_result.pose().euler_angles().z() * RAD_TO_DEG<< "\n";
        }
      //SaveLocalizationFile(FLAGS_localization_pose_filename, local_result);
    }
    // else
    // {
    //   AERROR <<"The last msf localization_status is NOT_VALID or NOT_STABLE,"
    //          <<"The last msf localization_status:" <<static_cast<int>(itr->state());
    // }
    
  }

  if (!integ_localization_list.empty()) {
    localization_state_ = integ_localization_list.back().state();
  }

  return;
}  

void MSFLocalization::OnGnssBestPose(
    const drivers::gnss::GnssBestPose &bestgnsspos_msg) {
  
  //AINFO <<"MSF localization has received GnssBestPose msg:" <<bestgnsspos_msg.DebugString();
  if ((localization_state_ == msf::LocalizationMeasureState::OK ||
       localization_state_ == msf::LocalizationMeasureState::VALID) &&
      FLAGS_gnss_only_init) {
    return;
  }
  
 
  localization_integ_.GnssBestPoseProcess(bestgnsspos_msg);  //将GNSS最佳位置消息进行转化，由全球坐标系转为ENU坐标系，最后转为utm坐标系，得到position和oriention以及方差，放进gnss_localization_list_

  if (FLAGS_gnss_debug_log_flag) {
    std::list<msf::LocalizationResult> gnss_localization_list;
    localization_integ_.GetGnssLocalizationList(&gnss_localization_list); //将gnss_localization_list_列表中的值赋值给gnss_localization_list

    for (auto itr = gnss_localization_list.begin();
         itr != gnss_localization_list.end(); ++itr) {
      latest_gnss_localization_status_ =
          static_cast<MeasureState>(itr->state());
      if (itr->state() == msf::LocalizationMeasureState::OK ||
          itr->state() == msf::LocalizationMeasureState::VALID) {
        AdapterManager::PublishLocalizationMsfGnss(itr->localization());
        LocalizationEstimate local_result = itr->localization();
        if (FLAGS_enable_csv_log) {
        msf_gnss_log_file_ << local_result.header().timestamp_sec() << "," << local_result.pose().position().x() 
                            << "," << local_result.pose().position().y() << "," << local_result.pose().position().z() 
                            << "," << "0" << "\n";
        }
        //SaveLocalizationFile(FLAGS_localization_msf_gnss_filename, local_result);
      }
      // else
      // {
      //   AERROR <<"The latest msf gnss_status is NOT_VALID or NOT_STABLE,"
      //        <<"The latest msf gnss_status:" <<static_cast<int>(itr->state());
      // }
      
    }
  }

  return;
}

void MSFLocalization::OnGnssRtkObs(
    const drivers::gnss::EpochObservation &raw_obs_msg) {
  if ((localization_state_ == msf::LocalizationMeasureState::OK ||
       localization_state_ == msf::LocalizationMeasureState::VALID) &&
      FLAGS_gnss_only_init) {
    return;
  }

  localization_integ_.RawObservationProcess(raw_obs_msg); //得到移动接收机通过原始观测数据解算出gnss_pnt_result_的位置和线速度以及方差，并返回定位测量状态OK

  if (FLAGS_gnss_debug_log_flag) {
    std::list<msf::LocalizationResult> gnss_localization_list;
    localization_integ_.GetGnssLocalizationList(&gnss_localization_list);

    for (auto itr = gnss_localization_list.begin();
         itr != gnss_localization_list.end(); ++itr) {
      latest_gnss_localization_status_ =
          static_cast<MeasureState>(itr->state());
      if (itr->state() == msf::LocalizationMeasureState::OK ||
          itr->state() == msf::LocalizationMeasureState::VALID) {
        AdapterManager::PublishLocalizationMsfGnss(itr->localization());
      }
    }
  }

  return;
}

void MSFLocalization::OnGnssRtkEph(
    const drivers::gnss::GnssEphemeris &gnss_orbit_msg) {
  if ((localization_state_ == msf::LocalizationMeasureState::OK ||
       localization_state_ == msf::LocalizationMeasureState::VALID) &&
      FLAGS_gnss_only_init) {
    return;
  }

  localization_integ_.RawEphemerisProcess(gnss_orbit_msg);  //处理gnss轨道消息，将gnss轨道消息发给gnss解算器
  return;
}

void MSFLocalization::OnGnssHeading(
  const drivers::gnss::Heading &gnssheading_msg) {
  //AINFO <<"MSF localization has received GnssHeading msg:" <<gnssheading_msg.DebugString();
  if ((localization_state_ == msf::LocalizationMeasureState::OK ||
       localization_state_ == msf::LocalizationMeasureState::VALID) &&
      FLAGS_gnss_only_init) {
    return;
  }
  
  localization_integ_.GnssHeadingProcess(gnssheading_msg);  //通过朝向，求得gnss_att.yaw放进measure_data中
  
  if (FLAGS_heading_debug_log_flag) {
    std::list<msf::LocalizationResult> heading_localization_list;
    localization_integ_.GetHeadingLocalizationList(&heading_localization_list);

    for (auto itr = heading_localization_list.begin();
         itr != heading_localization_list.end(); ++itr) {
      latest_heading_localization_status_ =
          static_cast<MeasureState>(itr->state());
      if (itr->state() == msf::LocalizationMeasureState::OK ||
          itr->state() == msf::LocalizationMeasureState::VALID) {
        //AdapterManager::PublishLocalizationMsfGnss(itr->localization());
        LocalizationEstimate local_result = itr->localization();
        if (FLAGS_enable_csv_log) {
        heading_log_file_ << local_result.header().timestamp_sec() << "," << "0" 
                            << "," << "0" << "," << "0"
                            << "," << local_result.pose().euler_angles().z() * RAD_TO_DEG<< "\n";

      }
    }
  }
}
}

bool MSFLocalization::LoadGnssAntennaExtrinsic(
    const std::string &file_path, double *offset_x, double *offset_y,
    double *offset_z, double *uncertainty_x, double *uncertainty_y,
    double *uncertainty_z) {
  YAML::Node config = YAML::LoadFile(file_path);
  if (config["leverarm"]) {
    if (config["leverarm"]["primary"]["offset"]) {
      *offset_x = config["leverarm"]["primary"]["offset"]["x"].as<double>();
      *offset_y = config["leverarm"]["primary"]["offset"]["y"].as<double>();
      *offset_z = config["leverarm"]["primary"]["offset"]["z"].as<double>();

      if (config["leverarm"]["primary"]["uncertainty"]) {
        *uncertainty_x =
            config["leverarm"]["primary"]["uncertainty"]["x"].as<double>();
        *uncertainty_y =
            config["leverarm"]["primary"]["uncertainty"]["y"].as<double>();
        *uncertainty_z =
            config["leverarm"]["primary"]["uncertainty"]["z"].as<double>();
      }
      return true;
    }
  }
  return false;
}

bool MSFLocalization::LoadImuVehicleExtrinsic(const std::string &file_path,
                                              double *quat_qx, double *quat_qy,
                                              double *quat_qz,
                                              double *quat_qw,
                                              double *trans_x,
                                              double *trans_y,
                                              double *trans_z){
  if (!common::util::PathExists(file_path)) {
    return false;
  }
  YAML::Node config = YAML::LoadFile(file_path);
  if (config["transform"]) {
    if (config["transform"]["translation"]) {
      *trans_x = config["transform"]["translation"]["x"].as<double>();
      *trans_y = config["transform"]["translation"]["y"].as<double>();
      *trans_z = config["transform"]["translation"]["z"].as<double>();
      if (config["transform"]["rotation"]) {
        *quat_qx = config["transform"]["rotation"]["x"].as<double>();
        *quat_qy = config["transform"]["rotation"]["y"].as<double>();
        *quat_qz = config["transform"]["rotation"]["z"].as<double>();
        *quat_qw = config["transform"]["rotation"]["w"].as<double>();
        return true;
      }
    }
  }
  return false;
}

bool MSFLocalization::LoadZoneIdFromFolder(const std::string &folder_path,
                                           int *zone_id) {
  std::string map_zone_id_folder;
  if (common::util::DirectoryExists(folder_path + "/map/000/north")) {
    map_zone_id_folder = folder_path + "/map/000/north";
  } else if (common::util::DirectoryExists(folder_path + "/map/000/south")) {
    map_zone_id_folder = folder_path + "/map/000/south";
  } else {
    return false;
  }

  auto folder_list = common::util::ListSubPaths(map_zone_id_folder);
  for (auto itr = folder_list.begin(); itr != folder_list.end(); ++itr) {
    *zone_id = std::stoi(*itr);   //把字符串转成int整形输出
    return true;
  }
  return false;
}


}  // namespace localization
}  // namespace jmc_auto
