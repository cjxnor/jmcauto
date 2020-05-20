/******************************************************************************
 * Copyright 2018 The jmc_auto Authors. All Rights Reserved.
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

#include "modules/localization/msf/local_integ/localization_integ_impl.h"

#include <list>
#include <queue>

#include "modules/common/time/timer.h"
#include "modules/common/time/time.h"
#include "modules/common/log.h"
#include "modules/localization/msf/common/util/frame_transform.h"

namespace jmc_auto {
namespace localization {
namespace msf {

using common::Status;
using jmc_auto::common::time::Clock;
LocalizationIntegImpl::LocalizationIntegImpl()
    : republish_process_(new MeasureRepublishProcess()),
      integ_process_(new LocalizationIntegProcess()),
      gnss_process_(new LocalizationGnssProcess()),
      lidar_process_(new LocalizationLidarProcess()),
      lidar_localization_list_max_size_(10),
      integ_localization_list_max_size_(50),
      gnss_localization_list_max_size_(10),
      heading_localization_list_max_size_(10),
      is_use_gnss_bestpose_(true), keep_lidar_running_(false),
      lidar_queue_max_size_(5), imu_altitude_from_lidar_localization_(0.0),
      imu_altitude_from_lidar_localization_available_(false),
      keep_imu_running_(false), imu_queue_max_size_(200),
      keep_gnss_running_(false), gnss_queue_max_size_(100),
      keep_gnss_heading_running_(false),gnss_heading_queue_max_size_(100),
      debug_log_flag_(true), enable_lidar_localization_(true),
      gnss_antenna_extrinsic_(Eigen::Affine3d::Identity()) {}

LocalizationIntegImpl::~LocalizationIntegImpl() {
  StopThreadLoop();

  delete republish_process_;
  delete lidar_process_;
  delete gnss_process_;
  delete integ_process_;
}

Status LocalizationIntegImpl::Init(
    const LocalizationIntegParam& params) {
  enable_lidar_localization_ = params.enable_lidar_localization;
  if (params.enable_lidar_localization == true) {
    auto state = lidar_process_->Init(params);  //加载激光雷达外参，以及加载点云地图、定位器localtor以及位置预测器pose_forcastor初始化设置
    if (!state.ok()) {
      return state;
    }
  }

  auto state = republish_process_->Init(params);  //初始化测量数据的参数，将gps时间转化成utcm时间，以及得到双天线与车身的偏航角、双天线偏移量在导航坐标系下的偏移量
  if (!state.ok()) {
    return state;
  }

  state = integ_process_->Init(params);  //初始化sins参数，并启动sins线程，将将measure_data的gnss经度、维度、高度(WGS-84坐标系下)、线速度(ENU坐标系也就是导航坐标系)以及姿态放进sins中
  if (!state.ok()) {
    return state;
  }

  if (params.gnss_mode == static_cast<int>(GnssMode::SELF)) {
    state = gnss_process_->Init(params);  //如果gnss模式是用原始观测值数据的，则设置gnss解算器启用ins-rtk差分系统
    is_use_gnss_bestpose_ = false;
    if (!state.ok()) {
      return state;
    }
  } else {
    is_use_gnss_bestpose_ = true;
  }

  if (params.is_using_raw_gnsspos) {
    gnss_antenna_extrinsic_.translation()(0) =
        params.imu_to_ant_offset.offset_x;
    gnss_antenna_extrinsic_.translation()(1) =
        params.imu_to_ant_offset.offset_y;
    gnss_antenna_extrinsic_.translation()(2) =
        params.imu_to_ant_offset.offset_z;
  } else {
    gnss_antenna_extrinsic_ = Eigen::Affine3d::Identity();
  }
  AINFO << "gnss and imu lever arm: "
        << gnss_antenna_extrinsic_.translation()(0) << " "
        << gnss_antenna_extrinsic_.translation()(1) << " "
        << gnss_antenna_extrinsic_.translation()(2);

  StartThreadLoop();  //启动线程

  return Status::OK();
}

void LocalizationIntegImpl::StartThreadLoop() {
  // run process thread  启动3个处理线程(点云、imu、gnss线程)
  keep_lidar_running_ = true;
  lidar_queue_max_size_ = 5;
  const auto &pcd_loop_func = [this] { PcdThreadLoop(); };
  lidar_data_thread_ = std::thread(pcd_loop_func);

  keep_imu_running_ = true;
  imu_queue_max_size_ = 200;
  const auto &imu_loop_func = [this] { ImuThreadLoop(); };
  imu_data_thread_ = std::thread(imu_loop_func);

  keep_gnss_running_ = true;
  gnss_queue_max_size_ = 100;
  const auto gnss_loop_func = [this] { GnssThreadLoop(); };
  gnss_function_thread_ = std::thread(gnss_loop_func);

  keep_gnss_heading_running_ = true;
  gnss_heading_queue_max_size_ = 100;
  const auto& gnss_heading_loop_func = [this] { GnssHeadingThreadLoop(); };
  gnss_heading_function_thread_ = std::thread(gnss_heading_loop_func);
}

void LocalizationIntegImpl::StopThreadLoop() {
  if (keep_lidar_running_.load()) {
    keep_lidar_running_ = false;
    lidar_data_signal_.notify_one();
    lidar_data_thread_.join();
  }

  if (keep_imu_running_.load()) {
    keep_imu_running_ = false;
    imu_data_signal_.notify_one();
    imu_data_thread_.join();
  }

  if (keep_gnss_running_.load()) {
    keep_gnss_running_ = false;
    gnss_function_signal_.notify_one();
    gnss_function_thread_.join();
  }

  if (keep_gnss_heading_running_.load()) {
    keep_gnss_heading_running_ = false;
    gnss_heading_function_signal_.notify_one();
    gnss_heading_function_thread_.join();
  }
}

void LocalizationIntegImpl::PcdProcess(
    const LidarFrame& lidar_frame) {
  lidar_data_queue_mutex_.lock();
  lidar_data_queue_.push(lidar_frame);
  lidar_data_signal_.notify_one();
  lidar_data_queue_mutex_.unlock();
  return;
}

void LocalizationIntegImpl::PcdThreadLoop() {
  AINFO << "Started pcd data process thread";
  while (keep_lidar_running_.load()) {
    {
      std::unique_lock<std::mutex> lock(lidar_data_queue_mutex_);
      size_t size = lidar_data_queue_.size();
      while (size > lidar_queue_max_size_) {
        lidar_data_queue_.pop();
        --size;
      }
      if (lidar_data_queue_.size() == 0) {
        lidar_data_signal_.wait(lock);
        continue;
      }
    }

    LidarFrame lidar_frame;
    int waiting_num = 0;
    {
      std::unique_lock<std::mutex> lock(lidar_data_queue_mutex_);
      lidar_frame = lidar_data_queue_.front();
      lidar_data_queue_.pop();
      waiting_num = lidar_data_queue_.size();
    }

    if (waiting_num > 2) {
      AWARN << waiting_num
            << " point cloud msg are waiting to process.";
    }

    PcdProcessImpl(lidar_frame);
  }
  AINFO << "Exited pcd data process thread";
}

void LocalizationIntegImpl::PcdProcessImpl(const LidarFrame& pcd_data) {
  // lidar -> republish -> integ
  lidar_process_->PcdProcess(pcd_data); //得到点云与地图匹配之后的定位值

  int state = 0;
  LocalizationEstimate lidar_localization;

  state = lidar_process_->GetResult(&lidar_localization); //得到定位pose、pose协方差及方向、方向偏差，并返回相应激光雷达状态
  
  MeasureData lidar_measure;
  AINFO <<"Current Lidar localization state is :" <<state;
  if (state == 2) {  // only state OK republish lidar msg  仅激光雷达状态后发布激光雷达消息
    republish_process_->LidarLocalProcess(lidar_localization, &lidar_measure); //将激光雷达得到的结果，赋值给测量数据中的gnss_pose的经度、纬度及高度及航向角以及其方差
    integ_process_->MeasureDataProcess(lidar_measure); //将测量数据放进测量数据队列中
    if (debug_log_flag_) {
    AINFO << std::setprecision(16)
          << "MeasureDataRepublish Tranfer utm coordinate Debug Log: lidarLocal msg: "
          << "[time:" << lidar_localization.header().timestamp_sec() << "]"
          << "[x:" << lidar_localization.pose().position().x() << "]"
          << "[y:" << lidar_localization.pose().position().y() << "]"
          << "[z:" << lidar_localization.pose().position().z() << "]"
          << "[std_x:" << lidar_localization.uncertainty().position_std_dev().x() << "]"
          << "[std_y:" << lidar_localization.uncertainty().position_std_dev().y() << "]"
          << "[std_z:" << lidar_localization.uncertainty().position_std_dev().z() << "]";
  } 

    imu_altitude_from_lidar_localization_ =
        lidar_localization.pose().position().z();
    imu_altitude_from_lidar_localization_available_ = true;  //来自激光雷达定位的imu海拔高度值，z直接从地图取的
  }

  lidar_localization_mutex_.lock();
  lidar_localization_list_.push_back(
      LocalizationResult(LocalizationMeasureState(state), lidar_localization));  //将定位测量状态及定位结果放进激光雷达定位列表中
  if (lidar_localization_list_.size() > lidar_localization_list_max_size_) {
    lidar_localization_list_.pop_front();
  }
  lidar_localization_mutex_.unlock();
}

void LocalizationIntegImpl::RawImuProcessRfu(
    const ImuData& imu_data) {
  // push to imu_data_queue
  imu_data_queue_mutex_.lock();
  imu_data_queue_.push(imu_data);
  imu_data_signal_.notify_one();
  imu_data_queue_mutex_.unlock();
}

void LocalizationIntegImpl::ImuThreadLoop() {
  AINFO << "Started imu data process thread";
  while (keep_imu_running_.load()) {
    {
      std::unique_lock<std::mutex> lock(imu_data_queue_mutex_);
      size_t size = imu_data_queue_.size();
      while (size > imu_queue_max_size_) {
        imu_data_queue_.pop();
        --size;
      }
      if (imu_data_queue_.size() == 0) {
        imu_data_signal_.wait(lock);
        continue;
      }
    }

    ImuData imu_data;
    int waiting_num = 0;
    {
      std::unique_lock<std::mutex> lock(imu_data_queue_mutex_);
      imu_data = imu_data_queue_.front();
      imu_data_queue_.pop();
      waiting_num = imu_data_queue_.size();
    }

    if (waiting_num > 10) {
      AWARN << waiting_num << " imu msg are waiting to process.";
    }

    ImuProcessImpl(imu_data);
  }
  AINFO << "Exited imu data process thread";
}

void LocalizationIntegImpl::ImuProcessImpl(const ImuData& imu_data) {
  // imu -> lidar
  // imu -> integ -> republish -> lidar -> publish

  // start_time = boost::posix_time::microsec_clock::local_time();
  if (enable_lidar_localization_) {
    lidar_process_->RawImuProcess(imu_data); //将imu数据放进激光雷达位置预测器中
  }
  integ_process_->RawImuProcess(imu_data); //将原始imu数据增加进sins系统中，得到ins_pva位置值,放进ins_pva中,并检验sins是否校准

  // integ
  IntegState state;
  LocalizationEstimate integ_localization;
  integ_process_->GetResult(&state, &integ_localization);  //通过将ins_pva坐标系转为utm_xy坐标系，得到位置、线速度、方向以及朝向等值，放进integ_localization
  
  AINFO <<"integ_localization INSPVA IntegState :" <<static_cast<int>(state);
  jmc_auto::localization::Pose* posepb_loc = integ_localization.mutable_pose();

  if (imu_altitude_from_lidar_localization_available_) {
    jmc_auto::common::PointENU* position = posepb_loc->mutable_position();  //从激光雷达定位中获取到的Imu海拔
    position->set_z(imu_altitude_from_lidar_localization_);
  }
  
  if (debug_log_flag_) {
    AINFO << std::setprecision(16)
          << "MeasureDataRepublish Tranfer utm coordinate Debug Log: integ_localization msg: "
          << "[time:" << integ_localization.header().timestamp_sec() << "]"
          << "[x:" << integ_localization.pose().position().x() << "]"
          << "[y:" << integ_localization.pose().position().y() << "]"
          << "[z:" << integ_localization.pose().position().z() << "]"
          << "[std_x:" << integ_localization.uncertainty().position_std_dev().x() << "]"
          << "[std_y:" << integ_localization.uncertainty().position_std_dev().y() << "]"
          << "[std_z:" << integ_localization.uncertainty().position_std_dev().z() << "]";
  }
  // set linear acceleration  设置线加速度
  Eigen::Vector3d orig_acceleration(imu_data.fb[0], imu_data.fb[1],
                                    imu_data.fb[2]);
  const jmc_auto::common::Quaternion& orientation =
      integ_localization.pose().orientation();
  Eigen::Quaternion<double> quaternion(orientation.qw(), orientation.qx(),
                                       orientation.qy(), orientation.qz());
  Eigen::Vector3d vec_acceleration =
      quaternion.toRotationMatrix() * orig_acceleration;

  jmc_auto::common::Point3D* linear_acceleration =
      posepb_loc->mutable_linear_acceleration();
  linear_acceleration->set_x(vec_acceleration(0));
  linear_acceleration->set_y(vec_acceleration(1));
  linear_acceleration->set_z(vec_acceleration(2) - 9.8);

  jmc_auto::common::Point3D* linear_acceleration_vrf =
      posepb_loc->mutable_linear_acceleration_vrf();
  linear_acceleration_vrf->set_x(imu_data.fb[0]);
  linear_acceleration_vrf->set_y(imu_data.fb[1]);
  linear_acceleration_vrf->set_z(imu_data.fb[2]);

  // set angular velocity   设置角速度
  Eigen::Vector3d orig_angular_velocity(imu_data.wibb[0], imu_data.wibb[1],
                                        imu_data.wibb[2]);
  Eigen::Vector3d vec_angular_velocity =
      quaternion.toRotationMatrix() * orig_angular_velocity;
  jmc_auto::common::Point3D* angular_velocity =
      posepb_loc->mutable_angular_velocity();
  angular_velocity->set_x(vec_angular_velocity(0));
  angular_velocity->set_y(vec_angular_velocity(1));
  angular_velocity->set_z(vec_angular_velocity(2));

  jmc_auto::common::Point3D* angular_velocity_vrf =
      posepb_loc->mutable_angular_velocity_vrf();
  angular_velocity_vrf->set_x(imu_data.wibb[0]);
  angular_velocity_vrf->set_y(imu_data.wibb[1]);
  angular_velocity_vrf->set_z(imu_data.wibb[2]);

  integ_localization_mutex_.lock();
  integ_localization_list_.push_back(LocalizationResult(
      LocalizationMeasureState(static_cast<int>(state)), integ_localization));
  if (integ_localization_list_.size() > integ_localization_list_max_size_) {
    integ_localization_list_.pop_front();
  }
  integ_localization_mutex_.unlock();

  InsPva integ_sins_pva;
  double covariance[9][9];
  integ_process_->GetResult(&state, &integ_sins_pva, covariance);  //将ins_pva拷给integ_sins_pva，得到融合后sins_pva协方差结果及返回状态(状态等于上面integstate值)

  // update republish
  republish_process_->IntegPvaProcess(integ_sins_pva);  //将integ_sins_pva消息值放进integ_pva队列中

  if (state != IntegState::NOT_INIT) {
    // pass result of integration localization to lidar process module
    if (enable_lidar_localization_
        && state != IntegState::NOT_STABLE) {
      lidar_process_->IntegPvaProcess(integ_sins_pva);  //将integ_sins_pva值传给激光雷达位置预测器
    }

    if (!is_use_gnss_bestpose_) {
      // pass localization result to gnss process module
      gnss_process_->IntegSinsPvaProcess(integ_sins_pva, covariance); //将sins_pva值传递给gnss解算器，进行gnss 经纬度、高度、线速度、姿态欧拉角的数据更新
    }
  }
  return;
}

void LocalizationIntegImpl::RawObservationProcess(
    const drivers::gnss::EpochObservation& raw_obs_msg) {
  if (is_use_gnss_bestpose_) {
    return;
  }

  // push process function to queue
  gnss_function_queue_mutex_.lock();
  gnss_function_queue_.push(std::function<void()>(std::bind(
      &LocalizationIntegImpl::RawObservationProcessImpl, this, raw_obs_msg)));
  gnss_function_signal_.notify_one();
  gnss_function_queue_mutex_.unlock();

  return;
}

void LocalizationIntegImpl::RawEphemerisProcess(
    const drivers::gnss::GnssEphemeris& gnss_orbit_msg) {
  if (is_use_gnss_bestpose_) {
    return;
  }

  // push process function to queue
  gnss_function_queue_mutex_.lock();
  gnss_function_queue_.push(std::function<void()>(std::bind(
      &LocalizationIntegImpl::RawEphemerisProcessImpl, this, gnss_orbit_msg)));
  gnss_function_signal_.notify_one();
  gnss_function_queue_mutex_.unlock();

  return;
}

void LocalizationIntegImpl::GnssBestPoseProcess(
    const drivers::gnss::GnssBestPose& bestgnsspos_msg) {
  if (!is_use_gnss_bestpose_) {
    return;
  }

  // push process function to queue
  gnss_function_queue_mutex_.lock();
  gnss_function_queue_.push(std::function<void()>(std::bind(
      &LocalizationIntegImpl::GnssBestPoseProcessImpl, this, bestgnsspos_msg)));
  gnss_function_signal_.notify_one();
  gnss_function_queue_mutex_.unlock();

  return;
}

void LocalizationIntegImpl::GnssHeadingProcess(
    const drivers::gnss::Heading& gnssheading_msg) {
  gnss_heading_function_queue_mutex_.lock();
  gnss_heading_function_queue_.push(std::function<void()>(std::bind(
      &LocalizationIntegImpl::GnssHeadingProcessImpl, this, gnssheading_msg)));
  gnss_heading_function_signal_.notify_one();
  gnss_heading_function_queue_mutex_.unlock();
  return;
}

void LocalizationIntegImpl::GnssHeadingThreadLoop() {
  AINFO << "Started gnss process thread";
  while (keep_gnss_heading_running_.load()) {
    {
      std::unique_lock<std::mutex> lock(gnss_heading_function_queue_mutex_);
      size_t size = gnss_heading_function_queue_.size();
      while (size > gnss_heading_queue_max_size_) {
        gnss_heading_function_queue_.pop();
        --size;
      }
      if (gnss_heading_function_queue_.size() == 0) {
        gnss_heading_function_signal_.wait(lock);
        continue;
      }
    }

    std::function<void()> gnss_heading_func;
    int waiting_num = 0;
    {
      std::unique_lock<std::mutex> lock(gnss_heading_function_queue_mutex_);
      gnss_heading_func = gnss_heading_function_queue_.front();
      gnss_heading_function_queue_.pop();
      waiting_num = gnss_heading_function_queue_.size();
    }

    if (waiting_num > 2) {
      AWARN << waiting_num << " gnss_heading function are waiting to process.";
    }
    gnss_heading_func();
  }
  AINFO << "Exited gnss_heading process thread";
  return;
}

void LocalizationIntegImpl::GnssHeadingProcessImpl(
    const drivers::gnss::Heading& gnssheading_msg) {
  MeasureData measure;
  int heading_status = 0;
  if (republish_process_->GnssHeadingProcess(gnssheading_msg, &measure,
                                             &heading_status)) {
    integ_process_->MeasureDataProcess(measure);
    LocalizationEstimate heading_localization;
    TransferHeadingMeasureToLocalization(measure, &heading_localization);
    heading_localization_mutex_.lock();
    heading_localization_list_.push_back(
        LocalizationResult(LocalizationMeasureState::OK, heading_localization));
    if (heading_localization_list_.size() > heading_localization_list_max_size_) {
      heading_localization_list_.pop_front();
    }
    heading_localization_mutex_.unlock();
  }
  return;
}

void LocalizationIntegImpl::TransferHeadingMeasureToLocalization(
    const MeasureData& measure, LocalizationEstimate *localization){
    CHECK_NOTNULL(localization);
    jmc_auto::common::Header* headerpb = localization->mutable_header();
    jmc_auto::localization::Pose* posepb = localization->mutable_pose();
    double timestamp = measure.time;
    localization->set_measurement_time(timestamp);
    headerpb->set_timestamp_sec(Clock::NowInSeconds());
    jmc_auto::common::Point3D *eulerangles = posepb->mutable_euler_angles();
    eulerangles->set_z(measure.gnss_att.yaw);
    return;
    }

void LocalizationIntegImpl::GnssThreadLoop() {
  AINFO << "Started gnss process thread";
  while (keep_gnss_running_.load()) {
    {
      std::unique_lock<std::mutex> lock(gnss_function_queue_mutex_);
      size_t size = gnss_function_queue_.size();
      while (size > gnss_queue_max_size_) {
        gnss_function_queue_.pop();
        --size;
      }
      if (gnss_function_queue_.size() == 0) {
        gnss_function_signal_.wait(lock);
        continue;
      }
    }

    std::function<void()> gnss_func;
    int waiting_num = 0;
    {
      std::unique_lock<std::mutex> lock(gnss_function_queue_mutex_);
      gnss_func = gnss_function_queue_.front();
      gnss_function_queue_.pop();
      waiting_num = gnss_function_queue_.size();
    }

    if (waiting_num > 2) {
      AWARN << waiting_num << " gnss function are waiting to process.";
    }

    gnss_func();
  }
  AINFO << "Exited gnss process thread";
  return;
}

void LocalizationIntegImpl::RawObservationProcessImpl(
    const drivers::gnss::EpochObservation& raw_obs_msg) {
  gnss_process_->RawObservationProcess(raw_obs_msg);  //得到移动接收机通过原始观测数据解算出gnss_pnt_result_的位置和线速度以及方差，并返回定位测量状态OK

  MeasureData gnss_measure;
  LocalizationMeasureState state = gnss_process_->GetResult(&gnss_measure); //将gnsspntresult值转换为融合后gnss测量值，position坐标系为地理坐标系WGS-84，线速度坐标系为ENU坐标系

  MeasureData measure;
  if (state == LocalizationMeasureState::OK
      || state == LocalizationMeasureState::VALID) {
    republish_process_->GnssLocalProcess(gnss_measure, &measure);  //将gnss测量值中地球坐标系的position转换为大地坐标系的位置，并且初始化线速度发给sins，并查看航向角偏差
    integ_process_->MeasureDataProcess(measure);  //将测量数据放进队列中
  }

  LocalizationEstimate gnss_localization;
  TransferGnssMeasureToLocalization(measure, &gnss_localization); //将以大地坐标系为位置转换为以utm为坐标系的位置和速度，放进gnss_localization中

  gnss_localization_mutex_.lock();
  gnss_localization_list_.push_back(
      LocalizationResult(state, gnss_localization));
  if (gnss_localization_list_.size() > gnss_localization_list_max_size_) {
    gnss_localization_list_.pop_front();
  }
  gnss_localization_mutex_.unlock();
  return;
}

void LocalizationIntegImpl::RawEphemerisProcessImpl(
    const drivers::gnss::GnssEphemeris& gnss_orbit_msg) {
  gnss_process_->RawEphemerisProcess(gnss_orbit_msg);
  return;
}

void LocalizationIntegImpl::GnssBestPoseProcessImpl(
    const drivers::gnss::GnssBestPose& bestgnsspos_msg) {
  MeasureData measure;
  
  //将bestgnsspos_msg全局坐标系的值，转为ENU坐标的经纬度值，放进measure中
  if (republish_process_->NovatelBestgnssposProcess(
      bestgnsspos_msg, &measure)) {
    integ_process_->MeasureDataProcess(measure); //将测量值放进测量数据队列中

    LocalizationEstimate gnss_localization;
    TransferGnssMeasureToLocalization(measure, &gnss_localization);  //将GNSS测量值转换为utm坐标系的position和orientation值，放进gnss_localization中
    
    if (debug_log_flag_) {
    AINFO << std::setprecision(16)
          << "MeasureDataRepublish Tranfer utm coordinate Debug Log: bestgnsspos msg: "
          << "[time:" << gnss_localization.header().timestamp_sec() << "]"
          << "[x:" << gnss_localization.pose().position().x() << "]"
          << "[y:" << gnss_localization.pose().position().y() << "]"
          << "[z:" << gnss_localization.pose().position().z() << "]"
          << "[std_x:" << gnss_localization.uncertainty().position_std_dev().x() << "]"
          << "[std_y:" << gnss_localization.uncertainty().position_std_dev().y() << "]"
          << "[std_z:" << gnss_localization.uncertainty().position_std_dev().z() << "]";
  }
    gnss_localization_mutex_.lock();
    gnss_localization_list_.push_back(
        LocalizationResult(LocalizationMeasureState::OK, gnss_localization));
    if (gnss_localization_list_.size() > gnss_localization_list_max_size_) {
      gnss_localization_list_.pop_front();
    }
    gnss_localization_mutex_.unlock();
  }
  return;
}

void LocalizationIntegImpl::TransferGnssMeasureToLocalization(
    const MeasureData& measure, LocalizationEstimate *localization) {
  CHECK_NOTNULL(localization);

  jmc_auto::common::Header* headerpb = localization->mutable_header();
  jmc_auto::localization::Pose* posepb = localization->mutable_pose();

  double timestamp = measure.time;
  localization->set_measurement_time(timestamp);
  headerpb->set_timestamp_sec(timestamp);

  UTMCoor utm_xy;
  LatlonToUtmXY(measure.gnss_pos.longitude,
                  measure.gnss_pos.latitude,
                  &utm_xy);

  jmc_auto::common::PointENU* position = posepb->mutable_position();
  position->set_x(utm_xy.x);
  position->set_y(utm_xy.y);
  position->set_z(measure.gnss_pos.height);

  jmc_auto::common::Quaternion* quaternion = posepb->mutable_orientation();
  quaternion->set_qx(0.0);
  quaternion->set_qy(0.0);
  quaternion->set_qz(0.0);
  quaternion->set_qw(1.0);

  jmc_auto::localization::Uncertainty* uncertainty =
      localization->mutable_uncertainty();

  jmc_auto::common::Point3D* position_std_dev =
      uncertainty->mutable_position_std_dev();
  position_std_dev->set_x(-1.0);
  position_std_dev->set_y(-1.0);
  position_std_dev->set_z(-1.0);

  if (measure.is_have_variance) {
    position_std_dev->set_x(measure.variance[0][0]);
    position_std_dev->set_y(measure.variance[1][1]);
    position_std_dev->set_z(measure.variance[2][2]);
  }

  jmc_auto::common::Point3D* orientation_std_dev =
      uncertainty->mutable_orientation_std_dev();
  orientation_std_dev->set_x(-1.0);
  orientation_std_dev->set_y(-1.0);
  orientation_std_dev->set_z(-1.0);

  return;
}

void LocalizationIntegImpl::GetLastestLidarLocalization(
    LocalizationMeasureState *state,
    LocalizationEstimate *lidar_localization) {
  CHECK_NOTNULL(state);
  CHECK_NOTNULL(lidar_localization);

  lidar_localization_mutex_.lock();
  if (lidar_localization_list_.size()) {
    *state = lidar_localization_list_.front().state();
    *lidar_localization = lidar_localization_list_.front().localization();
    lidar_localization_list_.clear();
  } else {
    *state = LocalizationMeasureState::NOT_VALID;
  }
  lidar_localization_mutex_.unlock();
  return;
}

void LocalizationIntegImpl::GetLastestIntegLocalization(
    LocalizationMeasureState *state,
    LocalizationEstimate *integ_localization) {
  CHECK_NOTNULL(state);
  CHECK_NOTNULL(integ_localization);

  integ_localization_mutex_.lock();
  if (integ_localization_list_.size()) {
    *state = integ_localization_list_.front().state();
    *integ_localization = integ_localization_list_.front().localization();
    integ_localization_list_.clear();
  } else {
    *state = LocalizationMeasureState::NOT_VALID;
  }
  integ_localization_mutex_.unlock();
  return;
}

void LocalizationIntegImpl::GetLastestGnssLocalization(
    LocalizationMeasureState *state,
    LocalizationEstimate *gnss_localization) {
  CHECK_NOTNULL(state);
  CHECK_NOTNULL(gnss_localization);

  gnss_localization_mutex_.lock();
  if (gnss_localization_list_.size()) {
    *state = gnss_localization_list_.front().state();
    *gnss_localization = gnss_localization_list_.front().localization();
    gnss_localization_list_.clear();
  } else {
    *state = LocalizationMeasureState::NOT_VALID;
  }
  gnss_localization_mutex_.unlock();
  return;
}

void LocalizationIntegImpl::GetLastestHeadingLocalization(
    LocalizationMeasureState *state,
    LocalizationEstimate *heading_localization) {
  CHECK_NOTNULL(state);
  CHECK_NOTNULL(heading_localization);

  heading_localization_mutex_.lock();
  if (heading_localization_list_.size()) {
    *state = heading_localization_list_.front().state();
    *heading_localization = heading_localization_list_.front().localization();
    heading_localization_list_.clear();
  } else {
    *state = LocalizationMeasureState::NOT_VALID;
  }
  heading_localization_mutex_.unlock();
  return;
}

void LocalizationIntegImpl::GetLidarLocalizationList(
    std::list<LocalizationResult> *results) {
  CHECK_NOTNULL(results);

  lidar_localization_mutex_.lock();
  *results = lidar_localization_list_;
  lidar_localization_list_.clear();
  lidar_localization_mutex_.unlock();
}

void LocalizationIntegImpl::GetIntegLocalizationList(
    std::list<LocalizationResult> *results) {
  CHECK_NOTNULL(results);

  integ_localization_mutex_.lock();
  *results = integ_localization_list_;
  integ_localization_list_.clear();
  integ_localization_mutex_.unlock();
}

void LocalizationIntegImpl::GetGnssLocalizationList(
    std::list<LocalizationResult> *results) {
  CHECK_NOTNULL(results);

  gnss_localization_mutex_.lock();
  *results = gnss_localization_list_;
  gnss_localization_list_.clear();
  gnss_localization_mutex_.unlock();
  return;
}

void LocalizationIntegImpl::GetHeadingLocalizationList(
    std::list<LocalizationResult> *results) {
  CHECK_NOTNULL(results);

  heading_localization_mutex_.lock();
  *results = heading_localization_list_;
  heading_localization_list_.clear();
  heading_localization_mutex_.unlock();
  return;
}

}  // namespace msf
}  // namespace localization
}  // namespace jmc_auto
