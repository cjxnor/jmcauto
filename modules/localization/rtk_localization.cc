#include "rtk_localization.h"

#include "modules/common/adapters/adapter_manager.h"
#include "modules/common/math/quaternion.h"
#include "modules/common/time/time.h"
#include "modules/localization/common/localization_gflags.h"

namespace jmc_auto {
namespace localization {

using ::Eigen::Vector3d;
using ::jmc_auto::common::adapter::AdapterManager;
using ::jmc_auto::common::adapter::ImuAdapter;
using ::jmc_auto::common::monitor::MonitorMessageItem;
using ::jmc_auto::common::Status;
using ::jmc_auto::common::time::Clock;

LocalizationBase* LocalizationBase::create_RTKLocalization() {
    return new RTKLocalization();
}

//下面为构造函数，构造函数只是对对象进行初始化，并且有系统自动执行一次。“：“表示赋值，设置定位消息监测、地图偏移量为0
RTKLocalization::RTKLocalization()
    : monitor_(MonitorMessageItem::LOCALIZATION),
      map_offset_{FLAGS_map_offset_x, FLAGS_map_offset_y, FLAGS_map_offset_z} {} //flags将gflags.cc中设定的地图偏移量值赋值初始化

//启动RTK定位，检查是否从IMU、GPS中读取到消息，如果读取到说明启动状态OK
Status RTKLocalization::Start() {
  AdapterManager::Init(FLAGS_rtk_adapter_config_file); //此函数操作为是否从RTK适配器配置中解析到消息

  // start ROS timer, one-shot = false, auto-start = true
  const double duration = 1.0 / FLAGS_localization_publish_freq; //持续时间0.01s
  timer_ = AdapterManager::CreateTimer(ros::Duration(duration),
                                       &RTKLocalization::OnTimer, this);
  jmc_auto::common::monitor::MonitorBuffer buffer(&monitor_); //定义监视器的缓冲区
  if (!AdapterManager::GetGps()) {
    buffer.ERROR() << "GPS input not initialized. Check file "
                   << FLAGS_rtk_adapter_config_file; //没有得到GPS消息，缓冲区报错检查GPS文件
    buffer.PrintLog();//打印LOG日志
    return Status(jmc_auto::common::LOCALIZATION_ERROR, "no GPS adapter");
  }
  if (!AdapterManager::GetImu()) {
    buffer.ERROR("IMU input not initialized. Check your adapter.conf file!");
    buffer.PrintLog();
    return Status(jmc_auto::common::LOCALIZATION_ERROR, "no IMU adapter");
  }
  return Status::OK();
}
//RTK定位结束、时间关闭
Status RTKLocalization::Stop() {
  timer_.stop();
  return Status::OK();
}

void RTKLocalization::OnTimer(const ros::TimerEvent &event) {
  double time_delay = jmc_auto::common::time::ToSecond(Clock::Now()) -
                      last_received_timestamp_sec_; //时间延迟=现在的时间-上一次接收到的时间戳（以秒为单位）
  jmc_auto::common::monitor::MonitorBuffer buffer(&monitor_);
  if (FLAGS_enable_gps_timestamp &&
      time_delay > FLAGS_gps_time_delay_tolerance) {
    buffer.ERROR() << "GPS message time delay: " << time_delay;
    buffer.PrintLog();
  }
//判断当前GPS的时间戳是否有延迟，没有则获取当前接收到的消息
  // Take a snapshot of the current received messages.
  AdapterManager::Observe();
//判断当前得到的消息是否为空，如果为空，是缓冲区数据为空还是本身服务器是否启动
    if (AdapterManager::GetGps()->Empty()) {
        AERROR << "GPS message buffer is empty.";
        if (service_started_) {
         buffer.ERROR("GPS message buffer is empty.");
       }
      return;
      }
  if (AdapterManager::GetImu()->Empty()) {
    AERROR << "IMU message buffer is empty.";
    if (service_started_) {
      buffer.ERROR("IMU message buffer is empty.");
    }
    return;
  }
  //if (AdapterManager::GetGps()->Empty()) {
    //  AERROR << "GPS message buffer is empty.";
      //if (service_started_) {
       //buffer.ERROR("GPS message buffer is empty.");
      //}
     //return;
  // }

  // publish localization messages
  PublishLocalization(); //发布定位消息初始化（构造函数初始化）
  service_started_ = true; //启动服务

  // watch dog
  RunWatchDog(); //运行看门狗

  last_received_timestamp_sec_ = jmc_auto::common::time::ToSecond(Clock::Now()); //然后再更新这次接收的消息时间戳，作为下次接收到消息的上一次时间。
}
//内插法公式
template <class T>
T RTKLocalization::InterpolateXYZ(const T &p1, const T &p2,
                                  const double &frac1) {
  T p;
  double frac2 = 1.0 - frac1;
  if (p1.has_x() && !std::isnan(p1.x()) && p2.has_x() && !std::isnan(p2.x())) {
    p.set_x(p1.x() * frac2 + p2.x() * frac1);
  }
  if (p1.has_y() && !std::isnan(p1.y()) && p2.has_y() && !std::isnan(p2.y())) {
    p.set_y(p1.y() * frac2 + p2.y() * frac1);
  }
  if (p1.has_z() && !std::isnan(p1.z()) && p2.has_z() && !std::isnan(p2.z())) {
    p.set_z(p1.z() * frac2 + p2.z() * frac1);
  }
  return p;
}

bool RTKLocalization::FindMatchingIMU(const double gps_timestamp_sec,
                                      Imu *imu_msg) {
  bool success = false;

  auto *imu_adapter = AdapterManager::GetImu(); //定义一个无参的构造函数，从适配器中得到IMU消息
  if (imu_adapter->Empty()) {
    AERROR << "[FindMatchingIMU]: Cannot find Matching IMU. "
           << "IMU message Queue is empty! GPS timestamp[" << gps_timestamp_sec
           << "]";
    return success;
  }
//扫描缓冲区，找到第一个比给的时间戳更新的IMU消息
  // scan imu buffer, find first imu message that is newer than the given
  // timestamp
  ImuAdapter::Iterator imu_it = imu_adapter->begin();
  for (; imu_it != imu_adapter->end(); ++imu_it) {
    if ((*imu_it)->header().timestamp_sec() - gps_timestamp_sec >
        FLAGS_timestamp_sec_tolerance) {
      break;
    }
  }

  success = true;
//如果找到的那个IMU数据不是最后一个，也不是第一个头，则说明是正常的数据
  if (imu_it != imu_adapter->end()) {  // found one
    if (imu_it == imu_adapter->begin()) {
      AERROR << "[FindMatchingIMU]: IMU queue too short or request too old. "
             << "Oldest timestamp["
             << imu_adapter->GetOldestObserved().header().timestamp_sec()
             << "], Newest timestamp["
             << imu_adapter->GetLatestObserved().header().timestamp_sec()
             << "], GPS timestamp[" << gps_timestamp_sec << "]";
      *imu_msg = imu_adapter->GetOldestObserved();  // the oldest imu
    } else {
      // here is the normal case
      auto imu_it_1 = imu_it;
      imu_it_1--; //当前找到的那个数据的前一个数据
      InterpolateIMU(**imu_it_1, **imu_it, gps_timestamp_sec, imu_msg);
    }
  } else {
    // give the newest imu, without extrapolation
    *imu_msg = imu_adapter->GetLatestObserved(); //如果找到的那个最新的IMU消息是最后一个消息，就不用内插，直接匹配当前IMU时间戳与GPS时间戳的差值

    if (fabs(imu_msg->header().timestamp_sec() - gps_timestamp_sec) >
        FLAGS_report_gps_imu_time_diff_threshold) {
      // 20ms threshold to report error
      AERROR << "[FindMatchingIMU]: Cannot find Matching IMU. "
             << "IMU messages too old"
             << "Newest timestamp["
             << imu_adapter->GetLatestObserved().header().timestamp_sec()
             << "], GPS timestamp[" << gps_timestamp_sec << "]";
    }
  }

  return success;
}

void RTKLocalization::InterpolateIMU(const Imu &imu1, const Imu &imu2,
                                     const double timestamp_sec, Imu *imu_msg) {
  if (timestamp_sec - imu1.header().timestamp_sec() <
      FLAGS_timestamp_sec_tolerance) {
    AERROR << "[InterpolateIMU]: the given time stamp[" << timestamp_sec
           << "] is older than the 1st message["
           << imu1.header().timestamp_sec() << "]";
    *imu_msg = imu1;
  } else if (timestamp_sec - imu2.header().timestamp_sec() >
             FLAGS_timestamp_sec_tolerance) {
    AERROR << "[InterpolateIMU]: the given time stamp[" << timestamp_sec
           << "] is newer than the 2nd message["
           << imu2.header().timestamp_sec() << "]";
    *imu_msg = imu1;
  } else {
    *imu_msg = imu1;
    imu_msg->mutable_header()->set_timestamp_sec(timestamp_sec);

    if (imu1.has_header() && imu1.header().has_timestamp_sec() &&
        imu2.has_header() && imu2.header().has_timestamp_sec()) {
      double time_diff =
          imu2.header().timestamp_sec() - imu1.header().timestamp_sec();
      if (fabs(time_diff) >= 0.001) {
        double frac1 =
            (timestamp_sec - imu1.header().timestamp_sec()) / time_diff;

        if (imu1.has_imu() && imu1.imu().has_angular_velocity() &&
            imu2.has_imu() && imu2.imu().has_angular_velocity()) {
          auto val = InterpolateXYZ(imu1.imu().angular_velocity(),
                                    imu2.imu().angular_velocity(), frac1);
          imu_msg->mutable_imu()->mutable_angular_velocity()->CopyFrom(val);
        }

        if (imu1.has_imu() && imu1.imu().has_linear_acceleration() &&
            imu2.has_imu() && imu2.imu().has_linear_acceleration()) {
          auto val = InterpolateXYZ(imu1.imu().linear_acceleration(),
                                    imu2.imu().linear_acceleration(), frac1);
          imu_msg->mutable_imu()->mutable_linear_acceleration()->CopyFrom(val);
        }
      }
    }
  }
}

void RTKLocalization::PrepareLocalizationMsg(
    LocalizationEstimate *localization) {
  const auto &gps_msg = AdapterManager::GetGps()->GetLatestObserved();//得到最新的GPS消息

  bool imu_valid = true;
  Imu imu_msg;
  //然后拿当前最新GPS消息下，找到匹配的IMU消息。然后在是否要内插纠正IMU消息的情况，去找匹配的IMU。如果没有找到匹配的消息，说明IMU消息无效；如果找到，则获得最新的IMU消息
  if (FLAGS_enable_gps_imu_interprolate) {
    // find the matching gps and imu message
    double gps_time_stamp = gps_msg.header().timestamp_sec(); //GPS消息的时间作为GPS时间戳
    if (!FindMatchingIMU(gps_time_stamp, &imu_msg)) {
      imu_valid = false;
    }
  } else {
    imu_msg = AdapterManager::GetImu()->GetLatestObserved(); //如果不用内插imu纠正，就直接获取
  }

  if (imu_valid &&
      fabs(gps_msg.header().timestamp_sec() - imu_msg.header().timestamp_sec() >
           FLAGS_gps_imu_timestamp_sec_diff_tolerance)) {
    // not the same time stamp, 20ms threshold  imu与GPS的时间戳不是相同时间戳，超过时间戳范围
    AERROR << "[PrepareLocalizationMsg]: time stamp of GPS["
           << gps_msg.header().timestamp_sec()
           << "] is different from timestamp of IMU["
           << imu_msg.header().timestamp_sec() << "]";
  }

  ComposeLocalizationMsg(gps_msg, imu_msg, localization);
}

void RTKLocalization::ComposeLocalizationMsg(
    const ::jmc_auto::localization::Gps &gps_msg,
    const ::jmc_auto::localization::Imu &imu_msg,
    LocalizationEstimate *localization) {
  localization->Clear(); //清空定位，初始化

  // header 填充定位的头
  AdapterManager::FillLocalizationHeader(FLAGS_localization_module_name,
                                         localization->mutable_header());
  if (FLAGS_enable_gps_timestamp) {
    // copy time stamp, do NOT use Clock::Now()
    localization->mutable_header()->set_timestamp_sec(
        gps_msg.header().timestamp_sec());
   // ROS_INFO_STREAM("gps_msg timestamp:\n" <<gps_msg.header().timestamp_sec());
    //ROS_INFO_STREAM("localization timestamp:\n" <<localization->mutable_header()->timestamp_sec());
  }

  // combine gps and imu
  auto mutable_pose = localization->mutable_pose();
  if (gps_msg.has_localization()) {
    const auto &pose = gps_msg.localization();

    if (pose.has_position()) {
      // position
      // world frame -> map frame 世界坐标系到地图坐标系（将世界的位置-地图偏移量）
      mutable_pose->mutable_position()->set_x(pose.position().x() -
                                              map_offset_[0]);
      mutable_pose->mutable_position()->set_y(pose.position().y() -
                                              map_offset_[1]);
      mutable_pose->mutable_position()->set_z(pose.position().z() -
                                              map_offset_[2]);
    }

    // orientation 设置航向
    if (pose.has_orientation()) {
      mutable_pose->mutable_orientation()->CopyFrom(pose.orientation());
      double heading = ::jmc_auto::common::math::QuaternionToHeading(
          pose.orientation().qw(), pose.orientation().qx(),
          pose.orientation().qy(), pose.orientation().qz());
      mutable_pose->set_heading(heading);
    }
    // linear velocity
    if (pose.has_linear_velocity()) {
      mutable_pose->mutable_linear_velocity()->CopyFrom(pose.linear_velocity());
    }
  }

  if (imu_msg.has_imu()) {
    const auto &imu = imu_msg.imu();
    // linear acceleration
    if (imu.has_linear_acceleration()) {
      if (FLAGS_enable_map_reference_unify) {
        if (localization->pose().has_orientation()) {
          // linear_acceleration: 以地图参考为统一坐标
          // convert from vehicle reference to map reference 将车辆坐标系转为地图参考
          Vector3d orig(imu.linear_acceleration().x(),
                        imu.linear_acceleration().y(),
                        imu.linear_acceleration().z()); //原始的IMU线加速度
          Vector3d vec = ::jmc_auto::common::math::QuaternionRotate(
              localization->pose().orientation(), orig); //将原始的IMU线加速进行四元数旋转
          mutable_pose->mutable_linear_acceleration()->set_x(vec[0]);
          mutable_pose->mutable_linear_acceleration()->set_y(vec[1]);
          mutable_pose->mutable_linear_acceleration()->set_z(vec[2]);

          // linear_acceleration_vfr
          mutable_pose->mutable_linear_acceleration_vrf()->CopyFrom(
              imu.linear_acceleration());

        } else {
          AERROR << "[PrepareLocalizationMsg]: "
                 << "fail to convert linear_acceleration";
        }
      } else {
        mutable_pose->mutable_linear_acceleration()->CopyFrom(
            imu.linear_acceleration());
      }
    }

    // angular velocity
    if (imu.has_angular_velocity()) {
      if (FLAGS_enable_map_reference_unify) {
        if (localization->pose().has_orientation()) {
          // angular_velocity:
          // convert from vehicle reference to map reference
          Vector3d orig(imu.angular_velocity().x(), imu.angular_velocity().y(),
                        imu.angular_velocity().z());
          Vector3d vec = ::jmc_auto::common::math::QuaternionRotate(
              localization->pose().orientation(), orig);
          mutable_pose->mutable_angular_velocity()->set_x(vec[0]);
          mutable_pose->mutable_angular_velocity()->set_y(vec[1]);
          mutable_pose->mutable_angular_velocity()->set_z(vec[2]);

          // angular_velocity_vf
          mutable_pose->mutable_angular_velocity_vrf()->CopyFrom(
              imu.angular_velocity());
        } else {
          AERROR << "[PrepareLocalizationMsg]: "
                 << "fail to convert angular_velocity";
        }
      } else {
        mutable_pose->mutable_angular_velocity()->CopyFrom(
            imu.angular_velocity());
      }
    }
  }

  //ROS_INFO_STREAM("After composing localization,message is:\n" <<mutable_pose->DebugString());
}

void RTKLocalization::PublishLocalization() {
  LocalizationEstimate localization;
  PrepareLocalizationMsg(&localization);

  ROS_INFO_STREAM("Estimating localization is:\n" <<localization.DebugString());
  // publish localization messages
  AdapterManager::PublishLocalization(localization);
  AINFO << "[OnTimer]: Localization message publish success!";
}

void RTKLocalization::RunWatchDog() {
  if (!FLAGS_enable_watchdog) {
    return;
  }

  bool msg_lost = false;

  jmc_auto::common::monitor::MonitorBuffer buffer(&monitor_);

  // check GPS time stamp against ROS timer  检查GPS时间戳对ROS的时间
  double gps_delay_sec =
      jmc_auto::common::time::ToSecond(Clock::Now()) -
      AdapterManager::GetGps()->GetLatestObserved().header().timestamp_sec();
  int64_t gps_delay_cycle_cnt =
      static_cast<int64_t>(gps_delay_sec * FLAGS_localization_publish_freq);
  if (FLAGS_enable_gps_timestamp &&
      (gps_delay_cycle_cnt > FLAGS_report_threshold_err_num)) {
    msg_lost = true;

    buffer.ERROR() << "Raw GPS Message Lost. GPS message is "
                   << gps_delay_cycle_cnt << " cycle " << gps_delay_sec
                   << " sec behind current time.";
    buffer.PrintLog();
  }

  // check IMU time stamp against ROS timer 检查IMU时间戳对ROS的时间
  double imu_delay_sec =
      jmc_auto::common::time::ToSecond(Clock::Now()) -
      AdapterManager::GetImu()->GetLatestObserved().header().timestamp_sec();
  int64_t imu_delay_cycle_cnt =
      static_cast<int64_t>(imu_delay_sec * FLAGS_localization_publish_freq);
  if (FLAGS_enable_gps_timestamp &&
      imu_delay_cycle_cnt > FLAGS_report_threshold_err_num) {
    msg_lost = true;

    buffer.ERROR() << "Raw GPS Message Lost. IMU message is "
                   << imu_delay_cycle_cnt << " cycle " << imu_delay_sec
                   << " sec behind current time.";
    buffer.PrintLog();
  }

  // to prevent it from beeping continuously
  if (msg_lost && (last_reported_timestamp_sec_ < 1. ||
                   jmc_auto::common::time::ToSecond(Clock::Now()) >
                       last_reported_timestamp_sec_ + 1.)) {
    AERROR << "gps/imu frame lost!";
    last_reported_timestamp_sec_ = jmc_auto::common::time::ToSecond(Clock::Now());
  }
}

}  // namespace localization
}  // namespace jmc_auto
