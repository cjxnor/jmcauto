#ifndef MODULES_LOCALIZATION_RTK_RTK_LOCALIZATION_H_
#define MODULES_LOCALIZATION_RTK_RTK_LOCALIZATION_H_

#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "ros/include/ros/ros.h"
#include "glog/logging.h"
#include "gtest/gtest_prod.h"
#include "modules/common/monitor/monitor.h"
#include "modules/common/status/status.h"
#include "modules/localization/localization_base.h"
#include "modules/localization/proto/gps.pb.h"
#include "modules/localization/proto/imu.pb.h"
#include "modules/localization/proto/localization.pb.h"

/**
 * @namespace jmc_auto::localization
 * @brief jmc_auto::localization
 */
namespace jmc_auto {
namespace localization {

/**
 * @class RTKLocalization
 *
 * @brief generate localization info based on RTK
 */
class RTKLocalization : public LocalizationBase {
 public:
  RTKLocalization(); 
  virtual ~RTKLocalization() = default;

  /**
   * @brief module start function
   * @return start status
   */
  jmc_auto::common::Status Start() override; //继承了localzationbase纯虚函数的接口，实现必须被重写(通过使用override避免一不小心没被重写)

  /**
   * @brief module stop function
   * @return stop status
   */
  jmc_auto::common::Status Stop() override;//继承了localzationbase纯虚函数的接口，实现必须被重写(通过使用override避免一不小心没被重写)


 private:
  void OnTimer(const ros::TimerEvent &event);
  void PublishLocalization();
  void RunWatchDog();

  void PrepareLocalizationMsg(LocalizationEstimate *localization);
  void ComposeLocalizationMsg(const ::jmc_auto::localization::Gps &gps,
                              const ::jmc_auto::localization::Imu &imu,
                              LocalizationEstimate *localization);
  bool FindMatchingIMU(const double gps_timestamp_sec, Imu *imu_msg);
  void InterpolateIMU(const Imu &imu1, const Imu &imu2,
                      const double timestamp_sec, Imu *msgbuf);
  template <class T>
  T InterpolateXYZ(const T &p1, const T &p2, const double &frac1);

 private:
  ros::Timer timer_;
  jmc_auto::common::monitor::Monitor monitor_;
  const std::vector<double> map_offset_;
  double last_received_timestamp_sec_ = 0.0;
  double last_reported_timestamp_sec_ = 0.0;
  bool service_started_ = false;

//   FRIEND_TEST(RTKLocalizationTest, InterpolateIMU);
//   FRIEND_TEST(RTKLocalizationTest, ComposeLocalizationMsg);
};

}  // namespace localization
}  // namespace jmc_auto

#endif  // MODULES_LOCALIZATION_RTK_RTK_LOCALIZATION_H_
