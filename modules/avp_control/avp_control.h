
#ifndef MODULES_AVP_CONTROL_CONTROL_H_
#define MODULES_AVP_CONTROL_CONTROL_H_

#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include "modules/canbus/proto/chassis.pb.h"
#include "modules/common/monitor_log/monitor_log_buffer.h"
#include "modules/avp_control/proto/avp_control_cmd.pb.h"
#include "modules/avp_control/proto/avp_control_conf.pb.h"
#include "modules/avp_control/proto/pad_msg.pb.h"
#include "modules/planning/proto/planning.pb.h"
#include "modules/common/jmc_auto_app.h"
#include "modules/common/util/util.h"
#include "modules/avp_control/controller/controller_agent.h"

/**
 * @namespace jmc_auto::avp_control
 * @brief jmc_auto::avp_control
 */
namespace jmc_auto {
namespace avp_control {

/**
 * @class Avp_Control
 *
 * @brief Avp_control module main class, it processes localization, chasiss, and
 * pad data to compute acceleration and steer torque values.
 */
class Control : public jmc_auto::common::JmcAutoApp {
  friend class ControlTestBase;

 public:
  Avp_Control()
      : monitor_logger_(jmc_auto::common::monitor::MonitorMessageItem::AVP_CONTROL) {}

  /**
   * @brief module name
   */
  std::string Name() const override;

  /**
   * @brief module initialization function
   * @return initialization status
   */
  jmc_auto::common::Status Init() override;

  /**
   * @brief module start function
   * @return start status
   */
  jmc_auto::common::Status Start() override;

  /**
   * @brief module stop function
   */
  void Stop() override;

  /**
   * @brief destructor
   */
  virtual ~Avp_Control() = default;

 private:
  // Upon receiving pad message
  void OnPad(const jmc_auto::avp_control::PadMessage &pad);
  // Upon receiving monitor message
  void OnMonitor(
      const jmc_auto::common::monitor::MonitorMessage &monitor_message);
  // Watch dog timer
  void OnTimer(const ros::TimerEvent &);
  common::Status ProduceControlCommand(ControlCommand *control_command);
  common::Status CheckInput();
  common::Status CheckTimestamp();
  common::Status CheckPad();
  void SendCmd(AvpControlCommand *control_command);
 private:
  double init_time_ = 0.0;
  localization::LocalizationEstimate localization_;
  canbus::Chassis chassis_;
  planning::ADCTrajectory trajectory_;
  PadMessage pad_msg_;
  ControllerAgent controller_agent_;
  ControlConf control_conf_;
  jmc_auto::common::monitor::MonitorLogger monitor_logger_;
  bool estop_ = false;
  std::string estop_reason_;
  bool pad_received_ = false;
  ros::Timer timer_;
};

}  // namespace avp_control
}  // namespace jmc_auto

#endif  // MODULES_CONTROL_CONTROL_H_
