#ifndef CONTROL_CONTROL_H_
#define CONTROL_CONTROL_H_
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include "modules/canbus/proto/chassis.pb.h"
#include "modules/common/jmc_auto_app.h"
#include "modules/common/monitor/monitor.h"
#include "modules/common/monitor/proto/monitor.pb.h"
#include "modules/common/util/util.h"
#include "modules/control/controller/controller_agent.h"
#include "modules/control/proto/control_cmd.pb.h"
#include "modules/control/proto/control_conf.pb.h"
#include "modules/control/proto/pad_msg.pb.h"
#include "modules/planning/proto/planning.pb.h"
#include "std_msgs/String.h"

namespace jmc_auto {
namespace control {

class Control : public jmc_auto::common::JmcAutoApp {
  friend class ControlTestBase;

 public:
  Control() : monitor_(jmc_auto::common::monitor::MonitorMessageItem::CONTROL) {}
  virtual std::string Name() const;
  virtual jmc_auto::common::Status Init();
  virtual jmc_auto::common::Status Start();
  virtual void Stop();
  virtual ~Control() = default;

 private:
 void OnPad(const jmc_auto::control::PadMessage& pad);
  // Upon receiving monitor message
  void OnMonitor(const jmc_auto::common::monitor::MonitorMessage& monitor_message);
  // Watch dog timer
  void OnTimer(const ros::TimerEvent&);
  Status ProduceControlCommand(ControlCommand* control_command);
  Status CheckInput();
  Status CheckTimestamp();
  Status CheckPad();
  void Alert();
  void SendCmd(ControlCommand* control_command);

 private:
  ::jmc_auto::localization::LocalizationEstimate localization_;
  ::jmc_auto::canbus::Chassis chassis_;
  ::jmc_auto::planning::ADCTrajectory trajectory_;
  ::jmc_auto::control::PadMessage pad_msg_;
  ControllerAgent controller_agent_;
  bool estop_ = false;
  bool pad_received_ = false;

  // unsigned int status_lost_ = 0;
  // unsigned int status_sanity_check_failed_ = 0;
  // unsigned int total_status_lost_ = 0;
  // unsigned int total_status_sanity_check_failed_ = 0;

  double last_alert_timestamp_ = 0.0;
  ControlConf control_conf_;
  jmc_auto::common::monitor::Monitor monitor_;
  ros::Timer timer_;
};

}  // namespace control
}  // namespace jmc_auto

#endif  // CONTROL_CONTROL_H_
