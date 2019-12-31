#include "modules/control/control.h"
#include <string>
#include "modules/common/adapters/adapter_gflags.h"
#include "modules/common/adapters/adapter_manager.h"
#include "modules/common/log.h"
#include "modules/common/time/time.h"
#include "modules/control/common/control_gflags.h"
#include "modules/localization/proto/localization.pb.h"
#include "ros/include/std_msgs/String.h"

namespace jmc_auto {
namespace control {

using ::jmc_auto::canbus::Chassis;
using ::jmc_auto::common::ErrorCode;
using ::jmc_auto::common::Status;
using ::jmc_auto::common::adapter::AdapterManager;
using ::jmc_auto::common::monitor::MonitorMessageItem;
using ::jmc_auto::common::time::Clock;
using ::jmc_auto::localization::LocalizationEstimate;
using ::jmc_auto::planning::ADCTrajectory;

#define CHECK_PROTO(a, b)                                          \
  if (!a.has_##b()) {                                              \
    AERROR << "PB invalid! [" << #a << "] has NO [" << #b << "]!"; \
    return Status(ErrorCode::CONTROL_COMPUTE_ERROR,                \
                  #a " missing pb field:" #b);                     \
  }

std::string Control::Name() const { return FLAGS_node_name; }

Status Control::Init() 
{
  AINFO << "Control init, starting ...";
  if (!::jmc_auto::common::util::GetProtoFromFile(FLAGS_control_conf_file,&control_conf_)) 
  {
    return Status(ErrorCode::CONTROL_INIT_ERROR,"Unable to load control conf file: " + FLAGS_control_conf_file);
  }

  AINFO << "Conf file: " << FLAGS_control_conf_file << " is loaded.";

  AdapterManager::Init(FLAGS_adapter_config_path);

  jmc_auto::common::monitor::MonitorBuffer buffer(&monitor_);

  // set controller
  if (!controller_agent_.Init(&control_conf_).ok()) 
  {
    std::string error_msg = "Control init controller failed! Stopping...";
    buffer.ERROR(error_msg);
    return Status(ErrorCode::CONTROL_INIT_ERROR, error_msg);
  }

  // lock it in case for after sub, init_vehicle not ready, but msg trigger
  // come
if (!AdapterManager::GetLocalization())
  {
    AERROR << "Localization is not initialized.";
  }

  if (!AdapterManager::GetChassis()) 
  {
    AERROR << "Chassis is not initialized.";
  }

  if (!AdapterManager::GetPlanningTrajectory())
  {
    AERROR << "Planning is not initialized.";
  }
  // if (AdapterManager::GetPad())
  // {
  //   AERROR << "Pad is not initialized.";
  // }
  if (!AdapterManager::GetMonitor())
  {
    AERROR << "Monitor is not initialized.";
  }
  if (!AdapterManager::GetControlCommand())
  {
    AERROR << "ControlCommand publisher is not initialized.";
  }
  // AdapterManager::SetPadCallback(&Control::OnPad, this);
  AdapterManager::SetMonitorCallback(&Control::OnMonitor, this);

  return Status::OK();
}

Status Control::Start() 
{
  AINFO << "Control resetting vehicle state, sleeping for 1000 ms ...";
  usleep(1000 * 1000);

  // should init_vehicle first, let car enter work status, then use status msg
  // trigger control

  AINFO << "Control default driving action is " << DrivingAction_Name(control_conf_.action());
  // pad_msg_.set_action(control_conf_.action());
  timer_ = AdapterManager::CreateTimer(ros::Duration(control_conf_.control_period()), &Control::OnTimer, this);
  AINFO << "Control init done!";
  jmc_auto::common::monitor::MonitorBuffer buffer(&monitor_);
  buffer.INFO("control started");
  AINFO << "control started";
  return Status::OK();
}

// void Control::OnPad(const jmc_auto::control::PadMessage& pad) {
//   pad_msg_ = pad;
//   AINFO << "Received Pad Msg:" << pad.DebugString();

//   if (!CheckPad().ok()) {
//     AERROR << "pad message check failed!";
//   }
//   // do something according to pad message
//   if (pad_msg_.action() == ::jmc_auto::control::DrivingAction::RESET) {
//     AINFO << "Control received RESET action!";
//     estop_ = false;
//   }
//   pad_received_ = true;
// }

void Control::OnMonitor(const jmc_auto::common::monitor::MonitorMessage& monitor_message) 
{
  for (const auto& item : monitor_message.item()) 
  {
    if (item.log_level() == MonitorMessageItem::FATAL) 
    {
      estop_ = true;
    }
  }
}

Status Control::ProduceControlCommand(ControlCommand* control_command) 
{
  Status status = CheckInput();
  // check data
  if (!status.ok()) 
  {
    AERROR << "Control input data failed: " << status.error_message();
    estop_ = true;
    Alert();
  } 
  else 
  {
    Status status_ts = CheckTimestamp();
    if (!status_ts.ok()) 
    {
      AERROR << "Input messages timeout";
      estop_ = true;
      Alert();
      status = status_ts;
    }
  }

  // check estop
  estop_ = estop_ || trajectory_.estop().is_estop();

  // if planning set estop, then no control process triggered
  if (!estop_) 
  {
    if (chassis_.driving_mode() == ::jmc_auto::canbus::Chassis::COMPLETE_MANUAL) 
    {
      controller_agent_.Reset();
      AINFO << "Reset Controllers in Manual Mode";
    }

    auto debug = control_command->mutable_debug()->mutable_input_debug();
    debug->mutable_localization_header()->CopyFrom(localization_.header());
    debug->mutable_canbus_header()->CopyFrom(chassis_.header());
    debug->mutable_trajectory_header()->CopyFrom(trajectory_.header());

    Status status_compute = controller_agent_.ComputeControlCommand(
        &localization_, &chassis_, &trajectory_, control_command);

    if (!status_compute.ok()) 
    {
      AERROR << "ComputeControlCommand failed";
      estop_ = true;
      status = status_compute;
    }
  }

  if (estop_) 
  {
    AWARN << "Estop triggered! No control core method executed!";
    // set Estop command
    control_command->set_speed(0);
    control_command->set_throttle(0);
    control_command->set_brake(control_conf_.soft_estop_brake());
  }
  // check signal
  if (trajectory_.has_signal()) 
  {
    control_command->mutable_signal()->CopyFrom(trajectory_.signal());
  }
  return status;
}

void Control::OnTimer(const ros::TimerEvent&) 
{
  double start_timestamp = jmc_auto::common::time::ToSecond(Clock::Now());
  ControlCommand control_command;
  control_command.set_gear_location(::jmc_auto::canbus::Chassis::GEAR_DRIVE);
  Status status = ProduceControlCommand(&control_command);
  if (!status.ok()) 
  {
    AERROR << "Failed to produce control command:" << status.error_message();
  }
  double end_timestamp = jmc_auto::common::time::ToSecond(Clock::Now());
  // if (pad_received_) {
  //   control_command.mutable_pad_msg()->CopyFrom(pad_msg_);
  //   pad_received_ = false;
  // }

  control_command.mutable_latency_stats()->set_total_time_ms((end_timestamp - start_timestamp) * 1000);
  AINFO << "control cycle time is: " << (end_timestamp - start_timestamp) * 1000 << " ms.";
  status.Save(control_command.mutable_header()->mutable_status());
  SendCmd(&control_command);
}

Status Control::CheckInput() 
{
  AdapterManager::Observe();
  auto localization_adapter = AdapterManager::GetLocalization();
  if (localization_adapter->Empty()) 
  {
    AINFO << "No Localization msg yet. ";
    return Status(ErrorCode::CONTROL_COMPUTE_ERROR, "No localization msg");
  }
  localization_ = localization_adapter->GetLatestObserved();
  ADEBUG << "Received localization:" << localization_.ShortDebugString();

  auto chassis_adapter = AdapterManager::GetChassis();
  if (chassis_adapter->Empty()) 
  {
    AINFO << "No Chassis msg yet. ";
    return Status(ErrorCode::CONTROL_COMPUTE_ERROR, "No chassis msg");
  }
  chassis_ = chassis_adapter->GetLatestObserved();
  ADEBUG << "Received chassis:" << chassis_.ShortDebugString();

  auto trajectory_adapter = AdapterManager::GetPlanningTrajectory();
  if (trajectory_adapter->Empty()) 
  {
    AINFO << "No planning msg yet. ";
    return Status(ErrorCode::CONTROL_COMPUTE_ERROR, "No planning msg");
  }
  trajectory_ = trajectory_adapter->GetLatestObserved();

  return Status::OK();
}

Status Control::CheckTimestamp() 
{
  if (!FLAGS_enable_input_timestamp_check || FLAGS_is_control_test_mode) 
  {
    ADEBUG << "Skip input timestamp check by gflags.";
    return Status::OK();
  }
  double current_timestamp = jmc_auto::common::time::ToSecond(Clock::Now());
  double localization_diff =
      current_timestamp - localization_.header().timestamp_sec();
  if (localization_diff >
      (FLAGS_max_localization_miss_num * control_conf_.localization_period())) {
    AERROR << "Localization msg lost for " << std::setprecision(6)
           << localization_diff << "s";
    return Status(ErrorCode::CONTROL_COMPUTE_ERROR, "Localization msg timeout");
  }

  double chassis_diff = current_timestamp - chassis_.header().timestamp_sec();
  if (chassis_diff >
      (FLAGS_max_chassis_miss_num * control_conf_.chassis_period())) {
    AERROR << "Chassis msg lost for " << std::setprecision(6) << chassis_diff
           << "s";
    return Status(ErrorCode::CONTROL_COMPUTE_ERROR, "Chassis msg timeout");
  }

  double trajectory_diff =
      current_timestamp - trajectory_.header().timestamp_sec();
  if (trajectory_diff >
      (FLAGS_max_planning_miss_num * control_conf_.trajectory_period())) {
    AERROR << "Trajectory msg lost for " << std::setprecision(6)
           << trajectory_diff << "s";
    return Status(ErrorCode::CONTROL_COMPUTE_ERROR, "Trajectory msg timeout");
  }
  return Status::OK();
}

void Control::SendCmd(ControlCommand* control_command) {
  // set header
  AdapterManager::FillControlCommandHeader(Name(),
                                           control_command->mutable_header());

  ADEBUG << control_command->ShortDebugString();
  if (FLAGS_is_control_test_mode) {
    ADEBUG << "Skip publish control command in test mode";
    return;
  }
  AdapterManager::PublishControlCommand(*control_command);
}

// Status Control::CheckPad() {
//   CHECK_PROTO(pad_msg_, action)
//   return Status::OK();
// }

void Control::Alert() {
  // do not alert too frequently
  // though "0" means first hit
  if (last_alert_timestamp_ > 0. &&
      (jmc_auto::common::time::ToSecond(Clock::Now()) - last_alert_timestamp_) <
          FLAGS_min_alert_interval) {
    return;
  }

  // update timestamp
  last_alert_timestamp_ = jmc_auto::common::time::ToSecond(Clock::Now());
}

void Control::Stop() {}

}  // namespace control
}  // namespace jmc_auto
