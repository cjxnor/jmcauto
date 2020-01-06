#include <glog/logging.h>
#include <chrono>
#include <mutex>
#include <thread>
#include "modules/canbus/proto/chassis.pb.h"
#include "modules/common/adapters/adapter_manager.h"
#include "modules/control/common/control_gflags.h"
#include "modules/control/proto/pad_msg.pb.h"

using jmc_auto::common::adapter::AdapterConfig;
using jmc_auto::common::adapter::AdapterManager;
using jmc_auto::common::adapter::AdapterManagerConfig;
using jmc_auto::canbus::Chassis;

namespace jmc_auto {
namespace control {
namespace {

class SwitchDrivingMode {
 public:
  static void EnterAutoMode() {
    // We always send a reset message before sending start.
    SendPadMessage(Chassis::COMPLETE_MANUAL, DrivingAction::RESET);
    WaitUntilManualMode();
    // delay for canbus reset
    sleep(1);
    SendPadMessage(Chassis::COMPLETE_AUTO_DRIVE, DrivingAction::START);
  }

  static void MonitorDrivingMode(const jmc_auto::canbus::Chassis& status) {
    auto driving_mode = status.driving_mode();
    std::lock_guard<std::mutex> guard(current_mode_mutex_);
    if (driving_mode != current_mode_) {
      AINFO << "Driving mode changed: " << current_mode_ << " -> "
            << driving_mode;
      current_mode_ = driving_mode;
    }
  }

 private:
  static void SendPadMessage(Chassis::DrivingMode mode, DrivingAction action) {
    AINFO << "Sending PadMessage, DrivingMode=" << mode
          << ", DrivingAction=" << action;
    PadMessage pb;
    pb.set_driving_mode(mode);
    pb.set_action(action);
    AdapterManager::FillPadHeader("enter_auto_mode", pb.mutable_header());
    AdapterManager::PublishPad(pb);
  }

  static void WaitUntilManualMode() {
    while (true) {
      {
        // Lock and access current driving mode.
        std::lock_guard<std::mutex> guard(current_mode_mutex_);
        if (current_mode_ == Chassis::COMPLETE_MANUAL) {
          return;
        }
      }
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
  }

  static std::mutex current_mode_mutex_;
  static Chassis::DrivingMode current_mode_;
};

// Init static members.
std::mutex SwitchDrivingMode::current_mode_mutex_;
Chassis::DrivingMode SwitchDrivingMode::current_mode_ =
    Chassis::COMPLETE_MANUAL;

}  // namespace
}  // namespace control
}  // namespace jmc_auto

int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);
  FLAGS_alsologtostderr = true;
  FLAGS_v = 4;

  google::ParseCommandLineFlags(&argc, &argv, true);

  ros::init(argc, argv, "enter_auto_mode");

  // Setup AdapterManager.
  AdapterManagerConfig config;
  config.set_is_ros(true);
  {
    auto* sub_config = config.add_config();
    sub_config->set_mode(AdapterConfig::PUBLISH_ONLY);
    sub_config->set_type(AdapterConfig::PAD);
  }

  {
    auto* sub_config = config.add_config();
    sub_config->set_mode(AdapterConfig::RECEIVE_ONLY);
    sub_config->set_type(AdapterConfig::CHASSIS);
  }
  AdapterManager::Init(config);
  AdapterManager::SetChassisCallback(
      jmc_auto::control::SwitchDrivingMode::MonitorDrivingMode);

  // FIXME: delay for ros pub/sub ready
  sleep(1);
  jmc_auto::control::SwitchDrivingMode::EnterAutoMode();
  return 0;
}
