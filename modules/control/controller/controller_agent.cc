#include "modules/control/controller/controller_agent.h"
#include <utility>

#include "modules/common/log.h"
#include "modules/common/time/time.h"
#include "modules/control/controller/lat_controller.h"
#include "modules/control/controller/lon_controller.h"

namespace jmc_auto {
namespace control {

using jmc_auto::common::time::Clock;

void ControllerAgent::RegisterControllers() {
  controller_factory_.Register(
      ControlConf::LAT_CONTROLLER,
      []() -> Controller * { return new LatController(); });
  controller_factory_.Register(
      ControlConf::LON_CONTROLLER,
      []() -> Controller * { return new LonController(); });
}

Status ControllerAgent::InitializeConf(const ControlConf *control_conf) {
  if (!control_conf) {
    AERROR << "control_conf is null";
    return Status(ErrorCode::CONTROL_INIT_ERROR, "Failed to load config");
  }
  control_conf_ = control_conf;
  // AINFO << control_conf_->DebugString();
  for (auto controller_type : control_conf_->active_controllers()) {
    auto controller = controller_factory_.CreateObject(
        static_cast<ControlConf::ControllerType>(controller_type));
    if (controller) {
      controller_list_.emplace_back(std::move(controller));
    } else {
      AERROR << "Controller: " << controller_type << "is not supported";
      return Status(ErrorCode::CONTROL_INIT_ERROR,
                    "Invalid controller type:" + controller_type);
    }
  }
  return Status::OK();
}

Status ControllerAgent::Init(const ControlConf *control_conf) {
  RegisterControllers();
  CHECK(InitializeConf(control_conf).ok()) << "Fail to initialize config.";
  for (auto &controller : controller_list_) {
    if (controller == NULL || !controller->Init(control_conf_).ok()) {
      if (controller != NULL) {
        AERROR << "Controller <" << controller->Name() << "> init failed!";
        return Status(ErrorCode::CONTROL_INIT_ERROR,
                      "Failed to init Controller:" + controller->Name());
      } else {
        return Status(ErrorCode::CONTROL_INIT_ERROR,
                      "Failed to init Controller");
      }
    }
    AINFO << "Controller <" << controller->Name() << "> init done!";
  }
  return Status::OK();
}

Status ControllerAgent::ComputeControlCommand(
    const ::jmc_auto::localization::LocalizationEstimate *localization,
    const ::jmc_auto::canbus::Chassis *chassis,
    const ::jmc_auto::planning::ADCTrajectory *trajectory,
    ::jmc_auto::control::ControlCommand *cmd) {
  for (auto &controller : controller_list_) {
    ADEBUG << "controller:" << controller->Name() << " processing ...";
    double start_timestamp = jmc_auto::common::time::ToSecond(Clock::Now());
    controller->ComputeControlCommand(localization, chassis, trajectory, cmd);
    double end_timestamp = jmc_auto::common::time::ToSecond(Clock::Now());
    AINFO << "controller: " << controller->Name() << " calculation time is: "
          << (end_timestamp - start_timestamp) * 1000 << " ms.";
    cmd->mutable_latency_stats()->add_controller_time_ms(
        (end_timestamp - start_timestamp) * 1000);
  }
  return Status::OK();
}

Status ControllerAgent::Reset() {
  for (auto &controller : controller_list_) {
    ADEBUG << "controller:" << controller->Name() << " reset...";
    controller->Reset();
  }
  return Status::OK();
}

}  // namespace control
}  // namespace jmc_auto
