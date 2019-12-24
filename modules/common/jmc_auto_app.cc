#include "modules/common/jmc_auto_app.h"
#include <csignal>
#include <string>
#include "gflags/gflags.h"
#include "modules/common/log.h"
#include "modules/common/status/status.h"
#include "modules/hmi/utils/hmi_status_helper.h"
#include "ros/include/ros/ros.h"

namespace jmc_auto {
namespace common {

void JmcAutoApp::ReportModuleStatus(
    const jmc_auto::hmi::ModuleStatus::Status status) {
  status_.set_name(Name());
  status_.set_status(status);
  ::jmc_auto::hmi::HMIStatusHelper::ReportModuleStatus(status_);
}

int JmcAutoApp::Spin() {
  ros::AsyncSpinner spinner(1);
  auto status = Init();
  if (!status.ok()) {
    AERROR << Name() << " Init failed: " << status;
    ReportModuleStatus(jmc_auto::hmi::ModuleStatus::UNINITIALIZED);
    return -1;
  }
  ReportModuleStatus(jmc_auto::hmi::ModuleStatus::INITIALIZED);
  status = Start();
  if (!status.ok()) {
    AERROR << Name() << " Start failed: " << status;
    ReportModuleStatus(jmc_auto::hmi::ModuleStatus::STOPPED);
    return -2;
  }
  ReportModuleStatus(jmc_auto::hmi::ModuleStatus::STARTED);
  spinner.start();
  ros::waitForShutdown();
  Stop();
  ReportModuleStatus(jmc_auto::hmi::ModuleStatus::STOPPED);
  AINFO << Name() << " exited.";
  return 0;
}

void jmc_auto_sigint_handler(int signal_num) {
  AINFO << "Received signal: " << signal_num;
  if (signal_num != SIGINT) {
    return;
  }
  bool static is_stopping = false;
  if (is_stopping) {
    return;
  }
  is_stopping = true;
  ros::shutdown();
}

}  // namespace jmc_auto
}  // namespace jmc_auto
