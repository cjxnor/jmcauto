#ifndef MODULES_JMC_AUTO_APP_H_
#define MODULES_JMC_AUTO_APP_H_
#include <csignal>
#include <string>
#include "gflags/gflags.h"
#include "modules/common/log.h"
#include "modules/common/status/status.h"
#include "modules/hmi/utils/hmi_status_helper.h"

#include "ros/include/ros/ros.h"

namespace jmc_auto {
namespace common {

class JmcAutoApp {
 public:
  virtual std::string Name() const = 0;
  virtual int Spin();
  virtual ~JmcAutoApp() = default;
 protected:
  virtual jmc_auto::common::Status Init() = 0;
  virtual jmc_auto::common::Status Start() = 0;
  virtual void Stop() = 0;
  virtual void ReportModuleStatus(const jmc_auto::hmi::ModuleStatus::Status status);

  jmc_auto::hmi::ModuleStatus status_;
};

void jmc_auto_sigint_handler(int signal_num);

}  // namespace common
}  // namespace jmc_auto

#define JMC_AUTO_MAIN(APP)                                       \
  int main(int argc, char **argv) {                            \
    google::InitGoogleLogging(argv[0]);                        \
    google::ParseCommandLineFlags(&argc, &argv, true);         \
    signal(SIGINT, jmc_auto::common::jmc_auto_sigint_handler); \
    APP jmc_auto_;                                           \
    ros::init(argc, argv, jmc_auto_.Name());                 \
    jmc_auto_.Spin();                                        \
    return 0;                                                  \
  }

#endif  // MODULES_JMC_AUTO_APP_H_
