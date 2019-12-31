#include "ros/include/ros/ros.h"
#include "modules/localization/common/localization_gflags.h"
#include "modules/localization/localization_base.h"
#include "modules/localization/localization.h"
#include "modules/common/status/status.h"
#include "modules/common/proto/error_code.pb.h"
#include "modules/common/log.h"
#include "modules/common/util/file.h"
#include "modules/localization/proto/localization_conf.pb.h"
#include "modules/localization/rtk_localization.h"
namespace jmc_auto{
namespace localization{

using jmc_auto::common::Status;
using jmc_auto::common::ErrorCode;


std::string Localization::Name() const
{
  return FLAGS_localization_module_name;
}

LocalizationBase* create_localizationbase(LocalizationConfig::LocalizationType localization_type, bool is_base_station = false) {
    switch (localization_type) {
    case LocalizationConfig::RTK:
        return LocalizationBase::create_RTKLocalization();

    default:
        return nullptr;
    }
}

Status Localization::Init() {
  if (!jmc_auto::common::util::GetProtoFromFile(FLAGS_localization_config_file,
                                              &config_)) {
    AERROR << "failed to load localization config file "
           << FLAGS_localization_config_file;
    return Status(ErrorCode::LOCALIZATION_ERROR,
                  "failed to load localization config file: " +
                      FLAGS_localization_config_file);
  }

  std::cout<<"Creating data parser of format: "<< config_.localization_type();
  return Status::OK();
} //定位初始化，从定位配置文件中获得

Status Localization::Start() {
  // localization_ =
  //     localization_factory_.CreateObject(config_.localization_type());

  localization_.reset(create_localizationbase(config_.localization_type(), false));

  if (!localization_) {
    return Status(ErrorCode::LOCALIZATION_ERROR,
                  "localization is not initialized with config : " +
                      config_.DebugString());
  }
  localization_->Start();

  return Status::OK();
}

void Localization::Stop() {}

int  Localization::Spin()
{
  ros::AsyncSpinner spinner(1); //开辟一个线程
  auto status = Init();
  if (!status.ok()) {
    AERROR << Name() << " Init failed: " << status;
    // ReportModuleStatus(jmc_auto::hmi::ModuleStatus::UNINITIALIZED);
    return -1;
  }
//   ReportModuleStatus(jmc_auto::hmi::ModuleStatus::INITIALIZED);
  status = Start();
  if (!status.ok()) {
    AERROR << Name() << " Start failed: " << status;
    // ReportModuleStatus(jmc_auto::hmi::ModuleStatus::STOPPED);
    return -2;
  }
//   ReportModuleStatus(jmc_auto::hmi::ModuleStatus::STARTED);
  spinner.start();
  ros::waitForShutdown();
  Stop();
//   ReportModuleStatus(jmc_auto::hmi::ModuleStatus::STOPPED);
  AINFO << Name() << " exited.";
  return 0;
}

}  // namespace localization
}  // namespace jmc_auto
