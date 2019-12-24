#ifndef MODULES_COMMON_ADAPTERS_ADAPTER_GFLAGS_H_
#define MODULES_COMMON_ADAPTERS_ADAPTER_GFLAGS_H_

#include "gflags/gflags.h"

DECLARE_string(adapter_config_path);
DECLARE_bool(enable_adapter_dump);
DECLARE_string(chassis_topic);
DECLARE_string(localization_topic);
DECLARE_string(planning_trajectory_topic);
DECLARE_string(control_command_topic);
DECLARE_string(monitor_topic);
DECLARE_string(chassis_detail_topic);
// DECLARE_string(pad_topic);
#endif  