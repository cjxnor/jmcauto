#include "modules/common/adapter/adapter_gflags.h"

DEFINE_string(adapter_config_path, "", "the file path of adapter config file");
DEFINE_string(chassis_topic, "/jmc_auto/canbus/chassis",
              "chassis topic name");
DEFINE_string(localization_topic, "/jmc_auto/localization/pose",
              "localization topic name");
DEFINE_string(planning_trajectory_topic, "/jmc_auto/planning",
              "planning trajectory topic name");
DEFINE_string(control_command_topic, "/jmc_auto/control",
              "control command topic name");
DEFINE_string(monitor_topic, "/jmc_auto/monitor", 
              "ROS topic for monitor");
DEFINE_bool(enable_adapter_dump, false,
            "Whether enable dumping the messages to "
            "/tmp/adapters/<topic_name>/<seq_num>.txt for debugging "
            "purposes.");
DEFINE_string(chassis_detail_topic, "/jmc_auto/canbus/chassis_detail",
              "chassis detail topic name");
// DEFINE_string(pad_topic, "/jmc_auto/control/pad", "control pad message topic name");