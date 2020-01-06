#include <chrono>
#include <thread>

#include "gflags/gflags.h"
#include "ros/ros.h"
#include "std_msgs/String.h"

#include "modules/canbus/proto/chassis.pb.h"
#include "modules/common/adapters/adapter_manager.h"
#include "modules/common/log.h"
#include "modules/control/common/control_gflags.h"
#include "modules/localization/proto/localization.pb.h"
#include "modules/planning/proto/planning.pb.h"

DEFINE_string(
    chassis_test_file, "modules/control/testdata/control_tester/chassis.pb.txt",
    "Used for sending simulated Chassis content to the control node.");
DEFINE_string(l10n_test_file,
              "modules/control/testdata/control_tester/localization.pb.txt",
              "Used for sending simulated localization to the control node.");
DEFINE_string(pad_msg_test_file,
              "modules/control/testdata/control_tester/pad_msg.pb.txt",
              "Used for sending simulated PadMsg content to the control node.");
DEFINE_string(
    planning_test_file,
    "modules/control/testdata/control_tester/planning.pb.txt",
    "Used for sending simulated Planning content to the control node.");
DEFINE_int32(num_seconds, 10, "Length of execution.");
DEFINE_int32(feed_frequency, 10,
             "Frequency with which protos are fed to control.");

using std::this_thread::sleep_for;

using ::jmc_auto::canbus::Chassis;
using ::jmc_auto::common::adapter::AdapterManager;
using ::jmc_auto::control::PadMessage;
using ::jmc_auto::localization::LocalizationEstimate;
using ::jmc_auto::planning::ADCTrajectory;

int main(int argc, char **argv) {
  google::InitGoogleLogging(argv[0]);
  google::ParseCommandLineFlags(&argc, &argv, true);
  FLAGS_alsologtostderr = true;
  FLAGS_adapter_config_path =
      "modules/control/testdata/control_tester/adapter.conf";
  ros::init(argc, argv, "control_tester");
  AdapterManager::Init();
  AINFO << "AdapterManager is initialized.";
  for (int i = 0; i < FLAGS_num_seconds * FLAGS_feed_frequency; ++i) {
    AdapterManager::FeedChassisProtoFile(FLAGS_chassis_test_file);
    AdapterManager::FeedLocalizationProtoFile(FLAGS_l10n_test_file);
    AdapterManager::FeedPadProtoFile(FLAGS_pad_msg_test_file);
    AdapterManager::FeedPlanningTrajectoryProtoFile(FLAGS_planning_test_file);
    sleep_for(std::chrono::milliseconds(1000 / FLAGS_feed_frequency));
  }
  AINFO << "Successfully fed proto files.";
  return 0;
}
