#include "ros/include/ros/ros.h"
#include "modules/localization/localization.h"
#include <csignal>
#include <string>
#include "gflags/gflags.h"
#include "modules/common/log.h"

void sigint_handler(int signal_num);

int main(int argc, char **argv)
{   
    google::InitGoogleLogging(argv[0]);
    google::ParseCommandLineFlags(&argc, &argv, true);
    signal(SIGINT, sigint_handler); 
    jmc_auto::localization::Localization localization_;
    ros::init(argc, argv, localization_.Name());
    localization_.Spin();                                   
    return 0;                                                  
}       

void sigint_handler(int signal_num) {
  std::cout<< "Received signal: " << signal_num;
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
