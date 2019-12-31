/******************************************************************************
 * Copyright 2017 The jmc_auto Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/

/**
 * @file
 */

#ifndef MODULES_JMC_AUTO_APP_H_
#define MODULES_JMC_AUTO_APP_H_

#include <csignal>
#include <string>

#include "gflags/gflags.h"
#include "modules/common/log.h"
#include "modules/common/status/status.h"
#include "modules/hmi/utils/hmi_status_helper.h"

#include "ros/include/ros/ros.h"

/**
 * @namespace jmc_auto::common
 * @brief jmc_auto::common
 */
namespace jmc_auto {
namespace common {

/**
 * @class jmc_autoApp
 *
 * @brief The base module class to define the interface of an jmc_auto app.
 * An jmc_auto app runs infinitely until being shutdown by SIGINT or ROS. Many
 * essential components in jmc_auto, such as localization and control are examples
 * of jmc_auto apps. The jmc_auto_MAIN macro helps developer to setup glog, gflag
 * and ROS in one line.
 */
class JmcAutoApp {
 public:
  /**
   * @brief module name. It is used to uniquely identify the app.
   */
  virtual std::string Name() const = 0;

  /**
   * @brief this is the entry point of an jmc_auto App. It initializes the app,
   * starts the app, and stop the app when the ros has shutdown.
   */
  virtual int Spin();

  /**
   * The default destructor.
   */
  virtual ~JmcAutoApp() = default;

 protected:
  /**
   * @brief The module initialization function. This is the first function being
   * called when the App starts. Usually this function loads the configurations,
   * subscribe the data from sensors or other modules.
   * @return Status initialization status
   */
  virtual jmc_auto::common::Status Init() = 0;

  /**
   * @brief The module start function. jmc_auto app usually triggered to execute
   * in two ways: 1. Triggered by upstream messages, or 2. Triggered by timer.
   * If an app is triggered by upstream messages, the Start() function usually
   * register a call back function that will be called when an upstream message
   * is received. If an app is triggered by timer, the Start() function usually
   * register a timer callback function.
   * @return Status start status
   */
  virtual jmc_auto::common::Status Start() = 0;

  /**
   * @brief The module stop function. This function will be called when
   * after ros::shutdown() has finished. In the default jmc_auto_MAIN macro,
   * ros::shutdown() is called when SIGINT is received.
   */
  virtual void Stop() = 0;

  /**
   * @brief report module status to HMI
   * @param status HMI status
   */
  virtual void ReportModuleStatus(
      const jmc_auto::hmi::ModuleStatus::Status status);

  jmc_auto::hmi::ModuleStatus status_;
};

void jmc_auto_app_sigint_handler(int signal_num);

}  // namespace common
}  // namespace jmc_auto

#define JMC_AUTO_MAIN(APP)                                       \
  int main(int argc, char **argv) {                            \
    google::InitGoogleLogging(argv[0]);                        \
    google::ParseCommandLineFlags(&argc, &argv, true);         \
    signal(SIGINT, jmc_auto::common::jmc_auto_app_sigint_handler); \
    APP jmc_auto_app_;                                           \
    ros::init(argc, argv, jmc_auto_app_.Name());                 \
    jmc_auto_app_.Spin();                                        \
    return 0;                                                  \
  }

#endif  // MODULES_jmc_auto_APP_H_
