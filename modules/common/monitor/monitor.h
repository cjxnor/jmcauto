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
 * @file monitor.h
 * @brief The class of Monitor
 */

#ifndef MODULES_MONITOR_MONITOR_H_
#define MODULES_MONITOR_MONITOR_H_

#include <sstream>
#include <string>
#include <utility>
#include <vector>
#include "glog/logging.h"

#include "modules/common/monitor/monitor_buffer.h"
#include "modules/common/monitor/proto/monitor.pb.h"

/**
 * @namespace jmc_auto::common::monitor
 * @brief jmc_auto::common::monitor
 */
namespace jmc_auto {
namespace common {
namespace monitor {
//using MessageItem = std::pair<MonitorMessageItem::LogLevel, std::string>;
/**
 * class Monitor
 *
 * @brief This class help collect and publish MonitorMessage pb to monitor
 * topic. A module who wants to publish message can use macro
 * `MONITOR(log_level, log_msg)` to record messages, and call
 * Publish to broadcast the message to other modules.
 */
class Monitor {
 public:
  /**
   * @brief Construct the monitor with the source of the monitor messages. The
   * source is usually the module name who publish the monitor messages.
   * @param source the source of the monitor messages.
   */
  explicit Monitor(const MonitorMessageItem::MessageSource& source)
      : source_(source) {}

  /**
   * @brief Publish the messages.
   * @param messages a list of messages for
   */
  virtual void Publish(const std::vector<MessageItem>& messages) const;

 private:
  virtual void DoPublish(MonitorMessage* message) const;

  MonitorMessageItem::MessageSource source_;
};

}  // namespace monitor
}  // namespace common
}  // namespace jmc_auto

#endif  // MODULES_MONITOR_MONITOR_H_
