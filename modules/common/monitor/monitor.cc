#include "modules/common/adapter/adapter_manager.h"
#include "modules/common/monitor/monitor.h"

namespace jmc_auto {
namespace common{
namespace monitor {

using jmc_auto::common::adapter::AdapterManager;

void Monitor::Publish(const std::vector<MessageItem> &messages) const {
  // compose a monitor message
  if (messages.empty()) {
    return;
  }
  MonitorMessage monitor_msg;

  for (const auto &msg_item : messages) {
    MonitorMessageItem *monitor_msg_item = monitor_msg.add_item();
    monitor_msg_item->set_source(source_);
    monitor_msg_item->set_log_level(msg_item.first);
    monitor_msg_item->set_msg(msg_item.second);
  }

  // publish monitor messages
  DoPublish(&monitor_msg);
}

void Monitor::DoPublish(MonitorMessage *message) const {
  AdapterManager::FillMonitorHeader("monitor", message->mutable_header());
  AdapterManager::PublishMonitor(*message);
}
 
} 
} 
} 
