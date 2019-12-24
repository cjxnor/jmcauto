#ifndef MODULES_MONITOR_MONITOR_H_
#define MODULES_MONITOR_MONITOR_H_

#include <sstream>
#include <string>
#include <utility>
#include <vector>
#include "glog/logging.h"

#include "modules/common/monitor/monitor_buffer.h"
#include "modules/common/monitor/proto/monitor.pb.h"

namespace jmc_auto {
namespace common{
namespace monitor {

class Monitor {
 public:
    explicit Monitor(const MonitorMessageItem::MessageSource& source): source_(source) {}
    virtual void Publish(const std::vector<MessageItem>& messages) const;
 private:
    virtual void DoPublish(MonitorMessage* message) const;
    MonitorMessageItem::MessageSource source_;
};

  
}  
} 
} 

#endif  