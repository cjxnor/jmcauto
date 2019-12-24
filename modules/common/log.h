#pragma once
#ifndef MODULES_COMMON_LOG_H_
#define MODULES_COMMON_LOG_H_

#include "glog/logging.h"

#define ADEBUG VLOG(4) << "[DEBUG] "
#define AINFO VLOG(3) << "[INFO] "
#define AWARN LOG(WARNING)
#define AERROR LOG(ERROR)
#define AFATAL LOG(FATAL)

#endif  