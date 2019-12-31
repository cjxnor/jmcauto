#ifndef DRIVERS_GNSS_UTILS_H
#define DRIVERS_GNSS_UTILS_H

#include <string>

#include "../../proto/config.pb.h"

namespace jmc_auto {
namespace drivers {
namespace gnss {

bool parse_config_text(const std::string& filename, config::Config* config);

std::string encode_base64(const std::string& in);

}  // namespace gnss
}  // namespace drivers
}  // namespace jmc_auto

#endif  // DRIVERS_GNSS_UTILS_H