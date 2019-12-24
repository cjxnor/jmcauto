#ifndef MODULES_COMMON_UTIL_H_
#define MODULES_COMMON_UTIL_H_

#include <string>

namespace jmc_auto {
namespace common {
namespace util{

/**
 * @brief Check if a string ends with a pattern.
 * @param original The original string. To see if it ends with some
 *        specified pattern.
 * @param pattern The target pattern. To see if the original string ends
 *        with it.
 * @return Whether the original string ends with the specified pattern.
 */
bool EndWith(const std::string& original, const std::string& pattern);

}  
}  
}
#endif  // MODULES_COMMON_UTIL_H_
