#include "modules/common/util/util.h"

namespace jmc_auto {
namespace common{
namespace util{

bool EndWith(const std::string& original, const std::string& pattern) {
  return original.length() >= pattern.length() &&
         original.substr(original.length() - pattern.length()) == pattern;
}

}
}  
}  
