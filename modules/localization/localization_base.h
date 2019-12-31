#ifndef MODULES_LOCALIZATION_LOCALIZATION_BASE_H_
#define MODULES_LOCALIZATION_LOCALIZATION_BASE_H_

#include "modules/common/status/status.h"

/**
 * @namespace jmc_auto::localization
 * @brief jmc_auto::localization
 */
namespace jmc_auto {
namespace localization {

class LocalizationBase {
 public:
  
  static LocalizationBase*  create_RTKLocalization();
 
  virtual ~LocalizationBase() = default;
   
  /**
   * @brief module start function
   * @return start status
   */
  virtual jmc_auto::common::Status Start() = 0;

  /**
   * @brief module stop function
   * @return stop status
   */
  virtual jmc_auto::common::Status Stop() = 0;
};

}  // namespace localization
}  // namespace jmc_auto

#endif  // MODULES_LOCALIZATION_LOCALIZATION_BASE_H_

