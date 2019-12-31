#include <string>
#include "modules/common/status/status.h"
#include "modules/localization/proto/localization_conf.pb.h"
#include "modules/localization/localization_base.h"
namespace jmc_auto{
namespace localization{
class Localization
{
      public:
          std::string Name() const;
          jmc_auto::common::Status Init();
          jmc_auto::common::Status Start();
          void Stop();
          int Spin();

     private:
         LocalizationConfig config_;
         std::unique_ptr<LocalizationBase> localization_;
        
};

}
}
