#ifndef MODULES_CONTROL_COMMON_PID_CONTROLLER_H_
#define MODULES_CONTROL_COMMON_PID_CONTROLLER_H_

#include "modules/control/proto/lon_controller_conf.pb.h"

namespace jmc_auto {
namespace control {

class PIDController {
 public:
  PIDController() = default;
  void Init(const PidConf &pid_conf);
  void SetPID(const PidConf &pid_conf);
  void Reset();
  double Control(const double error, const double dt);
  int saturation_status() const;
  bool integrator_hold() const;
 private:
  double kp_ = 0.0;
  double ki_ = 0.0;
  double kd_ = 0.0;
  double previous_error_ = 0.0;
  double previous_output_ = 0.0;
  double integral_ = 0.0;
  double saturation_high_ = 0.0;
  double saturation_low_ = 0.0;
  bool first_hit_ = false;
  bool integrator_enabled_ = false;
  bool integrator_hold_ = false;
  int saturation_status_ = 0;
};

}  // namespace control
}  // namespace jmc_auto

#endif  // MODULES_CONTROL_COMMON_PID_CONTROLLER_H_
