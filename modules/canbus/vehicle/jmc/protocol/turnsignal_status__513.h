/******************************************************************************
 * Copyright 2017 The Apollo Authors. All Rights Reserved.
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

#ifndef MODULES_CANBUS_VEHICLE_JMC_PROTOCOL_TURNSIGNAL_STATUS__513_H_
#define MODULES_CANBUS_VEHICLE_JMC_PROTOCOL_TURNSIGNAL_STATUS__513_H_

#include "modules/drivers/canbus/can_comm/protocol_data.h"
#include "modules/canbus/proto/chassis_detail.pb.h"

namespace apollo {
namespace canbus {
namespace jmc {

class Turnsignalstatus513 : public ::apollo::drivers::canbus::ProtocolData<
                    ::apollo::canbus::ChassisDetail> {
 public:
  static const int32_t ID;
  Turnsignalstatus513();
  void Parse(const std::uint8_t* bytes, int32_t length,
                     ChassisDetail* chassis) const override;

 private:

  // config detail: {'description': 'Lighting control(Status)', 'enum': {0: 'TURN_SIGNAL_STS_NONE', 1: 'TURN_SIGNAL_STS_LEFT', 2: 'TURN_SIGNAL_STS_RIGHT'}, 'precision': 1.0, 'len': 8, 'name': 'TURN_SIGNAL_STS', 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|2]', 'bit': 0, 'type': 'enum', 'order': 'intel', 'physical_unit': ''}
  Turnsignal_status__513::Turn_signal_stsType turn_signal_sts(const std::uint8_t* bytes, const int32_t length) const;
};

}  // namespace jmc
}  // namespace canbus
}  // namespace apollo

#endif  // MODULES_CANBUS_VEHICL_JMC_PROTOCOL_TURNSIGNAL_STATUS__513_H_
