/******************************************************************************
 * Copyright 2017 The jmc_auto Authors. All Rights Reserved.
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

#ifndef MODULES_CANBUS_VEHICLE_CX75_PROTOCOL_IPM_RIGHTLINE_0X490_490_H_
#define MODULES_CANBUS_VEHICLE_CX75_PROTOCOL_IPM_RIGHTLINE_0X490_490_H_

#include "modules/drivers/canbus/can_comm/protocol_data.h"
#include "modules/canbus/proto/chassis_detail.pb.h"

namespace jmc_auto {
namespace canbus {
namespace cx75 {

class Ipmrightline0x490490 : public ::jmc_auto::drivers::canbus::ProtocolData<
                    ::jmc_auto::canbus::ChassisDetail> {
 public:
  static const int32_t ID;
  Ipmrightline0x490490();
  void Parse(const std::uint8_t* bytes, int32_t length,
                     ChassisDetail* chassis) const override;

 private:

  // config detail: {'name': 'IPM_RightLine_dy', 'offset': -8.0, 'precision': 0.00390625, 'len': 12, 'is_signed_var': False, 'physical_range': '[-8|7.99609375]', 'bit': 15, 'type': 'double', 'order': 'motorola', 'physical_unit': 'm'}
  double ipm_rightline_dy(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'IPM_RightLine_dx_lookhead', 'offset': 0.0, 'precision': 0.25, 'len': 9, 'is_signed_var': False, 'physical_range': '[0|127.75]', 'bit': 19, 'type': 'double', 'order': 'motorola', 'physical_unit': 'm'}
  double ipm_rightline_dx_lookhead(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'IPM_RightLine_hor_curve', 'offset': -0.015, 'precision': 0.0001, 'len': 10, 'is_signed_var': False, 'physical_range': '[-0.015|0.0513]', 'bit': 26, 'type': 'double', 'order': 'motorola', 'physical_unit': ''}
  double ipm_rightline_hor_curve(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'IPM_RightLine_yawangle', 'offset': -1.0, 'precision': 0.000488281, 'len': 12, 'is_signed_var': False, 'physical_range': '[-1|0.999510695]', 'bit': 47, 'type': 'double', 'order': 'motorola', 'physical_unit': ''}
  double ipm_rightline_yawangle(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'IPM_RightLine_dx_start', 'offset': 0.0, 'precision': 0.25, 'len': 8, 'is_signed_var': False, 'physical_range': '[0|63.75]', 'bit': 7, 'type': 'double', 'order': 'motorola', 'physical_unit': 'm'}
  double ipm_rightline_dx_start(const std::uint8_t* bytes, const int32_t length) const;
};

}  // namespace cx75
}  // namespace canbus
}  // namespace jmc_auto

#endif  // MODULES_CANBUS_VEHICL_CX75_PROTOCOL_IPM_RIGHTLINE_0X490_490_H_
