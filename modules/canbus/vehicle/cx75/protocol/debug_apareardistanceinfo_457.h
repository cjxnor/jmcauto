/******************************************************************************
 * Copyright 2019 The Apollo Authors. All Rights Reserved.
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

#pragma once

#include "modules/drivers/canbus/can_comm/protocol_data.h"
#include "modules/canbus/proto/chassis_detail.pb.h"

namespace apollo {
namespace canbus {
namespace cx75 {

class Debugapareardistanceinfo457 : public ::apollo::drivers::canbus::ProtocolData<
                    ::apollo::canbus::ChassisDetail> {
 public:
  static const int32_t ID;
  Debugapareardistanceinfo457();
  void Parse(const std::uint8_t* bytes, int32_t length,
                     ChassisDetail* chassis) const override;

 private:

  // config detail: {'name': 'APARRS_Distance', 'offset': 0.0, 'precision': 0.001, 'len': 16, 'is_signed_var': False, 'physical_range': '[0|0]', 'bit': 7, 'type': 'double', 'order': 'motorola', 'physical_unit': 'm'}
  double aparrs_distance(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'APARRM_Distance', 'offset': 0.0, 'precision': 2.0, 'len': 8, 'is_signed_var': False, 'physical_range': '[0|0]', 'bit': 31, 'type': 'double', 'order': 'motorola', 'physical_unit': 'cm'}
  double aparrm_distance(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'APARR_Distance', 'offset': 0.0, 'precision': 2.0, 'len': 8, 'is_signed_var': False, 'physical_range': '[0|0]', 'bit': 23, 'type': 'double', 'order': 'motorola', 'physical_unit': 'cm'}
  double aparr_distance(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'APARLS_Distance', 'offset': 0.0, 'precision': 0.001, 'len': 16, 'is_signed_var': False, 'physical_range': '[0|0]', 'bit': 55, 'type': 'double', 'order': 'motorola', 'physical_unit': 'm'}
  double aparls_distance(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'APARL_Distance', 'offset': 0.0, 'precision': 2.0, 'len': 8, 'is_signed_var': False, 'physical_range': '[0|0]', 'bit': 47, 'type': 'double', 'order': 'motorola', 'physical_unit': 'cm'}
  double aparl_distance(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'APARLM_Distance', 'offset': 0.0, 'precision': 2.0, 'len': 8, 'is_signed_var': False, 'physical_range': '[0|0]', 'bit': 39, 'type': 'double', 'order': 'motorola', 'physical_unit': 'cm'}
  double aparlm_distance(const std::uint8_t* bytes, const int32_t length) const;
};

}  // namespace cx75
}  // namespace canbus
}  // namespace apollo


