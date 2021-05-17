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

class Debugparkassistparallel46c : public ::apollo::drivers::canbus::ProtocolData<
                    ::apollo::canbus::ChassisDetail> {
 public:
  static const int32_t ID;
  Debugparkassistparallel46c();
  void Parse(const std::uint8_t* bytes, int32_t length,
                     ChassisDetail* chassis) const override;

 private:

  // config detail: {'name': 'SWAR_TrgtAng1', 'offset': 0.0, 'precision': 0.0625, 'len': 16, 'is_signed_var': True, 'physical_range': '[-2048|2047.9375]', 'bit': 23, 'type': 'double', 'order': 'motorola', 'physical_unit': 'Degree'}
  double swar_trgtang1(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'SWAR_ReqActV1', 'enum': {0: 'SWAR_REQACTV1_VALID', 1: 'SWAR_REQACTV1_INVALID'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 8, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
  Debug_park_assist_parallel_46c::Swar_reqactv1Type swar_reqactv1(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'SWAR_ReqAct1', 'enum': {0: 'SWAR_REQACT1_FALSE', 1: 'SWAR_REQACT1_TRUE'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 9, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
  Debug_park_assist_parallel_46c::Swar_reqact1Type swar_reqact1(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'StrWhlTctlFdbkReqActRC1', 'offset': 0.0, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'physical_range': '[0|3]', 'bit': 1, 'type': 'int', 'order': 'motorola', 'physical_unit': ''}
  int strwhltctlfdbkreqactrc1(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'StrWhlTctlFdbkReqActProtVal1', 'offset': 0.0, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'physical_range': '[0|3]', 'bit': 5, 'type': 'int', 'order': 'motorola', 'physical_unit': ''}
  int strwhltctlfdbkreqactprotval1(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'StrWhlTctlFdbkReqAct1', 'enum': {0: 'STRWHLTCTLFDBKREQACT1_FALSE', 1: 'STRWHLTCTLFDBKREQACT1_TRUE'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 3, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
  Debug_park_assist_parallel_46c::Strwhltctlfdbkreqact1Type strwhltctlfdbkreqact1(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'StrWhlAngReqPrtVal1', 'offset': 0.0, 'precision': 1.0, 'len': 18, 'is_signed_var': False, 'physical_range': '[0|262143]', 'bit': 33, 'type': 'int', 'order': 'motorola', 'physical_unit': ''}
  int strwhlangreqprtval1(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'StrWhlAngReqARC1', 'offset': 0.0, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'physical_range': '[0|3]', 'bit': 35, 'type': 'int', 'order': 'motorola', 'physical_unit': ''}
  int strwhlangreqarc1(const std::uint8_t* bytes, const int32_t length) const;
};

}  // namespace cx75
}  // namespace canbus
}  // namespace apollo


