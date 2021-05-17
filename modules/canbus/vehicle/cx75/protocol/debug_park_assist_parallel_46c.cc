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

#include "modules/canbus/vehicle/cx75/protocol/debug_park_assist_parallel_46c.h"

#include "glog/logging.h"

#include "modules/drivers/canbus/common/byte.h"
#include "modules/drivers/canbus/common/canbus_consts.h"

namespace apollo {
namespace canbus {
namespace cx75 {

using ::apollo::drivers::canbus::Byte;

Debugparkassistparallel46c::Debugparkassistparallel46c() {}
const int32_t Debugparkassistparallel46c::ID = 0x2000046c;

void Debugparkassistparallel46c::Parse(const std::uint8_t* bytes, int32_t length,
                         ChassisDetail* chassis) const {
  chassis->mutable_cx75()->mutable_debug_park_assist_parallel_46c()->set_swar_trgtang1(swar_trgtang1(bytes, length));
  chassis->mutable_cx75()->mutable_debug_park_assist_parallel_46c()->set_swar_reqactv1(swar_reqactv1(bytes, length));
  chassis->mutable_cx75()->mutable_debug_park_assist_parallel_46c()->set_swar_reqact1(swar_reqact1(bytes, length));
  chassis->mutable_cx75()->mutable_debug_park_assist_parallel_46c()->set_strwhltctlfdbkreqactrc1(strwhltctlfdbkreqactrc1(bytes, length));
  chassis->mutable_cx75()->mutable_debug_park_assist_parallel_46c()->set_strwhltctlfdbkreqactprotval1(strwhltctlfdbkreqactprotval1(bytes, length));
  chassis->mutable_cx75()->mutable_debug_park_assist_parallel_46c()->set_strwhltctlfdbkreqact1(strwhltctlfdbkreqact1(bytes, length));
  chassis->mutable_cx75()->mutable_debug_park_assist_parallel_46c()->set_strwhlangreqprtval1(strwhlangreqprtval1(bytes, length));
  chassis->mutable_cx75()->mutable_debug_park_assist_parallel_46c()->set_strwhlangreqarc1(strwhlangreqarc1(bytes, length));
}

// config detail: {'name': 'swar_trgtang1', 'offset': 0.0, 'precision': 0.0625, 'len': 16, 'is_signed_var': True, 'physical_range': '[-2048|2047.9375]', 'bit': 23, 'type': 'double', 'order': 'motorola', 'physical_unit': 'Degree'}
double Debugparkassistparallel46c::swar_trgtang1(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(0, 8);

  Byte t1(bytes + 3);
  int32_t t = t1.get_byte(0, 8);
  x <<= 8;
  x |= t;

  x <<= 16;
  x >>= 16;

  double ret = x * 0.062500;
  return ret;
}

// config detail: {'name': 'swar_reqactv1', 'enum': {0: 'SWAR_REQACTV1_VALID', 1: 'SWAR_REQACTV1_INVALID'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 8, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Debug_park_assist_parallel_46c::Swar_reqactv1Type Debugparkassistparallel46c::swar_reqactv1(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 1);
  int32_t x = t0.get_byte(0, 1);

  Debug_park_assist_parallel_46c::Swar_reqactv1Type ret =  static_cast<Debug_park_assist_parallel_46c::Swar_reqactv1Type>(x);
  return ret;
}

// config detail: {'name': 'swar_reqact1', 'enum': {0: 'SWAR_REQACT1_FALSE', 1: 'SWAR_REQACT1_TRUE'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 9, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Debug_park_assist_parallel_46c::Swar_reqact1Type Debugparkassistparallel46c::swar_reqact1(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 1);
  int32_t x = t0.get_byte(1, 1);

  Debug_park_assist_parallel_46c::Swar_reqact1Type ret =  static_cast<Debug_park_assist_parallel_46c::Swar_reqact1Type>(x);
  return ret;
}

// config detail: {'name': 'strwhltctlfdbkreqactrc1', 'offset': 0.0, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'physical_range': '[0|3]', 'bit': 1, 'type': 'int', 'order': 'motorola', 'physical_unit': ''}
int Debugparkassistparallel46c::strwhltctlfdbkreqactrc1(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 0);
  int32_t x = t0.get_byte(0, 2);

  int ret = x;
  return ret;
}

// config detail: {'name': 'strwhltctlfdbkreqactprotval1', 'offset': 0.0, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'physical_range': '[0|3]', 'bit': 5, 'type': 'int', 'order': 'motorola', 'physical_unit': ''}
int Debugparkassistparallel46c::strwhltctlfdbkreqactprotval1(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 0);
  int32_t x = t0.get_byte(4, 2);

  int ret = x;
  return ret;
}

// config detail: {'name': 'strwhltctlfdbkreqact1', 'enum': {0: 'STRWHLTCTLFDBKREQACT1_FALSE', 1: 'STRWHLTCTLFDBKREQACT1_TRUE'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 3, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Debug_park_assist_parallel_46c::Strwhltctlfdbkreqact1Type Debugparkassistparallel46c::strwhltctlfdbkreqact1(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 0);
  int32_t x = t0.get_byte(3, 1);

  Debug_park_assist_parallel_46c::Strwhltctlfdbkreqact1Type ret =  static_cast<Debug_park_assist_parallel_46c::Strwhltctlfdbkreqact1Type>(x);
  return ret;
}

// config detail: {'name': 'strwhlangreqprtval1', 'offset': 0.0, 'precision': 1.0, 'len': 18, 'is_signed_var': False, 'physical_range': '[0|262143]', 'bit': 33, 'type': 'int', 'order': 'motorola', 'physical_unit': ''}
int Debugparkassistparallel46c::strwhlangreqprtval1(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 4);
  int32_t x = t0.get_byte(0, 2);

  Byte t1(bytes + 5);
  int32_t t = t1.get_byte(0, 8);
  x <<= 8;
  x |= t;

  Byte t2(bytes + 6);
  t = t2.get_byte(0, 8);
  x <<= 8;
  x |= t;

  int ret = x;
  return ret;
}

// config detail: {'name': 'strwhlangreqarc1', 'offset': 0.0, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'physical_range': '[0|3]', 'bit': 35, 'type': 'int', 'order': 'motorola', 'physical_unit': ''}
int Debugparkassistparallel46c::strwhlangreqarc1(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 4);
  int32_t x = t0.get_byte(2, 2);

  int ret = x;
  return ret;
}
}  // namespace cx75
}  // namespace canbus
}  // namespace apollo
