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

#include "modules/canbus/vehicle/cx75/protocol/mrr_0x238_238.h"

#include "glog/logging.h"

#include "modules/drivers/canbus/common/byte.h"
#include "modules/drivers/canbus/common/canbus_consts.h"

namespace jmc_auto {
namespace canbus {
namespace cx75 {

using ::jmc_auto::drivers::canbus::Byte;

Mrr0x238238::Mrr0x238238() {}
const int32_t Mrr0x238238::ID = 0x238;

void Mrr0x238238::Parse(const std::uint8_t* bytes, int32_t length,
                         ChassisDetail* chassis) const {
  chassis->mutable_cx75()->mutable_mrr_0x238_238()->set_acc_tgtaxlowercomftband(acc_tgtaxlowercomftband(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x238_238()->set_acc_tgtaxupperlim(acc_tgtaxupperlim(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x238_238()->set_acc_tgtaxlowerlim(acc_tgtaxlowerlim(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x238_238()->set_acc_tgtax(acc_tgtax(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x238_238()->set_rolling_counter_0x238(rolling_counter_0x238(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x238_238()->set_checksum_0x238(checksum_0x238(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x238_238()->set_acc_tgtaxuppercomftband(acc_tgtaxuppercomftband(bytes, length));
}

// config detail: {'name': 'acc_tgtaxlowercomftband', 'offset': 0.0, 'precision': 0.05, 'len': 8, 'is_signed_var': False, 'physical_range': '[0|3.2]', 'bit': 15, 'type': 'double', 'order': 'motorola', 'physical_unit': 'm s2'}
double Mrr0x238238::acc_tgtaxlowercomftband(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 1);
  int32_t x = t0.get_byte(0, 8);

  double ret = x * 0.050000;
  return ret;
}

// config detail: {'name': 'acc_tgtaxupperlim', 'offset': 0.0, 'precision': 0.1, 'len': 8, 'is_signed_var': False, 'physical_range': '[0|12.7]', 'bit': 23, 'type': 'double', 'order': 'motorola', 'physical_unit': 'm s3'}
double Mrr0x238238::acc_tgtaxupperlim(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(0, 8);

  double ret = x * 0.100000;
  return ret;
}

// config detail: {'name': 'acc_tgtaxlowerlim', 'offset': -12.7, 'precision': 0.1, 'len': 8, 'is_signed_var': False, 'physical_range': '[-12.7|0]', 'bit': 31, 'type': 'double', 'order': 'motorola', 'physical_unit': 'm s3'}
double Mrr0x238238::acc_tgtaxlowerlim(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 3);
  int32_t x = t0.get_byte(0, 8);

  double ret = x * 0.100000 + -12.700000;
  return ret;
}

// config detail: {'name': 'acc_tgtax', 'offset': -5.0, 'precision': 0.05, 'len': 11, 'is_signed_var': False, 'physical_range': '[-5|7.75]', 'bit': 47, 'type': 'double', 'order': 'motorola', 'physical_unit': 'm s2'}
double Mrr0x238238::acc_tgtax(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 5);
  int32_t x = t0.get_byte(0, 8);

  Byte t1(bytes + 6);
  int32_t t = t1.get_byte(5, 3);
  x <<= 3;
  x |= t;

  double ret = x * 0.050000 + -5.000000;
  return ret;
}

// config detail: {'name': 'rolling_counter_0x238', 'offset': 0.0, 'precision': 1.0, 'len': 4, 'is_signed_var': False, 'physical_range': '[0|15]', 'bit': 51, 'type': 'int', 'order': 'motorola', 'physical_unit': ''}
int Mrr0x238238::rolling_counter_0x238(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 6);
  int32_t x = t0.get_byte(0, 4);

  int ret = x;
  return ret;
}

// config detail: {'name': 'checksum_0x238', 'offset': 0.0, 'precision': 1.0, 'len': 8, 'is_signed_var': False, 'physical_range': '[0|255]', 'bit': 63, 'type': 'int', 'order': 'motorola', 'physical_unit': ''}
int Mrr0x238238::checksum_0x238(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 7);
  int32_t x = t0.get_byte(0, 8);

  int ret = x;
  return ret;
}

// config detail: {'name': 'acc_tgtaxuppercomftband', 'offset': 0.0, 'precision': 0.05, 'len': 8, 'is_signed_var': False, 'physical_range': '[0|3.2]', 'bit': 7, 'type': 'double', 'order': 'motorola', 'physical_unit': 'm s2'}
double Mrr0x238238::acc_tgtaxuppercomftband(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 0);
  int32_t x = t0.get_byte(0, 8);

  double ret = x * 0.050000;
  return ret;
}
}  // namespace cx75
}  // namespace canbus
}  // namespace jmc_auto
