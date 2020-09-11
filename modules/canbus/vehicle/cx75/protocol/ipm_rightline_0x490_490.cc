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

#include "modules/canbus/vehicle/cx75/protocol/ipm_rightline_0x490_490.h"

#include "glog/logging.h"

#include "modules/drivers/canbus/common/byte.h"
#include "modules/drivers/canbus/common/canbus_consts.h"

namespace jmc_auto {
namespace canbus {
namespace cx75 {

using ::jmc_auto::drivers::canbus::Byte;

Ipmrightline0x490490::Ipmrightline0x490490() {}
const int32_t Ipmrightline0x490490::ID = 0x490;

void Ipmrightline0x490490::Parse(const std::uint8_t* bytes, int32_t length,
                         ChassisDetail* chassis) const {
  chassis->mutable_cx75()->mutable_ipm_rightline_0x490_490()->set_ipm_rightline_dy(ipm_rightline_dy(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_rightline_0x490_490()->set_ipm_rightline_dx_lookhead(ipm_rightline_dx_lookhead(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_rightline_0x490_490()->set_ipm_rightline_hor_curve(ipm_rightline_hor_curve(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_rightline_0x490_490()->set_ipm_rightline_yawangle(ipm_rightline_yawangle(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_rightline_0x490_490()->set_ipm_rightline_dx_start(ipm_rightline_dx_start(bytes, length));
}

// config detail: {'name': 'ipm_rightline_dy', 'offset': -8.0, 'precision': 0.00390625, 'len': 12, 'is_signed_var': False, 'physical_range': '[-8|7.99609375]', 'bit': 15, 'type': 'double', 'order': 'motorola', 'physical_unit': 'm'}
double Ipmrightline0x490490::ipm_rightline_dy(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 1);
  int32_t x = t0.get_byte(0, 8);

  Byte t1(bytes + 2);
  int32_t t = t1.get_byte(4, 4);
  x <<= 4;
  x |= t;

  double ret = x * 0.003906 + -8.000000;
  return ret;
}

// config detail: {'name': 'ipm_rightline_dx_lookhead', 'offset': 0.0, 'precision': 0.25, 'len': 9, 'is_signed_var': False, 'physical_range': '[0|127.75]', 'bit': 19, 'type': 'double', 'order': 'motorola', 'physical_unit': 'm'}
double Ipmrightline0x490490::ipm_rightline_dx_lookhead(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(0, 4);

  Byte t1(bytes + 3);
  int32_t t = t1.get_byte(3, 5);
  x <<= 5;
  x |= t;

  double ret = x * 0.250000;
  return ret;
}

// config detail: {'name': 'ipm_rightline_hor_curve', 'offset': -0.015, 'precision': 0.0001, 'len': 10, 'is_signed_var': False, 'physical_range': '[-0.015|0.0513]', 'bit': 26, 'type': 'double', 'order': 'motorola', 'physical_unit': ''}
double Ipmrightline0x490490::ipm_rightline_hor_curve(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 3);
  int32_t x = t0.get_byte(0, 3);

  Byte t1(bytes + 4);
  int32_t t = t1.get_byte(1, 7);
  x <<= 7;
  x |= t;

  double ret = x * 0.000100 + -0.015000;
  return ret;
}

// config detail: {'name': 'ipm_rightline_yawangle', 'offset': -1.0, 'precision': 0.000488281, 'len': 12, 'is_signed_var': False, 'physical_range': '[-1|0.999510695]', 'bit': 47, 'type': 'double', 'order': 'motorola', 'physical_unit': ''}
double Ipmrightline0x490490::ipm_rightline_yawangle(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 5);
  int32_t x = t0.get_byte(0, 8);

  Byte t1(bytes + 6);
  int32_t t = t1.get_byte(4, 4);
  x <<= 4;
  x |= t;

  double ret = x * 0.000488 + -1.000000;
  return ret;
}

// config detail: {'name': 'ipm_rightline_dx_start', 'offset': 0.0, 'precision': 0.25, 'len': 8, 'is_signed_var': False, 'physical_range': '[0|63.75]', 'bit': 7, 'type': 'double', 'order': 'motorola', 'physical_unit': 'm'}
double Ipmrightline0x490490::ipm_rightline_dx_start(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 0);
  int32_t x = t0.get_byte(0, 8);

  double ret = x * 0.250000;
  return ret;
}
}  // namespace cx75
}  // namespace canbus
}  // namespace jmc_auto
