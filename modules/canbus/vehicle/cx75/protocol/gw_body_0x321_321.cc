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

#include "modules/canbus/vehicle/cx75/protocol/gw_body_0x321_321.h"

#include "glog/logging.h"

#include "modules/drivers/canbus/common/byte.h"
#include "modules/drivers/canbus/common/canbus_consts.h"

namespace jmc_auto {
namespace canbus {
namespace cx75 {

using ::jmc_auto::drivers::canbus::Byte;

Gwbody0x321321::Gwbody0x321321() {}
const int32_t Gwbody0x321321::ID = 0x321;

void Gwbody0x321321::Parse(const std::uint8_t* bytes, int32_t length,
                         ChassisDetail* chassis) const {
  chassis->mutable_cx75()->mutable_gw_body_0x321_321()->set_bcm_outsidetempdig(bcm_outsidetempdig(bytes, length));
  chassis->mutable_cx75()->mutable_gw_body_0x321_321()->set_bcm_outsidetemp(bcm_outsidetemp(bytes, length));
  chassis->mutable_cx75()->mutable_gw_body_0x321_321()->set_bcm_driving_mode_req_bcm(bcm_driving_mode_req_bcm(bytes, length));
  chassis->mutable_cx75()->mutable_gw_body_0x321_321()->set_bcm_powermode(bcm_powermode(bytes, length));
  chassis->mutable_cx75()->mutable_gw_body_0x321_321()->set_bcm_frntfoglmpsts(bcm_frntfoglmpsts(bytes, length));
  chassis->mutable_cx75()->mutable_gw_body_0x321_321()->set_bcm_lowbeamsts(bcm_lowbeamsts(bytes, length));
  chassis->mutable_cx75()->mutable_gw_body_0x321_321()->set_bcm_highbeamsts(bcm_highbeamsts(bytes, length));
  chassis->mutable_cx75()->mutable_gw_body_0x321_321()->set_bcm_ss_enablests(bcm_ss_enablests(bytes, length));
  chassis->mutable_cx75()->mutable_gw_body_0x321_321()->set_bcm_reardef_status(bcm_reardef_status(bytes, length));
  chassis->mutable_cx75()->mutable_gw_body_0x321_321()->set_bcm_brakefluidsts(bcm_brakefluidsts(bytes, length));
  chassis->mutable_cx75()->mutable_gw_body_0x321_321()->set_bcm_autolampsts(bcm_autolampsts(bytes, length));
  chassis->mutable_cx75()->mutable_gw_body_0x321_321()->set_bcm_poslmpsts(bcm_poslmpsts(bytes, length));
  chassis->mutable_cx75()->mutable_gw_body_0x321_321()->set_bcm_bgllumlvlsetting(bcm_bgllumlvlsetting(bytes, length));
  chassis->mutable_cx75()->mutable_gw_body_0x321_321()->set_bcm_reverse_gear(bcm_reverse_gear(bytes, length));
}

// config detail: {'name': 'bcm_outsidetempdig', 'enum': {0: 'BCM_OUTSIDETEMPDIG_NOFAULT', 1: 'BCM_OUTSIDETEMPDIG_SHORTCIRCUIT', 2: 'BCM_OUTSIDETEMPDIG_OPENCIRCUIT'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 1, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Gw_body_0x321_321::Bcm_outsidetempdigType Gwbody0x321321::bcm_outsidetempdig(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 0);
  int32_t x = t0.get_byte(0, 2);

  Gw_body_0x321_321::Bcm_outsidetempdigType ret =  static_cast<Gw_body_0x321_321::Bcm_outsidetempdigType>(x);
  return ret;
}

// config detail: {'name': 'bcm_outsidetemp', 'enum': {255: 'BCM_OUTSIDETEMP_INVALID'}, 'precision': 0.75, 'len': 8, 'is_signed_var': False, 'offset': -48.0, 'physical_range': '[-48|142.5]', 'bit': 15, 'type': 'enum', 'order': 'motorola', 'physical_unit': 'degC'}
Gw_body_0x321_321::Bcm_outsidetempType Gwbody0x321321::bcm_outsidetemp(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 1);
  int32_t x = t0.get_byte(0, 8);

  Gw_body_0x321_321::Bcm_outsidetempType ret =  static_cast<Gw_body_0x321_321::Bcm_outsidetempType>(x);
  return ret;
}

// config detail: {'name': 'bcm_driving_mode_req_bcm', 'enum': {0: 'BCM_DRIVING_MODE_REQ_BCM_NORMAL', 1: 'BCM_DRIVING_MODE_REQ_BCM_SNOW', 2: 'BCM_DRIVING_MODE_REQ_BCM_NOUSED', 3: 'BCM_DRIVING_MODE_REQ_BCM_SPORT', 4: 'BCM_DRIVING_MODE_REQ_BCM_ECO', 5: 'BCM_DRIVING_MODE_REQ_BCM_4L', 6: 'BCM_DRIVING_MODE_REQ_BCM_ROCK', 7: 'BCM_DRIVING_MODE_REQ_BCM_WETMUD', 8: 'BCM_DRIVING_MODE_REQ_BCM_SAND', 9: 'BCM_DRIVING_MODE_REQ_BCM_GHAT_FORN330L', 13: 'BCM_DRIVING_MODE_REQ_BCM_MANUAL_FORN330L', 14: 'BCM_DRIVING_MODE_REQ_BCM_ATSFAULTBCM', 15: 'BCM_DRIVING_MODE_REQ_BCM_INVALID'}, 'precision': 1.0, 'len': 4, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|15]', 'bit': 19, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Gw_body_0x321_321::Bcm_driving_mode_req_bcmType Gwbody0x321321::bcm_driving_mode_req_bcm(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(0, 4);

  Gw_body_0x321_321::Bcm_driving_mode_req_bcmType ret =  static_cast<Gw_body_0x321_321::Bcm_driving_mode_req_bcmType>(x);
  return ret;
}

// config detail: {'name': 'bcm_powermode', 'enum': {0: 'BCM_POWERMODE_UNDEFINED', 1: 'BCM_POWERMODE_OFF', 2: 'BCM_POWERMODE_ACC', 3: 'BCM_POWERMODE_ON', 4: 'BCM_POWERMODE_START'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 23, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Gw_body_0x321_321::Bcm_powermodeType Gwbody0x321321::bcm_powermode(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(5, 3);

  Gw_body_0x321_321::Bcm_powermodeType ret =  static_cast<Gw_body_0x321_321::Bcm_powermodeType>(x);
  return ret;
}

// config detail: {'name': 'bcm_frntfoglmpsts', 'enum': {0: 'BCM_FRNTFOGLMPSTS_INVALID', 1: 'BCM_FRNTFOGLMPSTS_OFF', 2: 'BCM_FRNTFOGLMPSTS_ON', 3: 'BCM_FRNTFOGLMPSTS_RESERVED'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 25, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Gw_body_0x321_321::Bcm_frntfoglmpstsType Gwbody0x321321::bcm_frntfoglmpsts(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 3);
  int32_t x = t0.get_byte(0, 2);

  Gw_body_0x321_321::Bcm_frntfoglmpstsType ret =  static_cast<Gw_body_0x321_321::Bcm_frntfoglmpstsType>(x);
  return ret;
}

// config detail: {'name': 'bcm_lowbeamsts', 'enum': {0: 'BCM_LOWBEAMSTS_INVALID', 1: 'BCM_LOWBEAMSTS_OFF', 2: 'BCM_LOWBEAMSTS_ON', 3: 'BCM_LOWBEAMSTS_RESERVED'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 27, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Gw_body_0x321_321::Bcm_lowbeamstsType Gwbody0x321321::bcm_lowbeamsts(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 3);
  int32_t x = t0.get_byte(2, 2);

  Gw_body_0x321_321::Bcm_lowbeamstsType ret =  static_cast<Gw_body_0x321_321::Bcm_lowbeamstsType>(x);
  return ret;
}

// config detail: {'name': 'bcm_highbeamsts', 'enum': {0: 'BCM_HIGHBEAMSTS_INVALID', 1: 'BCM_HIGHBEAMSTS_OFF', 2: 'BCM_HIGHBEAMSTS_ON', 3: 'BCM_HIGHBEAMSTS_RESERVED'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 29, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Gw_body_0x321_321::Bcm_highbeamstsType Gwbody0x321321::bcm_highbeamsts(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 3);
  int32_t x = t0.get_byte(4, 2);

  Gw_body_0x321_321::Bcm_highbeamstsType ret =  static_cast<Gw_body_0x321_321::Bcm_highbeamstsType>(x);
  return ret;
}

// config detail: {'name': 'bcm_ss_enablests', 'enum': {0: 'BCM_SS_ENABLESTS_INVALID', 1: 'BCM_SS_ENABLESTS_STARTSTOPISALLOW', 2: 'BCM_SS_ENABLESTS_STARTSTOPISFORBID', 3: 'BCM_SS_ENABLESTS_RESERVED'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 33, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Gw_body_0x321_321::Bcm_ss_enablestsType Gwbody0x321321::bcm_ss_enablests(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 4);
  int32_t x = t0.get_byte(0, 2);

  Gw_body_0x321_321::Bcm_ss_enablestsType ret =  static_cast<Gw_body_0x321_321::Bcm_ss_enablestsType>(x);
  return ret;
}

// config detail: {'name': 'bcm_reardef_status', 'enum': {0: 'BCM_REARDEF_STATUS_INVALID', 1: 'BCM_REARDEF_STATUS_REARDEFINACTIVE', 2: 'BCM_REARDEF_STATUS_REARDEFACTIVE', 3: 'BCM_REARDEF_STATUS_RESERVED'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 35, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Gw_body_0x321_321::Bcm_reardef_statusType Gwbody0x321321::bcm_reardef_status(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 4);
  int32_t x = t0.get_byte(2, 2);

  Gw_body_0x321_321::Bcm_reardef_statusType ret =  static_cast<Gw_body_0x321_321::Bcm_reardef_statusType>(x);
  return ret;
}

// config detail: {'name': 'bcm_brakefluidsts', 'enum': {0: 'BCM_BRAKEFLUIDSTS_INVALID', 1: 'BCM_BRAKEFLUIDSTS_NORMAL', 2: 'BCM_BRAKEFLUIDSTS_LOW', 3: 'BCM_BRAKEFLUIDSTS_RESERVED'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 37, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Gw_body_0x321_321::Bcm_brakefluidstsType Gwbody0x321321::bcm_brakefluidsts(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 4);
  int32_t x = t0.get_byte(4, 2);

  Gw_body_0x321_321::Bcm_brakefluidstsType ret =  static_cast<Gw_body_0x321_321::Bcm_brakefluidstsType>(x);
  return ret;
}

// config detail: {'name': 'bcm_autolampsts', 'enum': {0: 'BCM_AUTOLAMPSTS_INVALID', 1: 'BCM_AUTOLAMPSTS_INACTIVE', 2: 'BCM_AUTOLAMPSTS_ACTIVE', 3: 'BCM_AUTOLAMPSTS_RESERVED'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 39, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Gw_body_0x321_321::Bcm_autolampstsType Gwbody0x321321::bcm_autolampsts(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 4);
  int32_t x = t0.get_byte(6, 2);

  Gw_body_0x321_321::Bcm_autolampstsType ret =  static_cast<Gw_body_0x321_321::Bcm_autolampstsType>(x);
  return ret;
}

// config detail: {'name': 'bcm_poslmpsts', 'enum': {0: 'BCM_POSLMPSTS_NOUESD', 1: 'BCM_POSLMPSTS_OFF', 2: 'BCM_POSLMPSTS_ON', 3: 'BCM_POSLMPSTS_RESERVED'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 41, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Gw_body_0x321_321::Bcm_poslmpstsType Gwbody0x321321::bcm_poslmpsts(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 5);
  int32_t x = t0.get_byte(0, 2);

  Gw_body_0x321_321::Bcm_poslmpstsType ret =  static_cast<Gw_body_0x321_321::Bcm_poslmpstsType>(x);
  return ret;
}

// config detail: {'name': 'bcm_bgllumlvlsetting', 'enum': {0: 'BCM_BGLLUMLVLSETTING_0_100', 1: 'BCM_BGLLUMLVLSETTING_0_100', 2: 'BCM_BGLLUMLVLSETTING_0_100', 3: 'BCM_BGLLUMLVLSETTING_0_100', 4: 'BCM_BGLLUMLVLSETTING_0_100', 5: 'BCM_BGLLUMLVLSETTING_0_100', 6: 'BCM_BGLLUMLVLSETTING_0_100', 7: 'BCM_BGLLUMLVLSETTING_0_100', 8: 'BCM_BGLLUMLVLSETTING_0_100', 9: 'BCM_BGLLUMLVLSETTING_0_100', 10: 'BCM_BGLLUMLVLSETTING_0_100', 11: 'BCM_BGLLUMLVLSETTING_0_100', 12: 'BCM_BGLLUMLVLSETTING_0_100', 13: 'BCM_BGLLUMLVLSETTING_0_100', 14: 'BCM_BGLLUMLVLSETTING_0_100', 15: 'BCM_BGLLUMLVLSETTING_0_100', 16: 'BCM_BGLLUMLVLSETTING_0_100', 17: 'BCM_BGLLUMLVLSETTING_0_100', 18: 'BCM_BGLLUMLVLSETTING_0_100', 19: 'BCM_BGLLUMLVLSETTING_0_100', 20: 'BCM_BGLLUMLVLSETTING_0_100', 21: 'BCM_BGLLUMLVLSETTING_0_100', 22: 'BCM_BGLLUMLVLSETTING_0_100', 23: 'BCM_BGLLUMLVLSETTING_0_100', 24: 'BCM_BGLLUMLVLSETTING_0_100', 25: 'BCM_BGLLUMLVLSETTING_0_100', 26: 'BCM_BGLLUMLVLSETTING_0_100', 27: 'BCM_BGLLUMLVLSETTING_0_100', 28: 'BCM_BGLLUMLVLSETTING_0_100', 29: 'BCM_BGLLUMLVLSETTING_0_100', 30: 'BCM_BGLLUMLVLSETTING_0_100', 31: 'BCM_BGLLUMLVLSETTING_0_100', 32: 'BCM_BGLLUMLVLSETTING_0_100', 33: 'BCM_BGLLUMLVLSETTING_0_100', 34: 'BCM_BGLLUMLVLSETTING_0_100', 35: 'BCM_BGLLUMLVLSETTING_0_100', 36: 'BCM_BGLLUMLVLSETTING_0_100', 37: 'BCM_BGLLUMLVLSETTING_0_100', 38: 'BCM_BGLLUMLVLSETTING_0_100', 39: 'BCM_BGLLUMLVLSETTING_0_100', 40: 'BCM_BGLLUMLVLSETTING_0_100', 41: 'BCM_BGLLUMLVLSETTING_0_100', 42: 'BCM_BGLLUMLVLSETTING_0_100', 43: 'BCM_BGLLUMLVLSETTING_0_100', 44: 'BCM_BGLLUMLVLSETTING_0_100', 45: 'BCM_BGLLUMLVLSETTING_0_100', 46: 'BCM_BGLLUMLVLSETTING_0_100', 47: 'BCM_BGLLUMLVLSETTING_0_100', 48: 'BCM_BGLLUMLVLSETTING_0_100', 49: 'BCM_BGLLUMLVLSETTING_0_100', 50: 'BCM_BGLLUMLVLSETTING_0_100', 51: 'BCM_BGLLUMLVLSETTING_0_100', 52: 'BCM_BGLLUMLVLSETTING_0_100', 53: 'BCM_BGLLUMLVLSETTING_0_100', 54: 'BCM_BGLLUMLVLSETTING_0_100', 55: 'BCM_BGLLUMLVLSETTING_0_100', 56: 'BCM_BGLLUMLVLSETTING_0_100', 57: 'BCM_BGLLUMLVLSETTING_0_100', 58: 'BCM_BGLLUMLVLSETTING_0_100', 59: 'BCM_BGLLUMLVLSETTING_0_100', 60: 'BCM_BGLLUMLVLSETTING_0_100', 61: 'BCM_BGLLUMLVLSETTING_0_100', 62: 'BCM_BGLLUMLVLSETTING_0_100', 63: 'BCM_BGLLUMLVLSETTING_0_100', 64: 'BCM_BGLLUMLVLSETTING_0_100', 65: 'BCM_BGLLUMLVLSETTING_0_100', 66: 'BCM_BGLLUMLVLSETTING_0_100', 67: 'BCM_BGLLUMLVLSETTING_0_100', 68: 'BCM_BGLLUMLVLSETTING_0_100', 69: 'BCM_BGLLUMLVLSETTING_0_100', 70: 'BCM_BGLLUMLVLSETTING_0_100', 71: 'BCM_BGLLUMLVLSETTING_0_100', 72: 'BCM_BGLLUMLVLSETTING_0_100', 73: 'BCM_BGLLUMLVLSETTING_0_100', 74: 'BCM_BGLLUMLVLSETTING_0_100', 75: 'BCM_BGLLUMLVLSETTING_0_100', 76: 'BCM_BGLLUMLVLSETTING_0_100', 77: 'BCM_BGLLUMLVLSETTING_0_100', 78: 'BCM_BGLLUMLVLSETTING_0_100', 79: 'BCM_BGLLUMLVLSETTING_0_100', 80: 'BCM_BGLLUMLVLSETTING_0_100', 81: 'BCM_BGLLUMLVLSETTING_0_100', 82: 'BCM_BGLLUMLVLSETTING_0_100', 83: 'BCM_BGLLUMLVLSETTING_0_100', 84: 'BCM_BGLLUMLVLSETTING_0_100', 85: 'BCM_BGLLUMLVLSETTING_0_100', 86: 'BCM_BGLLUMLVLSETTING_0_100', 87: 'BCM_BGLLUMLVLSETTING_0_100', 88: 'BCM_BGLLUMLVLSETTING_0_100', 89: 'BCM_BGLLUMLVLSETTING_0_100', 90: 'BCM_BGLLUMLVLSETTING_0_100', 91: 'BCM_BGLLUMLVLSETTING_0_100', 92: 'BCM_BGLLUMLVLSETTING_0_100', 93: 'BCM_BGLLUMLVLSETTING_0_100', 94: 'BCM_BGLLUMLVLSETTING_0_100', 95: 'BCM_BGLLUMLVLSETTING_0_100', 96: 'BCM_BGLLUMLVLSETTING_0_100', 97: 'BCM_BGLLUMLVLSETTING_0_100', 98: 'BCM_BGLLUMLVLSETTING_0_100', 99: 'BCM_BGLLUMLVLSETTING_0_100', 100: 'BCM_BGLLUMLVLSETTING_0_100'}, 'precision': 1.0, 'len': 8, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|255]', 'bit': 55, 'type': 'enum', 'order': 'motorola', 'physical_unit': '%'}
Gw_body_0x321_321::Bcm_bgllumlvlsettingType Gwbody0x321321::bcm_bgllumlvlsetting(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 6);
  int32_t x = t0.get_byte(0, 8);

  Gw_body_0x321_321::Bcm_bgllumlvlsettingType ret =  static_cast<Gw_body_0x321_321::Bcm_bgllumlvlsettingType>(x);
  return ret;
}

// config detail: {'name': 'bcm_reverse_gear', 'enum': {0: 'BCM_REVERSE_GEAR_UNDEFINED', 1: 'BCM_REVERSE_GEAR_NOTINREVERSEGEAR', 2: 'BCM_REVERSE_GEAR_INREVERSEGEAR', 3: 'BCM_REVERSE_GEAR_RESERVED'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 7, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Gw_body_0x321_321::Bcm_reverse_gearType Gwbody0x321321::bcm_reverse_gear(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 0);
  int32_t x = t0.get_byte(6, 2);

  Gw_body_0x321_321::Bcm_reverse_gearType ret =  static_cast<Gw_body_0x321_321::Bcm_reverse_gearType>(x);
  return ret;
}
}  // namespace cx75
}  // namespace canbus
}  // namespace jmc_auto
