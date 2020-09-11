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

#include "modules/canbus/vehicle/cx75/protocol/pam_0x271_271.h"

#include "glog/logging.h"

#include "modules/drivers/canbus/common/byte.h"
#include "modules/drivers/canbus/common/canbus_consts.h"

namespace jmc_auto {
namespace canbus {
namespace cx75 {

using ::jmc_auto::drivers::canbus::Byte;

Pam0x271271::Pam0x271271() {}
const int32_t Pam0x271271::ID = 0x271;

void Pam0x271271::Parse(const std::uint8_t* bytes, int32_t length,
                         ChassisDetail* chassis) const {
  chassis->mutable_cx75()->mutable_pam_0x271_271()->set_pam_infodisplayreq(pam_infodisplayreq(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x271_271()->set_pam_objectstsflm(pam_objectstsflm(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x271_271()->set_pam_objectstsflc(pam_objectstsflc(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x271_271()->set_pam_objectstsfrc(pam_objectstsfrc(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x271_271()->set_pam_objectstsfrm(pam_objectstsfrm(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x271_271()->set_pam_objectstsrlm(pam_objectstsrlm(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x271_271()->set_pam_objectstsrlc(pam_objectstsrlc(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x271_271()->set_pam_objectstsrrc(pam_objectstsrrc(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x271_271()->set_pam_objectstsrrm(pam_objectstsrrm(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x271_271()->set_pam_chimecmdsoundstatus(pam_chimecmdsoundstatus(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x271_271()->set_pam_rearsystemworksts(pam_rearsystemworksts(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x271_271()->set_pam_frontsystemworksts(pam_frontsystemworksts(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x271_271()->set_pam_parkingbarsts(pam_parkingbarsts(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x271_271()->set_pam_chimecmdsoundcadence(pam_chimecmdsoundcadence(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x271_271()->set_pam_parkingbarpercent(pam_parkingbarpercent(bytes, length));
}

// config detail: {'name': 'pam_infodisplayreq', 'enum': {0: 'PAM_INFODISPLAYREQ_NO_REQUEST', 1: 'PAM_INFODISPLAYREQ_REQ_FORWARD_AGAIN', 2: 'PAM_INFODISPLAYREQ_REQ_TURN_LEVER', 3: 'PAM_INFODISPLAYREQ_REQ_GEAR_P', 4: 'PAM_INFODISPLAYREQ_REQ_CONFIRM_SWITCH', 5: 'PAM_INFODISPLAYREQ_REQ_SEARCHINGPROCESS', 6: 'PAM_INFODISPLAYREQ_REQ_DRIVE_FW', 7: 'PAM_INFODISPLAYREQ_REQ_STOP', 8: 'PAM_INFODISPLAYREQ_REQ_FUNCTION_SELECT', 9: 'PAM_INFODISPLAYREQ_REQ_FUNCTION_OFF', 10: 'PAM_INFODISPLAYREQ_REQ_PROCESS_BAR', 11: 'PAM_INFODISPLAYREQ_PPSC_REQUEST_ONLY', 12: 'PAM_INFODISPLAYREQ_CPSC_REQUEST_ONLY', 13: 'PAM_INFODISPLAYREQ_PPSC_CPSC_REQUEST', 14: 'PAM_INFODISPLAYREQ_REQ_GEAR_R', 15: 'PAM_INFODISPLAYREQ_REQ_GEAR_D', 16: 'PAM_INFODISPLAYREQ_REQ_DRIVE_BW', 17: 'PAM_INFODISPLAYREQ_REQ_SLOW_DOWN', 18: 'PAM_INFODISPLAYREQ_REQ_RELEASE_BRAKE_ANDSTEERING_WHEEL', 19: 'PAM_INFODISPLAYREQ_REQ_CLOSE_DOOR', 20: 'PAM_INFODISPLAYREQ_REQ_BUCKLE_SEAT_BELT', 21: 'PAM_INFODISPLAYREQ_REQ_REPRESS_DEAD_MAN_SWITCH', 22: 'PAM_INFODISPLAYREQ_REQ_PRESS_BRAKE_PEDAL', 23: 'PAM_INFODISPLAYREQ_REQ_GEAR_R_AND_BRAKE', 24: 'PAM_INFODISPLAYREQ_REQ_FUNCTION_COMPLETE', 25: 'PAM_INFODISPLAYREQ_REQ_FUNCTION_NOT_AVAILABLE', 26: 'PAM_INFODISPLAYREQ_RESERVED'}, 'precision': 1.0, 'len': 8, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|255]', 'bit': 15, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x271_271::Pam_infodisplayreqType Pam0x271271::pam_infodisplayreq(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 1);
  int32_t x = t0.get_byte(0, 8);

  Pam_0x271_271::Pam_infodisplayreqType ret =  static_cast<Pam_0x271_271::Pam_infodisplayreqType>(x);
  return ret;
}

// config detail: {'name': 'pam_objectstsflm', 'enum': {0: 'PAM_OBJECTSTSFLM_NO_OBJECT', 1: 'PAM_OBJECTSTSFLM_OBJECT_IN_ZONE_1', 2: 'PAM_OBJECTSTSFLM_OBJECT_ZONE_2', 3: 'PAM_OBJECTSTSFLM_OBJECT_ZONE_3', 4: 'PAM_OBJECTSTSFLM_OBJECT_ZONE_4', 5: 'PAM_OBJECTSTSFLM_OBJECT_ZONE_5'}, 'precision': 1.0, 'len': 4, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|15]', 'bit': 19, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x271_271::Pam_objectstsflmType Pam0x271271::pam_objectstsflm(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(0, 4);

  Pam_0x271_271::Pam_objectstsflmType ret =  static_cast<Pam_0x271_271::Pam_objectstsflmType>(x);
  return ret;
}

// config detail: {'name': 'pam_objectstsflc', 'enum': {0: 'PAM_OBJECTSTSFLC_NO_OBJECT', 1: 'PAM_OBJECTSTSFLC_OBJECT_IN_ZONE_1', 2: 'PAM_OBJECTSTSFLC_OBJECT_ZONE_2', 3: 'PAM_OBJECTSTSFLC_OBJECT_ZONE_3'}, 'precision': 1.0, 'len': 4, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|15]', 'bit': 23, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x271_271::Pam_objectstsflcType Pam0x271271::pam_objectstsflc(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(4, 4);

  Pam_0x271_271::Pam_objectstsflcType ret =  static_cast<Pam_0x271_271::Pam_objectstsflcType>(x);
  return ret;
}

// config detail: {'name': 'pam_objectstsfrc', 'enum': {0: 'PAM_OBJECTSTSFRC_NO_OBJECT', 1: 'PAM_OBJECTSTSFRC_OBJECT_IN_ZONE_1', 2: 'PAM_OBJECTSTSFRC_OBJECT_ZONE_2', 3: 'PAM_OBJECTSTSFRC_OBJECT_ZONE_3'}, 'precision': 1.0, 'len': 4, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|15]', 'bit': 27, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x271_271::Pam_objectstsfrcType Pam0x271271::pam_objectstsfrc(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 3);
  int32_t x = t0.get_byte(0, 4);

  Pam_0x271_271::Pam_objectstsfrcType ret =  static_cast<Pam_0x271_271::Pam_objectstsfrcType>(x);
  return ret;
}

// config detail: {'name': 'pam_objectstsfrm', 'enum': {0: 'PAM_OBJECTSTSFRM_NO_OBJECT', 1: 'PAM_OBJECTSTSFRM_OBJECT_IN_ZONE_1', 2: 'PAM_OBJECTSTSFRM_OBJECT_ZONE_2', 3: 'PAM_OBJECTSTSFRM_OBJECT_ZONE_3', 4: 'PAM_OBJECTSTSFRM_OBJECT_ZONE_4', 5: 'PAM_OBJECTSTSFRM_OBJECT_ZONE_5'}, 'precision': 1.0, 'len': 4, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|15]', 'bit': 31, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x271_271::Pam_objectstsfrmType Pam0x271271::pam_objectstsfrm(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 3);
  int32_t x = t0.get_byte(4, 4);

  Pam_0x271_271::Pam_objectstsfrmType ret =  static_cast<Pam_0x271_271::Pam_objectstsfrmType>(x);
  return ret;
}

// config detail: {'name': 'pam_objectstsrlm', 'enum': {0: 'PAM_OBJECTSTSRLM_NO_OBJECT', 1: 'PAM_OBJECTSTSRLM_OBJECT_IN_ZONE1', 2: 'PAM_OBJECTSTSRLM_OBJECT_ZONE2', 3: 'PAM_OBJECTSTSRLM_OBJECT_ZONE3', 4: 'PAM_OBJECTSTSRLM_OBJECT_ZONE4', 5: 'PAM_OBJECTSTSRLM_OBJECT_ZONE5', 6: 'PAM_OBJECTSTSRLM_OBJECT_ZONE6', 7: 'PAM_OBJECTSTSRLM_OBJECT_ZONE7', 8: 'PAM_OBJECTSTSRLM_RESERVED'}, 'precision': 1.0, 'len': 4, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|15]', 'bit': 35, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x271_271::Pam_objectstsrlmType Pam0x271271::pam_objectstsrlm(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 4);
  int32_t x = t0.get_byte(0, 4);

  Pam_0x271_271::Pam_objectstsrlmType ret =  static_cast<Pam_0x271_271::Pam_objectstsrlmType>(x);
  return ret;
}

// config detail: {'name': 'pam_objectstsrlc', 'enum': {0: 'PAM_OBJECTSTSRLC_NO_OBJECT', 1: 'PAM_OBJECTSTSRLC_OBJECT_IN_ZONE_1', 2: 'PAM_OBJECTSTSRLC_OBJECT_ZONE_2', 3: 'PAM_OBJECTSTSRLC_OBJECT_ZONE_3'}, 'precision': 1.0, 'len': 4, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|15]', 'bit': 39, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x271_271::Pam_objectstsrlcType Pam0x271271::pam_objectstsrlc(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 4);
  int32_t x = t0.get_byte(4, 4);

  Pam_0x271_271::Pam_objectstsrlcType ret =  static_cast<Pam_0x271_271::Pam_objectstsrlcType>(x);
  return ret;
}

// config detail: {'name': 'pam_objectstsrrc', 'enum': {0: 'PAM_OBJECTSTSRRC_NO_OBJECT', 1: 'PAM_OBJECTSTSRRC_OBJECT_IN_ZONE_1', 2: 'PAM_OBJECTSTSRRC_OBJECT_ZONE_2', 3: 'PAM_OBJECTSTSRRC_OBJECT_ZONE_3'}, 'precision': 1.0, 'len': 4, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|15]', 'bit': 43, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x271_271::Pam_objectstsrrcType Pam0x271271::pam_objectstsrrc(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 5);
  int32_t x = t0.get_byte(0, 4);

  Pam_0x271_271::Pam_objectstsrrcType ret =  static_cast<Pam_0x271_271::Pam_objectstsrrcType>(x);
  return ret;
}

// config detail: {'name': 'pam_objectstsrrm', 'enum': {0: 'PAM_OBJECTSTSRRM_NO_OBJECT', 1: 'PAM_OBJECTSTSRRM_OBJECT_IN_ZONE_1', 2: 'PAM_OBJECTSTSRRM_OBJECT_ZONE_2', 3: 'PAM_OBJECTSTSRRM_OBJECT_ZONE_3', 4: 'PAM_OBJECTSTSRRM_OBJECT_ZONE_4', 5: 'PAM_OBJECTSTSRRM_OBJECT_ZONE_5', 6: 'PAM_OBJECTSTSRRM_OBJECT_ZONE_6', 7: 'PAM_OBJECTSTSRRM_OBJECT_ZONE_7'}, 'precision': 1.0, 'len': 4, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|15]', 'bit': 47, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x271_271::Pam_objectstsrrmType Pam0x271271::pam_objectstsrrm(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 5);
  int32_t x = t0.get_byte(4, 4);

  Pam_0x271_271::Pam_objectstsrrmType ret =  static_cast<Pam_0x271_271::Pam_objectstsrrmType>(x);
  return ret;
}

// config detail: {'name': 'pam_chimecmdsoundstatus', 'enum': {0: 'PAM_CHIMECMDSOUNDSTATUS_NOWARNING', 1: 'PAM_CHIMECMDSOUNDSTATUS_FRONTSYSTEMWARNING', 2: 'PAM_CHIMECMDSOUNDSTATUS_REARSYSTEMWARNING', 3: 'PAM_CHIMECMDSOUNDSTATUS_APA'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 49, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x271_271::Pam_chimecmdsoundstatusType Pam0x271271::pam_chimecmdsoundstatus(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 6);
  int32_t x = t0.get_byte(0, 2);

  Pam_0x271_271::Pam_chimecmdsoundstatusType ret =  static_cast<Pam_0x271_271::Pam_chimecmdsoundstatusType>(x);
  return ret;
}

// config detail: {'name': 'pam_rearsystemworksts', 'enum': {0: 'PAM_REARSYSTEMWORKSTS_DISABLE', 1: 'PAM_REARSYSTEMWORKSTS_ENABLE', 2: 'PAM_REARSYSTEMWORKSTS_ACTIVE', 3: 'PAM_REARSYSTEMWORKSTS_FAILED'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 51, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x271_271::Pam_rearsystemworkstsType Pam0x271271::pam_rearsystemworksts(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 6);
  int32_t x = t0.get_byte(2, 2);

  Pam_0x271_271::Pam_rearsystemworkstsType ret =  static_cast<Pam_0x271_271::Pam_rearsystemworkstsType>(x);
  return ret;
}

// config detail: {'name': 'pam_frontsystemworksts', 'enum': {0: 'PAM_FRONTSYSTEMWORKSTS_DISABLE', 1: 'PAM_FRONTSYSTEMWORKSTS_ENABLE', 2: 'PAM_FRONTSYSTEMWORKSTS_ACTIVE', 3: 'PAM_FRONTSYSTEMWORKSTS_FAILED'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 53, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x271_271::Pam_frontsystemworkstsType Pam0x271271::pam_frontsystemworksts(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 6);
  int32_t x = t0.get_byte(4, 2);

  Pam_0x271_271::Pam_frontsystemworkstsType ret =  static_cast<Pam_0x271_271::Pam_frontsystemworkstsType>(x);
  return ret;
}

// config detail: {'name': 'pam_parkingbarsts', 'enum': {0: 'PAM_PARKINGBARSTS_DISPLAY_OFF', 1: 'PAM_PARKINGBARSTS_DISPLAY_ON_FROM_TOP_TO_BOTTOM', 2: 'PAM_PARKINGBARSTS_DISPLAY_ON_FROM_BOTTOM_TO_TOP'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|2]', 'bit': 55, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x271_271::Pam_parkingbarstsType Pam0x271271::pam_parkingbarsts(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 6);
  int32_t x = t0.get_byte(6, 2);

  Pam_0x271_271::Pam_parkingbarstsType ret =  static_cast<Pam_0x271_271::Pam_parkingbarstsType>(x);
  return ret;
}

// config detail: {'name': 'pam_chimecmdsoundcadence', 'enum': {0: 'PAM_CHIMECMDSOUNDCADENCE_TONE_0_NO_WARNING', 1: 'PAM_CHIMECMDSOUNDCADENCE_TONE_1', 2: 'PAM_CHIMECMDSOUNDCADENCE_TONE_2', 3: 'PAM_CHIMECMDSOUNDCADENCE_TONE_3', 4: 'PAM_CHIMECMDSOUNDCADENCE_TONE_4', 5: 'PAM_CHIMECMDSOUNDCADENCE_TONE_5', 6: 'PAM_CHIMECMDSOUNDCADENCE_TONE_6', 7: 'PAM_CHIMECMDSOUNDCADENCE_TONE_7', 8: 'PAM_CHIMECMDSOUNDCADENCE_RPA_NOK', 9: 'PAM_CHIMECMDSOUNDCADENCE_RPA_OK', 10: 'PAM_CHIMECMDSOUNDCADENCE_TONE_10_PAM_FAILED_TONE', 11: 'PAM_CHIMECMDSOUNDCADENCE_TONE_11_PAM_WARNING_TONE', 12: 'PAM_CHIMECMDSOUNDCADENCE_TONE_12_PAM_SUCCESSFUL_TONE'}, 'precision': 1.0, 'len': 4, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|14]', 'bit': 59, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x271_271::Pam_chimecmdsoundcadenceType Pam0x271271::pam_chimecmdsoundcadence(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 7);
  int32_t x = t0.get_byte(0, 4);

  Pam_0x271_271::Pam_chimecmdsoundcadenceType ret =  static_cast<Pam_0x271_271::Pam_chimecmdsoundcadenceType>(x);
  return ret;
}

// config detail: {'name': 'pam_parkingbarpercent', 'enum': {0: 'PAM_PARKINGBARPERCENT_0PERCENT', 1: 'PAM_PARKINGBARPERCENT_1PERCENT', 2: 'PAM_PARKINGBARPERCENT_2PERCENT', 3: 'PAM_PARKINGBARPERCENT_3PERCENT', 4: 'PAM_PARKINGBARPERCENT_4PERCENT', 5: 'PAM_PARKINGBARPERCENT_5PERCENT', 6: 'PAM_PARKINGBARPERCENT_6PERCENT', 7: 'PAM_PARKINGBARPERCENT_7PERCENT', 8: 'PAM_PARKINGBARPERCENT_8PERCENT', 9: 'PAM_PARKINGBARPERCENT_9PERCENT', 10: 'PAM_PARKINGBARPERCENT_10PERCENT', 11: 'PAM_PARKINGBARPERCENT_11PERCENT', 12: 'PAM_PARKINGBARPERCENT_12PERCENT', 13: 'PAM_PARKINGBARPERCENT_13PERCENT', 14: 'PAM_PARKINGBARPERCENT_14PERCENT', 15: 'PAM_PARKINGBARPERCENT_15PERCENT', 16: 'PAM_PARKINGBARPERCENT_16PERCENT', 17: 'PAM_PARKINGBARPERCENT_17PERCENT', 18: 'PAM_PARKINGBARPERCENT_18PERCENT', 19: 'PAM_PARKINGBARPERCENT_19PERCENT', 20: 'PAM_PARKINGBARPERCENT_20PERCENT', 21: 'PAM_PARKINGBARPERCENT_21PERCENT', 22: 'PAM_PARKINGBARPERCENT_22PERCENT', 23: 'PAM_PARKINGBARPERCENT_23PERCENT', 24: 'PAM_PARKINGBARPERCENT_24PERCENT', 25: 'PAM_PARKINGBARPERCENT_25PERCENT', 26: 'PAM_PARKINGBARPERCENT_26PERCENT', 27: 'PAM_PARKINGBARPERCENT_27PERCENT', 28: 'PAM_PARKINGBARPERCENT_28PERCENT', 29: 'PAM_PARKINGBARPERCENT_29PERCENT', 30: 'PAM_PARKINGBARPERCENT_30PERCENT', 31: 'PAM_PARKINGBARPERCENT_31PERCENT', 32: 'PAM_PARKINGBARPERCENT_32PERCENT', 33: 'PAM_PARKINGBARPERCENT_33PERCENT', 34: 'PAM_PARKINGBARPERCENT_34PERCENT', 35: 'PAM_PARKINGBARPERCENT_35PERCENT', 36: 'PAM_PARKINGBARPERCENT_36PERCENT', 37: 'PAM_PARKINGBARPERCENT_37PERCENT', 38: 'PAM_PARKINGBARPERCENT_38PERCENT', 39: 'PAM_PARKINGBARPERCENT_39PERCENT', 40: 'PAM_PARKINGBARPERCENT_40PERCENT', 41: 'PAM_PARKINGBARPERCENT_41PERCENT', 42: 'PAM_PARKINGBARPERCENT_42PERCENT', 43: 'PAM_PARKINGBARPERCENT_43PERCENT', 44: 'PAM_PARKINGBARPERCENT_44PERCENT', 45: 'PAM_PARKINGBARPERCENT_45PERCENT', 46: 'PAM_PARKINGBARPERCENT_46PERCENT', 47: 'PAM_PARKINGBARPERCENT_47PERCENT', 48: 'PAM_PARKINGBARPERCENT_48PERCENT', 49: 'PAM_PARKINGBARPERCENT_49PERCENT', 50: 'PAM_PARKINGBARPERCENT_50PERCENT', 51: 'PAM_PARKINGBARPERCENT_51PERCENT', 52: 'PAM_PARKINGBARPERCENT_52PERCENT', 53: 'PAM_PARKINGBARPERCENT_53PERCENT', 54: 'PAM_PARKINGBARPERCENT_54PERCENT', 55: 'PAM_PARKINGBARPERCENT_55PERCENT', 56: 'PAM_PARKINGBARPERCENT_56PERCENT', 57: 'PAM_PARKINGBARPERCENT_57PERCENT', 58: 'PAM_PARKINGBARPERCENT_58PERCENT', 59: 'PAM_PARKINGBARPERCENT_59PERCENT', 60: 'PAM_PARKINGBARPERCENT_60PERCENT', 61: 'PAM_PARKINGBARPERCENT_61PERCENT', 62: 'PAM_PARKINGBARPERCENT_62PERCENT', 63: 'PAM_PARKINGBARPERCENT_63PERCENT', 64: 'PAM_PARKINGBARPERCENT_64PERCENT', 65: 'PAM_PARKINGBARPERCENT_65PERCENT', 66: 'PAM_PARKINGBARPERCENT_66PERCENT', 67: 'PAM_PARKINGBARPERCENT_67PERCENT', 68: 'PAM_PARKINGBARPERCENT_68PERCENT', 69: 'PAM_PARKINGBARPERCENT_69PERCENT', 70: 'PAM_PARKINGBARPERCENT_70PERCENT', 71: 'PAM_PARKINGBARPERCENT_71PERCENT', 72: 'PAM_PARKINGBARPERCENT_72PERCENT', 73: 'PAM_PARKINGBARPERCENT_73PERCENT', 74: 'PAM_PARKINGBARPERCENT_74PERCENT', 75: 'PAM_PARKINGBARPERCENT_75PERCENT', 76: 'PAM_PARKINGBARPERCENT_76PERCENT', 77: 'PAM_PARKINGBARPERCENT_77PERCENT', 78: 'PAM_PARKINGBARPERCENT_78PERCENT', 79: 'PAM_PARKINGBARPERCENT_79PERCENT', 80: 'PAM_PARKINGBARPERCENT_80PERCENT', 81: 'PAM_PARKINGBARPERCENT_81PERCENT', 82: 'PAM_PARKINGBARPERCENT_82PERCENT', 83: 'PAM_PARKINGBARPERCENT_83PERCENT', 84: 'PAM_PARKINGBARPERCENT_84PERCENT', 85: 'PAM_PARKINGBARPERCENT_85PERCENT', 86: 'PAM_PARKINGBARPERCENT_86PERCENT', 87: 'PAM_PARKINGBARPERCENT_87PERCENT', 88: 'PAM_PARKINGBARPERCENT_88PERCENT', 89: 'PAM_PARKINGBARPERCENT_89PERCENT', 90: 'PAM_PARKINGBARPERCENT_90PERCENT', 91: 'PAM_PARKINGBARPERCENT_91PERCENT', 92: 'PAM_PARKINGBARPERCENT_92PERCENT', 93: 'PAM_PARKINGBARPERCENT_93PERCENT', 94: 'PAM_PARKINGBARPERCENT_94PERCENT', 95: 'PAM_PARKINGBARPERCENT_95PERCENT', 96: 'PAM_PARKINGBARPERCENT_96PERCENT', 97: 'PAM_PARKINGBARPERCENT_97PERCENT', 98: 'PAM_PARKINGBARPERCENT_98PERCENT', 99: 'PAM_PARKINGBARPERCENT_99PERCENT', 100: 'PAM_PARKINGBARPERCENT_100PERCENT', 101: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 102: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 103: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 104: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 105: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 106: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 107: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 108: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 109: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 110: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 111: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 112: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 113: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 114: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 115: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 116: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 117: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 118: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 119: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 120: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 121: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 122: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 123: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 124: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 125: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 126: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA', 127: 'PAM_PARKINGBARPERCENT_NO_DISPLAY_APA'}, 'precision': 1.0, 'len': 8, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|100]', 'bit': 7, 'type': 'enum', 'order': 'motorola', 'physical_unit': '%'}
Pam_0x271_271::Pam_parkingbarpercentType Pam0x271271::pam_parkingbarpercent(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 0);
  int32_t x = t0.get_byte(0, 8);

  Pam_0x271_271::Pam_parkingbarpercentType ret =  static_cast<Pam_0x271_271::Pam_parkingbarpercentType>(x);
  return ret;
}
}  // namespace cx75
}  // namespace canbus
}  // namespace jmc_auto
