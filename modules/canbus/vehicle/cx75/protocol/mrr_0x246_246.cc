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

#include "modules/canbus/vehicle/cx75/protocol/mrr_0x246_246.h"

#include "glog/logging.h"

#include "modules/drivers/canbus/common/byte.h"
#include "modules/drivers/canbus/common/canbus_consts.h"

namespace jmc_auto {
namespace canbus {
namespace cx75 {

using ::jmc_auto::drivers::canbus::Byte;

Mrr0x246246::Mrr0x246246() {}
const int32_t Mrr0x246246::ID = 0x246;

void Mrr0x246246::Parse(const std::uint8_t* bytes, int32_t length,
                         ChassisDetail* chassis) const {
  chassis->mutable_cx75()->mutable_mrr_0x246_246()->set_taugapset(taugapset(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x246_246()->set_dxtarobj(dxtarobj(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x246_246()->set_acchmi_mode(acchmi_mode(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x246_246()->set_accfailinfo(accfailinfo(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x246_246()->set_takeoverreq(takeoverreq(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x246_246()->set_mrr_fcw_sensitive(mrr_fcw_sensitive(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x246_246()->set_aeb_state(aeb_state(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x246_246()->set_acc_startstop_infor(acc_startstop_infor(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x246_246()->set_fcw_prewarning(fcw_prewarning(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x246_246()->set_fcw_latentwarning(fcw_latentwarning(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x246_246()->set_fcw_state(fcw_state(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x246_246()->set_obj_speed(obj_speed(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x246_246()->set_rolling_counter_0x246(rolling_counter_0x246(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x246_246()->set_textinfo(textinfo(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x246_246()->set_checksum_0x246(checksum_0x246(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x246_246()->set_vsetdis(vsetdis(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x246_246()->set_objvalid(objvalid(bytes, length));
}

// config detail: {'name': 'taugapset', 'enum': {0: 'TAUGAPSET_TAUGAP_0', 1: 'TAUGAPSET_TAUGAP_1', 2: 'TAUGAPSET_TAUGAP_2', 3: 'TAUGAPSET_TAUGAP_3', 4: 'TAUGAPSET_TAUGAP_4', 5: 'TAUGAPSET_TAUGAP_5', 6: 'TAUGAPSET_TAUGAP_6', 7: 'TAUGAPSET_TAUGAP_7'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 11, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x246_246::TaugapsetType Mrr0x246246::taugapset(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 1);
  int32_t x = t0.get_byte(1, 3);

  Mrr_0x246_246::TaugapsetType ret =  static_cast<Mrr_0x246_246::TaugapsetType>(x);
  return ret;
}

// config detail: {'name': 'dxtarobj', 'enum': {0: 'DXTAROBJ_DISTANCE_0', 1: 'DXTAROBJ_DISTANCE_1', 2: 'DXTAROBJ_DISTANCE_2', 3: 'DXTAROBJ_DISTANCE_3', 4: 'DXTAROBJ_DISTANCE_4', 5: 'DXTAROBJ_DISTANCE_5', 6: 'DXTAROBJ_DISTANCE_6', 7: 'DXTAROBJ_DISTANCE_7'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 14, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x246_246::DxtarobjType Mrr0x246246::dxtarobj(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 1);
  int32_t x = t0.get_byte(4, 3);

  Mrr_0x246_246::DxtarobjType ret =  static_cast<Mrr_0x246_246::DxtarobjType>(x);
  return ret;
}

// config detail: {'name': 'acchmi_mode', 'enum': {0: 'ACCHMI_MODE_OFF_MODE', 1: 'ACCHMI_MODE_PASSIVE_MODE', 2: 'ACCHMI_MODE_STAND_BY_MODE', 3: 'ACCHMI_MODE_ACTIVE_CONTROL_MODE', 4: 'ACCHMI_MODE_BRAKE_ONLY_MODE', 5: 'ACCHMI_MODE_OVERRIDE', 6: 'ACCHMI_MODE_STANDSTILL', 7: 'ACCHMI_MODE_FAILURE_MODE'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 18, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x246_246::Acchmi_modeType Mrr0x246246::acchmi_mode(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(0, 3);

  Mrr_0x246_246::Acchmi_modeType ret =  static_cast<Mrr_0x246_246::Acchmi_modeType>(x);
  return ret;
}

// config detail: {'name': 'accfailinfo', 'enum': {0: 'ACCFAILINFO_NO_ERROR', 1: 'ACCFAILINFO_ERROR'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 19, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x246_246::AccfailinfoType Mrr0x246246::accfailinfo(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(3, 1);

  Mrr_0x246_246::AccfailinfoType ret =  static_cast<Mrr_0x246_246::AccfailinfoType>(x);
  return ret;
}

// config detail: {'name': 'takeoverreq', 'enum': {0: 'TAKEOVERREQ_NO_TAKEOVER_REQUEST', 1: 'TAKEOVERREQ_VALID_TAKEOVER_REQUEST'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 20, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x246_246::TakeoverreqType Mrr0x246246::takeoverreq(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(4, 1);

  Mrr_0x246_246::TakeoverreqType ret =  static_cast<Mrr_0x246_246::TakeoverreqType>(x);
  return ret;
}

// config detail: {'name': 'mrr_fcw_sensitive', 'enum': {0: 'MRR_FCW_SENSITIVE_UNAVAILABLE', 1: 'MRR_FCW_SENSITIVE_LEVEL1_LOW_SENSITIVE', 2: 'MRR_FCW_SENSITIVE_LEVEL2_NORMAL', 3: 'MRR_FCW_SENSITIVE_LEVEL3_HIGH_SENSITIVE'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 23, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x246_246::Mrr_fcw_sensitiveType Mrr0x246246::mrr_fcw_sensitive(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(6, 2);

  Mrr_0x246_246::Mrr_fcw_sensitiveType ret =  static_cast<Mrr_0x246_246::Mrr_fcw_sensitiveType>(x);
  return ret;
}

// config detail: {'name': 'aeb_state', 'enum': {0: 'AEB_STATE_UNAVAILABLE', 1: 'AEB_STATE_OFF', 2: 'AEB_STATE_STANDBY', 3: 'AEB_STATE_ACTIVE_NO_INTERVENTION', 4: 'AEB_STATE_ACTIVE', 5: 'AEB_STATE_RESERVED'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 27, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x246_246::Aeb_stateType Mrr0x246246::aeb_state(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 3);
  int32_t x = t0.get_byte(1, 3);

  Mrr_0x246_246::Aeb_stateType ret =  static_cast<Mrr_0x246_246::Aeb_stateType>(x);
  return ret;
}

// config detail: {'name': 'acc_startstop_infor', 'enum': {0: 'ACC_STARTSTOP_INFOR_ACC_STOPALLOWED', 1: 'ACC_STARTSTOP_INFOR_ACC_STOPFORBIDDEN', 2: 'ACC_STARTSTOP_INFOR_ACC_STARTREQUEST', 3: 'ACC_STARTSTOP_INFOR_ACC_SYSTEMFAILURE'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 29, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x246_246::Acc_startstop_inforType Mrr0x246246::acc_startstop_infor(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 3);
  int32_t x = t0.get_byte(4, 2);

  Mrr_0x246_246::Acc_startstop_inforType ret =  static_cast<Mrr_0x246_246::Acc_startstop_inforType>(x);
  return ret;
}

// config detail: {'name': 'fcw_prewarning', 'enum': {0: 'FCW_PREWARNING_NO_WARNING', 1: 'FCW_PREWARNING_WARNING'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 30, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x246_246::Fcw_prewarningType Mrr0x246246::fcw_prewarning(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 3);
  int32_t x = t0.get_byte(6, 1);

  Mrr_0x246_246::Fcw_prewarningType ret =  static_cast<Mrr_0x246_246::Fcw_prewarningType>(x);
  return ret;
}

// config detail: {'name': 'fcw_latentwarning', 'enum': {0: 'FCW_LATENTWARNING_NO_WARNING', 1: 'FCW_LATENTWARNING_WARNING'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 31, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x246_246::Fcw_latentwarningType Mrr0x246246::fcw_latentwarning(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 3);
  int32_t x = t0.get_byte(7, 1);

  Mrr_0x246_246::Fcw_latentwarningType ret =  static_cast<Mrr_0x246_246::Fcw_latentwarningType>(x);
  return ret;
}

// config detail: {'name': 'fcw_state', 'enum': {0: 'FCW_STATE_UNAVAILABLE', 1: 'FCW_STATE_OFF', 2: 'FCW_STATE_STANDBY', 3: 'FCW_STATE_ACTIVE_NO_INTERVENTION', 4: 'FCW_STATE_ACTIVE', 5: 'FCW_STATE_RESERVED'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 39, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x246_246::Fcw_stateType Mrr0x246246::fcw_state(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 4);
  int32_t x = t0.get_byte(5, 3);

  Mrr_0x246_246::Fcw_stateType ret =  static_cast<Mrr_0x246_246::Fcw_stateType>(x);
  return ret;
}

// config detail: {'name': 'obj_speed', 'offset': 0.0, 'precision': 1.0, 'len': 8, 'is_signed_var': False, 'physical_range': '[0|255]', 'bit': 47, 'type': 'int', 'order': 'motorola', 'physical_unit': ''}
int Mrr0x246246::obj_speed(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 5);
  int32_t x = t0.get_byte(0, 8);

  int ret = x;
  return ret;
}

// config detail: {'name': 'rolling_counter_0x246', 'offset': 0.0, 'precision': 1.0, 'len': 4, 'is_signed_var': False, 'physical_range': '[0|15]', 'bit': 51, 'type': 'int', 'order': 'motorola', 'physical_unit': ''}
int Mrr0x246246::rolling_counter_0x246(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 6);
  int32_t x = t0.get_byte(0, 4);

  int ret = x;
  return ret;
}

// config detail: {'name': 'textinfo', 'enum': {0: 'TEXTINFO_NO_DISPLAY', 1: 'TEXTINFO_ACC_IS_SWITCHED_ON', 2: 'TEXTINFO_ACC_IS_SWITCHED_OFF', 3: 'TEXTINFO_ACC_IS_CANCELLED', 4: 'TEXTINFO_ACC_ACTIVE', 5: 'TEXTINFO_MRR_BLINDNESS', 6: 'TEXTINFO_ACC_AND_PEBS_ERROR', 7: 'TEXTINFO_EPB_ACTIVATE', 8: 'TEXTINFO_NO_FORWARD_GEAR', 9: 'TEXTINFO_SEATBELT_UNBUCKLED', 10: 'TEXTINFO_ESP_OFF', 11: 'TEXTINFO_SPEED_OVER_150KPH', 12: 'TEXTINFO_DOOR_OPEN', 13: 'TEXTINFO_OVERRIDE', 14: 'TEXTINFO_ESP_ERROR', 15: 'TEXTINFO_UNCALIBRATED'}, 'precision': 1.0, 'len': 4, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|15]', 'bit': 55, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x246_246::TextinfoType Mrr0x246246::textinfo(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 6);
  int32_t x = t0.get_byte(4, 4);

  Mrr_0x246_246::TextinfoType ret =  static_cast<Mrr_0x246_246::TextinfoType>(x);
  return ret;
}

// config detail: {'name': 'checksum_0x246', 'offset': 0.0, 'precision': 1.0, 'len': 8, 'is_signed_var': False, 'physical_range': '[0|255]', 'bit': 63, 'type': 'int', 'order': 'motorola', 'physical_unit': ''}
int Mrr0x246246::checksum_0x246(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 7);
  int32_t x = t0.get_byte(0, 8);

  int ret = x;
  return ret;
}

// config detail: {'name': 'vsetdis', 'offset': 0.0, 'precision': 0.5, 'len': 9, 'is_signed_var': False, 'physical_range': '[0|255.5]', 'bit': 7, 'type': 'double', 'order': 'motorola', 'physical_unit': 'kph'}
double Mrr0x246246::vsetdis(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 0);
  int32_t x = t0.get_byte(0, 8);

  Byte t1(bytes + 1);
  int32_t t = t1.get_byte(7, 1);
  x <<= 1;
  x |= t;

  double ret = x * 0.500000;
  return ret;
}

// config detail: {'name': 'objvalid', 'enum': {0: 'OBJVALID_NO_OBJECT', 1: 'OBJVALID_TARGET_OBJECT_DETECTED'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 8, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x246_246::ObjvalidType Mrr0x246246::objvalid(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 1);
  int32_t x = t0.get_byte(0, 1);

  Mrr_0x246_246::ObjvalidType ret =  static_cast<Mrr_0x246_246::ObjvalidType>(x);
  return ret;
}
}  // namespace cx75
}  // namespace canbus
}  // namespace jmc_auto
