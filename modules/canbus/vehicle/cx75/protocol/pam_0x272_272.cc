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

#include "modules/canbus/vehicle/cx75/protocol/pam_0x272_272.h"

#include "glog/logging.h"

#include "modules/drivers/canbus/common/byte.h"
#include "modules/drivers/canbus/common/canbus_consts.h"

namespace jmc_auto {
namespace canbus {
namespace cx75 {

using ::jmc_auto::drivers::canbus::Byte;

Pam0x272272::Pam0x272272() {}
const int32_t Pam0x272272::ID = 0x272;

void Pam0x272272::Parse(const std::uint8_t* bytes, int32_t length,
                         ChassisDetail* chassis) const {
  chassis->mutable_cx75()->mutable_pam_0x272_272()->set_apa_parkslot_state(apa_parkslot_state(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x272_272()->set_sdg_objectsts_frs(sdg_objectsts_frs(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x272_272()->set_sdg_objectstsrls(sdg_objectstsrls(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x272_272()->set_apa_selectedside(apa_selectedside(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x272_272()->set_sdg_objectstsrrs(sdg_objectstsrrs(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x272_272()->set_sdg_objectstsfrs_rrs(sdg_objectstsfrs_rrs(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x272_272()->set_apa_quit_indication(apa_quit_indication(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x272_272()->set_apa_recover_int_indication(apa_recover_int_indication(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x272_272()->set_sdg_objectstsfls_rls(sdg_objectstsfls_rls(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x272_272()->set_apa_indication(apa_indication(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x272_272()->set_sdg_objectstsfls(sdg_objectstsfls(bytes, length));
}

// config detail: {'name': 'apa_parkslot_state', 'enum': {0: 'APA_PARKSLOT_STATE_NO_SLOT', 1: 'APA_PARKSLOT_STATE_SLOT_LEFT', 2: 'APA_PARKSLOT_STATE_SLOT_RIGHT', 3: 'APA_PARKSLOT_STATE_INVALID'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 1, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x272_272::Apa_parkslot_stateType Pam0x272272::apa_parkslot_state(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 0);
  int32_t x = t0.get_byte(0, 2);

  Pam_0x272_272::Apa_parkslot_stateType ret =  static_cast<Pam_0x272_272::Apa_parkslot_stateType>(x);
  return ret;
}

// config detail: {'name': 'sdg_objectsts_frs', 'enum': {0: 'SDG_OBJECTSTS_FRS_NO_OBJECT', 1: 'SDG_OBJECTSTS_FRS_OBJECT_IN_ZONE_1', 2: 'SDG_OBJECTSTS_FRS_OBJECT_IN_ZONE_2', 3: 'SDG_OBJECTSTS_FRS_OBJECT_IN_ZONE_3'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 12, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x272_272::Sdg_objectsts_frsType Pam0x272272::sdg_objectsts_frs(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 1);
  int32_t x = t0.get_byte(2, 3);

  Pam_0x272_272::Sdg_objectsts_frsType ret =  static_cast<Pam_0x272_272::Sdg_objectsts_frsType>(x);
  return ret;
}

// config detail: {'name': 'sdg_objectstsrls', 'enum': {0: 'SDG_OBJECTSTSRLS_NO_OBJECT', 1: 'SDG_OBJECTSTSRLS_OBJECT_IN_ZONE_1', 2: 'SDG_OBJECTSTSRLS_OBJECT_IN_ZONE_2', 3: 'SDG_OBJECTSTSRLS_OBJECT_IN_ZONE_3'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 15, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x272_272::Sdg_objectstsrlsType Pam0x272272::sdg_objectstsrls(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 1);
  int32_t x = t0.get_byte(5, 3);

  Pam_0x272_272::Sdg_objectstsrlsType ret =  static_cast<Pam_0x272_272::Sdg_objectstsrlsType>(x);
  return ret;
}

// config detail: {'name': 'apa_selectedside', 'enum': {0: 'APA_SELECTEDSIDE_NONE', 1: 'APA_SELECTEDSIDE_LEFT', 2: 'APA_SELECTEDSIDE_RIGHT', 3: 'APA_SELECTEDSIDE_RESERVED'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 17, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x272_272::Apa_selectedsideType Pam0x272272::apa_selectedside(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(0, 2);

  Pam_0x272_272::Apa_selectedsideType ret =  static_cast<Pam_0x272_272::Apa_selectedsideType>(x);
  return ret;
}

// config detail: {'name': 'sdg_objectstsrrs', 'enum': {0: 'SDG_OBJECTSTSRRS_NO_OBJECT', 1: 'SDG_OBJECTSTSRRS_OBJECT_IN_ZONE_1', 2: 'SDG_OBJECTSTSRRS_OBJECT_IN_ZONE_2', 3: 'SDG_OBJECTSTSRRS_OBJECT_IN_ZONE_3'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 20, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x272_272::Sdg_objectstsrrsType Pam0x272272::sdg_objectstsrrs(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(2, 3);

  Pam_0x272_272::Sdg_objectstsrrsType ret =  static_cast<Pam_0x272_272::Sdg_objectstsrrsType>(x);
  return ret;
}

// config detail: {'name': 'sdg_objectstsfrs_rrs', 'enum': {0: 'SDG_OBJECTSTSFRS_RRS_NO_OBJECT', 1: 'SDG_OBJECTSTSFRS_RRS_OBJECT_IN_ZONE_1', 2: 'SDG_OBJECTSTSFRS_RRS_OBJECT_IN_ZONE_2', 3: 'SDG_OBJECTSTSFRS_RRS_OBJECT_IN_ZONE_3'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 23, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x272_272::Sdg_objectstsfrs_rrsType Pam0x272272::sdg_objectstsfrs_rrs(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(5, 3);

  Pam_0x272_272::Sdg_objectstsfrs_rrsType ret =  static_cast<Pam_0x272_272::Sdg_objectstsfrs_rrsType>(x);
  return ret;
}

// config detail: {'name': 'apa_quit_indication', 'enum': {0: 'APA_QUIT_INDICATION_NO_REQUEST', 1: 'APA_QUIT_INDICATION_REQ_QUIT_EXTERNAL_ECU_FAILURE', 2: 'APA_QUIT_INDICATION_REQ_QUIT_APA_FAILURE', 3: 'APA_QUIT_INDICATION_REQ_QUIT_SPEED_HIGH', 4: 'APA_QUIT_INDICATION_REQ_QUIT_TIMING_OVERFLOW', 5: 'APA_QUIT_INDICATION_REQ_QUIT_MOVE_TIMES_OVERFLOW', 6: 'APA_QUIT_INDICATION_REQ_QUIT_RECOVER_INT_TIMS_OVERFLOW', 7: 'APA_QUIT_INDICATION_REQ_QUIT_GAS_PEDAL', 8: 'APA_QUIT_INDICATION_REQ_QUIT_GEAR_INTERVENTION', 9: 'APA_QUIT_INDICATION_REQ_QUIT_EXTERNAL_ECU_ACTVIE', 10: 'APA_QUIT_INDICATION_REQ_QUIT_ACC', 11: 'APA_QUIT_INDICATION_REQ_QUIT_TRAJECTORY', 12: 'APA_QUIT_INDICATION_REQ_QUIT_SPACE_LIMIT', 13: 'APA_QUIT_INDICATION_REQ_QUIT_NO_OBJECT_IN_FRONT', 14: 'APA_QUIT_INDICATION_REQ_QUIT_SEAT_BELT_UNBUCKLE', 15: 'APA_QUIT_INDICATION_REQ_QUIT_DRIVER_DOOR', 16: 'APA_QUIT_INDICATION_REQ_QUIT_EPB_APPLY', 17: 'APA_QUIT_INDICATION_REQ_QUIT_VEHICLE_BLOCK', 18: 'APA_QUIT_INDICATION_REQ_QUIT_GEAR_INTERRUPT', 19: 'APA_QUIT_INDICATION_REQ_QUIT_STEERING_WHEEL_HANDS_ON', 20: 'APA_QUIT_INDICATION_REQ_QUIT_ABOVE_SLOPE_LIMT', 21: 'APA_QUIT_INDICATION_RESERVED'}, 'precision': 1.0, 'len': 5, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|31]', 'bit': 36, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x272_272::Apa_quit_indicationType Pam0x272272::apa_quit_indication(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 4);
  int32_t x = t0.get_byte(0, 5);

  Pam_0x272_272::Apa_quit_indicationType ret =  static_cast<Pam_0x272_272::Apa_quit_indicationType>(x);
  return ret;
}

// config detail: {'name': 'apa_recover_int_indication', 'enum': {0: 'APA_RECOVER_INT_INDICATION_NO_REQUEST', 1: 'APA_RECOVER_INT_INDICATION_REQ_RECOVER_DEAD_MAN_SWITCH_RELEASE', 2: 'APA_RECOVER_INT_INDICATION_REQ_RECOVER_FOUND_OBSTACLE_IN_TRAJECTORY', 3: 'APA_RECOVER_INT_INDICATION_REQ_RECOVER_NON_DRIVER_DOOR_OPEN', 4: 'APA_RECOVER_INT_INDICATION_REQ_RECOVER_BRAKE_PEDAL_RELEASE', 5: 'APA_RECOVER_INT_INDICATION_RESERVED'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 39, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x272_272::Apa_recover_int_indicationType Pam0x272272::apa_recover_int_indication(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 4);
  int32_t x = t0.get_byte(5, 3);

  Pam_0x272_272::Apa_recover_int_indicationType ret =  static_cast<Pam_0x272_272::Apa_recover_int_indicationType>(x);
  return ret;
}

// config detail: {'name': 'sdg_objectstsfls_rls', 'enum': {0: 'SDG_OBJECTSTSFLS_RLS_NO_OBJECT', 1: 'SDG_OBJECTSTSFLS_RLS_OBJECT_IN_ZONE_1', 2: 'SDG_OBJECTSTSFLS_RLS_OBJECT_IN_ZONE_2', 3: 'SDG_OBJECTSTSFLS_RLS_OBJECT_IN_ZONE_3'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 4, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x272_272::Sdg_objectstsfls_rlsType Pam0x272272::sdg_objectstsfls_rls(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 0);
  int32_t x = t0.get_byte(2, 3);

  Pam_0x272_272::Sdg_objectstsfls_rlsType ret =  static_cast<Pam_0x272_272::Sdg_objectstsfls_rlsType>(x);
  return ret;
}

// config detail: {'name': 'apa_indication', 'enum': {0: 'APA_INDICATION_NO_ACTIVE', 1: 'APA_INDICATION_PPSC_ACTIVE', 2: 'APA_INDICATION_CPSC_ACTIVE', 3: 'APA_INDICATION_POC_ACTIVE', 4: 'APA_INDICATION_RESERVED'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 47, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x272_272::Apa_indicationType Pam0x272272::apa_indication(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 5);
  int32_t x = t0.get_byte(5, 3);

  Pam_0x272_272::Apa_indicationType ret =  static_cast<Pam_0x272_272::Apa_indicationType>(x);
  return ret;
}

// config detail: {'name': 'sdg_objectstsfls', 'enum': {0: 'SDG_OBJECTSTSFLS_NO_OBJECT', 1: 'SDG_OBJECTSTSFLS_OBJECT_IN_ZONE_1', 2: 'SDG_OBJECTSTSFLS_OBJECT_IN_ZONE_2', 3: 'SDG_OBJECTSTSFLS_OBJECT_IN_ZONE_3'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 7, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x272_272::Sdg_objectstsflsType Pam0x272272::sdg_objectstsfls(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 0);
  int32_t x = t0.get_byte(5, 3);

  Pam_0x272_272::Sdg_objectstsflsType ret =  static_cast<Pam_0x272_272::Sdg_objectstsflsType>(x);
  return ret;
}
}  // namespace cx75
}  // namespace canbus
}  // namespace jmc_auto
