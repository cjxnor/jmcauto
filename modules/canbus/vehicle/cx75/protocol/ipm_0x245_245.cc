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

#include "modules/canbus/vehicle/cx75/protocol/ipm_0x245_245.h"

#include "glog/logging.h"

#include "modules/drivers/canbus/common/byte.h"
#include "modules/drivers/canbus/common/canbus_consts.h"

namespace jmc_auto {
namespace canbus {
namespace cx75 {

using ::jmc_auto::drivers::canbus::Byte;

Ipm0x245245::Ipm0x245245() {}
const int32_t Ipm0x245245::ID = 0x245;

void Ipm0x245245::Parse(const std::uint8_t* bytes, int32_t length,
                         ChassisDetail* chassis) const {
  chassis->mutable_cx75()->mutable_ipm_0x245_245()->set_ipm_laneassit_torquereqstatus(ipm_laneassit_torquereqstatus(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_0x245_245()->set_ipm_laneassit_torquevalidity(ipm_laneassit_torquevalidity(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_0x245_245()->set_ipm_laneassit_sensitivity(ipm_laneassit_sensitivity(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_0x245_245()->set_ipm_laneassit_warningaudio(ipm_laneassit_warningaudio(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_0x245_245()->set_ipm_laneassit_leftvisualization(ipm_laneassit_leftvisualization(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_0x245_245()->set_ipm_laneassit_rightvisualization(ipm_laneassit_rightvisualization(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_0x245_245()->set_ipm_slaspdlimitunits(ipm_slaspdlimitunits(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_0x245_245()->set_ipm_slastate(ipm_slastate(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_0x245_245()->set_ipm_laneassit_status(ipm_laneassit_status(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_0x245_245()->set_ipm_slaspdlimit(ipm_slaspdlimit(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_0x245_245()->set_ipm_hma_status(ipm_hma_status(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_0x245_245()->set_ipm_tjaica_status(ipm_tjaica_status(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_0x245_245()->set_rolling_counter_0x245(rolling_counter_0x245(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_0x245_245()->set_ipm_ldwwarningtype(ipm_ldwwarningtype(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_0x245_245()->set_ipm_laneassit_handsonreq(ipm_laneassit_handsonreq(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_0x245_245()->set_ipm_hma_highbeamreq(ipm_hma_highbeamreq(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_0x245_245()->set_checksum_0x245(checksum_0x245(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_0x245_245()->set_ipm_laneassit_torquereq(ipm_laneassit_torquereq(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_0x245_245()->set_ipm_laneassittype(ipm_laneassittype(bytes, length));
  chassis->mutable_cx75()->mutable_ipm_0x245_245()->set_ipm_laneassit_warningvibration(ipm_laneassit_warningvibration(bytes, length));
}

// config detail: {'name': 'ipm_laneassit_torquereqstatus', 'enum': {0: 'IPM_LANEASSIT_TORQUEREQSTATUS_NO_REQUEST', 1: 'IPM_LANEASSIT_TORQUEREQSTATUS_TORQUE_REQUEST', 2: 'IPM_LANEASSIT_TORQUEREQSTATUS_RESERVED', 3: 'IPM_LANEASSIT_TORQUEREQSTATUS_RESERVED'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 11, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Ipm_0x245_245::Ipm_laneassit_torquereqstatusType Ipm0x245245::ipm_laneassit_torquereqstatus(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 1);
  int32_t x = t0.get_byte(2, 2);

  Ipm_0x245_245::Ipm_laneassit_torquereqstatusType ret =  static_cast<Ipm_0x245_245::Ipm_laneassit_torquereqstatusType>(x);
  return ret;
}

// config detail: {'name': 'ipm_laneassit_torquevalidity', 'enum': {0: 'IPM_LANEASSIT_TORQUEVALIDITY_VALID', 1: 'IPM_LANEASSIT_TORQUEVALIDITY_INVALID'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 12, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Ipm_0x245_245::Ipm_laneassit_torquevalidityType Ipm0x245245::ipm_laneassit_torquevalidity(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 1);
  int32_t x = t0.get_byte(4, 1);

  Ipm_0x245_245::Ipm_laneassit_torquevalidityType ret =  static_cast<Ipm_0x245_245::Ipm_laneassit_torquevalidityType>(x);
  return ret;
}

// config detail: {'name': 'ipm_laneassit_sensitivity', 'enum': {0: 'IPM_LANEASSIT_SENSITIVITY_HIGHSENSITIVITY', 1: 'IPM_LANEASSIT_SENSITIVITY_LOWSENSITIVITY'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 16, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Ipm_0x245_245::Ipm_laneassit_sensitivityType Ipm0x245245::ipm_laneassit_sensitivity(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(0, 1);

  Ipm_0x245_245::Ipm_laneassit_sensitivityType ret =  static_cast<Ipm_0x245_245::Ipm_laneassit_sensitivityType>(x);
  return ret;
}

// config detail: {'name': 'ipm_laneassit_warningaudio', 'enum': {0: 'IPM_LANEASSIT_WARNINGAUDIO_INACTIVE', 1: 'IPM_LANEASSIT_WARNINGAUDIO_ACTIVE'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 17, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Ipm_0x245_245::Ipm_laneassit_warningaudioType Ipm0x245245::ipm_laneassit_warningaudio(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(1, 1);

  Ipm_0x245_245::Ipm_laneassit_warningaudioType ret =  static_cast<Ipm_0x245_245::Ipm_laneassit_warningaudioType>(x);
  return ret;
}

// config detail: {'name': 'ipm_laneassit_leftvisualization', 'enum': {0: 'IPM_LANEASSIT_LEFTVISUALIZATION_NO_DISPLAY', 1: 'IPM_LANEASSIT_LEFTVISUALIZATION_LINE_TRACKING', 2: 'IPM_LANEASSIT_LEFTVISUALIZATION_INTERVENTION', 3: 'IPM_LANEASSIT_LEFTVISUALIZATION_WARNING'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 19, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Ipm_0x245_245::Ipm_laneassit_leftvisualizationType Ipm0x245245::ipm_laneassit_leftvisualization(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(2, 2);

  Ipm_0x245_245::Ipm_laneassit_leftvisualizationType ret =  static_cast<Ipm_0x245_245::Ipm_laneassit_leftvisualizationType>(x);
  return ret;
}

// config detail: {'name': 'ipm_laneassit_rightvisualization', 'enum': {0: 'IPM_LANEASSIT_RIGHTVISUALIZATION_NO_DISPLAY', 1: 'IPM_LANEASSIT_RIGHTVISUALIZATION_LINE_TRACKING', 2: 'IPM_LANEASSIT_RIGHTVISUALIZATION_INTERVENTION', 3: 'IPM_LANEASSIT_RIGHTVISUALIZATION_WARNING'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 21, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Ipm_0x245_245::Ipm_laneassit_rightvisualizationType Ipm0x245245::ipm_laneassit_rightvisualization(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(4, 2);

  Ipm_0x245_245::Ipm_laneassit_rightvisualizationType ret =  static_cast<Ipm_0x245_245::Ipm_laneassit_rightvisualizationType>(x);
  return ret;
}

// config detail: {'name': 'ipm_slaspdlimitunits', 'enum': {0: 'IPM_SLASPDLIMITUNITS_UNKNOWN', 1: 'IPM_SLASPDLIMITUNITS_KMH', 2: 'IPM_SLASPDLIMITUNITS_MPH', 3: 'IPM_SLASPDLIMITUNITS_RESERVED'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 25, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Ipm_0x245_245::Ipm_slaspdlimitunitsType Ipm0x245245::ipm_slaspdlimitunits(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 3);
  int32_t x = t0.get_byte(0, 2);

  Ipm_0x245_245::Ipm_slaspdlimitunitsType ret =  static_cast<Ipm_0x245_245::Ipm_slaspdlimitunitsType>(x);
  return ret;
}

// config detail: {'name': 'ipm_slastate', 'enum': {0: 'IPM_SLASTATE_OFF', 1: 'IPM_SLASTATE_FUSION_MODE', 2: 'IPM_SLASTATE_VISION_MODE', 3: 'IPM_SLASTATE_NAVIGATION_ONLY_MODE', 4: 'IPM_SLASTATE_DEFECT'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 28, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Ipm_0x245_245::Ipm_slastateType Ipm0x245245::ipm_slastate(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 3);
  int32_t x = t0.get_byte(2, 3);

  Ipm_0x245_245::Ipm_slastateType ret =  static_cast<Ipm_0x245_245::Ipm_slastateType>(x);
  return ret;
}

// config detail: {'name': 'ipm_laneassit_status', 'enum': {0: 'IPM_LANEASSIT_STATUS_OFF', 1: 'IPM_LANEASSIT_STATUS_STANDBY', 2: 'IPM_LANEASSIT_STATUS_LDW_ACTIVE_LKA_STANDBY', 3: 'IPM_LANEASSIT_STATUS_LDW_STANDBY_LKA_ACTIVE', 4: 'IPM_LANEASSIT_STATUS_ACTIVE', 5: 'IPM_LANEASSIT_STATUS_FAULT', 6: 'IPM_LANEASSIT_STATUS_CAMERA_BLOCKED', 7: 'IPM_LANEASSIT_STATUS_CAMERA_UNCALIBRATED'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 31, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Ipm_0x245_245::Ipm_laneassit_statusType Ipm0x245245::ipm_laneassit_status(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 3);
  int32_t x = t0.get_byte(5, 3);

  Ipm_0x245_245::Ipm_laneassit_statusType ret =  static_cast<Ipm_0x245_245::Ipm_laneassit_statusType>(x);
  return ret;
}

// config detail: {'name': 'ipm_slaspdlimit', 'enum': {0: 'IPM_SLASPDLIMIT_NO_DISPLAY', 1: 'IPM_SLASPDLIMIT_SPL_CANCELLED', 2: 'IPM_SLASPDLIMIT_SPL_5', 3: 'IPM_SLASPDLIMIT_SPL_10', 4: 'IPM_SLASPDLIMIT_SPL_15', 5: 'IPM_SLASPDLIMIT_SPL_20', 6: 'IPM_SLASPDLIMIT_SPL_25', 7: 'IPM_SLASPDLIMIT_SPL_30', 8: 'IPM_SLASPDLIMIT_SPL_35', 9: 'IPM_SLASPDLIMIT_SPL_40', 10: 'IPM_SLASPDLIMIT_SPL_45', 11: 'IPM_SLASPDLIMIT_SPL_50', 12: 'IPM_SLASPDLIMIT_SPL_55', 13: 'IPM_SLASPDLIMIT_SPL_60', 14: 'IPM_SLASPDLIMIT_SPL_65', 15: 'IPM_SLASPDLIMIT_SPL_70', 16: 'IPM_SLASPDLIMIT_SPL_75', 17: 'IPM_SLASPDLIMIT_SPL_80', 18: 'IPM_SLASPDLIMIT_SPL_85', 19: 'IPM_SLASPDLIMIT_SPL_90', 20: 'IPM_SLASPDLIMIT_SPL_95', 21: 'IPM_SLASPDLIMIT_SPL_100', 22: 'IPM_SLASPDLIMIT_SPL_105', 23: 'IPM_SLASPDLIMIT_SPL_110', 24: 'IPM_SLASPDLIMIT_SPL_115', 25: 'IPM_SLASPDLIMIT_SPL_120', 26: 'IPM_SLASPDLIMIT_SPL_125', 27: 'IPM_SLASPDLIMIT_SPL_130'}, 'precision': 1.0, 'len': 8, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|255]', 'bit': 39, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Ipm_0x245_245::Ipm_slaspdlimitType Ipm0x245245::ipm_slaspdlimit(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 4);
  int32_t x = t0.get_byte(0, 8);

  Ipm_0x245_245::Ipm_slaspdlimitType ret =  static_cast<Ipm_0x245_245::Ipm_slaspdlimitType>(x);
  return ret;
}

// config detail: {'name': 'ipm_hma_status', 'enum': {0: 'IPM_HMA_STATUS_OFF', 1: 'IPM_HMA_STATUS_PASSIVE', 2: 'IPM_HMA_STATUS_STANDBY', 3: 'IPM_HMA_STATUS_ACTIVE', 4: 'IPM_HMA_STATUS_FAULT', 5: 'IPM_HMA_STATUS_CAMERA_BLOCKED', 6: 'IPM_HMA_STATUS_RESERVED', 7: 'IPM_HMA_STATUS_RESERVED'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 42, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Ipm_0x245_245::Ipm_hma_statusType Ipm0x245245::ipm_hma_status(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 5);
  int32_t x = t0.get_byte(0, 3);

  Ipm_0x245_245::Ipm_hma_statusType ret =  static_cast<Ipm_0x245_245::Ipm_hma_statusType>(x);
  return ret;
}

// config detail: {'name': 'ipm_tjaica_status', 'enum': {0: 'IPM_TJAICA_STATUS_INACTIVE', 1: 'IPM_TJAICA_STATUS_ACTIVE'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 47, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Ipm_0x245_245::Ipm_tjaica_statusType Ipm0x245245::ipm_tjaica_status(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 5);
  int32_t x = t0.get_byte(7, 1);

  Ipm_0x245_245::Ipm_tjaica_statusType ret =  static_cast<Ipm_0x245_245::Ipm_tjaica_statusType>(x);
  return ret;
}

// config detail: {'name': 'rolling_counter_0x245', 'offset': 0.0, 'precision': 1.0, 'len': 4, 'is_signed_var': False, 'physical_range': '[0|15]', 'bit': 51, 'type': 'int', 'order': 'motorola', 'physical_unit': ''}
int Ipm0x245245::rolling_counter_0x245(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 6);
  int32_t x = t0.get_byte(0, 4);

  int ret = x;
  return ret;
}

// config detail: {'name': 'ipm_ldwwarningtype', 'enum': {0: 'IPM_LDWWARNINGTYPE_AUDIBLE_WARNING_AND_WHEELSTEER_SHAKE', 1: 'IPM_LDWWARNINGTYPE_AUDIBLE_WARNING', 2: 'IPM_LDWWARNINGTYPE_WHEELSTEER_SHAKE', 3: 'IPM_LDWWARNINGTYPE_RESERVED'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 53, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Ipm_0x245_245::Ipm_ldwwarningtypeType Ipm0x245245::ipm_ldwwarningtype(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 6);
  int32_t x = t0.get_byte(4, 2);

  Ipm_0x245_245::Ipm_ldwwarningtypeType ret =  static_cast<Ipm_0x245_245::Ipm_ldwwarningtypeType>(x);
  return ret;
}

// config detail: {'name': 'ipm_laneassit_handsonreq', 'enum': {0: 'IPM_LANEASSIT_HANDSONREQ_INACTIVE', 1: 'IPM_LANEASSIT_HANDSONREQ_ACTIVE'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 54, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Ipm_0x245_245::Ipm_laneassit_handsonreqType Ipm0x245245::ipm_laneassit_handsonreq(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 6);
  int32_t x = t0.get_byte(6, 1);

  Ipm_0x245_245::Ipm_laneassit_handsonreqType ret =  static_cast<Ipm_0x245_245::Ipm_laneassit_handsonreqType>(x);
  return ret;
}

// config detail: {'name': 'ipm_hma_highbeamreq', 'enum': {0: 'IPM_HMA_HIGHBEAMREQ_NO_REQUEST', 1: 'IPM_HMA_HIGHBEAMREQ_HIGH_BEAM_REQUEST'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 55, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Ipm_0x245_245::Ipm_hma_highbeamreqType Ipm0x245245::ipm_hma_highbeamreq(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 6);
  int32_t x = t0.get_byte(7, 1);

  Ipm_0x245_245::Ipm_hma_highbeamreqType ret =  static_cast<Ipm_0x245_245::Ipm_hma_highbeamreqType>(x);
  return ret;
}

// config detail: {'name': 'checksum_0x245', 'offset': 0.0, 'precision': 1.0, 'len': 8, 'is_signed_var': False, 'physical_range': '[0|255]', 'bit': 63, 'type': 'int', 'order': 'motorola', 'physical_unit': ''}
int Ipm0x245245::checksum_0x245(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 7);
  int32_t x = t0.get_byte(0, 8);

  int ret = x;
  return ret;
}

// config detail: {'name': 'ipm_laneassit_torquereq', 'offset': -10.24, 'precision': 0.01, 'len': 11, 'is_signed_var': False, 'physical_range': '[-10.24|10.22]', 'bit': 7, 'type': 'double', 'order': 'motorola', 'physical_unit': 'Nm'}
double Ipm0x245245::ipm_laneassit_torquereq(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 0);
  int32_t x = t0.get_byte(0, 8);

  Byte t1(bytes + 1);
  int32_t t = t1.get_byte(5, 3);
  x <<= 3;
  x |= t;

  double ret = x * 0.010000 + -10.240000;
  return ret;
}

// config detail: {'name': 'ipm_laneassittype', 'enum': {0: 'IPM_LANEASSITTYPE_UNAVAILABLE', 1: 'IPM_LANEASSITTYPE_LDW', 2: 'IPM_LANEASSITTYPE_LKA', 3: 'IPM_LANEASSITTYPE_LDW_LKA', 4: 'IPM_LANEASSITTYPE_TJA_ICA', 5: 'IPM_LANEASSITTYPE_TJA_ICA_LDW', 6: 'IPM_LANEASSITTYPE_RESERVED'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 8, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Ipm_0x245_245::Ipm_laneassittypeType Ipm0x245245::ipm_laneassittype(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 1);
  int32_t x = t0.get_byte(0, 1);

  Byte t1(bytes + 2);
  int32_t t = t1.get_byte(6, 2);
  x <<= 2;
  x |= t;

  Ipm_0x245_245::Ipm_laneassittypeType ret =  static_cast<Ipm_0x245_245::Ipm_laneassittypeType>(x);
  return ret;
}

// config detail: {'name': 'ipm_laneassit_warningvibration', 'enum': {0: 'IPM_LANEASSIT_WARNINGVIBRATION_INACTIVE', 1: 'IPM_LANEASSIT_WARNINGVIBRATION_ACTIVE'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 9, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Ipm_0x245_245::Ipm_laneassit_warningvibrationType Ipm0x245245::ipm_laneassit_warningvibration(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 1);
  int32_t x = t0.get_byte(1, 1);

  Ipm_0x245_245::Ipm_laneassit_warningvibrationType ret =  static_cast<Ipm_0x245_245::Ipm_laneassit_warningvibrationType>(x);
  return ret;
}
}  // namespace cx75
}  // namespace canbus
}  // namespace jmc_auto
