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

#include "modules/canbus/vehicle/cx75/protocol/mrr_0x239_239.h"

#include "glog/logging.h"

#include "modules/drivers/canbus/common/byte.h"
#include "modules/drivers/canbus/common/canbus_consts.h"

namespace jmc_auto {
namespace canbus {
namespace cx75 {

using ::jmc_auto::drivers::canbus::Byte;

Mrr0x239239::Mrr0x239239() {}
const int32_t Mrr0x239239::ID = 0x239;

void Mrr0x239239::Parse(const std::uint8_t* bytes, int32_t length,
                         ChassisDetail* chassis) const {
  chassis->mutable_cx75()->mutable_mrr_0x239_239()->set_acc_uppercomftbandreq(acc_uppercomftbandreq(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x239_239()->set_acc_brakepreferred(acc_brakepreferred(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x239_239()->set_eba_req(eba_req(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x239_239()->set_aeb_req(aeb_req(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x239_239()->set_acc_standstillreq(acc_standstillreq(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x239_239()->set_acc_driveoff(acc_driveoff(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x239_239()->set_awb_level(awb_level(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x239_239()->set_abp_req(abp_req(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x239_239()->set_awb_req(awb_req(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x239_239()->set_aba_req(aba_req(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x239_239()->set_aeb_tgtax(aeb_tgtax(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x239_239()->set_acc_state(acc_state(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x239_239()->set_rolling_counter_0x239(rolling_counter_0x239(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x239_239()->set_checksum_0x239(checksum_0x239(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x239_239()->set_shutdownmode(shutdownmode(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_0x239_239()->set_aba_level(aba_level(bytes, length));
}

// config detail: {'name': 'acc_uppercomftbandreq', 'enum': {0: 'ACC_UPPERCOMFTBANDREQ_NO_DEMAND', 1: 'ACC_UPPERCOMFTBANDREQ_DEMAND'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 0, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x239_239::Acc_uppercomftbandreqType Mrr0x239239::acc_uppercomftbandreq(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 0);
  int32_t x = t0.get_byte(0, 1);

  Mrr_0x239_239::Acc_uppercomftbandreqType ret =  static_cast<Mrr_0x239_239::Acc_uppercomftbandreqType>(x);
  return ret;
}

// config detail: {'name': 'acc_brakepreferred', 'enum': {0: 'ACC_BRAKEPREFERRED_NO_DEMAND', 1: 'ACC_BRAKEPREFERRED_DEMAND'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 1, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x239_239::Acc_brakepreferredType Mrr0x239239::acc_brakepreferred(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 0);
  int32_t x = t0.get_byte(1, 1);

  Mrr_0x239_239::Acc_brakepreferredType ret =  static_cast<Mrr_0x239_239::Acc_brakepreferredType>(x);
  return ret;
}

// config detail: {'name': 'eba_req', 'enum': {0: 'EBA_REQ_NO_DEMAND', 1: 'EBA_REQ_DEMAND'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 12, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x239_239::Eba_reqType Mrr0x239239::eba_req(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 1);
  int32_t x = t0.get_byte(4, 1);

  Mrr_0x239_239::Eba_reqType ret =  static_cast<Mrr_0x239_239::Eba_reqType>(x);
  return ret;
}

// config detail: {'name': 'aeb_req', 'enum': {0: 'AEB_REQ_NO_DEMAND', 1: 'AEB_REQ_DEMAND'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 13, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x239_239::Aeb_reqType Mrr0x239239::aeb_req(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 1);
  int32_t x = t0.get_byte(5, 1);

  Mrr_0x239_239::Aeb_reqType ret =  static_cast<Mrr_0x239_239::Aeb_reqType>(x);
  return ret;
}

// config detail: {'name': 'acc_standstillreq', 'enum': {0: 'ACC_STANDSTILLREQ_NO_DEMAND', 1: 'ACC_STANDSTILLREQ_DEMAND'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 14, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x239_239::Acc_standstillreqType Mrr0x239239::acc_standstillreq(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 1);
  int32_t x = t0.get_byte(6, 1);

  Mrr_0x239_239::Acc_standstillreqType ret =  static_cast<Mrr_0x239_239::Acc_standstillreqType>(x);
  return ret;
}

// config detail: {'name': 'acc_driveoff', 'enum': {0: 'ACC_DRIVEOFF_NO_DEMAND', 1: 'ACC_DRIVEOFF_DEMAND'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 15, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x239_239::Acc_driveoffType Mrr0x239239::acc_driveoff(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 1);
  int32_t x = t0.get_byte(7, 1);

  Mrr_0x239_239::Acc_driveoffType ret =  static_cast<Mrr_0x239_239::Acc_driveoffType>(x);
  return ret;
}

// config detail: {'name': 'awb_level', 'enum': {0: 'AWB_LEVEL_NO_LEVEL', 1: 'AWB_LEVEL_LEVEL_1', 2: 'AWB_LEVEL_LEVEL_2', 3: 'AWB_LEVEL_LEVEL_3', 4: 'AWB_LEVEL_LEVEL_4'}, 'precision': 1.0, 'len': 4, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|15]', 'bit': 19, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x239_239::Awb_levelType Mrr0x239239::awb_level(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(0, 4);

  Mrr_0x239_239::Awb_levelType ret =  static_cast<Mrr_0x239_239::Awb_levelType>(x);
  return ret;
}

// config detail: {'name': 'abp_req', 'enum': {0: 'ABP_REQ_NO_DEMAND', 1: 'ABP_REQ_DEMAND'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 21, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x239_239::Abp_reqType Mrr0x239239::abp_req(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(5, 1);

  Mrr_0x239_239::Abp_reqType ret =  static_cast<Mrr_0x239_239::Abp_reqType>(x);
  return ret;
}

// config detail: {'name': 'awb_req', 'enum': {0: 'AWB_REQ_NO_DEMAND', 1: 'AWB_REQ_DEMAND'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 22, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x239_239::Awb_reqType Mrr0x239239::awb_req(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(6, 1);

  Mrr_0x239_239::Awb_reqType ret =  static_cast<Mrr_0x239_239::Awb_reqType>(x);
  return ret;
}

// config detail: {'name': 'aba_req', 'enum': {0: 'ABA_REQ_NO_DEMAND', 1: 'ABA_REQ_DEMAND'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 23, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x239_239::Aba_reqType Mrr0x239239::aba_req(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(7, 1);

  Mrr_0x239_239::Aba_reqType ret =  static_cast<Mrr_0x239_239::Aba_reqType>(x);
  return ret;
}

// config detail: {'name': 'aeb_tgtax', 'offset': -16.0, 'precision': 0.05, 'len': 16, 'is_signed_var': False, 'physical_range': '[-16|16]', 'bit': 31, 'type': 'double', 'order': 'motorola', 'physical_unit': 'm s2'}
double Mrr0x239239::aeb_tgtax(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 3);
  int32_t x = t0.get_byte(0, 8);

  Byte t1(bytes + 4);
  int32_t t = t1.get_byte(0, 8);
  x <<= 8;
  x |= t;

  double ret = x * 0.050000 + -16.000000;
  return ret;
}

// config detail: {'name': 'acc_state', 'enum': {0: 'ACC_STATE_OFF_MODE', 1: 'ACC_STATE_PASSIVE_MODE', 2: 'ACC_STATE_STAND_BY_MODE', 3: 'ACC_STATE_ACTIVE_CONTROL_MODE', 4: 'ACC_STATE_BRAKE_ONLY_MODE', 5: 'ACC_STATE_OVERRIDE', 6: 'ACC_STATE_STANDSTILL', 7: 'ACC_STATE_FAILURE_MODE'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 5, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x239_239::Acc_stateType Mrr0x239239::acc_state(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 0);
  int32_t x = t0.get_byte(3, 3);

  Mrr_0x239_239::Acc_stateType ret =  static_cast<Mrr_0x239_239::Acc_stateType>(x);
  return ret;
}

// config detail: {'name': 'rolling_counter_0x239', 'offset': 0.0, 'precision': 1.0, 'len': 4, 'is_signed_var': False, 'physical_range': '[0|15]', 'bit': 51, 'type': 'int', 'order': 'motorola', 'physical_unit': ''}
int Mrr0x239239::rolling_counter_0x239(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 6);
  int32_t x = t0.get_byte(0, 4);

  int ret = x;
  return ret;
}

// config detail: {'name': 'checksum_0x239', 'offset': 0.0, 'precision': 1.0, 'len': 8, 'is_signed_var': False, 'physical_range': '[0|255]', 'bit': 63, 'type': 'int', 'order': 'motorola', 'physical_unit': ''}
int Mrr0x239239::checksum_0x239(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 7);
  int32_t x = t0.get_byte(0, 8);

  int ret = x;
  return ret;
}

// config detail: {'name': 'shutdownmode', 'enum': {0: 'SHUTDOWNMODE_SOFT_OFF', 1: 'SHUTDOWNMODE_FAST_OFF', 2: 'SHUTDOWNMODE_RESERVED', 3: 'SHUTDOWNMODE_INITIAL'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 7, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x239_239::ShutdownmodeType Mrr0x239239::shutdownmode(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 0);
  int32_t x = t0.get_byte(6, 2);

  Mrr_0x239_239::ShutdownmodeType ret =  static_cast<Mrr_0x239_239::ShutdownmodeType>(x);
  return ret;
}

// config detail: {'name': 'aba_level', 'enum': {0: 'ABA_LEVEL_LEVEL_0', 1: 'ABA_LEVEL_LEVEL_1', 2: 'ABA_LEVEL_LEVEL_2', 3: 'ABA_LEVEL_LEVEL_3'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 9, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_0x239_239::Aba_levelType Mrr0x239239::aba_level(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 1);
  int32_t x = t0.get_byte(0, 2);

  Mrr_0x239_239::Aba_levelType ret =  static_cast<Mrr_0x239_239::Aba_levelType>(x);
  return ret;
}
}  // namespace cx75
}  // namespace canbus
}  // namespace jmc_auto
