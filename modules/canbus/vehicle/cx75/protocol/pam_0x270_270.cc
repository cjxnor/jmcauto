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

#include "modules/canbus/vehicle/cx75/protocol/pam_0x270_270.h"

#include "glog/logging.h"

#include "modules/drivers/canbus/common/byte.h"
#include "modules/drivers/canbus/common/canbus_consts.h"

namespace jmc_auto {
namespace canbus {
namespace cx75 {

using ::jmc_auto::drivers::canbus::Byte;

Pam0x270270::Pam0x270270() {}
const int32_t Pam0x270270::ID = 0x270;

void Pam0x270270::Parse(const std::uint8_t* bytes, int32_t length,
                         ChassisDetail* chassis) const {
  chassis->mutable_cx75()->mutable_pam_0x270_270()->set_pam_esp_target_gear_request(pam_esp_target_gear_request(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x270_270()->set_pam_brakefunctionmode(pam_brakefunctionmode(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x270_270()->set_stopstartinhibit_apa(stopstartinhibit_apa(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x270_270()->set_pam_apaf(pam_apaf(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x270_270()->set_pam_cmdepssts(pam_cmdepssts(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x270_270()->set_pam_sts(pam_sts(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x270_270()->set_pam_brakemodests(pam_brakemodests(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x270_270()->set_pam_failurebrakemode(pam_failurebrakemode(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x270_270()->set_pam_esp_speed_target(pam_esp_speed_target(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x270_270()->set_pam_esp_stop_distance(pam_esp_stop_distance(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x270_270()->set_rolling_counter_0x270(rolling_counter_0x270(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x270_270()->set_checksum_0x270(checksum_0x270(bytes, length));
  chassis->mutable_cx75()->mutable_pam_0x270_270()->set_pam_trgtepsstrgwhlang(pam_trgtepsstrgwhlang(bytes, length));
}

// config detail: {'name': 'pam_esp_target_gear_request', 'enum': {0: 'PAM_ESP_TARGET_GEAR_REQUEST_NO_REQUEST', 1: 'PAM_ESP_TARGET_GEAR_REQUEST_PARK', 2: 'PAM_ESP_TARGET_GEAR_REQUEST_REVERSE', 3: 'PAM_ESP_TARGET_GEAR_REQUEST_NEUTRAL', 4: 'PAM_ESP_TARGET_GEAR_REQUEST_DRIVE'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 18, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x270_270::Pam_esp_target_gear_requestType Pam0x270270::pam_esp_target_gear_request(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(0, 3);

  Pam_0x270_270::Pam_esp_target_gear_requestType ret =  static_cast<Pam_0x270_270::Pam_esp_target_gear_requestType>(x);
  return ret;
}

// config detail: {'name': 'pam_brakefunctionmode', 'enum': {0: 'PAM_BRAKEFUNCTIONMODE_NO_ACTION', 1: 'PAM_BRAKEFUNCTIONMODE_AUTOMATICPARK'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 19, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x270_270::Pam_brakefunctionmodeType Pam0x270270::pam_brakefunctionmode(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(3, 1);

  Pam_0x270_270::Pam_brakefunctionmodeType ret =  static_cast<Pam_0x270_270::Pam_brakefunctionmodeType>(x);
  return ret;
}

// config detail: {'name': 'stopstartinhibit_apa', 'enum': {0: 'STOPSTARTINHIBIT_APA_FALSE', 1: 'STOPSTARTINHIBIT_APA_TRUE'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 20, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x270_270::Stopstartinhibit_apaType Pam0x270270::stopstartinhibit_apa(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(4, 1);

  Pam_0x270_270::Stopstartinhibit_apaType ret =  static_cast<Pam_0x270_270::Stopstartinhibit_apaType>(x);
  return ret;
}

// config detail: {'name': 'pam_apaf', 'enum': {0: 'PAM_APAF_NORMAL', 1: 'PAM_APAF_APA_FAILURE'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 21, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x270_270::Pam_apafType Pam0x270270::pam_apaf(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(5, 1);

  Pam_0x270_270::Pam_apafType ret =  static_cast<Pam_0x270_270::Pam_apafType>(x);
  return ret;
}

// config detail: {'name': 'pam_cmdepssts', 'enum': {0: 'PAM_CMDEPSSTS_NO_REQUEST', 1: 'PAM_CMDEPSSTS_CONTROL_EPS_REQUEST', 2: 'PAM_CMDEPSSTS_EPS_CONTROL'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|2]', 'bit': 23, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x270_270::Pam_cmdepsstsType Pam0x270270::pam_cmdepssts(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(6, 2);

  Pam_0x270_270::Pam_cmdepsstsType ret =  static_cast<Pam_0x270_270::Pam_cmdepsstsType>(x);
  return ret;
}

// config detail: {'name': 'pam_sts', 'enum': {0: 'PAM_STS_OFF', 1: 'PAM_STS_STANDBY_STANDBY_ENABLE', 2: 'PAM_STS_SEARCHING_ENABLE', 3: 'PAM_STS_GUIDANCE_ACTIVE_ACTIVE', 4: 'PAM_STS_COMPLETED', 5: 'PAM_STS_FAILURE_DISABLE', 6: 'PAM_STS_TERMINATED', 7: 'PAM_STS_RESERVED'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 26, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x270_270::Pam_stsType Pam0x270270::pam_sts(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 3);
  int32_t x = t0.get_byte(0, 3);

  Pam_0x270_270::Pam_stsType ret =  static_cast<Pam_0x270_270::Pam_stsType>(x);
  return ret;
}

// config detail: {'name': 'pam_brakemodests', 'enum': {0: 'PAM_BRAKEMODESTS_INIT', 1: 'PAM_BRAKEMODESTS_STANDBY', 2: 'PAM_BRAKEMODESTS_ACTIVE', 3: 'PAM_BRAKEMODESTS_MANEUVERFINISHED', 4: 'PAM_BRAKEMODESTS_SUSPEND', 5: 'PAM_BRAKEMODESTS_ABORT'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 29, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x270_270::Pam_brakemodestsType Pam0x270270::pam_brakemodests(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 3);
  int32_t x = t0.get_byte(3, 3);

  Pam_0x270_270::Pam_brakemodestsType ret =  static_cast<Pam_0x270_270::Pam_brakemodestsType>(x);
  return ret;
}

// config detail: {'name': 'pam_failurebrakemode', 'enum': {0: 'PAM_FAILUREBRAKEMODE_IDLE_NO_BRAKING', 1: 'PAM_FAILUREBRAKEMODE_COMFORTABLE_RESERVED', 2: 'PAM_FAILUREBRAKEMODE_EMERGENCY', 3: 'PAM_FAILUREBRAKEMODE_RESERVED'}, 'precision': 1.0, 'len': 2, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|3]', 'bit': 31, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Pam_0x270_270::Pam_failurebrakemodeType Pam0x270270::pam_failurebrakemode(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 3);
  int32_t x = t0.get_byte(6, 2);

  Pam_0x270_270::Pam_failurebrakemodeType ret =  static_cast<Pam_0x270_270::Pam_failurebrakemodeType>(x);
  return ret;
}

// config detail: {'name': 'pam_esp_speed_target', 'offset': 0.0, 'precision': 0.1, 'len': 8, 'is_signed_var': False, 'physical_range': '[0|25.4]', 'bit': 39, 'type': 'double', 'order': 'motorola', 'physical_unit': 'kph'}
double Pam0x270270::pam_esp_speed_target(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 4);
  int32_t x = t0.get_byte(0, 8);

  double ret = x * 0.100000;
  return ret;
}

// config detail: {'name': 'pam_esp_stop_distance', 'offset': 0.0, 'precision': 1.0, 'len': 12, 'is_signed_var': False, 'physical_range': '[0|4094]', 'bit': 47, 'type': 'int', 'order': 'motorola', 'physical_unit': 'cm'}
int Pam0x270270::pam_esp_stop_distance(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 5);
  int32_t x = t0.get_byte(0, 8);

  Byte t1(bytes + 6);
  int32_t t = t1.get_byte(4, 4);
  x <<= 4;
  x |= t;

  int ret = x;
  return ret;
}

// config detail: {'name': 'rolling_counter_0x270', 'offset': 0.0, 'precision': 1.0, 'len': 4, 'is_signed_var': False, 'physical_range': '[0|15]', 'bit': 51, 'type': 'int', 'order': 'motorola', 'physical_unit': ''}
int Pam0x270270::rolling_counter_0x270(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 6);
  int32_t x = t0.get_byte(0, 4);

  int ret = x;
  return ret;
}

// config detail: {'name': 'checksum_0x270', 'offset': 0.0, 'precision': 1.0, 'len': 8, 'is_signed_var': False, 'physical_range': '[0|255]', 'bit': 63, 'type': 'int', 'order': 'motorola', 'physical_unit': ''}
int Pam0x270270::checksum_0x270(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 7);
  int32_t x = t0.get_byte(0, 8);

  int ret = x;
  return ret;
}

// config detail: {'name': 'pam_trgtepsstrgwhlang', 'offset': -780.0, 'precision': 0.0238, 'len': 16, 'is_signed_var': False, 'physical_range': '[-780|779.7092]', 'bit': 7, 'type': 'double', 'order': 'motorola', 'physical_unit': 'deg'}
double Pam0x270270::pam_trgtepsstrgwhlang(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 0);
  int32_t x = t0.get_byte(0, 8);

  Byte t1(bytes + 1);
  int32_t t = t1.get_byte(0, 8);
  x <<= 8;
  x |= t;

  double ret = x * 0.023800 + -780.000000;
  return ret;
}
}  // namespace cx75
}  // namespace canbus
}  // namespace jmc_auto
