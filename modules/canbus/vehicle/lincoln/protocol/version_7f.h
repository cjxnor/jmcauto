/******************************************************************************
 * Copyright 2017 The JmcAuto Authors. All Rights Reserved.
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

/**
 * @file verion_7f.h
 * @brief the class of Version7f (for lincoln vehicle)
 */

#ifndef MODULES_CANBUS_VEHICL_LINCOLN_PROTOCOL_VERSION_7F_H_
#define MODULES_CANBUS_VEHICL_LINCOLN_PROTOCOL_VERSION_7F_H_

#include "modules/drivers/canbus/can_comm/protocol_data.h"
#include "modules/canbus/proto/chassis_detail.pb.h"

/**
 * @namespace jmc_auto::canbus::lincoln
 * @brief jmc_auto::canbus::lincoln
 */
namespace jmc_auto {
namespace canbus {
namespace lincoln {

/**
 * @class Version7f
 *
 * @brief one of the protocol data of lincoln vehicle
 */
class Version7f : public ::jmc_auto::drivers::canbus::ProtocolData<
                    ::jmc_auto::canbus::ChassisDetail> {
 public:
  static const int32_t ID;

  /*
   * @brief parse received data
   * @param bytes a pointer to the input bytes
   * @param length the length of the input bytes
   * @param chassis_detail the parsed chassis_detail
   */
  virtual void Parse(const std::uint8_t *bytes, int32_t length,
                     ChassisDetail *chassis_detail) const;

  /**
   * @brief get module name based on byte array.
   * @param bytes a pointer to the byte array
   * @param length the length of the byte array
   * @return the value of byte input
   */
  int32_t module_name(const std::uint8_t *bytes, int32_t length) const;

  /**
   * @brief get major version based on byte array.
   * @param bytes a pointer to the byte array
   * @param length the length of the byte array
   * @return the value of major version
   */
  int32_t major_version(const std::uint8_t *bytes, int32_t length) const;

  /**
   * @brief get minor version based on byte array.
   * @param bytes a pointer to the byte array
   * @param length the length of the byte array
   * @return the value of minor version
   */
  int32_t minor_version(const std::uint8_t *bytes, int32_t length) const;

  /**
   * @brief get build number based on byte array.
   * @param bytes a pointer to the byte array
   * @param length the length of the byte array
   * @return the value of build number
   */
  int32_t build_number(const std::uint8_t *bytes, int32_t length) const;
};

}  // namespace lincoln
}  // namespace canbus
}  // namespace jmc_auto

#endif  // MODULES_CANBUS_VEHICL_LINCOLN_PROTOCOL_VERSION_7F_H_
