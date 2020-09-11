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

#ifndef MODULES_CANBUS_VEHICLE_CX75_PROTOCOL_MRR_FROBJ_0X480_480_H_
#define MODULES_CANBUS_VEHICLE_CX75_PROTOCOL_MRR_FROBJ_0X480_480_H_

#include "modules/drivers/canbus/can_comm/protocol_data.h"
#include "modules/canbus/proto/chassis_detail.pb.h"

namespace jmc_auto {
namespace canbus {
namespace cx75 {

class Mrrfrobj0x480480 : public ::jmc_auto::drivers::canbus::ProtocolData<
                    ::jmc_auto::canbus::ChassisDetail> {
 public:
  static const int32_t ID;
  Mrrfrobj0x480480();
  void Parse(const std::uint8_t* bytes, int32_t length,
                     ChassisDetail* chassis) const override;

 private:

  // config detail: {'name': 'MRR_L_Object_dy', 'offset': -15.0, 'precision': 0.0625, 'len': 9, 'is_signed_var': False, 'physical_range': '[-15|15]', 'bit': 11, 'type': 'double', 'order': 'motorola', 'physical_unit': ''}
  double mrr_l_object_dy(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'MRR_L_Obj_0x_class', 'enum': {0: 'MRR_L_OBJ_0X_CLASS_UNKNOWN', 1: 'MRR_L_OBJ_0X_CLASS_CAR', 2: 'MRR_L_OBJ_0X_CLASS_TRUCK', 3: 'MRR_L_OBJ_0X_CLASS_TWO_WHEELER'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 18, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
  Mrr_frobj_0x480_480::Mrr_l_obj_0x_classType mrr_l_obj_0x_class(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'MRR_R_Object_dx', 'offset': 0.0, 'precision': 0.0625, 'len': 12, 'is_signed_var': False, 'physical_range': '[0|255.875]', 'bit': 31, 'type': 'double', 'order': 'motorola', 'physical_unit': ''}
  double mrr_r_object_dx(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'MRR_R_Object_dy', 'offset': -15.0, 'precision': 0.0625, 'len': 9, 'is_signed_var': False, 'physical_range': '[-15|15]', 'bit': 35, 'type': 'double', 'order': 'motorola', 'physical_unit': ''}
  double mrr_r_object_dy(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'MRR_R_Obj_0x_class', 'enum': {0: 'MRR_R_OBJ_0X_CLASS_UNKNOWN', 1: 'MRR_R_OBJ_0X_CLASS_CAR', 2: 'MRR_R_OBJ_0X_CLASS_TRUCK', 3: 'MRR_R_OBJ_0X_CLASS_TWO_WHEELER'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 42, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
  Mrr_frobj_0x480_480::Mrr_r_obj_0x_classType mrr_r_obj_0x_class(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'MRR_LeftTargrtDetection', 'enum': {0: 'MRR_LEFTTARGRTDETECTION_NOT_DECTECTED', 1: 'MRR_LEFTTARGRTDETECTION_DECTECTED'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 54, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
  Mrr_frobj_0x480_480::Mrr_lefttargrtdetectionType mrr_lefttargrtdetection(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'MRR_RightTargrtDetection', 'enum': {0: 'MRR_RIGHTTARGRTDETECTION_NOT_DECTECTED', 1: 'MRR_RIGHTTARGRTDETECTION_DECTECTED'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 55, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
  Mrr_frobj_0x480_480::Mrr_righttargrtdetectionType mrr_righttargrtdetection(const std::uint8_t* bytes, const int32_t length) const;

  // config detail: {'name': 'MRR_L_Object_dx', 'offset': 0.0, 'precision': 0.0625, 'len': 12, 'is_signed_var': False, 'physical_range': '[0|255.875]', 'bit': 7, 'type': 'double', 'order': 'motorola', 'physical_unit': ''}
  double mrr_l_object_dx(const std::uint8_t* bytes, const int32_t length) const;
};

}  // namespace cx75
}  // namespace canbus
}  // namespace jmc_auto

#endif  // MODULES_CANBUS_VEHICL_CX75_PROTOCOL_MRR_FROBJ_0X480_480_H_
