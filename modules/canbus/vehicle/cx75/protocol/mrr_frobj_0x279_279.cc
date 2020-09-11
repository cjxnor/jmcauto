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

#include "modules/canbus/vehicle/cx75/protocol/mrr_frobj_0x279_279.h"

#include "glog/logging.h"

#include "modules/drivers/canbus/common/byte.h"
#include "modules/drivers/canbus/common/canbus_consts.h"

namespace jmc_auto {
namespace canbus {
namespace cx75 {

using ::jmc_auto::drivers::canbus::Byte;

Mrrfrobj0x279279::Mrrfrobj0x279279() {}
const int32_t Mrrfrobj0x279279::ID = 0x279;

void Mrrfrobj0x279279::Parse(const std::uint8_t* bytes, int32_t length,
                         ChassisDetail* chassis) const {
  chassis->mutable_cx75()->mutable_mrr_frobj_0x279_279()->set_mrr_f_object_dy(mrr_f_object_dy(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_frobj_0x279_279()->set_mrr_f_obj_0x_class(mrr_f_obj_0x_class(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_frobj_0x279_279()->set_mrr_ff_object_dx(mrr_ff_object_dx(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_frobj_0x279_279()->set_mrr_ff_object_dy(mrr_ff_object_dy(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_frobj_0x279_279()->set_mrr_ff_obj_0x_class(mrr_ff_obj_0x_class(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_frobj_0x279_279()->set_mrr_fftargrtdetection(mrr_fftargrtdetection(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_frobj_0x279_279()->set_mrr_peddetection(mrr_peddetection(bytes, length));
  chassis->mutable_cx75()->mutable_mrr_frobj_0x279_279()->set_mrr_f_object_dx(mrr_f_object_dx(bytes, length));
}

// config detail: {'name': 'mrr_f_object_dy', 'offset': -15.0, 'precision': 0.0625, 'len': 9, 'is_signed_var': False, 'physical_range': '[-15|15]', 'bit': 11, 'type': 'double', 'order': 'motorola', 'physical_unit': ''}
double Mrrfrobj0x279279::mrr_f_object_dy(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 1);
  int32_t x = t0.get_byte(0, 4);

  Byte t1(bytes + 2);
  int32_t t = t1.get_byte(3, 5);
  x <<= 5;
  x |= t;

  double ret = x * 0.062500 + -15.000000;
  return ret;
}

// config detail: {'name': 'mrr_f_obj_0x_class', 'enum': {0: 'MRR_F_OBJ_0X_CLASS_UNKNOWN', 1: 'MRR_F_OBJ_0X_CLASS_CAR', 2: 'MRR_F_OBJ_0X_CLASS_TRUCK', 3: 'MRR_F_OBJ_0X_CLASS_TWO_WHEELER'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 18, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_frobj_0x279_279::Mrr_f_obj_0x_classType Mrrfrobj0x279279::mrr_f_obj_0x_class(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 2);
  int32_t x = t0.get_byte(0, 3);

  Mrr_frobj_0x279_279::Mrr_f_obj_0x_classType ret =  static_cast<Mrr_frobj_0x279_279::Mrr_f_obj_0x_classType>(x);
  return ret;
}

// config detail: {'name': 'mrr_ff_object_dx', 'offset': 0.0, 'precision': 0.0625, 'len': 12, 'is_signed_var': False, 'physical_range': '[0|255.875]', 'bit': 31, 'type': 'double', 'order': 'motorola', 'physical_unit': ''}
double Mrrfrobj0x279279::mrr_ff_object_dx(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 3);
  int32_t x = t0.get_byte(0, 8);

  Byte t1(bytes + 4);
  int32_t t = t1.get_byte(4, 4);
  x <<= 4;
  x |= t;

  double ret = x * 0.062500;
  return ret;
}

// config detail: {'name': 'mrr_ff_object_dy', 'offset': -15.0, 'precision': 0.0625, 'len': 9, 'is_signed_var': False, 'physical_range': '[-15|15]', 'bit': 35, 'type': 'double', 'order': 'motorola', 'physical_unit': ''}
double Mrrfrobj0x279279::mrr_ff_object_dy(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 4);
  int32_t x = t0.get_byte(0, 4);

  Byte t1(bytes + 5);
  int32_t t = t1.get_byte(3, 5);
  x <<= 5;
  x |= t;

  double ret = x * 0.062500 + -15.000000;
  return ret;
}

// config detail: {'name': 'mrr_ff_obj_0x_class', 'enum': {0: 'MRR_FF_OBJ_0X_CLASS_UNKNOWN', 1: 'MRR_FF_OBJ_0X_CLASS_CAR', 2: 'MRR_FF_OBJ_0X_CLASS_TRUCK', 3: 'MRR_FF_OBJ_0X_CLASS_TWO_WHEELER'}, 'precision': 1.0, 'len': 3, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|7]', 'bit': 42, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_frobj_0x279_279::Mrr_ff_obj_0x_classType Mrrfrobj0x279279::mrr_ff_obj_0x_class(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 5);
  int32_t x = t0.get_byte(0, 3);

  Mrr_frobj_0x279_279::Mrr_ff_obj_0x_classType ret =  static_cast<Mrr_frobj_0x279_279::Mrr_ff_obj_0x_classType>(x);
  return ret;
}

// config detail: {'name': 'mrr_fftargrtdetection', 'enum': {0: 'MRR_FFTARGRTDETECTION_NOT_DECTECTED', 1: 'MRR_FFTARGRTDETECTION_DECTECTED'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 54, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_frobj_0x279_279::Mrr_fftargrtdetectionType Mrrfrobj0x279279::mrr_fftargrtdetection(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 6);
  int32_t x = t0.get_byte(6, 1);

  Mrr_frobj_0x279_279::Mrr_fftargrtdetectionType ret =  static_cast<Mrr_frobj_0x279_279::Mrr_fftargrtdetectionType>(x);
  return ret;
}

// config detail: {'name': 'mrr_peddetection', 'enum': {0: 'MRR_PEDDETECTION_NOT_DECTECTED', 1: 'MRR_PEDDETECTION_DECTECTED'}, 'precision': 1.0, 'len': 1, 'is_signed_var': False, 'offset': 0.0, 'physical_range': '[0|1]', 'bit': 55, 'type': 'enum', 'order': 'motorola', 'physical_unit': ''}
Mrr_frobj_0x279_279::Mrr_peddetectionType Mrrfrobj0x279279::mrr_peddetection(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 6);
  int32_t x = t0.get_byte(7, 1);

  Mrr_frobj_0x279_279::Mrr_peddetectionType ret =  static_cast<Mrr_frobj_0x279_279::Mrr_peddetectionType>(x);
  return ret;
}

// config detail: {'name': 'mrr_f_object_dx', 'offset': 0.0, 'precision': 0.0625, 'len': 12, 'is_signed_var': False, 'physical_range': '[0|255.875]', 'bit': 7, 'type': 'double', 'order': 'motorola', 'physical_unit': ''}
double Mrrfrobj0x279279::mrr_f_object_dx(const std::uint8_t* bytes, int32_t length) const {
  Byte t0(bytes + 0);
  int32_t x = t0.get_byte(0, 8);

  Byte t1(bytes + 1);
  int32_t t = t1.get_byte(4, 4);
  x <<= 4;
  x |= t;

  double ret = x * 0.062500;
  return ret;
}
}  // namespace cx75
}  // namespace canbus
}  // namespace jmc_auto
