/* Copyright 2017 The Apollo Authors. All Rights Reserved.

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
==============================================================================*/

#include "modules/canbus/vehicle/jmc/jmc_message_manager.h"

#include "modules/canbus/vehicle/jmc/protocol/brake_command_111.h"
#include "modules/canbus/vehicle/jmc/protocol/control_command_115.h"
#include "modules/canbus/vehicle/jmc/protocol/gear_command_114.h"
#include "modules/canbus/vehicle/jmc/protocol/steer_command_112.h"
#include "modules/canbus/vehicle/jmc/protocol/throttle_command_110.h"
#include "modules/canbus/vehicle/jmc/protocol/turnsignal_command_113.h"

#include "modules/canbus/vehicle/jmc/protocol/brake_status__511.h"
#include "modules/canbus/vehicle/jmc/protocol/ecu_status_1_515.h"
#include "modules/canbus/vehicle/jmc/protocol/ecu_status_2_516.h"
#include "modules/canbus/vehicle/jmc/protocol/ecu_status_3_517.h"
#include "modules/canbus/vehicle/jmc/protocol/gear_status_514.h"
#include "modules/canbus/vehicle/jmc/protocol/steer_status__512.h"
#include "modules/canbus/vehicle/jmc/protocol/throttle_status__510.h"
#include "modules/canbus/vehicle/jmc/protocol/turnsignal_status__513.h"

namespace apollo {
namespace canbus {
namespace jmc {

JmcMessageManager::JmcMessageManager() {
  // Control Messages
  AddSendProtocolData<Brakecommand111, true>();
  AddSendProtocolData<Controlcommand115, true>();
  AddSendProtocolData<Gearcommand114, true>();
  AddSendProtocolData<Steercommand112, true>();
  AddSendProtocolData<Throttlecommand110, true>();
  AddSendProtocolData<Turnsignalcommand113, true>();

  // Report Messages
  AddRecvProtocolData<Brakestatus511, true>();
  AddRecvProtocolData<Ecustatus1515, true>();
  AddRecvProtocolData<Ecustatus2516, true>();
  AddRecvProtocolData<Ecustatus3517, true>();
  AddRecvProtocolData<Gearstatus514, true>();
  AddRecvProtocolData<Steerstatus512, true>();
  AddRecvProtocolData<Throttlestatus510, true>();
  AddRecvProtocolData<Turnsignalstatus513, true>();
}

JmcMessageManager::~JmcMessageManager() {}

}  // namespace jmc
}  // namespace canbus
}  // namespace apollo
