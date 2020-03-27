load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "jmc_vehicle_factory",
    srcs = [
        "jmc_vehicle_factory.cc",
    ],
    hdrs = [
        "jmc_vehicle_factory.h",
    ],
    deps = [
        ":jmc_controller",
        ":jmc_message_manager",
        "//modules/canbus/vehicle:abstract_vehicle_factory",
    ],
)

cc_library(
    name = "jmc_message_manager",
    srcs = [
        "jmc_message_manager.cc",
    ],
    hdrs = [
        "jmc_message_manager.h",
    ],
    deps = [
        "//modules/drivers/canbus/common:canbus_common",
        "//modules/canbus/proto:canbus_proto",
        "//modules/drivers/canbus/can_comm:message_manager_base",
        "//modules/canbus/vehicle/jmc/protocol:canbus_jmc_protocol",
    ],
)

cc_library(
    name = "jmc_controller",
    srcs = [
        "jmc_controller.cc",
    ],
    hdrs = [
        "jmc_controller.h",
    ],
    deps = [
        ":jmc_message_manager",
        "//modules/drivers/canbus/can_comm:can_sender",
        "//modules/drivers/canbus/common:canbus_common",
        "//modules/canbus/proto:canbus_proto",
        "//modules/drivers/canbus/can_comm:message_manager_base",
        "//modules/canbus/vehicle:vehicle_controller_base",
        "//modules/canbus/vehicle/jmc/protocol:canbus_jmc_protocol",
    ],
)

cpplint()
