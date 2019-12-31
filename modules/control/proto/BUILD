load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

cc_proto_library(
    name = "calibration_table_proto",
    deps = [
        ":calibration_table_proto_lib",
    ],
)

proto_library(
    name = "calibration_table_proto_lib",
    srcs = [
        ":calibration_table.proto",
    ],
)

cc_proto_library(
    name = "lat_controller_conf_proto",
    deps = [
        ":lat_controller_conf_proto_lib",
    ],
)

proto_library(
    name = "lat_controller_conf_proto_lib",
    srcs = [
        ":lat_controller_conf.proto",
    ],
)

cc_proto_library(
    name = "control_conf_proto",
    deps = [
        ":control_conf_proto_lib",
    ],
)

proto_library(
    name = "control_conf_proto_lib",
    srcs = [
        ":control_conf.proto",
    ],
    deps = [
        "//modules/canbus/proto:canbus_proto_lib",
        ":pad_msg_proto_lib",
        ":lon_controller_conf_proto_lib",
        ":lat_controller_conf_proto_lib",
    ],
)

cc_proto_library(
    name = "lon_controller_conf_proto",
    deps = [
        ":lon_controller_conf_proto_lib",
    ],
)

proto_library(
    name = "lon_controller_conf_proto_lib",
    srcs = [
        ":lon_controller_conf.proto",
    ],
    deps = [
        ":calibration_table_proto_lib",
    ],
)

cc_proto_library(
    name = "pad_msg_proto",
    deps = [
        ":pad_msg_proto_lib",
    ],
)

proto_library(
    name = "pad_msg_proto_lib",
    srcs = [
        ":pad_msg.proto",
    ],
    deps = [
        "//modules/common/proto:header_proto_lib", 
        "//modules/canbus/proto:canbus_proto_lib",
    ],
)

cc_proto_library(
    name = "control_cmd_proto",
    deps = [
        ":control_cmd_proto_lib",
    ],
)

proto_library(
    name = "control_cmd_proto_lib",
    srcs = [
        ":control_cmd.proto",
    ],
    deps = [
        "//modules/common/proto:header_proto_lib",
        "//modules/canbus/proto:canbus_proto_lib",
        ":pad_msg_proto_lib",
    ],
)

cc_proto_library(
    name = "control_proto",
    deps = [
        ":control_proto_lib",
    ],
)

proto_library(
    name = "control_proto_lib",
    deps = [
        ":control_cmd_proto_lib",
        ":control_conf_proto_lib",
        ":calibration_table_proto_lib",
        ":lon_controller_conf_proto_lib",
        ":lat_controller_conf_proto_lib",
        ":pad_msg_proto_lib",
    ],
)