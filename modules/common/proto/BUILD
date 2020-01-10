load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

cc_proto_library(
    name = "error_code_proto",
    deps = [
        ":error_code_proto_lib",
    ],
)

proto_library(
    name = "error_code_proto_lib",
    srcs = [
        ":error_code.proto",
    ],
)

cc_proto_library(
    name = "header_proto",
    deps = [
        ":header_proto_lib",
    ],
)

proto_library(
    name = "header_proto_lib",
    srcs = [
        ":header.proto",
    ],
    deps = [
        ":error_code_proto_lib",
    ],
)

cc_proto_library(
    name = "geometry_proto",
    deps = [
        ":geometry_proto_lib",
    ],
)

proto_library(
    name = "geometry_proto_lib",
    srcs = [
        ":geometry.proto",
    ],
)

cc_proto_library(
    name = "common_proto",
    deps = [
        ":common_proto_lib",
    ],
)

proto_library(
    name = "common_proto_lib",
    deps = [
        ":error_code_proto_lib",
        ":header_proto_lib",
        ":geometry_proto_lib",
    ],
)
cc_proto_library(
    name = "vehicle_signal_proto",
    deps = [
        ":vehicle_signal_proto_lib",
    ],
)

proto_library(
    name = "vehicle_signal_proto_lib",
    srcs = [
        "vehicle_signal.proto",
    ],
)

proto_library(
    name = "drive_state_proto_lib",
    srcs = [
        "drive_state.proto",
    ],
)

cc_proto_library(
    name = "drive_state_proto",
    deps = [
        ":drive_state_proto_lib",
    ],
)

proto_library(
    name = "gnss_status_proto_lib",
    srcs = [
        "gnss_status.proto",
    ],
    deps = [
        ":header_proto_lib",
    ],
)

cc_proto_library(
    name = "gnss_status_proto",
    deps = [
        ":gnss_status_proto_lib",
    ],
)
