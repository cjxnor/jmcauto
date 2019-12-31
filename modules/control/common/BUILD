load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "control_gflags",
    srcs = [
        "control_gflags.cc",
    ],
    hdrs = [
        "control_gflags.h",
    ],
    deps = [
        "//external:gflags",
    ],
)

cc_library(
    name = "base_types",
    hdrs = [
        "base_types.h",
    ],
    deps = [
        ":definitions",
        "//modules/common:log",
        "@eigen//:eigen",
    ],
)

cc_library(
    name = "definitions",
    srcs = [],
    hdrs = [
        "definitions.h",
    ],
    deps = [
        "//modules/common/proto:error_code_proto",
        "//modules/common/status:status",
    ],
)

cc_library(
    name = "hysteresis_filter",
    srcs = [
        "hysteresis_filter.cc",
    ],
    hdrs = [
        "hysteresis_filter.h",
    ],
)

cc_library(
    name = "interpolation_2d",
    srcs = [
        "interpolation_2d.cc",
    ],
    hdrs = [
        "interpolation_2d.h",
    ],
    deps = [
        "//modules/common:log",
        "@eigen//:eigen",
    ],
)

cc_library(
    name = "pid_controller",
    srcs = [
        "pid_controller.cc",
    ],
    hdrs = [
        "pid_controller.h",
    ],
    deps = [
        "//modules/common:log",
        "//modules/control/proto:control_proto",
    ],
)

cc_library(
    name = "trajectory_analyzer",
    srcs = [
        "trajectory_analyzer.cc",
    ],
    hdrs = [
        "trajectory_analyzer.h",
    ],
    deps = [
        ":base_types",
        "//modules/common:log",
        "//modules/common/math:linear_interpolation",
        "//modules/common/math:search",
        "//modules/common/vehicle_state:vehicle_state",
        "//modules/planning/proto:planning_proto",
    ],
)

cc_library(
    name = "common",
    deps = [
        ":base_types",
        ":control_gflags",
        ":definitions",
        ":hysteresis_filter",
        ":interpolation_2d",
        ":pid_controller",
        ":trajectory_analyzer",
    ],
)