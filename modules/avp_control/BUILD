load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "lib_pad_terminal",
    deps = [
        "//modules/avp_control/common",
    ],
)

cc_library(
    name = "avp_control_lib",
    srcs = [
        "avp_control.cc",
    ],
    hdrs = glob([
        "*.h",
    ]),
    deps = [
        "//modules/canbus/proto:canbus_proto",
        "//modules/common",
        "//modules/common:jmc_auto_app",
        "//modules/common/adapters:adapter_manager",
        "//modules/common/monitor_log",
        "//modules/common/time",
        "//modules/common/util",
        "//modules/avp_control/common",
        "//modules/avp_control/controller",
        "//modules/avp_control/proto:avpcontrol_proto",
        "//modules/localization/proto:localization_proto",
        "//modules/perception/proto:perception_proto",
        "//modules/planning/proto:planning_proto",
        "//modules/prediction/proto:prediction_proto",
        "@ros//:ros_common",
    ],
)

cc_binary(
    name = "avp_control",
    srcs = ["main.cc"],
    deps = [
        ":avp_control_lib",
        "//external:gflags",
        "//modules/avp_control/common",
    ],
)

cpplint()
