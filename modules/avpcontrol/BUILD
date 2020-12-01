load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "lib_pad_terminal",
    deps = [
        "//modules/avpcontrol/common",
    ],
)

cc_library(
    name = "avpcontrol_lib",
    srcs = [
        "avpcontrol.cc",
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
        "//modules/avpcontrol/common",
        "//modules/avpcontrol/controller",
        "//modules/avpcontrol/proto:avpcontrol_proto",
        "//modules/localization/proto:localization_proto",
        "//modules/perception/proto:perception_proto",
        "//modules/planning/proto:planning_proto",
        "//modules/prediction/proto:prediction_proto",
        "@ros//:ros_common",
    ],
)

cc_binary(
    name = "avpcontrol",
    srcs = ["main.cc"],
    deps = [
        ":avpcontrol_lib",
        "//external:gflags",
        "//modules/avpcontrol/common",
    ],
)

cpplint()
