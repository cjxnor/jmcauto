load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "adapter_gflags",
    srcs = [
        "adapter_gflags.cc",
    ],
    hdrs = [
        "adapter_gflags.h",
    ],
    deps = [
        "//external:gflags",
    ],
)

cc_library(
    name = "adapter_manager",
    srcs = [
        "adapter_manager.cc",
    ],
    hdrs = [
        "adapter_manager.h",
    ],
    deps = [
        ":adapter_gflags",
        ":message_adapters",
        ":adapter",
        "//modules/common/adapter/proto:adapter_config_proto",
        "//modules/common/monitor/proto:monitor_proto",
        "//modules/common:log",
        "//modules/common/util:util",
        "//modules/common:macro",
        "@glog",
        "@ros//:ros_common",
    ],
)

cc_library(
    name = "adapter",
    hdrs = [
        "adapter.h",
    ],
    deps = [
        ":adapter_gflags",
        "//modules/common/proto:header_proto",
        "//modules/common/time:time",
        "//modules/common/util:file",
        "//modules/common/util:util",
        "@com_google_protobuf//:protobuf",
        "@glog",
        "@ros//:ros_common",
    ],
)


cc_library(
    name = "message_adapters",
    hdrs = [
        "message_adapters.h",
    ],
    deps = [
        ":adapter",
        "//modules/common/monitor/proto:monitor_proto",
        "//modules/control/proto:control_cmd_proto",
        "//modules/canbus/proto:chassis_proto",
        "//modules/localization/proto:localization_proto",
        "//modules/planning/proto:planning_proto",
        "@glog",
         "//modules/canbus/proto:chassis_detail_proto",
    ],
)