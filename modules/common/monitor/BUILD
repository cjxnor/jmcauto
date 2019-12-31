load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "monitor",
    srcs = [
        "monitor.cc",
        "monitor_buffer.cc",
    ],
    hdrs = [
        "monitor.h", 
        "monitor_buffer.h",
    ],
    deps = [
        "//modules/common:log",
        "//modules/common/adapters:adapter_manager",
        "//modules/common/monitor/proto:monitor_proto",
        "//modules/common/proto:common_proto",
        "//modules/common/time:time",
        "@glog//:glog",
        "@gtest//:gtest",
    ],
)
