load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "remotecontrol_common",
    srcs = [
        "remotecontrol_gflags.cc",
    ],
    hdrs = [
        "remotecontrol_gflags.h",
    ],
    deps = [
        "//external:gflags",
    ],
)

cpplint()