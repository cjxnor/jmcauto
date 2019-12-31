load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "vehicle_state",
    srcs = [
        "vehicle_state.cc",
    ],
    hdrs = [
        "vehicle_state.h",
    ],
    deps = [
        "//modules/canbus/proto:canbus_proto",
        "//modules/common:log",
        "//modules/common/math:quaternion",
        #"//modules/localization/common:localization_common",
        "//modules/localization/common:localization_gflag",
        "@eigen//:eigen",
    ],
)
