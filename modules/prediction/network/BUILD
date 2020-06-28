load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "net_util",
    srcs = [
        "net_util.cc",
    ],
    hdrs = [
        "net_util.h",
    ],
    deps = [
        "//modules/common:log",
        "//modules/prediction/proto:network_model_proto",
        "@eigen//:eigen",
    ],
)

cc_library(
    name = "net_layer",
    srcs = [
        "net_layer.cc",
    ],
    hdrs = [
        "net_layer.h",
    ],
    deps = [
        "//modules/common:log",
        "//modules/prediction/network:net_util",
        "//modules/prediction/proto:network_model_proto",
        "@eigen//:eigen",
    ],
)

cc_library(
    name = "net_model",
    srcs = [
        "net_model.cc",
    ],
    hdrs = [
        "net_model.h",
    ],
    deps = [
        "//modules/common:log",
        "//modules/common/util",
        "//modules/prediction/network:net_layer",
        "//modules/prediction/proto:network_model_proto",
        "@eigen//:eigen",
    ],
)

cpplint()
