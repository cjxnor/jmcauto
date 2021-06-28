load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "sequence_type_fuser",
    srcs = [
        "fuser_util.cc",
        "sequence_type_fuser.cc",
    ],
    hdrs = [
        "base_type_fuser.h",
        "fuser_util.h",
        "sequence_type_fuser.h",
    ],
    deps = [
        ":object_sequence",
        "//modules/common",
        "//modules/common:log",
        "//modules/perception/common",
        "//modules/perception/common:pcl_util",
        "//modules/perception/lib/base",
        "//modules/perception/lib/config_manager",
        "//modules/perception/obstacle/common",
        "//modules/perception/proto:sequence_type_fuser_config_lib_proto",
        "@eigen",
    ],
)

cc_library(
    name = "object_sequence",
    srcs = [
        "object_sequence.cc",
    ],
    hdrs = [
        "object_sequence.h",
    ],
    deps = [
        "//modules/common",
        "//modules/common:log",
        "//modules/perception/common",
        "//modules/perception/common:pcl_util",
        "//modules/perception/lib/base",
        "//modules/perception/lib/config_manager",
        "//modules/perception/obstacle/common",
        "//modules/perception/obstacle/lidar/interface",
        "@eigen",
    ],
)

cc_test(
    name = "object_sequence_test",
    size = "small",
    srcs = [
        "object_sequence_test.cc",
    ],
    deps = [
        ":object_sequence",
        "@gtest//:main",
    ],
)

cpplint()
