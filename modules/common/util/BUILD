load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "util",
    srcs = [
        ":util.cc",
    ],
    hdrs = [
        ":util.h",
    ],
)

cc_library(
    name = "file",
    srcs = [
        ":file.cc",
    ],
    hdrs = [
        ":file.h",
    ],
    deps = [
        "//modules/common:log",
        ":util",
        "@com_google_protobuf//:protobuf",
    ],
)

cc_library(
    name = "factory",
    hdrs = [
        ":factory.h",
    ],
    deps = [
        "//modules/common:log",
    ],
)
