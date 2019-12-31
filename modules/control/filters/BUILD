load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "digital_filter",
    srcs = [
        "digital_filter.cc",
    ],
    hdrs = [
        "digital_filter.h",
    ],
    deps = [
        ":digital_filter_coefficients",
        "//modules/common:log",
    ],
)

cc_library(
    name = "mean_filter",
    srcs = [
        "mean_filter.cc",
    ],
    hdrs = [
        "mean_filter.h",
    ],
    deps = [
        "//modules/common:log",
    ],
)

cc_library(
    name = "digital_filter_coefficients",
    srcs = [
        "digital_filter_coefficients.cc",
    ],
    hdrs = [
        "digital_filter_coefficients.h",
    ],
)

cc_library(
    name = "filters",
    deps = [
        ":digital_filter",
        ":digital_filter_coefficients",
        ":mean_filter",
    ],
)