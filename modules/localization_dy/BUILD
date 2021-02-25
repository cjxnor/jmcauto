load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "localization_base",
    srcs = [
        "localization_base.cc",
    ],
    hdrs = [
        "localization_base.h",
    ],
    deps = [
        "//modules/common",
        "//modules/common/configs:config_gflags",
        "//modules/common/status",
        "//modules/localization_dy/common:localization_common",
        "//modules/localization_dy/proto:localization_proto",
        "@ros//:ros_common",
    ],
)

cc_library(
    name = "localization_lib",
    srcs = [
        "localization.cc",
    ],
    hdrs = [
        "localization.h",
    ],
    deps = [
        "//external:gflags",
        "//modules/common:jmc_auto_app",
        "//modules/common/util",
        "//modules/common/util:factory",
        "//modules/localization_dy:localization_base",
    # ] + select({
    #     "//tools/platforms:x86_64": [
    #         "//modules/localization_dy/msf:msf_localization",
    #         "//modules/localization_dy/msf/local_map/lossy_map:localization_msf_lossy_map",
    #     ],
    #     "//conditions:default": [
    #     ],
    # }) + [
        "//modules/localization_dy/proto:gnss_pnt_result_proto",
        "//modules/localization_dy/proto:measure_proto",
        "//modules/localization_dy/rtk:rtk_localization",
        # "//modules/localization_dy/vins:vins_localization",
	
   

    ],
)

cc_binary(
    name = "localization_dy",
    srcs = [
        "main.cc",
    ],
    data = [
        "//modules/localization_dy/conf:localization_adapter_manager_config",
    ],
    deps = [
        ":localization_lib",
    ],
)

filegroup(
    name = "localization_testdata",
    srcs = glob(["testdata/*"]),
)

cpplint()
