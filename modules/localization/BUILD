load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "localization_base",
    hdrs = [
        "localization_base.h",
    ],
    deps = [
    #     "//src/jmc_localization/src/impl:status",
    "//modules/common/status:status",
     ],

)

cc_library(
    name = "localization",
    srcs = [
        "localization.cc",
    ],
    hdrs = [
        "localization.h",
    ],
    deps = [
        
        "//external:gflags",
        "//modules/localization/common:localization_gflag",
        "//modules/common/status:status",
        ":localization_base",
        "//modules/localization/proto:localization_conf_proto",
        "//modules/common/util",
         "//modules/common:log",

        # "//src/jmc_localization/src/impl/util:log",
        # "//src/jmc_localization/src/impl/util:util_util",
        # "//src/jmc_localization/src/impl/util:file",
        ":rtk_localization",
        "@glog",
        "@ros//:ros_common",
    ],
)

cc_library(
    name = "rtk_localization",
    srcs = [
        "rtk_localization.cc",
    ],
    hdrs = [
        "rtk_localization.h",
    ],
    deps = [
        # "//src/jmc_localization/src/impl:status",
        # "//src/jmc_localization/src/monitor:monitor",
        # ":localization_base",
        # "//src/jmc_localization/src/proto:localization_proto",
        # "//src/jmc_localization/src/proto:gps_proto",
        # "//src/jmc_localization/src/proto:imu_proto",
        # "//src/jmc_localization/src/proto:common_proto",
        # "//src/jmc_localization/src/proto:localization_conf_proto",

        # "//src/jmc_localization/src/adapters:adapter_manager",
        # "//src/jmc_localization/include:time",
        # "//src/jmc_localization/src/impl/math:quaternion",
        # "//external:gflags",
        # "//src/jmc_localization/src/gflag:localization_gflag",

        "//modules/common/status:status",
        "//modules/common/monitor:monitor",
        ":localization_base",
        "//modules/localization/proto:localization_proto",
        "//modules/localization/proto:gps_proto",
        "//modules/localization/proto:imu_proto",
        "//modules/common/proto:common_proto",
        "//modules/localization/proto:localization_conf_proto",

        "//modules/common/adapters:adapter_manager",
        "//modules/common/time:time",
        "//modules/common/math:quaternion",
        "//external:gflags",
        "//modules/localization/common:localization_gflag",
        "@gtest",
        "@glog",
        "@ros//:ros_common",
    ],
)

cc_binary(
    name = "localization_nodelet",
    srcs = [
        "localization_nodelet.cc",
    ],
    
    data = [
        "//modules/localization/conf:localization_adapter_manager_config",
    ],
    deps = [
        ":localization",
        "@ros//:ros_common",
        "//external:gflags",
        "//modules/common:log",
    ],
)


#cpplint()
