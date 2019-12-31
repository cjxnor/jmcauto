load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

cc_proto_library(
    name = "localization_conf_proto",
    deps = [
        ":localization_conf_proto_lib",
    ],
)

proto_library(
    name = "localization_conf_proto_lib",
    srcs = [
        "localization_conf.proto",
    ],
)

# cc_proto_library(
#     name = "error_code_proto",
#     deps = [
#         ":error_code_proto_lib",
#     ],
# )

# proto_library(
#     name = "error_code_proto_lib",
#     srcs = [
#         "error_code.proto",
#     ],
# )

# cc_proto_library(
#     name = "geometry_proto",
#     deps = [
#         ":geometry_proto_lib",
#     ],
# )

# proto_library(
#     name = "geometry_proto_lib",
#     srcs = [
#         "geometry.proto",
#     ],
# )

# cc_proto_library(
#     name = "header_proto",
#     deps = [
#         ":header_proto_lib",
#     ],
# )

# proto_library(
#     name = "header_proto_lib",
#     srcs = [
#         "header.proto",
#     ],
#     deps = [
#         ":error_code_proto_lib",
#     ],
# )

# cc_proto_library(
#     name = "common_proto",
#     deps = [
#         ":common_proto_lib",
#     ],
# )

# proto_library(
#     name = "common_proto_lib",
#     deps = [
#         ":error_code_proto_lib",
#         ":header_proto_lib",
#         ":geometry_proto_lib",
#     ],
# )


cc_proto_library(
    name = "pose_proto",
    deps = [
        ":pose_proto_lib",
    ],
)

proto_library(
    name = "pose_proto_lib",
    srcs = [
        "pose.proto",
    ],
    deps = [
        "//modules/common/proto:geometry_proto_lib",
    ],
)


cc_proto_library(
    name = "gps_proto",
    deps = [
        ":gps_proto_lib",
    ],
)

proto_library(
    name = "gps_proto_lib",
    srcs = [
        "gps.proto",
    ],
    deps = [
        "//modules/common/proto:header_proto_lib",
        ":pose_proto_lib",
    ],

)

cc_proto_library(
    name = "imu_proto",
    deps = [
        ":imu_proto_lib",
    ],
)

proto_library(
    name = "imu_proto_lib",
    srcs = [
        "imu.proto",
    ],
    deps = [
       "//modules/common/proto:header_proto_lib",
        ":pose_proto_lib",
        "//modules/common/proto:geometry_proto_lib",
    ],

)


cc_proto_library(
    name = "localization_proto",
    deps = [
        ":localization_proto_lib",
    ],
)

proto_library(
    name = "localization_proto_lib",
    srcs = [
        "localization.proto",
    ],
    deps = [
       "//modules/common/proto:header_proto_lib",
        ":pose_proto_lib",
        "//modules/common/proto:geometry_proto_lib",
    ],

)

# cc_proto_library(
#     name = "adapter_config_proto",
#     deps = [
#         ":adapter_config_proto_lib",
#     ],
# )

# proto_library(
#     name = "adapter_config_proto_lib",
#     srcs = [
#         "adapter_config.proto",
#     ],
# )

# cc_proto_library(
#     name = "monitor_proto",
#     deps = [
#         ":monitor_proto_lib",
#     ],
# )

# proto_library(
#     name = "monitor_proto_lib",
#     srcs = [
#         "monitor.proto",
#     ],
#     deps = [
#         ":header_proto_lib",
#     ],

# )