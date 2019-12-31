load("//tools:cpplint.bzl", "cpplint")
package(default_visibility = ["//visibility:public"])




cc_proto_library(
    name = "vehicle_config_proto",
    deps = [
        ":vehicle_config_proto_lib",
    ],
)

proto_library(
    name = "vehicle_config_proto_lib",
    srcs = ["config_extrinsics.proto",
            "vehicle_config.proto",
    ],
    deps = [
       "//modules/common/proto:common_proto_lib",
    ],
)



cpplint()