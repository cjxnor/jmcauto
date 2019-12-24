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
    srcs = [
        "vehicle_config.proto",
    ],
    deps = [
        "//modules/common/proto:header_proto_lib",
         "//modules/common/proto:geometry_proto_lib",
    ],
)

cc_proto_library(
    name = "config_extrinsics_proto",
    deps = [
        ":config_extrinsics_proto_lib",
    ],
)

proto_library(
    name = "config_extrinsics_proto_lib",
    srcs = [
        "config_extrinsics.proto",
    ],
    deps = [
        "//modules/common/proto:geometry_proto_lib",
        
    ],
)