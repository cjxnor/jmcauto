
#load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

cc_proto_library(
    name = "planning_proto",
    deps = [
        ":planning_proto_lib",
    ],
)

proto_library(
    name = "planning_proto_lib",
    srcs = [
        "planning.proto",
       # "planning_internal.proto",
    ],
    deps = [
       "//modules/canbus/proto:canbus_proto_lib",
        "//modules/common/proto:common_proto_lib",
       # "//modules/decision/proto:decision_proto_lib",
        "//modules/localization/proto:localization_proto_lib",
       # "//modules/perception/proto:perception_proto_lib",
       # "//modules/prediction/proto:prediction_proto_lib",
        "//modules/common/proto:header_proto_lib",
        "//modules/localization/proto:pose_proto_lib",
    ],
)
