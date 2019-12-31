load("//tools:cpplint.bzl", "cpplint")
package(default_visibility = ["//visibility:public"])




cc_proto_library(
    name = "simulation_world_proto",
    deps = [
        ":simulation_world_proto_lib",
    ],
)

proto_library(
    name = "simulation_world_proto_lib",
    srcs = ["simulation_world_proto.proto"],
    deps = [
         "//modules/common/monitor/proto:monitor_proto",
        #"//modules/decision/proto:decision_proto",
        "//modules/planning/proto:planning_proto",
    ],
)




cpplint()