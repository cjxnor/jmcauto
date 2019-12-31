load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])



cc_proto_library(
    name = "runtime_status_proto",
    deps = [
        ":runtime_status_proto_lib",
    ],
)

proto_library(
    name = "runtime_status_proto_lib",
    srcs = [
        "runtime_status.proto",
    ],
   
)


cc_proto_library(
    name = "ros_node_proto",
    deps = [
        ":ros_node_protoo_lib",
    ],
)

proto_library(
    name = "ros_node_proto_lib",
    srcs = [
        "ros_node.proto",
    ],
   
)


cpplint()