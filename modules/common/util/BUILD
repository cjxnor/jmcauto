load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

# cc_library(
#     name = "util",
#     srcs = [
#         ":util.cc",
       
#     ],
#     hdrs = [
#         ":util.h",
        
#     ],
# )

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
    name = "util",
    srcs = [
        "file.cc",
        "util.cc",
    ],
    hdrs = [
        "file.h",
         "util.h",
    ],
     deps = [
        "//modules/common/time",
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


cc_library(
    name = "string_tokenizer",
    srcs = [
        ":string_tokenizer.cc",
    ],
    hdrs = [
        ":string_tokenizer.h",
    ],
    deps = [
        "//modules/common:log",
        ":util",
        "@com_google_protobuf//:protobuf",
    ],
)