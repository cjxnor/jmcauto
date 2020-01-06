
cc_library(
    name = "steerwheel",
    srcs = ["steerwheel.cpp"],
    hdrs = ["steerwheel.h"],
    deps = [
         "@lib_usb//:libusb",
         "@ros//:ros_common",
    ],
)

cc_binary(
    name = "Steer_Wheel",
    srcs = ["Steer_Wheel.cpp"],
    deps = [
        ":steerwheel",
        "@ros//:ros_common",
    ],
)

cc_library(
    name = "steerwheel_data",
    srcs = ["steerwheel_data.cpp"],
    hdrs = ["steerwheel_data.h"],
    deps = [
         "@ros//:ros_common",
    ],
)

cc_binary(
    name = "Steer_Wheel_Data",
    srcs = ["Steer_Wheel_Data.cpp"],
    deps = [
        ":steerwheel_data",
        "@ros//:ros_common",
    ],
)

cc_library(
    name = "controltransmit",
    srcs = ["controltransmit.cpp"],
    hdrs = ["controltransmit.h"],
    deps = [
         "//modules/Remote_5G/proto:remote_control",
         "//modules/Remote_5G/proto:vehicle_chassis",
         "@ros//:ros_common",
    ],
)

cc_binary(
    name = "Control_Transmit",
    srcs = ["Control_Transmit.cpp"],
    deps = [
        ":controltransmit",
        "@ros//:ros_common",
    ],
)
