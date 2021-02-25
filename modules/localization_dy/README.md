# Localization

## Introduction
  This module provides localization_dy service. There are two methods provided by default. One is RTK(Real Time Kinematic) based method which incorporates GPS and IMU information, the other is multi-sensor fusion method which incorporates GPS, IMU, and LiDAR information.

## Input
  In the provided RTK localization_dy method, there are two inputs:
  * GPS - The Global Position System.
  * IMU - Inertial Measurement Unit.
  
  In the provided multi-sensor fusion localization_dy method, there are three inputs:
  * GPS - The Global Position System.
  * IMU - Inertial Measurement Unit.
  * LiDAR - Light Detection And Ranging Sensor.
  For more information, refer to [multi-sensor fusion localizaiton](https://github.com/jmc_autoAuto/jmc_auto/tree/master/modules/localization_dy/msf/README.md).

## Output
  * An object instance defined by Protobuf message `LocalizationEstimate`, which can be found in file `localization_dy/proto/localization_dy.proto`.

## Add localization_dy implementation
  Currently the RTK based localization_dy is implemented in class `RTKLocalization`. If a new localization_dy method need to be implemented with a name such as `FooLocalization`, you can follow the following steps:

  1. In `proto/localization_config.proto`, add `FOO` in the `LocalizationType` enum type.

  1. Go to the `modules/localization_dy` directory, and create a `foo` directory. In the `foo` directory, implement class `FooLocalization` following the `RTKLocalization` class in the `rtk` directory. `FooLocalization` has to be a subclass of `LocalizationBase`. Also create file foo/BUILD following file `rtk/BUILD`.

  1. You need to register `FooLocalizatoin` class in function `Localization::RegisterLocalizationMethods()`, which is located in cpp file `localization_dy.cc`. You can register by inserting the following code at the end of the function:
  
  ```
  localization_factory_.Register(LocalizationConfing::FOO, []()->LocalizationBase* { return new FooLocalization(); });
  ```
  
  Make sure your code can be compiled by including the header files that defines class `FooLocalization`.

  1. Now you can go back to the `jmc_auto` root directory and build your code with command `bash jmc_auto.sh build`.
