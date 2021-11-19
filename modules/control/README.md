# control
*******

# Introduction
******
  Based on planning and current car status, use different control algorithms to
  generate comfortable driving experience. Control modules can work both in normal mode and navigation mode.

******

# Input

******
  Planning trajectory
  Car status
  Localization
  Dreamview AUTO mode change request
******
# Output
  control command (steering, throttle, brake) to chassis.
*******
## jmcauto_3.0
*******
删除暂时还没用到的MPC控制器以及没用到的函数
*******
LQR 控制器名称 calibration.pb.txt LAT_CONTROLLER
--11/19 CONTROL V1.0.1 UPDATE
