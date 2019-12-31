#ifndef MODEULES_LOCALIZATION_COMMON_LOCALIZATION_GFLAGS_H_
#define MODEULES_LOCALIZATION_COMMON_LOCALIZATION_GFLAGS_H_

#include "gflags/gflags.h"

DECLARE_string(localization_module_name); //声明定位模块名字

DECLARE_double(localization_publish_freq); //声明定位发布的频率

DECLARE_string(localization_config_file); //声明定位配置文件夹
DECLARE_string(rtk_adapter_config_file); //声明RTK适配器配置文件夹
// DECLARE_string(camera_adapter_config_file); //声明摄像头适配器配置文件夹
// DECLARE_string(camera_parameter_config_file); //声明摄像头参数配置文件夹

DECLARE_bool(enable_gps_imu_interprolate); //声明GPS与IMU内插
DECLARE_bool(enable_map_reference_unify);  //声明地图参考统一
DECLARE_bool(enable_watchdog); //声明看门狗

DECLARE_double(gps_time_delay_tolerance); //声明GPS时间延迟差阀值
DECLARE_double(imu_time_delay_tolerance); //声明imu时间延迟差阀值
// DECLARE_double(camera_time_delay_tolerance); //声明摄像头时间延迟差阀值
DECLARE_double(gps_imu_timestamp_sec_diff_tolerance); //声明gps与imu时间差戳值，以秒为单位计算
DECLARE_double(timestamp_sec_tolerance); //时间戳阀值，以秒为单位

DECLARE_double(map_offset_x);
DECLARE_double(map_offset_y); //声明地图偏移量
DECLARE_double(map_offset_z);

DECLARE_int32(monitor_level);

DECLARE_int32(report_threshold_err_num);
DECLARE_double(report_gps_imu_time_diff_threshold);

DECLARE_bool(enable_gps_timestamp); 
// DECLARE_bool(enable_camera_timestamp);

#endif  // MODEULES_LOCALIZATION_COMMON_LOCALIZATION_GFLAGS_H_
