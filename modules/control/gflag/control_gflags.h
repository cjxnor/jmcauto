#ifndef MODULES_CONTROL_COMMON_CONTROL_GFLAGS_H_
#define MODULES_CONTROL_COMMON_CONTROL_GFLAGS_H_

#include "gflags/gflags.h"

// data file
DECLARE_string(control_conf_file);

DECLARE_double(min_alert_interval);
DECLARE_bool(enable_csv_debug);

// gflags for test purpose
DECLARE_bool(use_state_exact_match);

// temporary gflag for test purpose
DECLARE_bool(enable_speed_station_preview);

DECLARE_bool(enable_control_watchdog);
DECLARE_string(node_name);
DECLARE_bool(is_control_test_mode);
DECLARE_bool(use_preview_speed_for_table);

DECLARE_bool(enable_input_timestamp_check);

DECLARE_int32(max_localization_miss_num);
DECLARE_int32(max_chassis_miss_num);
DECLARE_int32(max_planning_miss_num);

DECLARE_double(max_acceleration_when_stopped);
DECLARE_double(max_abs_speed_when_stopped);

DECLARE_double(steer_angle_rate);

#endif  