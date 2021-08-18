/*****************************************************************************
 * Copyright 2017 The JmcAuto Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/

#include "modules/control/controller/pid_stantly_controller.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <string>
#include <utility>
#include <vector>

#include "Eigen/LU"

#include "modules/common/configs/vehicle_config_helper.h"
#include "modules/common/log.h"
#include "modules/common/math/linear_quadratic_regulator.h"
#include "modules/common/math/math_utils.h"
#include "modules/common/math/quaternion.h"
#include "modules/common/time/time.h"
#include "modules/common/util/string_util.h"
#include "modules/control/common/control_gflags.h"
#include "modules/common/configs/config_gflags.h"

namespace jmc_auto {
namespace control {

using jmc_auto::common::ErrorCode;
using jmc_auto::common::Point3D;
using jmc_auto::common::Status;
using jmc_auto::common::TrajectoryPoint;
using jmc_auto::common::VehicleStateProvider;
using jmc_auto::common::util::StrCat;
using Matrix = Eigen::MatrixXd;
using jmc_auto::common::time::Clock;
using jmc_auto::common::PathPoint;
namespace {

std::string GetLogFileName() {
  time_t raw_time;
  char name_buffer[80];
  std::time(&raw_time);
  strftime(name_buffer, 80, "/tmp/steer_log_simple_optimal_%F_%H%M%S.csv",
           localtime(&raw_time));
  return std::string(name_buffer);
}

void WriteHeaders(std::ofstream &file_stream) {
  file_stream << "current_lateral_error,"
              << "current_ref_heading,"
              << "current_heading,"
              << "current_heading_error,"
              << "heading_error_rate,"
              << "lateral_error_rate,"
              << "current_curvature,"
              << "steer_angle,"
              << "steer_angle_feedforward,"
              << "steer_angle_lateral_contribution,"
              << "steer_angle_lateral_rate_contribution,"
              << "steer_angle_heading_contribution,"
              << "steer_angle_heading_rate_contribution,"
              << "steer_angle_feedback,"
              << "steering_position,"
              << "v" << std::endl;
}
}  // namespace

PidStantlyController::PidStantlyController() : name_("Pid_Stantly combined Lateral Controller") {
  if (FLAGS_enable_csv_debug) {
    steer_log_file_.open(GetLogFileName());
    steer_log_file_ << std::fixed;
    steer_log_file_ << std::setprecision(6);
    WriteHeaders(steer_log_file_);
  }
  AINFO << "Using " << name_;
}

LatController::~PidStantlyController() { CloseLogFile(); }

bool LatController::LoadControlConf(const ControlConf *control_conf) {
  const auto &vehicle_param_ =
      common::VehicleConfigHelper::instance()->GetConfig().vehicle_param();
  //TODO:calibration中增加PidStantlyController配置参数
  ts_ = control_conf->pid_stantly_controller_conf().ts();
  CHECK_GT(ts_, 0.0) << "[PidStantlyController] Invalid control update interval.";

  wheelbase_ = vehicle_param_.wheel_base();
  steer_transmission_ratio_ = vehicle_param_.steer_ratio();
  steering_max_degree_ = vehicle_param_.max_steer_angle() / M_PI * 180;
//预瞄距离
  lookahead =  control_conf->pid_stantly_controller_conf().lookahead_station();
  lookback = control_conf->pid_stantly_controller_conf().lookback_station();

   //车辆前端距车辆质心距离
  lf_ = wheelbase_ * (1.0 - mass_front / mass_);// mass_front越大，Lf越小
  lr_ = wheelbase_ * (1.0 - mass_rear / mass_);//后端距质心距离
  fr_ = lf_ + lr_ ;
  // moment of inertia
  iz_ = lf_ * lf_ * mass_front + lr_ * lr_ * mass_rear;
  lqr_eps_ = control_conf->lat_controller_conf().eps();
  lqr_max_iteration_ = control_conf->lat_controller_conf().max_iteration();
  minimum_speed_protection_ = control_conf->minimum_speed_protection();
  AINFO << "Load lat control conf file succeed!" ;
  return true;
}

void LatController::ProcessLogs(const SimpleLateralDebug *debug,
                                const canbus::Chassis *chassis) {
  // StrCat supports 9 arguments at most.
  const std::string log_str = StrCat(
      StrCat(debug->lateral_error(), ",", debug->ref_heading(), ",",
             VehicleStateProvider::instance()->heading(), ",",
             debug->heading_error(), ","),
      StrCat(debug->heading_error_rate(), ",", debug->lateral_error_rate(), ",",
             debug->curvature(), ",", debug->steer_angle(), ","),
      StrCat(debug->steer_angle_feedforward(), ",",
             debug->steer_angle_lateral_contribution(), ",",
             debug->steer_angle_lateral_rate_contribution(), ",",
             debug->steer_angle_heading_contribution(), ","),
      StrCat(debug->steer_angle_heading_rate_contribution(), ",",
             debug->steer_angle_feedback(), ",", chassis->steering_percentage(),
             ",", VehicleStateProvider::instance()->linear_velocity()));
  if (FLAGS_enable_csv_debug) {
    steer_log_file_ << log_str << std::endl;
  }
  //ADEBUG << "Steer_Control_Detail: " << log_str;
}

void LatController::LogInitParameters() {
  AINFO << name_ << " begin.";
  AINFO << "[LatController parameters]"
        << " mass_: " << mass_ << ","
        << " iz_: " << iz_ << ","
        << " lf_: " << lf_ << ","
        << " lr_: " << lr_;
}

void LatController::InitializeFilters(const ControlConf *control_conf) {
  // Low pass filter
  std::vector<double> den(3, 0.0);
  std::vector<double> num(3, 0.0);
  common::LpfCoefficients(
      ts_, control_conf->lat_controller_conf().cutoff_freq(), &den, &num);
  digital_filter_.set_coefficients(den, num);
  lateral_error_filter_ = common::MeanFilter(
      control_conf->lat_controller_conf().mean_filter_window_size());
  heading_error_filter_ = common::MeanFilter(
      control_conf->lat_controller_conf().mean_filter_window_size());
  AINFO << "LAT Filter init succeed!" ;
}

Status LatController::Init(const ControlConf *control_conf) {
  control_conf_ = control_conf;
  if (!LoadControlConf(control_conf)) {
    AERROR << "failed to load control conf";
    return Status(ErrorCode::CONTROL_COMPUTE_ERROR,
                  "failed to load control_conf");
  }
  InitializeFilters(control_conf_);
  //PID初始化
  lateral_pid_controller_.Init(control_conf_->lat_controller_conf().lateral_pid_conf());
//  auto &lat_controller_conf = control_conf->lat_controller_conf();
//  LoadLatGainScheduler(lat_controller_conf);
//  LoadSteerCalibrationTable(lat_controller_conf);
//  steering_pid_controller_.Init(lat_controller_conf.steering_pid_conf()) ;
//  AINFO << "LAT PID coeff " << lat_controller_conf.steering_pid_conf().kp() ;
  LogInitParameters();
  AINFO << "Lat init succeed!";
//  use_dymethed = false ;
  return Status::OK();
}

void LatController::CloseLogFile() {
  if (FLAGS_enable_csv_debug && steer_log_file_.is_open()) {
    steer_log_file_.close();
  }
}

void LatController::Stop() { CloseLogFile(); }

std::string LatController::Name() const { return name_; }

Status LatController::ComputeControlCommand(
    const localization::LocalizationEstimate *localization,
    const canbus::Chassis *chassis,
    const planning::ADCTrajectory *planning_published_trajectory,
    ControlCommand *cmd) {
    
    auto vehicle_state = VehicleStateProvider::instance() ;
    chassis_ = chassis;
    trajectory_analyzer_ = std::move(TrajectoryAnalyzer(planning_published_trajectory)); 
    SimpleLateralDebug *debug = cmd->mutable_debug()->mutable_simple_lat_debug();
    debug->Clear();
   
    debug->set_is_parking_mode(planning_published_trajectory->decision().main_decision().has_parking()); 
    debug->set_is_summon_mode(planning_published_trajectory->decision().main_decision().has_summon());
    
    if (planning_published_trajectory->decision().main_decision().has_parking()|| planning_published_trajectory->decision().main_decision().has_summon())
    {
        ADEBUG << "Parking mode" ;
        /***********************************************************
        //sub_1:计算预瞄点及距离预瞄点最近的轨迹路径点----------------start
        front_com:前轴中心坐标
        driving_orientation:车辆前进方向
        preview_position:预瞄位置
        preview_point:根据预瞄位置匹配的预瞄点
        ************************************************************/

        //1.1 计算车辆前轴中心坐标
        const auto &front_com = vehicle_state->ComputeCOMPosition(fr_);
        //1.2 更新航向
        UpdateDrivingOrientation();
        //1.3 D 档 R档下找预瞄点    
        if (vehicle_state->gear() == canbus::Chassis::GEAR_REVERSE)
        {
          preview_position.set_x(vehicle_state->x()+lookback*std::cos(driving_orientation));
          preview_position.set_y(vehicle_state->y()+lookback*std::sin(driving_orientation));
        }else
        {
          preview_position.set_x(front_com.x() + lookahead*std::cos(driving_orientation));
          preview_position.set_y(front_com.y() + lookahead*std::sin(driving_orientation));
        }
        //1.4 找轨迹点中距离预瞄点最近的点
        const auto preview_point = trajectory_analyzer_.QueryMatchedPathPoint(preview_position.x(),preview_position.y());
       
        /***********************************************************
        //sub_2: 计算预瞄点和预瞄位置的横向偏差----------------------start
        ************************************************************/
        
        //2.1 计算横向误差lateral_error
        double lateral_error = -(preview_point.x() - preview_position.x())*std::sin(preview_point.theta())
                              + (preview_point.y() - preview_position.y()*std::cos(preview_point.theta()));
                
        


        steering_angle = steering_angle_feedback + steering_angle_feedforward + lateral_error_angle_compensate ;
       
        ComputeSteeringAngle(steering_angle) ;
        preGear = planning_published_trajectory->gear() ;
        cmd->set_steering_angle(steering_angle) ;
    //    return Status::OK();
    }else
    {
        ADEBUG << "Driving Mode" ;
        //重置泊车第一端轨迹状态
        //gear_change_num = 0 ;
        debug->set_is_parking_mode(false) ;
        debug->is_summon_mode(false);
        //轨迹不转化到质心
        cf_ = control_conf_->lat_controller_conf().cf();
        cr_ = control_conf_->lat_controller_conf().cr();
        //Q矩阵
        for (int i = 0; i < q_param_size ; i++)
        {
          matrix_q_(i,i) = control_conf_->lat_controller_conf().matrix_q(i) ;
          ADEBUG << "Q(" << i << ") " << matrix_q_(i, i) ;
        }
        matrix_a_(1, 2) = (cf_ + cr_) / mass_;
        matrix_a_(3, 2) = (lf_ * cf_ - lr_ * cr_) / iz_;
        matrix_a_coeff_(1, 1) = -(cf_ + cr_) / mass_;
        matrix_a_coeff_(1, 3) = (lr_ * cr_ - lf_ * cf_) / mass_;
        matrix_a_coeff_(3, 1) = (lr_ * cr_ - lf_ * cf_) / iz_;
        matrix_a_coeff_(3, 3) = -1.0 * (lf_ * lf_ * cf_ + lr_ * lr_ * cr_) / iz_;
        matrix_b_(1, 0) = cf_ / mass_;
        matrix_b_(3, 0) = lf_ * cf_ / iz_;
        matrix_bd_ = matrix_b_ * ts_;
        //更新航向，倒车时要+pi
        UpdateDrivingOrientation();
        //更新X
        UpdateState(debug);
        //更新A
        UpdateMatrix();
        //A离散
        UpdateMatrixCompound();
        //LQR求解
        common::math::SolveLQRProblem(matrix_adc_,matrix_bdc_,matrix_q_,matrix_r_,
                                      lqr_eps_,lqr_max_iteration_,&matrix_k_);
        //计算方向盘转角
        //前轮弧度 -> 方向盘弧度 -> 方向盘角度
        double steering_angle_feedback = -(matrix_k_ * matrix_state_)(0,0) 
                                * steer_transmission_ratio_ * rad_to_deg ;
        ADEBUG << "steering_angle_feedback " << steering_angle_feedback ;
        double steering_angle_feedforward = ComputeFeedForward(debug);
         ADEBUG << "steering_angle_feedforward " << steering_angle_feedforward ;
        steering_angle = steering_angle_feedback + steering_angle_feedforward ;
        ComputeSteeringAngle(steering_angle) ;
        cmd->set_steering_angle(steering_angle) ;
      //  return Status::OK();

    }
    preGear = planning_published_trajectory->gear() ;
    ADEBUG << "gear " << vehicle_state->gear() ;
    ADEBUG << "CAR speed" << vehicle_state->linear_velocity() ;
    ADEBUG << "steering angle command " << steering_angle ;
    cmd->set_steering_rate(FLAGS_steer_angle_rate);
  const double steer_angle_lateral_contribution =
      -matrix_k_(0, 0) * matrix_state_(0, 0) * 180 / M_PI * steer_transmission_ratio_;

  const double steer_angle_lateral_rate_contribution =
      -matrix_k_(0, 1) * matrix_state_(1, 0) * 180 / M_PI * steer_transmission_ratio_;

  const double steer_angle_heading_contribution =
      -matrix_k_(0, 2) * matrix_state_(2, 0) * 180 / M_PI * steer_transmission_ratio_;

  const double steer_angle_heading_rate_contribution =
      -matrix_k_(0, 3) * matrix_state_(3, 0) * 180 / M_PI * steer_transmission_ratio_;
  ADEBUG << "Q(0-3) contribution" << steer_angle_lateral_contribution << "," 
            << steer_angle_lateral_rate_contribution << ","
            << steer_angle_heading_contribution << ","
            << steer_angle_heading_rate_contribution ;

  debug->set_heading(vehicle_state->heading());
//  debug->set_steer_angle_feedforward(steer_angle_feedforward);
//  debug->set_steer_angle_feedback(steer_angle_feedback);
  debug->set_steering_position(chassis->steering_percentage()/steer_transmission_ratio_/180*M_PI);
  debug->set_ref_speed(vehicle_state->linear_velocity());
  debug->set_steer_targe_position_error(steering_angle - chassis->steering_percentage()) ;//增加车轮目标位置和实际位置误差输出信息
  ADEBUG << "steering_position:" << debug->steering_position();
  ADEBUG << "steering_angle :" << steering_angle ;
  ProcessLogs(debug, chassis); 
    return Status::OK();

}

Status LatController::Reset() {
  //steering_pid_controller_.Reset();
  lateral_pid_controller_.Reset();
  return Status::OK();
}
//更新状态矩阵
void LatController::UpdateState(SimpleLateralDebug *debug) {
  auto vehicle_state = VehicleStateProvider::instance();
  if (debug->is_parking_mode() || debug->is_summon_mode())
  {
     const auto &com = vehicle_state->ComputeCOMPosition(lr_);
     vehicle_x = com.x() ;
     vehicle_y = com.y() ;
     ComputeLateralErrors(vehicle_x,vehicle_y,
                         driving_orientation,
                         vehicle_state->linear_velocity(),
                         vehicle_state->angular_velocity(),
                         vehicle_state->linear_acceleration(),
                         trajectory_analyzer_, debug);
  }else
  {
    ComputeLateralErrors(vehicle_state->x(),vehicle_state->y(),
                         driving_orientation,
                         vehicle_state->linear_velocity(),
                         vehicle_state->angular_velocity(),
                         vehicle_state->linear_acceleration(),
                         trajectory_analyzer_, debug);
  }
  // Reverse heading error if vehicle is going in reverse
    if (vehicle_state->gear() ==
        canbus::Chassis::GEAR_REVERSE) {
     debug->set_heading_error(-debug->heading_error());
      AINFO << "vehicle is going in reverse!" ;
    }
// State matrix update;
  // First four elements are fixed;
    matrix_state_(0, 0) = debug->lateral_error();
    matrix_state_(1, 0) = debug->lateral_error_rate();
    matrix_state_(2, 0) = debug->heading_error();
    matrix_state_(3, 0) = debug->heading_error_rate();
    ADEBUG << "lateral_error " <<debug->lateral_error();
    ADEBUG << "lateral_error_rate " <<debug->lateral_error_rate();
    ADEBUG << "heading_error " <<debug->heading_error();
    ADEBUG << "heading_error_rate " <<debug->heading_error_rate();
    AINFO << "Update state X succeed!";
}

void LatController::UpdateMatrix() {
  // 倒车模式下，用运动模型替代动力学模型
   double v = 0.0 ;
    if (VehicleStateProvider::instance()->gear() ==
      canbus::Chassis::GEAR_REVERSE) {
    v = std::min(-VehicleStateProvider::instance()->linear_velocity(),
                 -minimum_speed_protection_);
    ADEBUG << "UpdateMatrix v= " << v ;
    matrix_a_(0, 2) = matrix_a_coeff_(0, 2) * v;
  } else {
    v = std::max(VehicleStateProvider::instance()->linear_velocity(),
                 minimum_speed_protection_);
    matrix_a_(0, 2) = 0.0;
 //   v= minimum_speed_protection_ ;
  }
  matrix_a_(1, 1) = matrix_a_coeff_(1, 1) / v;
  matrix_a_(1, 3) = matrix_a_coeff_(1, 3) / v;
  matrix_a_(3, 1) = matrix_a_coeff_(3, 1) / v;
  matrix_a_(3, 3) = matrix_a_coeff_(3, 3) / v;
  Matrix matrix_i = Matrix::Identity(matrix_a_.cols(), matrix_a_.cols());
  matrix_ad_ = (matrix_i - ts_ * 0.5 * matrix_a_).inverse() *
               (matrix_i + ts_ * 0.5 * matrix_a_);
  AINFO << "Update Matrix A succeed!" ;
}

void LatController::UpdateMatrixCompound() {
  // Initialize preview matrix
  matrix_adc_.block(0, 0, basic_state_size_, basic_state_size_) = matrix_ad_;
  matrix_bdc_.block(0, 0, basic_state_size_, 1) = matrix_bd_;
  
  AINFO << "UpdateMatrixCompound succeed!" ;
}

double LatController::ComputeFeedForward(SimpleLateralDebug *debug) const {
  ADEBUG << "kappa_printf " << ref_curvature ;
  const double kv =
      lr_ * mass_ / 2 / cf_ / wheelbase_ - lf_ * mass_ / 2 / cr_ / wheelbase_;
  double ref_curvature = debug->curvature() ;
  // then change it from rad to %
  const double v = VehicleStateProvider::instance()->linear_velocity();
  double steer_angle_feedforwardterm = 0.0;
  if (debug->is_parking_mode()) {
    steer_angle_feedforwardterm = wheelbase_ * ref_curvature * rad_to_deg * steer_transmission_ratio_ ;
  } else {
    steer_angle_feedforwardterm =wheelbase_ * ref_curvature * rad_to_deg * steer_transmission_ratio_ ;
//        (wheelbase_ * ref_curvature + kv * v * v * ref_curvature -
//         matrix_k_(0, 2) *
//             (lr_ * ref_curvature -
//              lf_ * mass_ * v * v * ref_curvature / 2 / cr_ / wheelbase_)) *
//        rad_to_deg * steer_transmission_ratio_ ;
  }
  AINFO << "ComputeFeedForward succeed!" ;
  return steer_angle_feedforwardterm;
}

void LatController::ComputeLateralErrors(
    const double x, const double y, const double theta, const double linear_v,
    const double angular_v,const double linear_a, const TrajectoryAnalyzer &trajectory_analyzer,
    SimpleLateralDebug *debug) {
   double heading_error = 0.0 ;
   double lateral_error = 0.0 ;
   double lateral_error_rate = 0.0 ;
    //泊车时选取预瞄点为目标点
    auto match_nearest_point = trajectory_analyzer.QueryMatchedPathPoint(x,y);
    ADEBUG << "x_error y_error heading_error " << x - match_nearest_point.x() << " "
                                                  y - match_nearest_point.y() << " "
                                                  theta - match_nearest_point.theta();

    auto target_point = trajectory_analyzer.QueryPreviewPointByPosition(x,y,preview_window_);
    double target_point_theta = target_point.path_point().theta() ;
    if (VehicleStateProvider::instance()->gear() == canbus::Chassis::GEAR_REVERSE)
    {
      target_point_theta = common::math::NormalizeAngle(target_point.path_point().theta() + M_PI );
    }
    
    ADEBUG << "target point " << target_point.ShortDebugString() ;
    ADEBUG << "x,y " << x << " , " << y ; 
    double dx = x - target_point.path_point().x();
    double dy = y - target_point.path_point().y();
    ADEBUG << "dx dy " << dx << " , " << dy ;
    //以目标点航向建立SL坐标系
    double cos_theta = std::cos(target_point_theta);
    double sin_theta = std::sin(target_point_theta);
    //横向误差，SL坐标系
    lateral_error = dy * cos_theta - dx * sin_theta;
    debug->set_lateral_error(lateral_error) ;
    //航向误差
    heading_error = common::math::NormalizeAngle(theta - target_point_theta);
    debug->set_ref_heading(target_point_theta);
    debug->set_heading_error(heading_error);
    ADEBUG << "theta " << theta << " target theta " << target_point_theta ;
    //曲率
    debug->set_curvature(target_point.path_point().kappa());
    //横向误差变化率
    lateral_error_rate = linear_v * std::sin(heading_error);
    debug->set_lateral_error(lateral_error_rate);
    //航向误差率
    debug->set_ref_heading_rate(target_point.path_point().kappa() * linear_v);
    if (VehicleStateProvider::instance()->gear() == canbus::Chassis::GEAR_REVERSE)
    {
      debug->set_heading_rate(-angular_v) ;
    }else
    {
      debug->set_heading_rate(angular_v);
    }
    debug->set_heading_error_rate(debug->heading_rate() - debug->ref_heading_rate()); 

    return ;
   
}

//load steer_torque calibration
void LatController::LoadSteerCalibrationTable(const LatControllerConf &lat_controller_conf){
  const auto &steer_torque_table = lat_controller_conf.steer_calibration_table() ;
  AINFO << "Steer_torque calibration table is loaded,the size of calibration is" 
      << steer_torque_table.steer_calibration_size() ;
  Interpolation1D::DataType xy ;
  for (const auto &calibration : steer_torque_table.steer_calibration()){
    xy.push_back(std::make_pair(calibration.angle(),
                                  calibration.torque())) ;
  }
  steer_torque_interpolation_.reset(new Interpolation1D) ;
  CHECK(steer_torque_interpolation_->Init(xy))<<"Fail to init steer_torque_interpolation"  ;
   AINFO << "Load Lateral control steering-torque calibration succeed!";
}

void LatController::UpdateDrivingOrientation() {
  auto vehicle_state = VehicleStateProvider::instance();
  driving_orientation = vehicle_state->heading();
  matrix_bd_ = matrix_b_ * ts_;
  // Reverse the driving direction if the vehicle is in reverse mode
  if (FLAGS_reverse_heading_control) {
    if (vehicle_state->gear() == canbus::Chassis::GEAR_REVERSE) {
      driving_orientation =
          common::math::NormalizeAngle(driving_orientation + M_PI);
      // Update Matrix_b for reverse mode
      matrix_bd_ = -matrix_b_ * ts_;
      ADEBUG << "Matrix_b changed due to gear direction";
    }
  }
}

void LatController::ComputeSteeringAngle(double & steering_angle_) 
{
  // steering_angle = feedback + feedforward ;
   //限制在方向盘最大转角内 
 //  steering_angle = common::math::Clamp(steering_angle,-steering_max_degree_,steering_max_degree_);
   ADEBUG << "origin steering_angle" << steering_angle_ ;
   //数字滤波
//   steering_angle_ = digital_filter_.Filter(steering_angle);
//   ADEBUG << "after digital filter steering_angle" << steering_angle_ ;
   //和底盘反馈当前方向盘角度对比,前后差值不能超过90度
   double steering_angle_diff = steering_angle_ - chassis_->steering_percentage() ;
   steering_angle_diff = common::math::Clamp(steering_angle_diff,-60.0,60.0) ;
   steering_angle_ = chassis_->steering_percentage() + steering_angle_diff ;
   ADEBUG << "after chassis limited steering angle " << steering_angle_ ;
   //均值滤波
   // steering_angle_ = lateral_error_filter_.Update(steering_angle_);
   //限制角度防止底盘执行超调
   steering_angle = common::math::Clamp(steering_angle_,-482.0,482.0) ;
   return ;   
}

}  // namespace control
}  // namespace jmc_auto
