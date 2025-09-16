/******************************************************************************
 * Copyright 2019 The jmc_auto Authors. All Rights Reserved.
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

/**
 * @file
 **/

#include "modules/planning/tasks/deciders/open_space_decider/open_space_roi_decider.h"

#include <utility>

#include "modules/common/util/point_factory.h"
#include "modules/planning/common/planning_context.h"
#include "modules/routing/core/navigator.h"
//#include "modules/planning/proto/decision.pb.h"

namespace jmc_auto {
namespace planning {

using jmc_auto::common::ErrorCode;
using jmc_auto::common::Status;
using jmc_auto::common::math::Box2d;
using jmc_auto::common::math::Vec2d;
using jmc_auto::hdmap::HDMapUtil;
using jmc_auto::hdmap::LaneInfoConstPtr;
using jmc_auto::hdmap::LaneSegment;
using jmc_auto::hdmap::ParkingSpaceInfoConstPtr;
using jmc_auto::hdmap::Path;

OpenSpaceRoiDecider::OpenSpaceRoiDecider(const TaskConfig &config)
    : Decider(config) {
  hdmap_ = hdmap::HDMapUtil::BaseMapPtr();
  CHECK_NOTNULL(hdmap_);
  vehicle_params_ =
      jmc_auto::common::VehicleConfigHelper::GetConfig().vehicle_param();
}

//在stage.cc/ExecuteTaskOnOpenSpace()中被调用
Status OpenSpaceRoiDecider::Process(Frame *frame) {   //下一个 OPEN_SPACE_TRAJECTORY_PROVIDER
  if (frame == nullptr) {
    const std::string msg =
        "Invalid frame, fail to process the OpenSpaceRoiDecider.";
    AERROR << msg;
    return Status(ErrorCode::PLANNING_ERROR, msg);
  }

  vehicle_state_ = frame->vehicle_state();
  obstacles_by_frame_ = frame->GetObstacleList(); //obstacles_包含虚拟障碍物，和预测模块添加的障碍物，在frame.cc中被赋值
  //START ADD
//  start_collision_ = frame->parking_start_collision();

  std::array<Vec2d, 4> spot_vertices;   //车位的顶点
  Path nearby_path;
  // @brief vector of different obstacle consisting of vertice points.The
  // obstacle and the vertices order are in counter-clockwise order
  std::vector<std::vector<common::math::Vec2d>> roi_boundary;

  const auto &roi_type = config_.open_space_roi_decider_config().roi_type();//roi_type:PARKING
  if (roi_type == OpenSpaceRoiDeciderConfig::PARKING) {
    // const auto &routing_request =
    //     frame->local_view().routing->routing_request();

    // if (routing_request.has_parking_info() &&
    //     routing_request.parking_info().has_parking_space_id()) {
    //   target_parking_spot_id_ =
    //       routing_request.parking_info().parking_space_id();
    target_parking_spot_id_ = frame->local_view().parkingspace_id;  //string, 车位id，在Planning::CheckParkingSpace()被赋值
    // } else {
    //   const std::string msg = "Failed to get parking space id from routing";
    //   AERROR << msg;
    //   return Status(ErrorCode::PLANNING_ERROR, msg);
    // }

    if (!GetParkingSpot(frame, &spot_vertices, &nearby_path)) { //获取车位顶点的坐标，及车辆nearest_lane的后继和前继Lane构成的Path
      const std::string msg = "Fail to get parking boundary from map";
      AERROR << msg;
      return Status(ErrorCode::PLANNING_ERROR, msg);
    }

    if(frame->local_view().pad_msg->appmode() == 4){  //SUMMON_INPARKING = 4;车位内召唤
//      if(summon_direction_ == UNKNOW){
//        ADEBUG << "JISUAN";
        SummonDirection(frame, spot_vertices);  //确定LEFT_SUMMON还是RIGHT_SUMMON，哪条路径短选哪条
        ADEBUG << "SUMMON TYPE:" << summon_direction_;
//      }
    }else{
      summon_direction_ = UNKNOW;
    }

    SetOrigin(frame, spot_vertices);  //把车位的左上点设为起点，设置左上指向右上的方向为车位的heading

    CheckParkingType(frame, spot_vertices);

    CheckNeedTruncate(frame);
    
    SetParkingSpotEndPose(frame, spot_vertices);  //设置车辆在终点时的位置信息，分情况讨论：PARKING, SUMMON_INPARKING等,包括x,y,heading,speed

    if (!GetParkingBoundary(frame, spot_vertices, nearby_path, &roi_boundary)) {  //根据道路及车位边界构建boundary
      const std::string msg = "Fail to get parking boundary from map";
      AERROR << msg;
      return Status(ErrorCode::PLANNING_ERROR, msg);
    }
    
    //NEW ADD 与上面注释交换位置
//    SetParkingSpotEndPose(frame, spot_vertices);

  } else if (roi_type == OpenSpaceRoiDeciderConfig::PULL_OVER) {
    if (!GetPullOverSpot(frame, &spot_vertices, &nearby_path)) {
      const std::string msg = "Fail to get parking boundary from map";
      AERROR << msg;
      return Status(ErrorCode::PLANNING_ERROR, msg);
    }

    SetOrigin(frame, spot_vertices);

    SetPullOverSpotEndPose(frame);

    if (!GetPullOverBoundary(frame, spot_vertices, nearby_path,
                             &roi_boundary)) {
      const std::string msg = "Fail to get parking boundary from map";
      AERROR << msg;
      return Status(ErrorCode::PLANNING_ERROR, msg);
    }
  } else if (roi_type == OpenSpaceRoiDeciderConfig::PARK_AND_GO) {
    ADEBUG << "in Park_and_Go";
    nearby_path =
        frame->reference_line_info().front().reference_line().GetMapPath();

    ADEBUG << "nearby_path: " << nearby_path.DebugString();
    ADEBUG << "found nearby_path";
    if (!PlanningContext::Instance()
             ->planning_status()
             .park_and_go()
             .has_adc_init_position()) {
      const std::string msg = "ADC initial position is unavailable";
      AERROR << msg;
      return Status(ErrorCode::PLANNING_ERROR, msg);
    }
    SetOriginFromADC(frame, nearby_path);
    ADEBUG << "SetOrigin";
    SetParkAndGoEndPose(frame);
    ADEBUG << "SetEndPose";
    if (!GetParkAndGoBoundary(frame, nearby_path, &roi_boundary)) {
      const std::string msg = "Fail to get park and go boundary from map";
      AERROR << msg;
      return Status(ErrorCode::PLANNING_ERROR, msg);
    }
  } else {
    const std::string msg =
        "chosen open space roi secenario type not implemented";
    AERROR << msg;
    return Status(ErrorCode::PLANNING_ERROR, msg);
  }

  if (!FormulateBoundaryConstraints(roi_boundary, frame)) { //加入障碍物边界
    const std::string msg = "Fail to formulate boundary constraints";
    AERROR << msg;
    return Status(ErrorCode::PLANNING_ERROR, msg);
  }

  return Status::OK();
}

//NEW ADD  HORIZONTAL PARKING
void OpenSpaceRoiDecider::CheckParkingType(Frame *const frame, const std::array<common::math::Vec2d, 4> &vertices){
    LaneInfoConstPtr nearest_lane;
    common::PointENU point;
    point.set_x(frame->local_view().pad_msg->parking_space_info().point_left_up().x());
    point.set_y(frame->local_view().pad_msg->parking_space_info().point_left_up().y());
    double s = 0.0;
    double l = 0.0;
    int status = hdmap_->GetNearestLane(point, &nearest_lane, &s, &l);
    if(status != 0){
      ADEBUG << "Find Nearest Lane Failed, So Check parking type faild";
      return;
    }
    double lane_heading = nearest_lane->Heading(s);
    double parking_heading = (vertices[0] - vertices[1]).Angle();
    double heading_diff = std::abs(common::math::NormalizeAngle(lane_heading - parking_heading));
    ADEBUG << "lane head:" << lane_heading << " parking head:" << parking_heading << " diff:" << heading_diff;
    if(heading_diff < 0.2){   //0.2 * 57.3 = 11.46
      ADEBUG << "HORIZONTAL";
      parking_type_ = HORIZONTAL;
      frame->set_parking_type(planning::Parking_Type::HORIZONTAL);
    }else if(heading_diff > 1.2){   //1.2 * 57.3 = 68.76
      parking_type_ = VERTICAL;
      frame->set_parking_type(planning::Parking_Type::VERTICAL);
    }else{
      parking_type_ = OBLIQUE;
      frame->set_parking_type(planning::Parking_Type::OBLIQUE);
    }
}

void OpenSpaceRoiDecider::CheckNeedTruncate(Frame *const frame){
    if(frame->local_view().pad_msg->appmode() != planning::SUMMON_INPARKING){
      return;
    }

    jmc_auto::common::math::Vec2d summon_point;
    auto end_x_enu = frame->local_view().pad_msg->point().end().x();
    auto end_y_enu = frame->local_view().pad_msg->point().end().y();
    summon_point.set_x(end_x_enu);
    summon_point.set_y(end_y_enu);

    const auto &origin_point = frame->open_space_info().origin_point();
    const auto &origin_heading = frame->open_space_info().origin_heading();

    summon_point -= origin_point;
    summon_point.SelfRotate(-origin_heading);

    jmc_auto::common::PointENU start_point;
    start_point.set_x(frame->local_view().pad_msg->parking_space_info().point_left_up().x());
    start_point.set_y(frame->local_view().pad_msg->parking_space_info().point_left_up().y());

    double s = 0.0;
    double l = 0.0;
    LaneInfoConstPtr nearest_lane;
    int status = hdmap_->GetNearestLane(start_point, &nearest_lane, &s, &l);
    if(status != 0){
      ADEBUG << "short summon. failed to find nearest lane.";
      return;
    }

    jmc_auto::common::math::Box2d judge_box;
    
    if(parking_type_ == HORIZONTAL){
    
      auto box_width = nearest_lane->GetWidth(s);
      judge_box = jmc_auto::common::math::Box2d::CreateAABox({0.0, -0.3}, {-box_width, 5.0});
    
    }else if((parking_type_ == VERTICAL) || ( parking_type_ == OBLIQUE)){
      
      if(summon_direction_ == RIGHT_SUMMON){

        auto box_width = nearest_lane->GetWidth(s);
        judge_box = jmc_auto::common::math::Box2d::CreateAABox({0.0, 0.0}, {10.0, box_width});
      
      }else if(summon_direction_ == LEFT_SUMMON){
      
        auto box_width = nearest_lane->GetRoadWidth(s);
        judge_box = jmc_auto::common::math::Box2d::CreateAABox({2.7, 0.0}, {-10.0, box_width});
      
      }else{
        ADEBUG << "short summon. unknown summon direction.";
        return;
      }
    
    }else{
      ADEBUG << "short summon. unknown parking type.";
      return;
    }

    auto is_point_in = judge_box.IsPointIn(summon_point);
    ADEBUG << "short summon. parking type : " << parking_type_ << " summon direction : " << summon_direction_ << " is point in : " << is_point_in;

    if(is_point_in){
      frame->mutable_open_space_info()->set_need_truncate(true);
    }

}

//确定车位内Summon方向：RIGHT_SUMMON,LEFT_SUMMON，原则是哪条路径短选哪条
void OpenSpaceRoiDecider::SummonDirection(Frame *const frame, const std::array<common::math::Vec2d, 4> &vertices){
    auto left_top = vertices[0];
    auto right_top = vertices[3];
    common::PointENU rightsummon_point;
    rightsummon_point.set_x((left_top.x() + right_top.x())/2);  //左上点和右上点的中点
    rightsummon_point.set_y((left_top.y() + right_top.y())/2);

    //左边没空间
    double rightsummon_s = 0.0;
    double rightsummon_l = 0.0;
    hdmap::LaneInfoConstPtr rightsummon_lane;
    Vec2d heading_vec = vertices[0] - vertices[1];
    if (hdmap_->GetNearestLaneWithHeading(
            rightsummon_point, 10.0, heading_vec.Angle(), M_PI / 1.5, &rightsummon_lane,     //120°范围内搜索
            &rightsummon_s, &rightsummon_l) == 0) {
    //  std::cout << "111";
      if(rightsummon_lane->lane().turn() != 1){ //NO_TURN = 1;
        ADEBUG << "parking in the turn lane" << rightsummon_lane->lane().id().id();
        summon_direction_ = rightsummon_s < 3 ? LEFT_SUMMON : RIGHT_SUMMON;
        return;
      }
      if(rightsummon_s < 10){
        int pre_lanes_num = rightsummon_lane->lane().predecessor_id_size(); //前继Lane
        if(pre_lanes_num != 0){
          bool no_turn = false;
          for(int i = 0; i < pre_lanes_num; ++i){   //前继Lane中必须要有一条直道
            auto pre_lane_id = rightsummon_lane->lane().predecessor_id(i);
            auto pre_lane = hdmap_->GetLaneById(pre_lane_id);
            if(pre_lane->lane().turn() == 1){ //NO_TURN = 1
              no_turn = true;
              break;
            }
          }
          if(!no_turn){   //前继Lane都是弯道，所以只能RIGHT_SUMMON
            ADEBUG << "left not summon space choice right summon";
            summon_direction_ = RIGHT_SUMMON;
            return;
          }
        }
      }
    }else{
      ADEBUG << "summon get nearestlane failed";
      return;
    }
    //右边没空间
   double leftsummon_s = 0.0;
    hdmap::LaneInfoConstPtr leftsummon_lane;
    if(rightsummon_lane->lane().left_neighbor_reverse_lane_id_size() > 0){  //根据rightsummon的lane获取leftsummon的lane
      auto left_laneid = rightsummon_lane->lane().left_neighbor_reverse_lane_id(0);
      leftsummon_lane = hdmap_->GetLaneById(left_laneid);
      leftsummon_s = leftsummon_lane->total_length() - rightsummon_s;
    }else{  //没有找到rightsummon的lane的反向车道，即没有leftsummon的lane，只能rightsummon
      common::PointENU leftsummon_point;
      double leftsummon_l = 0.0;
      leftsummon_point.set_x((left_top.x() + right_top.x())/2); //左泊出点选在左上和右上的中点，沿y轴正方向移动4.5米处
      leftsummon_point.set_y(((left_top.y() + right_top.y())/2) + 4.5);
      int status = hdmap_->GetNearestLane(leftsummon_point, &leftsummon_lane, &leftsummon_s, &leftsummon_l);
      if(status != 0){
        ADEBUG << "left summon get nearestlane failed";
        return;
      }
//      if(leftsummon_lane->lane().turn() != 1){
//        ADEBUG << "parking in the turn lane: " << leftsummon_lane->lane().id().id();
//        summon_direction_ = leftsummon_s < 3 ? RIGHT_SUMMON : LEFT_SUMMON;
//        return;
//      }
    }
    if(leftsummon_s < 12){
        int next_lanes_num = leftsummon_lane->lane().predecessor_id_size(); //  前继Lane
        if(next_lanes_num != 0){    //前继Lane必须要有一条直道
          bool No_turn = false;
          for(int i = 0; i < next_lanes_num; ++i){
            auto next_lane_id = leftsummon_lane->lane().predecessor_id(i);
            auto next_lane = hdmap_->GetLaneById(next_lane_id);
            if(next_lane->lane().turn() == 1){
              No_turn = true;
              break;
            }
          }
          if(!No_turn){   //leftsummon的lane的s<12，且前继车道都是弯道，只能leftsummon
            ADEBUG << "right not summon space choice left summon";
            summon_direction_ = LEFT_SUMMON;
            return;
          }
        }
    }

//    auto left_laneid = rightsummon_lane->lane().left_neighbor_reverse_lane_id(0);
//    auto leftsummon_lane = hdmap_->GetLaneById(left_laneid);
//    double leftsummon_s = leftsummon_lane->total_length() - rightsummon_s;
//    if(leftsummon_s < 12){
//        int next_lanes_num = rightsummon_lane->lane().successor_id_size();
//        if(next_lanes_num != 0){
//          bool No_turn = false;
//          for(int i = 0; i < next_lanes_num; ++i){
//            auto next_lane_id = rightsummon_lane->lane().successor_id(i);
//            auto next_lane = hdmap_->GetLaneById(next_lane_id);
//            if(next_lane->lane().turn() == 1){
//              No_turn = true;
//              break;
//            }
//          }
//          if(!No_turn){
//            ADEBUG << "right not summon space choice left summon";
//            summon_direction_ = LEFT_SUMMON;
//            return;
//          }
//        }
//    }
    
    common::PointENU summon_point;  //summon的终点？
    summon_point.set_x(frame->local_view().pad_msg->point().end().x());   //包含start和end两个点
    summon_point.set_y(frame->local_view().pad_msg->point().end().y());
    double summon_s = 0.0;
    double summon_l = 0.0;
    hdmap::LaneInfoConstPtr summon_lane;
    if (hdmap_->GetNearestLane(summon_point, &summon_lane, &summon_s, &summon_l) != 0) {  //搜索summon终点附近的Lane
      AERROR << "Failed to find nearest lane from map at position: "
             << summon_point.DebugString();
      return;
    }
    //左泊出路径构建
    auto request_left = frame->local_view().routing->routing_request();
    request_left.clear_header();
    request_left.clear_waypoint();
    auto *left_point = request_left.add_waypoint();   //左泊出routing request起点设置
    left_point->set_id(leftsummon_lane->id().id());
    left_point->set_s(leftsummon_s);
    left_point->mutable_pose()->CopyFrom(rightsummon_point);  //rightsummon_point是车位左上和右上的中点，左泊出和右泊出都要经过该点
    auto *end_point1 = request_left.add_waypoint();
    end_point1->set_id(summon_lane->id().id());
    end_point1->set_s(summon_s);
    end_point1->mutable_pose()->CopyFrom(summon_point);
    //右泊出路径构建
    auto request_right = frame->local_view().routing->routing_request();
    request_right.clear_header();
    request_right.clear_waypoint();
    auto *right_point = request_right.add_waypoint();
    right_point->set_id(rightsummon_lane->id().id());
    right_point->set_s(rightsummon_s);
    right_point->mutable_pose()->CopyFrom(rightsummon_point); //左泊车的起点选左上和右上的中点，routing轨迹会不会有问题？
    auto *end_point2 = request_right.add_waypoint();
    end_point2->set_id(summon_lane->id().id());
    end_point2->set_s(summon_s);
    end_point2->mutable_pose()->CopyFrom(summon_point);
    //获取路径长度
    routing::Navigator navigator(jmc_auto::hdmap::RoutingMapFile());
//    navigator_ptr.reset(new routing::Navigator(jmc_auto::hdmap::RoutingMapFile()));
//    ADEBUG << jmc_auto::hdmap::RoutingMapFile();
    //double left_distance = navigator_ptr->DistanceRouting(request_left);
    double right_distance = navigator.DistanceRouting(request_right);
    double left_distance = navigator.DistanceRouting(request_left);
    if(left_distance < 0 && right_distance < 0) return;
    //选择短的路径泊出
    ADEBUG << "left_summon_distance:" << left_distance << " right_summon_distance:" << right_distance;
    if(left_distance > right_distance && right_distance > 0){
      summon_direction_ = RIGHT_SUMMON;
    }else{
      summon_direction_ = LEFT_SUMMON;
    }
}


// get origin from ADC
void OpenSpaceRoiDecider::SetOriginFromADC(Frame *const frame,
                                           const hdmap::Path &nearby_path) {
  // get ADC box
  const auto &park_and_go_status =
      PlanningContext::Instance()->planning_status().park_and_go();

  const double adc_init_x = park_and_go_status.adc_init_position().x();
  const double adc_init_y = park_and_go_status.adc_init_position().y();
  const double adc_init_heading = park_and_go_status.adc_init_heading();
  common::math::Vec2d adc_init_position = {adc_init_x, adc_init_y};
  const double adc_length = vehicle_params_.length();
  const double adc_width = vehicle_params_.width();
  // ADC box
  Box2d adc_box(adc_init_position, adc_init_heading, adc_length, adc_width);
  // get vertices from ADC box
  std::vector<common::math::Vec2d> adc_corners;
  adc_box.GetAllCorners(&adc_corners);
  for (size_t i = 0; i < adc_corners.size(); ++i) {
    ADEBUG << "ADC [" << i << "]x: " << std::setprecision(9)
           << adc_corners[i].x();
    ADEBUG << "ADC [" << i << "]y: " << std::setprecision(9)
           << adc_corners[i].y();
  }
  auto left_top = adc_corners[3];

  ADEBUG << "left_top x: " << std::setprecision(9) << left_top.x();
  ADEBUG << "left_top y: " << std::setprecision(9) << left_top.y();

  // rotate the points to have the lane to be horizontal to x axis positive
  // direction and scale them base on the origin point
  // heading angle
  double heading;
  if (!nearby_path.GetHeadingAlongPath(left_top, &heading)) {
    AERROR << "fail to get heading on reference line";
    return;
  }

  frame->mutable_open_space_info()->set_origin_heading(
      common::math::NormalizeAngle(heading));
  ADEBUG << "heading: " << heading;
  frame->mutable_open_space_info()->mutable_origin_point()->set_x(left_top.x());
  frame->mutable_open_space_info()->mutable_origin_point()->set_y(left_top.y());
}

void OpenSpaceRoiDecider::SetOrigin(
    Frame *const frame, const std::array<common::math::Vec2d, 4> &vertices) {
  auto left_top = vertices[0];
  auto right_top = vertices[3];
  // rotate the points to have the lane to be horizontal to x axis positive   和x轴正方向水平
  // direction and scale them base on the origin point
  Vec2d heading_vec = right_top - left_top; //由left_top指向right_top
  frame->mutable_open_space_info()->set_origin_heading(heading_vec.Angle());
  frame->mutable_open_space_info()->mutable_origin_point()->set_x(left_top.x());  //左上点
  frame->mutable_open_space_info()->mutable_origin_point()->set_y(left_top.y());
}

void OpenSpaceRoiDecider::SetParkingSpotEndPose(  //设置车辆在终点时的参数，包括坐标，heading，速度
    Frame *const frame, const std::array<common::math::Vec2d, 4> &vertices) { //输入是车位的四个顶点坐标
  auto left_top = vertices[0];
  auto left_down = vertices[1];
  auto right_down = vertices[2];
  auto right_top = vertices[3];

  const auto &origin_point = frame->open_space_info().origin_point(); //在SetOrigin()设置，车位的左上点
  ADEBUG << "SetParkingSpotEndPose : origin_point : {x = " origin_point.x() << ", y = " << origin_point.y() << "}";
  const auto &origin_heading = frame->open_space_info().origin_heading(); //在SetOrigin()设置，车位的右上点减左上点，从左上点指向右上点的向量的角度
  ADEBUG << "SetParkingSpotEndPose : origin_heading : " << origin_heading;

  // End pose is set in normalized boundary
  left_top -= origin_point;               //相对于左上点的相对坐标，应该是把左上点移到了原点，右上点移到了x轴正方向，左下点移到了y轴负方向
  left_top.SelfRotate(-origin_heading); //绕origin_heading反方向旋转
  ADEBUG << "SetParkingSpotEndPose : left top after rotate : {x = " left_top.x() << ", y = " << left_top.y() << "}";
  left_down -= origin_point;
  left_down.SelfRotate(-origin_heading);
  ADEBUG << "SetParkingSpotEndPose : left down after rotate : {x = " left_down.x() << ", y = " << left_down.y() << "}";
  right_top -= origin_point;
  right_top.SelfRotate(-origin_heading);
  ADEBUG << "SetParkingSpotEndPose : right top after rotate : {x = " right_top.x() << ", y = " << right_top.y() << "}";
  right_down -= origin_point;
  right_down.SelfRotate(-origin_heading);
  ADEBUG << "SetParkingSpotEndPose : right down after rotate : {x = " right_down.x() << ", y = " << right_down.y() << "}";

  ADEBUG << "left_down.x():" << left_down.x() << " left_down.y():" << left_down.y();
  // TODO(Jinyun): adjust end pose setting for more parking spot configurations
  double parking_spot_heading = (left_down - left_top).Angle(); //移动旋转完成之后是-90°，方向朝上的车位是-90°，方向朝下的车位是90°
  ADEBUG << "parking spot heading : " << parking_spot_heading;
  double end_x = (left_top.x() + right_top.x()) / 2.0;  //相对坐标下左上和右上点的中点
//+ 0.05;
  double end_y = 0.0;
  
  auto *end_pose =    //返回std::vector<double>类型，包括x, y, heading and speed。
    frame->mutable_open_space_info()->mutable_open_space_end_pose();  //end_pose是相对坐标？？

//NEW ADD callback
  if(frame->local_view().pad_msg->appmode() == 4){  //SUMMON_INPARKING
    //NEW ADD HORIZONTAL PARKING
    if(parking_type_ == HORIZONTAL){
      ADEBUG << "HORIZONTAL parking endpose";
      end_x = -2;
      end_y = 5;
      end_pose->push_back(end_x);
      end_pose->push_back(end_y);
      end_pose->push_back(common::math::NormalizeAngle(parking_spot_heading + M_PI));
      end_pose->push_back(0.0);
      return;
    }

    end_x = -10;    //相对坐标
    end_y = 3.5;
    if(summon_direction_ == RIGHT_SUMMON){
      end_x = 11;
      end_y = 3;
    }
    ADEBUG << "summon endpose";
  //  auto xy_boundary = frame->open_space_info().ROI_xy_boundary();
  //  if (end_x < xy_boundary[0] || end_x > xy_boundary[1] ||
  //    end_y < xy_boundary[2] || end_y > xy_boundary[3]) {
  //    AERROR << "end_pose of xy boundary of parking ROI, So not use second parking";
  //    frame->set_second_parking(false);
  //  }else{
      end_pose->push_back(end_x); //四个值依次是：x, y, heading and speed
      end_pose->push_back(end_y);
      //弧度角归一化，将弧度角归一化到-PI~PI范围内，RIGHT_SUMMON：0，LEFT_SUMMON：-PI
      end_pose->push_back(summon_direction_ == RIGHT_SUMMON ? common::math::NormalizeAngle(parking_spot_heading + M_PI_2) : common::math::NormalizeAngle(parking_spot_heading - M_PI_2));
      //end_pose->push_back(
     //   common::math::NormalizeAngle(parking_spot_heading + M_PI));
      end_pose->push_back(0.0); //速度
  //    ADEBUG << " First heading:" << end_pose->at(2);
  //    ADEBUG << "parking_spot_heading:" << parking_spot_heading;
      return;
  //  }
  }
  //下面应该是是PARKING的end pose设置
  const double parking_depth_buffer =
      config_.open_space_roi_decider_config().parking_depth_buffer(); //parking_depth_buffer: 0.2
  CHECK_GE(parking_depth_buffer, 0.0);
  const bool parking_inwards =
      config_.open_space_roi_decider_config().parking_inwards();  //parking_inwards: false，inwards是指头朝车位里停车？
  const double top_to_down_distance = left_top.y() - left_down.y();
  if (parking_spot_heading > common::math::kMathEpsilon) {  //1e-10，方向朝下的车位？ (left_down - left_top).Angle()
    if (parking_inwards) {
      end_y = left_down.y() - (vehicle_params_.front_edge_to_center() +   //得到的应该是车辆后轴中心进入车位的距离
                           parking_depth_buffer);
//NEW ADD   
      // left_down.y() - (std::max(3.0 * -top_to_down_distance / 4.0,
      //                              vehicle_params_.front_edge_to_center()) +
      //                     parking_depth_buffer);

    } else {
  //   end_y =  vehicle_params_.back_edge_to_center() + parking_depth_buffer + 0.8;
//NEW ADD
       ADEBUG << "end_Position 2";
       end_y = left_down.y() - vehicle_params_.back_edge_to_center() - parking_depth_buffer;
       
//(std::max(-top_to_down_distance / 4.0,
//                                     vehicle_params_.back_edge_to_center()) +
//                               parking_depth_buffer);
    }
  } else {        //方向朝上的车位？
    if (parking_inwards) {
      end_y = left_down.y() + (vehicle_params_.front_edge_to_center() +
                           parking_depth_buffer);
//NEW ADD
   //       left_down.y() + (std::max(3.0 * top_to_down_distance / 4.0,
   //                                 vehicle_params_.front_edge_to_center()) +
   //                        parking_depth_buffer);
    } else {
      ADEBUG << "end_position 4";
      end_y = left_down.y() + vehicle_params_.back_edge_to_center() + parking_depth_buffer;
     // if(left_down.y() > -5.6) end_y = left_down.y() + 0.5;
//      if(end_y < -4.2) end_y = -4.5;
//NEW ADD
//end_y = left_down.y() + (std::max(top_to_down_distance / 4.0,
//                                     vehicle_params_.back_edge_to_center()) +
//                               parking_depth_buffer);
    }
  }
  
 // auto *end_pose =
 //     frame->mutable_open_space_info()->mutable_open_space_end_pose();
//适配倾斜车位
  if(parking_type_ == OBLIQUE){
    double buff = 0.2;
    double off_x = std::cos(common::math::NormalizeAngle(parking_spot_heading + M_PI))*1.2;
    double off_y = std::sin(common::math::NormalizeAngle(parking_spot_heading + M_PI))*1.2;
    end_x = (left_down.x() + right_down.x()) / 2.0 + off_x + buff;
    end_y = (left_down.y() + right_down.y()) / 2.0 + off_y + buff;
    ADEBUG << "OFF X:" << off_x << " y:" << off_y;
  }

  end_pose->push_back(end_x);
  end_pose->push_back(end_y);
  if (config_.open_space_roi_decider_config().parking_inwards()) {    //parking_inwards: false
    end_pose->push_back(parking_spot_heading);
  } else {
    end_pose->push_back(
        common::math::NormalizeAngle(parking_spot_heading + M_PI));
  }
  end_pose->push_back(0.0); //速度

  ADEBUG << "end_pose:  x:" << end_x << " y:" << end_y;
  ADEBUG << " heading:" << end_pose->at(2);
  ADEBUG << "parking_inwards: " << config_.open_space_roi_decider_config().parking_inwards();
}

void OpenSpaceRoiDecider::SetPullOverSpotEndPose(Frame *const frame) {
  const auto &pull_over_status =
      PlanningContext::Instance()->planning_status().pull_over();
  const double pull_over_x = pull_over_status.position().x();
  const double pull_over_y = pull_over_status.position().y();
  double pull_over_theta = pull_over_status.theta();

  // Normalize according to origin_point and origin_heading
  const auto &origin_point = frame->open_space_info().origin_point();
  const auto &origin_heading = frame->open_space_info().origin_heading();
  Vec2d center(pull_over_x, pull_over_y);
  center -= origin_point;
  center.SelfRotate(-origin_heading);
  pull_over_theta =
      common::math::NormalizeAngle(pull_over_theta - origin_heading);

  auto *end_pose =
      frame->mutable_open_space_info()->mutable_open_space_end_pose();
  end_pose->push_back(center.x());
  end_pose->push_back(center.y());
  end_pose->push_back(pull_over_theta);
  // end pose velocity set to be zero
  end_pose->push_back(0.0);
}

void OpenSpaceRoiDecider::SetParkAndGoEndPose(Frame *const frame) {
  const double kSTargetBuffer =
      config_.open_space_roi_decider_config().end_pose_s_distance();
  const double kSpeedRatio = 0.1;  // after adjust speed is 10% of speed limit
  // get vehicle current location
  // get vehicle s,l info
  auto park_and_go_status = PlanningContext::Instance()
                                ->mutable_planning_status()
                                ->mutable_park_and_go();

  const double adc_init_x = park_and_go_status->adc_init_position().x();
  const double adc_init_y = park_and_go_status->adc_init_position().y();

  ADEBUG << "ADC position (x): " << std::setprecision(9) << adc_init_x;
  ADEBUG << "ADC position (y): " << std::setprecision(9) << adc_init_y;

  const common::math::Vec2d adc_position = {adc_init_x, adc_init_y};
  common::SLPoint adc_position_sl;

  // get nearest reference line
  const auto &reference_line_list = frame->reference_line_info();
  ADEBUG << reference_line_list.size();
  const auto reference_line_info = std::min_element(
      reference_line_list.begin(), reference_line_list.end(),
      [&](const ReferenceLineInfo &ref_a, const ReferenceLineInfo &ref_b) {
        common::SLPoint adc_position_sl_a;
        common::SLPoint adc_position_sl_b;
        ref_a.reference_line().XYToSL(adc_position, &adc_position_sl_a);
        ref_b.reference_line().XYToSL(adc_position, &adc_position_sl_b);
        return std::fabs(adc_position_sl_a.l()) <
               std::fabs(adc_position_sl_b.l());
      });

  const auto &reference_line = reference_line_info->reference_line();
  reference_line.XYToSL(adc_position, &adc_position_sl);

  // target is at reference line
  const double target_s = adc_position_sl.s() + kSTargetBuffer;
  const auto reference_point = reference_line.GetReferencePoint(target_s);
  const double target_x = reference_point.x();
  const double target_y = reference_point.y();
  double target_theta = reference_point.heading();

  park_and_go_status->mutable_adc_adjust_end_pose()->set_x(target_x);
  park_and_go_status->mutable_adc_adjust_end_pose()->set_y(target_y);

  ADEBUG << "center.x(): " << std::setprecision(9) << target_x;
  ADEBUG << "center.y(): " << std::setprecision(9) << target_y;
  ADEBUG << "target_theta: " << std::setprecision(9) << target_theta;

  // Normalize according to origin_point and origin_heading
  const auto &origin_point = frame->open_space_info().origin_point();
  const auto &origin_heading = frame->open_space_info().origin_heading();
  Vec2d center(target_x, target_y);
  center -= origin_point;
  center.SelfRotate(-origin_heading);
  target_theta = common::math::NormalizeAngle(target_theta - origin_heading);

  auto *end_pose =
      frame->mutable_open_space_info()->mutable_open_space_end_pose();

  end_pose->push_back(center.x());
  end_pose->push_back(center.y());
  end_pose->push_back(target_theta);

  ADEBUG << "ADC position (x): " << std::setprecision(9) << (*end_pose)[0];
  ADEBUG << "ADC position (y): " << std::setprecision(9) << (*end_pose)[1];
  ADEBUG << "reference_line ID: " << reference_line_info->Lanes().Id();

  // end pose velocity set to be speed limit
  double target_speed = reference_line.GetSpeedLimitFromS(target_s);
  end_pose->push_back(kSpeedRatio * target_speed);
}

void OpenSpaceRoiDecider::GetRoadBoundary(
    Frame *const frame, const hdmap::Path &nearby_path, const double center_line_s,   //center_line_s:车位左上点和右上点中点的s
    const common::math::Vec2d &origin_point, const double origin_heading, //origin_point:车位的左上点（大地坐标系），origin_heading:车位左上点指向右上点向量的角度
    std::vector<Vec2d> *left_lane_boundary,   //left_lane_boundary是check_point_s对应的Road左边界Vec2d点
    std::vector<Vec2d> *right_lane_boundary,  //left_lane_boundary是check_point_s对应的Road右边界Vec2d点
    std::vector<Vec2d> *center_lane_boundary_left,  //center_lane_boundary_left是check_point_s对应的MapPathPoint
    std::vector<Vec2d> *center_lane_boundary_right, //center_lane_boundary_right是check_point_s对应的MapPathPoint
    std::vector<double> *center_lane_s_left,  //center_lane_s_left就是是check_point_s
    std::vector<double> *center_lane_s_right, //center_lane_s_right就是是check_point_s
    std::vector<double> *left_lane_road_width,  //left_lane_road_width是check_point_s处的Road左侧宽度
    std::vector<double> *right_lane_road_width) {   //right_lane_road_width是check_point_s处的Road右侧宽度
  double start_s =          //center_line_s是车位左上点和右上点的中点在path上投影的s，减完之后有没有可能 < 0
      center_line_s -       //roi_longitudinal_range_start: 12
      config_.open_space_roi_decider_config().roi_longitudinal_range_start();
  double end_s =
      center_line_s +       //roi_longitudinal_range_end: 10
      config_.open_space_roi_decider_config().roi_longitudinal_range_end();

 // if(frame->local_view().pad_msg->appmode() == 2){
 //   end_s += 4;
 // }

  //summon_direction只在SUMMON_INPARKING = 4(车位内召唤)是被赋值，其他情况为UNKNOWN
  if(summon_direction_ == RIGHT_SUMMON || parking_type_ == HORIZONTAL){
    start_s = center_line_s - 5;
    end_s = center_line_s + 15;
  }

//NEW ADD  解决寻找车位模式不能泊入问题
  if(frame->local_view().pad_msg->appmode() == 2){    //PARKING_NOID = 2;
//    common::math::Vec2d vehicle_point(vehicle_state_.x(), vehicle_state_.y());
//    double vehicle_s = 0.0;
//    double vehicle_l = 0.0;
//    ADEBUG << "NOID mode end_s adjust";
//    if (!(nearby_path.GetProjection(vehicle_point, &vehicle_s, &vehicle_l))){
//      AERROR << "fail to get parking spot points' projections on reference line";
//    }else{
    //  ADEBUG << "NOIDIS:" << center_line_s;
      end_s = center_line_s + 12;
//    }
  }


  ADEBUG << "test core20220719 : start_s = " << start_s;
  for(const auto lane_seg : nearby_path.lane_segments()){
    ADEBUG << "test core20220719 lane id : " << lane_seg.lane->id().id() << " start s : " << lane_seg.start_s << " end s : " << lane_seg.end_s;
  }

  hdmap::MapPathPoint start_point = nearby_path.GetSmoothPoint(start_s);
  double last_check_point_heading = start_point.heading();
  double index = 0.0;
  double check_point_s = start_s;

  // For the road boundary, add key points to left/right side boundary
  // separately. Iterate s_value to check key points at a step of
  // roi_line_segment_length. Key points include: start_point, end_point, points
  // where path curvature is large, points near left/right road-curb corners
  while (check_point_s <= end_s) {  //check_point_s在start_s的基础上递增
    hdmap::MapPathPoint check_point = nearby_path.GetSmoothPoint(check_point_s);
    double check_point_heading = check_point.heading();
    bool is_center_lane_heading_change =    //larger curvature的点
        std::abs(common::math::NormalizeAngle(check_point_heading -
                                              last_check_point_heading)) >
        config_.open_space_roi_decider_config().roi_line_segment_min_angle(); //roi_line_segment_min_angle: 0.15
    last_check_point_heading = check_point_heading;

    ADEBUG << "is is_center_lane_heading_change: "
           << is_center_lane_heading_change << " check_point_s = " << check_point_s;
    // Check if the current center-lane checking-point is start point || end
    // point || or point with larger curvature. If yes, mark it as an anchor
    // point. larger
   // bool is_anchor_point = check_point_s == start_s || check_point_s == end_s;
// ||                           is_center_lane_heading_change;

    // NEW ADD ONE PARKING
    bool is_anchor_point = frame->borrow_parking() ? (check_point_s == start_s || check_point_s == end_s || //起点、终点或者航向变化较大的点，返回true
                                                     is_center_lane_heading_change) : 
                                                     (check_point_s == start_s || check_point_s == end_s);

    // Add key points to the left-half boundary，只构建了起点和终点，以及curb变化比较大的点？
    AddBoundaryKeyPoint(frame, nearby_path, check_point_s, start_s, end_s,  //构建左边界点，start_s、end_s应该不变
                        is_anchor_point, true, center_lane_boundary_left,   //true表示是左边界，false表示右边界，center_lane_boundary_left是check_point_s对应的MapPathPoint
                         //borrow_parking为true时，left_lane_boundary只包含in_anchor_point为true的点（即起点和终点），以及curb变化大的点（应该没有吧）
                        left_lane_boundary, center_lane_s_left,//left_lane_boundary是check_point_s对应的Road左边界Vec2d点，center_lane_s_left就是是check_point_s
                        left_lane_road_width);  //borrow_paring为false时，就包括起点终点和中间的一些点，left_lane_road_width是check_point_s处的Road左侧宽度
    // Add key points to the right-half boundary
    AddBoundaryKeyPoint(frame, nearby_path, check_point_s, start_s, end_s,  //构建右边界点
                        is_anchor_point, false, center_lane_boundary_right,
                        right_lane_boundary, center_lane_s_right,
                        right_lane_road_width);
    if (check_point_s == end_s) {
      break;
    }
    index += 1.0;
    check_point_s =   //check_point_s向前移动0.5米
        start_s +
        index *
            config_.open_space_roi_decider_config().roi_line_segment_length();  //roi_line_segment_length: 0.5
    check_point_s = check_point_s >= end_s ? end_s : check_point_s;
  }

  size_t left_point_size = left_lane_boundary->size();  //size_t is the type returned by the sizeof operator
  size_t right_point_size = right_lane_boundary->size();
  for (size_t i = 0; i < left_point_size; i++) {
  //  ADEBUG << "LEFT_WIDTH:" << left_lane_road_width->at(i);
    left_lane_boundary->at(i) -= origin_point;    //把点由大地坐标系转换到相对于origin_point的相对坐标系
    left_lane_boundary->at(i).SelfRotate(-origin_heading);
//    ADEBUG << "left bound x:" << left_lane_boundary->at(i).x() << " y:" << left_lane_boundary->at(i).y();
  }
  for (size_t i = 0; i < right_point_size; i++) {
//    ADEBUG << "RIGHT_WIDTH:" << right_lane_road_width->at(i);
    right_lane_boundary->at(i) -= origin_point;
    right_lane_boundary->at(i).SelfRotate(-origin_heading);
//    ADEBUG << "right bound x:" << right_lane_boundary->at(i).x() << " y:" << right_lane_boundary->at(i).y();
  }
}

void OpenSpaceRoiDecider::GetRoadBoundaryFromMap(
    const hdmap::Path &nearby_path, const double center_line_s,
    const Vec2d &origin_point, const double origin_heading,
    std::vector<Vec2d> *left_lane_boundary,
    std::vector<Vec2d> *right_lane_boundary,
    std::vector<Vec2d> *center_lane_boundary_left,
    std::vector<Vec2d> *center_lane_boundary_right,
    std::vector<double> *center_lane_s_left,
    std::vector<double> *center_lane_s_right,
    std::vector<double> *left_lane_road_width,
    std::vector<double> *right_lane_road_width) {
  // Longitudinal range can be asymmetric.
  double start_s =
      center_line_s -
      config_.open_space_roi_decider_config().roi_longitudinal_range_start();
  double end_s =
      center_line_s +
      config_.open_space_roi_decider_config().roi_longitudinal_range_end();
  hdmap::MapPathPoint start_point = nearby_path.GetSmoothPoint(start_s);

  double check_point_s = start_s;

  while (check_point_s <= end_s) {
    hdmap::MapPathPoint check_point = nearby_path.GetSmoothPoint(check_point_s);

    // get road boundaries
    double left_road_width = nearby_path.GetRoadLeftWidth(check_point_s);
    double right_road_width = nearby_path.GetRoadRightWidth(check_point_s);

    double current_road_width = std::max(left_road_width, right_road_width);

    // get road boundaries at current location
    common::PointENU check_point_xy;
    std::vector<hdmap::RoadRoiPtr> road_boundaries;
    std::vector<hdmap::JunctionInfoConstPtr> junctions;
    check_point_xy.set_x(check_point.x());
    check_point_xy.set_y(check_point.y());
    hdmap_->GetRoadBoundaries(check_point_xy, current_road_width,
                              &road_boundaries, &junctions);

    if (check_point_s < center_line_s) {
      for (size_t i = 0;
           i < (*road_boundaries.at(0)).left_boundary.line_points.size(); i++) {
        right_lane_boundary->emplace_back(
            Vec2d((*road_boundaries.at(0)).left_boundary.line_points[i].x(),
                  (*road_boundaries.at(0)).left_boundary.line_points[i].y()));
      }
      for (size_t i = 0;
           i < (*road_boundaries.at(0)).right_boundary.line_points.size();
           i++) {
        left_lane_boundary->emplace_back(
            Vec2d((*road_boundaries.at(0)).right_boundary.line_points[i].x(),
                  (*road_boundaries.at(0)).right_boundary.line_points[i].y()));
      }
    } else {
      for (size_t i = 0;
           i < (*road_boundaries.at(0)).left_boundary.line_points.size(); i++) {
        left_lane_boundary->emplace_back(
            Vec2d((*road_boundaries.at(0)).left_boundary.line_points[i].x(),
                  (*road_boundaries.at(0)).left_boundary.line_points[i].y()));
      }
      for (size_t i = 0;
           i < (*road_boundaries.at(0)).right_boundary.line_points.size();
           i++) {
        right_lane_boundary->emplace_back(
            Vec2d((*road_boundaries.at(0)).right_boundary.line_points[i].x(),
                  (*road_boundaries.at(0)).right_boundary.line_points[i].y()));
      }
    }

    center_lane_boundary_right->emplace_back(check_point);
    center_lane_boundary_left->emplace_back(check_point);
    center_lane_s_left->emplace_back(check_point_s);
    center_lane_s_right->emplace_back(check_point_s);
    left_lane_road_width->emplace_back(left_road_width);
    right_lane_road_width->emplace_back(right_road_width);

    check_point_s = check_point_s + config_.open_space_roi_decider_config()
                                        .roi_line_segment_length_from_map();
  }

  size_t left_point_size = left_lane_boundary->size();
  size_t right_point_size = right_lane_boundary->size();
//  ADEBUG << "right_road_boundary size: " << right_lane_boundary->size();
//  ADEBUG << "left_road_boundary size: " << left_lane_boundary->size();
  for (size_t i = 0; i < left_point_size; i++) {
    left_lane_boundary->at(i) -= origin_point;
    left_lane_boundary->at(i).SelfRotate(-origin_heading);
//    ADEBUG << "left_road_boundary: [" << std::setprecision(9)
//           << left_lane_boundary->at(i).x() << ", "
//           << left_lane_boundary->at(i).y() << "]";
  }
  for (size_t i = 0; i < right_point_size; i++) {
    right_lane_boundary->at(i) -= origin_point;
    right_lane_boundary->at(i).SelfRotate(-origin_heading);
//    ADEBUG << "right_road_boundary: [" << std::setprecision(9)
//           << right_lane_boundary->at(i).x() << ", "
//           << right_lane_boundary->at(i).y() << "]";
  }
  if (!left_lane_boundary->empty()) {
    sort(left_lane_boundary->begin(), left_lane_boundary->end(),
         [](const Vec2d &first_pt, const Vec2d &second_pt) {
           return first_pt.x() < second_pt.x() ||
                  (first_pt.x() == second_pt.x() &&
                   first_pt.y() < second_pt.y());
         });
    auto unique_end =
        std::unique(left_lane_boundary->begin(), left_lane_boundary->end());
    left_lane_boundary->erase(unique_end, left_lane_boundary->end());
  }
  if (!right_lane_boundary->empty()) {
    sort(right_lane_boundary->begin(), right_lane_boundary->end(),
         [](const Vec2d &first_pt, const Vec2d &second_pt) {
           return first_pt.x() < second_pt.x() ||
                  (first_pt.x() == second_pt.x() &&
                   first_pt.y() < second_pt.y());
         });
    auto unique_end =
        std::unique(right_lane_boundary->begin(), right_lane_boundary->end());
    right_lane_boundary->erase(unique_end, right_lane_boundary->end());
  }
}

void OpenSpaceRoiDecider::AddBoundaryKeyPoint(
    Frame *const frame, const hdmap::Path &nearby_path, const double check_point_s,   //check_point_s在start_s基础上递增
    const double start_s, const double end_s, const bool is_anchor_point,   //start_s、end_s应该是不变的，is_anchor_point在start_s、end_s或航向变化比较大（borrow_parking）时为true
    const bool is_left_curb, std::vector<Vec2d> *center_lane_boundary,
    std::vector<Vec2d> *curb_lane_boundary, std::vector<double> *center_lane_s,
    std::vector<double> *road_width) {
  // Check if current central-lane checking point's mapping on the left/right
  // road boundary is a key point. The road boundary point is a key point if
  // one of the following two confitions is satisfied:
  // 1. the current central-lane point is an anchor point: (a start/end point
  // or the point on path with large curvatures)  large curvature的条件被注释掉了
  // 2. the point on the left/right lane boundary is close to a curb corner
  // As indicated below:
  // (#) Key Point Type 1: Lane anchor points
  // (*) Key Point Type 2: Curb-corner points   curb-corner 路的转角？？
  //                                                         #
  // Path Direction -->                                     /    /   #
  // Left Lane Boundary   #--------------------------------#    /   /
  //                                                           /   /
  // Center Lane          - - - - - - - - - - - - - - - - - - /   /
  //                                                             /
  // Right Lane Boundary  #--------*                 *----------#
  //                                \               /
  //                                 *-------------*

  // road width changes slightly at the turning point of a path
  // TODO(SHU): 1. consider distortion introduced by curvy road; 2. use both
  // round boundaries for single-track road; 3. longitudinal range may not be
  // symmetric
  const double previous_distance_s = std::min(    //当前check_point_s与start_s之间的距离，和0.5的较小者
      config_.open_space_roi_decider_config().roi_line_segment_length(),    //roi_line_segment_length: 0.5
      check_point_s - start_s);
  const double next_distance_s = std::min(        //当前check_point_s与end_s之间的距离，和0.5的较小者
      config_.open_space_roi_decider_config().roi_line_segment_length(),
      end_s - check_point_s);

  hdmap::MapPathPoint current_check_point =   //当前check point
      nearby_path.GetSmoothPoint(check_point_s);
  hdmap::MapPathPoint previous_check_point =  //上一个check point
      nearby_path.GetSmoothPoint(check_point_s - previous_distance_s);
  hdmap::MapPathPoint next_check_point =      //下一个check point
      nearby_path.GetSmoothPoint(check_point_s + next_distance_s);

  double current_check_point_heading = current_check_point.heading();


  //NEW ADD
  double current_road_width;
  if(CheckIsinJunctionByS(nearby_path, check_point_s)){
     current_road_width =     //在弯道
      is_left_curb ? nearby_path.GetRoadLeftWidth(check_point_s)*2 +  //is_left_curb : true表示left boundary，false表示right boundary
                     nearby_path.GetRoadRightWidth(check_point_s)
                   : nearby_path.GetRoadRightWidth(check_point_s);
  }else{
     current_road_width =    //不在弯道
      is_left_curb ? nearby_path.GetRoadLeftWidth(check_point_s)    //LeftWidth包括了对向车道的宽度
                   : nearby_path.GetRoadRightWidth(check_point_s);
  }

  //START ADD
//  if(is_left_curb && start_collision_){
//    current_road_width += 0.3;
//  }

//  double current_road_width =
//      is_left_curb ? nearby_path.GetRoadLeftWidth(check_point_s)
//                   : nearby_path.GetRoadRightWidth(check_point_s);

  // If the current center-lane checking point is an anchor point, then add
  // current left/right curb boundary point as a key point
  if (is_anchor_point) {    //起点或终点
    double point_vec_cos =
        is_left_curb ? std::cos(current_check_point_heading + M_PI / 2.0)   //指向点的左侧
                     : std::cos(current_check_point_heading - M_PI / 2.0);  //指向点的右侧
    double point_vec_sin =
        is_left_curb ? std::sin(current_check_point_heading + M_PI / 2.0)
                     : std::sin(current_check_point_heading - M_PI / 2.0);
    Vec2d curb_lane_point = Vec2d(current_road_width * point_vec_cos, //指向check point左侧或右侧的向量，向量大小是road width
                                  current_road_width * point_vec_sin);
    curb_lane_point = curb_lane_point + current_check_point;  //根据left road width或right road width计算的相对于check point点
    center_lane_boundary->push_back(current_check_point);
    curb_lane_boundary->push_back(curb_lane_point);
    center_lane_s->push_back(check_point_s);
    road_width->push_back(current_road_width);
    return;
  }

//NEW ADD   不是anchor_point情况
  double previous_road_width;
  double next_road_width;
  if(CheckIsinJunctionByS(nearby_path, (check_point_s - previous_distance_s))){ //检查check_point_s前一个点的情况
    previous_road_width =   //在路口情况
      is_left_curb ? nearby_path.GetRoadLeftWidth(check_point_s - previous_distance_s)*2 +
                     nearby_path.GetRoadRightWidth(check_point_s - previous_distance_s)
                   : nearby_path.GetRoadRightWidth(check_point_s - previous_distance_s);
  }else{
    previous_road_width =
      is_left_curb ? nearby_path.GetRoadLeftWidth(check_point_s - previous_distance_s)
                   : nearby_path.GetRoadRightWidth(check_point_s - previous_distance_s);
  }

  if(CheckIsinJunctionByS(nearby_path, (check_point_s + next_distance_s))){ //检查check_point_s后一个点的情况
    next_road_width =
      is_left_curb ? nearby_path.GetRoadLeftWidth(check_point_s + next_distance_s)*2 +
                     nearby_path.GetRoadRightWidth(check_point_s + next_distance_s)
                   : nearby_path.GetRoadRightWidth(check_point_s + next_distance_s);
  }else{
    next_road_width =
      is_left_curb ? nearby_path.GetRoadLeftWidth(check_point_s + next_distance_s)
                   : nearby_path.GetRoadRightWidth(check_point_s + next_distance_s);
  }

//  double previous_road_width =
//      is_left_curb
//          ? nearby_path.GetRoadLeftWidth(check_point_s - previous_distance_s)
//          : nearby_path.GetRoadRightWidth(check_point_s - previous_distance_s);
//  double next_road_width =
//      is_left_curb
//          ? nearby_path.GetRoadLeftWidth(check_point_s + next_distance_s)
//          : nearby_path.GetRoadRightWidth(check_point_s + next_distance_s);
  double previous_curb_segment_angle =
      (current_road_width - previous_road_width) / previous_distance_s;
  double next_segment_angle =
      (next_road_width - current_road_width) / next_distance_s;
  double current_curb_point_delta_theta =
      next_segment_angle - previous_curb_segment_angle;

  // If the delta angle between the previous curb segment and the next curb
  // segment is large (near a curb corner), then add current curb_lane_point
  // as a key point.
  if (!frame->borrow_parking() || std::abs(current_curb_point_delta_theta) >  //borrow_parking()在destination.cc中被赋true，即借临近车位泊入时
      config_.open_space_roi_decider_config()   //borrow_parking为false时会进入
          .curb_heading_tangent_change_upper_limit()) { //curb_heading_tangent_change_upper_limit: 0.15
    double point_vec_cos =
        is_left_curb ? std::cos(current_check_point_heading + M_PI / 2.0)
                     : std::cos(current_check_point_heading - M_PI / 2.0);
    double point_vec_sin =
        is_left_curb ? std::sin(current_check_point_heading + M_PI / 2.0)
                     : std::sin(current_check_point_heading - M_PI / 2.0);
    Vec2d curb_lane_point = Vec2d(current_road_width * point_vec_cos,
                                  current_road_width * point_vec_sin);
    curb_lane_point = curb_lane_point + current_check_point;
    center_lane_boundary->push_back(current_check_point);
    curb_lane_boundary->push_back(curb_lane_point);
    center_lane_s->push_back(check_point_s);
    road_width->push_back(current_road_width);
  }
}

bool OpenSpaceRoiDecider::GetParkingBoundary(
    Frame *const frame, const std::array<Vec2d, 4> &vertices,
    const hdmap::Path &nearby_path,
    std::vector<std::vector<common::math::Vec2d>> *const roi_parking_boundary) {
//  auto left_top = vertices[0];
//  ADEBUG << "left_top: " << left_top.x() << ", " << left_top.y();
//  auto left_down = vertices[1];
//  ADEBUG << "left_down: " << left_down.x() << ", " << left_down.y();
//  auto right_down = vertices[2];
//  ADEBUG << "right_down: " << right_down.x() << ", " << left_down.y();
//  auto right_top = vertices[3];
//  ADEBUG << "right_top: " << right_top.x() << ", " << right_top.y();

//适配水平车位
//  auto left_top = vertices[1];
//  auto left_down = vertices[2];
//  auto right_down = vertices[3];
//  auto right_top = vertices[0];

  common::math::Vec2d left_top;
  common::math::Vec2d left_down;
  common::math::Vec2d right_down;
  common::math::Vec2d right_top;

//NEW ADD  HORIZONTAL PARKING
  if(parking_type_ == HORIZONTAL){
    left_top = vertices[1];   //vertices[]是在本文件的GetParkingSpot()中被赋值的
    left_down = vertices[2];
    right_down = vertices[3];
    right_top = vertices[0];
  }else{
    left_top = vertices[0];
    left_down = vertices[1];
    right_down = vertices[2];
    right_top = vertices[3];
  }
  ADEBUG << "left_top: " << left_top.x() << ", " << left_top.y();
  ADEBUG << "left_down: " << left_down.x() << ", " << left_down.y();
  ADEBUG << "right_down: " << right_down.x() << ", " << left_down.y();
  ADEBUG << "right_top: " << right_top.x() << ", " << right_top.y();




  const auto &origin_point = frame->open_space_info().origin_point(); //在SetOrigin()设置，车位的左上点
  ADEBUG << std::setprecision(9) << "origin_point: " << origin_point.x() << ", " << origin_point.y();
  const auto &origin_heading = frame->open_space_info().origin_heading(); //在SetOrigin()设置，左上点指向右上点向量的角度

  //NEW ADD 解决泊车压角问题
 // if(left_top.x() - right_top.x() <=0){
//    right_down.set_x(right_down.x() - 0.2);
//    right_top.set_x(right_down.x() - 0.2);
//  }else{
//    right_down.set_x(right_down.x() + 0.2);
//    right_top.set_x(right_down.x() + 0.2);
//  }

  double left_top_s = 0.0;
  double left_top_l = 0.0;
  double right_top_s = 0.0;
  double right_top_l = 0.0;
  if (!(nearby_path.GetProjection(left_top, &left_top_s, &left_top_l) &&    //把车位的左上点和右上点投影到nearby_path上，投影的s是从path的起点开始累加的
        nearby_path.GetProjection(right_top, &right_top_s, &right_top_l))) {
    AERROR << "fail to get parking spot points' projections on reference line";
    return false;
  }

  left_top -= origin_point;     //车位四个角点相对origin_point（车位左上点）的坐标，将方向向上的车位和向下的车位统一处理？？
  left_top.SelfRotate(-origin_heading);
  left_down -= origin_point;    //左上点移到了坐标原点，右上点移到了x轴，左下点移到了负y轴
  left_down.SelfRotate(-origin_heading);
  right_top -= origin_point;
  right_top.SelfRotate(-origin_heading);
  right_down -= origin_point;
  right_down.SelfRotate(-origin_heading);

  //left_top.set_x(left_top.x() - 2);
  //left_down.set_x(left_down.x() - 2);

//解决压线不能泊出问题
  //SUMMON_INPARKING = 4;borrow_parking在destination.cc中被设置
  if(parking_type_ != HORIZONTAL && (frame->local_view().pad_msg->appmode() == 4 || frame->borrow_parking() || frame->destination_replan())){
//    left_top.set_x(left_top.x() - 0.3);
//    left_down.set_x(left_down.x() - 0.3);
    double buff = 1.5;
    double offset = std::fabs(vehicle_state_.x() - origin_point.x()); //车辆后轴中心与车位左上点x方向上的差值，origin_point是大地坐标系
    ADEBUG << std::setprecision(9) << "ego collision: offset = " << vehicle_state_.x() << " - " << origin_point.x() << " = " << offset;
    if(offset <= 1){    //车辆整体偏左
      left_top.set_x(left_top.x() + offset - buff); //不是-offset-buff？
      left_down.set_x(left_down.x() + offset - buff);
      ADEBUG << "ego collision: left side collides. <<<";
    }else if(offset >= 1.6){  //车辆整体偏右    borrow_parking时会用到，就是把右边界往右移
      right_top.set_x(right_top.x() + offset + buff);
      right_down.set_x(right_down.x() + offset + buff);
      ADEBUG << "ego collision: right side collides. >>>";
    }
    else{   //车辆是斜的
      double ego_length = vehicle_params_.length();
      double ego_width = vehicle_params_.width();
      double shift_distance =
           ego_length / 2.0 - vehicle_params_.back_edge_to_center();  //车辆中心点到后轴中心的距离
      
      common::math::Vec2d vehicle_state_ref(vehicle_state_.x(), vehicle_state_.y());
      vehicle_state_ref -= origin_point;
      vehicle_state_ref.SelfRotate(-origin_heading); 
      double phi_ref = common::math::NormalizeAngle(vehicle_state_.heading() - origin_heading);
      Box2d ego_box(    //建立车辆Box，Box的center在车辆的中心，车辆Box是建立在大地坐标系下的，不是相对origin点的坐标系
         {vehicle_state_ref.x() + shift_distance * std::cos(phi_ref), vehicle_state_ref.y() + shift_distance * std::sin(phi_ref)}, phi_ref, ego_length, ego_width);
      ADEBUG << std::setprecision(9) << "ego collision: ego_center { " << ego_box.center_x() << "," << ego_box.center_y() << " }";
      ADEBUG << std::setprecision(9) << "ego collision: ego heading : " << ego_box.heading();
      ADEBUG << std::setprecision(9) << "ego collision: shift distance : " << shift_distance;
      ADEBUG << std::setprecision(9) << "ego collision: ego_box point0 { " << ego_box.GetAllCorners()[0].x() << "," << ego_box.GetAllCorners()[0].y() << " }"; 
      ADEBUG << std::setprecision(9) << "ego collision: ego_box point1 { " << ego_box.GetAllCorners()[1].x() << "," << ego_box.GetAllCorners()[1].y() << " }"; 
      ADEBUG << std::setprecision(9) << "ego collision: ego_box point2 { " << ego_box.GetAllCorners()[2].x() << "," << ego_box.GetAllCorners()[2].y() << " }"; 
      ADEBUG << std::setprecision(9) << "ego collision: ego_box point3 { " << ego_box.GetAllCorners()[3].x() << "," << ego_box.GetAllCorners()[3].y() << " }"; 
      ADEBUG << std::setprecision(9) << "ego collision: left top { " << left_top.x() << "," << left_top.y() << " }";
      ADEBUG << std::setprecision(9) << "ego collision: left down { " << left_down.x() << "," << left_down.y() << " }";
     // common::math::Vec2d ego_position(vehicle_state_.x(), vehicle_state_.y());
     // Box2d ego_box(ego_position, vehicle_state_.heading(), ego_length, ego_width);
      //偏左压角
      common::math::LineSegment2d left_bound(left_top, left_down);
      if(ego_box.HasOverlap(left_bound)){
        ADEBUG << std::setprecision(9) << "ego collision: left top { " << left_top.x() << "," << left_top.y() << " }";
        ADEBUG << std::setprecision(9) << "ego collision: left down { " << left_down.x() << "," << left_down.y() << " }";
        ADEBUG << "ego collision: left side corner collides with the parking line. <<<<<";
        double off_set = std::min(std::fabs(left_top.x() - ego_box.max_x()), std::fabs(left_top.x() - ego_box.min_x()));
        left_top.set_x(left_top.x() - off_set - 0.5);
        left_down.set_x(left_down.x() - off_set - 0.5);
      }
      else{
        //偏右压角
        common::math::LineSegment2d right_bound(right_top, right_down);
        //common::math::Vec2d right_top_point(right_top.x(), right_top.y());
        //right_top_point.SelfRotate(origin_heading);
        //right_top_point += origin_point;
        if(ego_box.HasOverlap(right_bound)){
          ADEBUG << std::setprecision(9) << "ego collision: right top { " << right_top.x() << "," << right_top.y() << " }";
          ADEBUG << std::setprecision(9) << "ego collision: right down { " << right_down.x() << "," << right_down.y() << " }";
          ADEBUG << "ego collision: right side corner collides with the parking line. >>>>>";
          double off_set = std::min(std::fabs(right_top.x() - ego_box.max_x()), std::fabs(right_top.x() - ego_box.min_x()));
          right_top.set_x(right_top.x() + off_set + 0.5);
          right_down.set_x(right_down.x() + off_set + 0.5);
        }
      }
    }
    //left_down.set_y(left_down.y() - 1);
    //right_down.set_y(right_down.y() - 1);
   // ADEBUG << "COLLISION:" << left_down.x() << " " << left_down.y();
  }

//NEW ADD  HORIZONTAL PARKING
  double buff = 1;
  if(parking_type_ == HORIZONTAL){
    left_down.set_x(left_down.x() + buff);
    right_down.set_x(right_down.x() + buff);
    left_top.set_x(left_top.x() + buff);
    right_top.set_x(right_top.x() + buff);
  }

//  if(frame->local_view().pad_msg->appmode() == 4){
////    left_top.set_x(left_top.x() - 0.3);
////    left_down.set_x(left_down.x() - 0.3);
  //  double buff = 1.5;
  //  double offset = vehicle_state_.x() - origin_point.x();
  //  if(offset <= 1){
  //    left_top.set_x(left_top.x() + offset - buff);
  //    left_down.set_x(left_down.x() + offset - buff);
  //  }else if(offset >= 1.6){
  //    right_top.set_x(right_top.x() + offset + buff);
  //    right_down.set_x(right_down.x() + offset + buff);
  //  }
  //  left_down.set_y(left_down.y() - 1);
  //  right_down.set_y(right_down.y() - 1);
   // ADEBUG << "COLLISION:" << left_down.x() << " " << left_down.y();
  //}

  const double center_line_s = (left_top_s + right_top_s) / 2.0;  //左上点和右上点的中点的s
  std::vector<Vec2d> left_lane_boundary;
  std::vector<Vec2d> right_lane_boundary;
  // The pivot points on the central lane, mapping with the key points on
  // the left lane boundary.
  std::vector<Vec2d> center_lane_boundary_left;
  // The pivot points on the central lane, mapping with the key points on
  // the right lane boundary.
  std::vector<Vec2d> center_lane_boundary_right;
  // The s-value for the anchor points on the center_lane_boundary_left.
  std::vector<double> center_lane_s_left;
  // The s-value for the anchor points on the center_lane_boundary_right.
  std::vector<double> center_lane_s_right;
  // The left-half road width between the pivot points on the
  // center_lane_boundary_left and key points on the
  // left_lane_boundary.
  std::vector<double> left_lane_road_width;
  // The right-half road width between the pivot points on the
  // center_lane_boundary_right and key points on the
  // right_lane_boundary.
  std::vector<double> right_lane_road_width;

  GetRoadBoundary(frame, nearby_path, center_line_s, origin_point, origin_heading,  //origin_heading:由车位左上点指向右上点的向量的角度
                  &left_lane_boundary, &right_lane_boundary,
                  &center_lane_boundary_left, &center_lane_boundary_right,
                  &center_lane_s_left, &center_lane_s_right,  //center_lane_s_left和center_lane_s_right应该是相同的？
                  &left_lane_road_width, &right_lane_road_width);
  //运行完GetRoadBoundary后，left_lane_boundary和right_lane_boundary都是相对坐标

  // If smaller than zero, the parking spot is on the right of the lane
  // Left, right, down or opposite of the boundary is decided when viewing the
  // parking spot upward
  const double average_l = (left_top_l + right_top_l) / 2.0;  //左上点,右上点在path上投影的l
  std::vector<Vec2d> boundary_points;

  // TODO(jiaxuan): Write a half-boundary formation function and call it twice
  // to avoid duplicated manipulations on the left and right sides
  if (average_l < 0) {   //l小于0，说明车位在path右边，见planning/proto/sl_boundary.proto
    // if average_l is lower than zero, the parking spot is on the right
    // lane boundary and assume that the lane half width is average_l
    ADEBUG << "average_l is less than 0 in OpenSpaceROI";

    //NEW ADD  HORIZONTAL PARKING
    if(parking_type_ == HORIZONTAL){
      size_t point_size = right_lane_boundary.size();
      for (size_t i = 0; i < point_size; i++) {
        right_lane_boundary[i].set_x(right_lane_boundary[i].x() + buff);  //double buff = 1;  水平车位的右边界的x整体 + buff，即右边界沿道路宽度方向加了buff
      }
    }

//    size_t point_size = right_lane_boundary.size();
//    for (size_t i = 0; i < point_size; i++) {
//        right_lane_boundary[i].set_x(right_lane_boundary[i].x() + buff);
//      right_lane_boundary[i].SelfRotate(origin_heading);
//      right_lane_boundary[i] += origin_point;
//      right_lane_boundary[i] -= center_lane_boundary_right[i];
//      right_lane_boundary[i] /= right_lane_road_width[i];
//      right_lane_boundary[i] *= (-average_l);
//      right_lane_boundary[i] += center_lane_boundary_right[i];
//      right_lane_boundary[i] -= origin_point;
//      right_lane_boundary[i].SelfRotate(-origin_heading);
//    }
    //此时的left_lane_boundary和right_lane_boundary都是在相对于origin point的相对坐标系下，在GetRoadBoundary()中操作的
    auto point_left_to_left_top_connor_s = std::lower_bound(  //返回[begin(),end())之间，第一个不小于left_top_s值（大于或等于）的迭代器
        center_lane_s_right.begin(), center_lane_s_right.end(), left_top_s);  //left_top_s是车位左上点的s
    size_t point_left_to_left_top_connor_index = std::distance( //返回两个迭代器之间的距离
        center_lane_s_right.begin(), point_left_to_left_top_connor_s);
    point_left_to_left_top_connor_index =
        point_left_to_left_top_connor_index == 0
            ? point_left_to_left_top_connor_index
            : point_left_to_left_top_connor_index - 1;
    auto point_left_to_left_top_connor_itr =
        right_lane_boundary.begin() + point_left_to_left_top_connor_index;
    auto point_right_to_right_top_connor_s = std::upper_bound(  //返回[begin(),end())之间，第一个大于right_top_s值的迭代器
        center_lane_s_right.begin(), center_lane_s_right.end(), right_top_s);   //right_top_s是车位右上点的s
    size_t point_right_to_right_top_connor_index = std::distance(
        center_lane_s_right.begin(), point_right_to_right_top_connor_s);
    auto point_right_to_right_top_connor_itr =
        right_lane_boundary.begin() + point_right_to_right_top_connor_index;  //最终找到了path中包含left_top_s和right_top_s的部分

    std::copy(right_lane_boundary.begin(), point_left_to_left_top_connor_itr,   //复制right_lane_boundary.begin()到还没到left_top的那部分元素
              std::back_inserter(boundary_points)); //类似于对boundary_points执行push_back操作

    std::vector<Vec2d> parking_spot_boundary{left_top, left_down, right_down,   //车位的boundary
                                             right_top};

    std::copy(parking_spot_boundary.begin(), parking_spot_boundary.end(),
              std::back_inserter(boundary_points));

    std::copy(point_right_to_right_top_connor_itr, right_lane_boundary.end(), //复制超过right_top到right_lane_boundary.end()那部分元素
              std::back_inserter(boundary_points));

    std::reverse_copy(left_lane_boundary.begin(), left_lane_boundary.end(),
                      std::back_inserter(boundary_points));

    // reinsert the initial point to the back to from closed loop
    boundary_points.push_back(right_lane_boundary.front());//rightboundary_begin--left_top--left_down--right_down--right_top--rightboundary_end--reverse_leftboundary--rightboundary_begin

    // disassemble line into line2d segments  将rightboundary、车位四个点、leftboundary用一段段的segment连接起来
    for (size_t i = 0; i < point_left_to_left_top_connor_index; i++) {
      std::vector<Vec2d> segment{right_lane_boundary[i],
                                 right_lane_boundary[i + 1]};
      roi_parking_boundary->push_back(segment);
      ADEBUG << "right_segment x:" << right_lane_boundary[i].x() << " y:" << right_lane_boundary[i].y();
    }

    std::vector<Vec2d> left_stitching_segment{
        right_lane_boundary[point_left_to_left_top_connor_index], left_top};  //与车位的左上点接起来
    roi_parking_boundary->push_back(left_stitching_segment);

    std::vector<Vec2d> left_parking_spot_segment{left_top, left_down};
    std::vector<Vec2d> down_parking_spot_segment{left_down, right_down};
    std::vector<Vec2d> right_parking_spot_segment{right_down, right_top};
    roi_parking_boundary->push_back(left_parking_spot_segment);
    roi_parking_boundary->push_back(down_parking_spot_segment);
    roi_parking_boundary->push_back(right_parking_spot_segment);

    ADEBUG<< "left_top x:" << left_top.x() << " y:" << left_top.y();
    ADEBUG<< "left_down x:" << left_down.x() << " y:" << left_down.y();
    ADEBUG<< "right_down x:" << right_down.x() << " y:" << right_down.y();
    ADEBUG<< "right_top x:" << right_top.x() << " y:" << right_top.y();


    std::vector<Vec2d> right_stitching_segment{     //车位右上点与right_lane_boundary连接起来
        right_top, right_lane_boundary[point_right_to_right_top_connor_index]};
    roi_parking_boundary->push_back(right_stitching_segment);

    size_t right_lane_boundary_last_index = right_lane_boundary.size() - 1;
    for (size_t i = point_right_to_right_top_connor_index;
         i < right_lane_boundary_last_index; i++) {
      std::vector<Vec2d> segment{right_lane_boundary[i],
                                 right_lane_boundary[i + 1]};
      roi_parking_boundary->push_back(segment);
      ADEBUG << "right_segment x:" << right_lane_boundary[i].x() << " y:" << right_lane_boundary[i].y();
    }

    size_t left_lane_boundary_last_index = left_lane_boundary.size() - 1;
    //NEW ADD 
    std::vector<Vec2d> boundart_segment{right_lane_boundary[right_lane_boundary_last_index],  //最后一个rightboundary与最后一个leftboundary接起来
                                 left_lane_boundary[left_lane_boundary_last_index]};
    roi_parking_boundary->push_back(boundart_segment);

    for (size_t i = left_lane_boundary_last_index; i > 0; i--) {  //left_lane_boundary反向连接起来
      std::vector<Vec2d> segment{left_lane_boundary[i],
                                 left_lane_boundary[i - 1]};
     // left_lane_boundary[i].set_x(left_lane_boundary[i].x() + 4);
      roi_parking_boundary->push_back(segment);
    }
        //第一个rightboundary与第一个leftboundary没有接起来？？
  } else {
    // if average_l is higher than zero, the parking spot is on the left
    // lane boundary and assume that the lane half width is average_l
    ADEBUG << "average_l is greater than 0 in OpenSpaceROI";
    size_t point_size = left_lane_boundary.size();
    for (size_t i = 0; i < point_size; i++) {
      left_lane_boundary[i].SelfRotate(origin_heading);   //从相对坐标系转换到大地坐标系
      left_lane_boundary[i] += origin_point;
      left_lane_boundary[i] -= center_lane_boundary_left[i];
      left_lane_boundary[i] /= left_lane_road_width[i];
      left_lane_boundary[i] *= average_l;
      left_lane_boundary[i] += center_lane_boundary_left[i];
      left_lane_boundary[i] -= origin_point;
      left_lane_boundary[i].SelfRotate(-origin_heading);
 //     ADEBUG << "left_lane_boundary[" << i << "]: " << left_lane_boundary[i].x()
 //            << ", " << left_lane_boundary[i].y();
    }

    auto point_right_to_right_top_connor_s = std::lower_bound(
        center_lane_s_left.begin(), center_lane_s_left.end(), right_top_s);
    size_t point_right_to_right_top_connor_index = std::distance(
        center_lane_s_left.begin(), point_right_to_right_top_connor_s);
    if (point_right_to_right_top_connor_index > 0) {
      --point_right_to_right_top_connor_index;
    }
    auto point_right_to_right_top_connor_itr =
        left_lane_boundary.begin() + point_right_to_right_top_connor_index;

    auto point_left_to_left_top_connor_s = std::upper_bound(
        center_lane_s_left.begin(), center_lane_s_left.end(), left_top_s);
    size_t point_left_to_left_top_connor_index = std::distance(
        center_lane_s_left.begin(), point_left_to_left_top_connor_s);
    auto point_left_to_left_top_connor_itr =
        left_lane_boundary.begin() + point_left_to_left_top_connor_index;

    std::copy(right_lane_boundary.begin(), right_lane_boundary.end(),
              std::back_inserter(boundary_points));

    std::reverse_copy(point_left_to_left_top_connor_itr,
                      left_lane_boundary.end(),
                      std::back_inserter(boundary_points));

    std::vector<Vec2d> parking_spot_boundary{left_top, left_down, right_down,
                                             right_top};
    std::copy(parking_spot_boundary.begin(), parking_spot_boundary.end(),
              std::back_inserter(boundary_points));

    std::reverse_copy(left_lane_boundary.begin(),
                      point_right_to_right_top_connor_itr,
                      std::back_inserter(boundary_points));

    // reinsert the initial point to the back to from closed loop
    boundary_points.push_back(right_lane_boundary.front());

    // disassemble line into line2d segments
    size_t right_lane_boundary_last_index = right_lane_boundary.size() - 1;
    for (size_t i = 0; i < right_lane_boundary_last_index; i++) {
      std::vector<Vec2d> segment{right_lane_boundary[i],
                                 right_lane_boundary[i + 1]};
      roi_parking_boundary->push_back(segment);
    }

    size_t left_lane_boundary_last_index = left_lane_boundary.size() - 1;
    for (size_t i = left_lane_boundary_last_index;
         i > point_left_to_left_top_connor_index; i--) {
      std::vector<Vec2d> segment{left_lane_boundary[i],
                                 left_lane_boundary[i - 1]};
      roi_parking_boundary->push_back(segment);
    }

    std::vector<Vec2d> left_stitching_segment{
        left_lane_boundary[point_left_to_left_top_connor_index], left_top};
    roi_parking_boundary->push_back(left_stitching_segment);

    std::vector<Vec2d> left_parking_spot_segment{left_top, left_down};
    std::vector<Vec2d> down_parking_spot_segment{left_down, right_down};
    std::vector<Vec2d> right_parking_spot_segment{right_down, right_top};
    roi_parking_boundary->push_back(left_parking_spot_segment);
    roi_parking_boundary->push_back(down_parking_spot_segment);
    roi_parking_boundary->push_back(right_parking_spot_segment);

   //NEW ADD
    std::vector<Vec2d> right_stitching_segment{
        right_top, left_lane_boundary[point_right_to_right_top_connor_index]};
    roi_parking_boundary->push_back(right_stitching_segment);

    for (size_t i = point_right_to_right_top_connor_index; i > 0; --i) {
      std::vector<Vec2d> segment{left_lane_boundary[i],
                                 left_lane_boundary[i - 1]};
      roi_parking_boundary->push_back(segment);
    }
  }

  // Fuse line segments into convex contraints  fuse:融合   roi_parking_boundary是本函数的返回值
  if (!FuseLineSegments(roi_parking_boundary)) {  //std::vector<std::vector<common::math::Vec2d>> *const roi_parking_boundary
    AERROR << "FuseLineSegments failed in parking ROI";
    return false;
  }
  // Get xy boundary
  auto xminmax = std::minmax_element( //找出boundary_points的横坐标最大的点和最小的点，minmax_element返回的是一个pair<first,second>,first指向的是[begin,end)中最小的元素，second指向的是最大的元素
      boundary_points.begin(), boundary_points.end(),
      [](const Vec2d &a, const Vec2d &b) { return a.x() < b.x(); });
  auto yminmax = std::minmax_element(   //找出boundary_points的纵坐标的最大的点和最小的点
      boundary_points.begin(), boundary_points.end(),
      [](const Vec2d &a, const Vec2d &b) { return a.y() < b.y(); });
  std::vector<double> ROI_xy_boundary{xminmax.first->x(), xminmax.second->x(),  //boundary，xmin,xmax,ymin,ymax
                                      yminmax.first->y(), yminmax.second->y()};
  auto *xy_boundary =
      frame->mutable_open_space_info()->mutable_ROI_xy_boundary();//返回std::vector<double> ROI_xy_boundary_;
  xy_boundary->assign(ROI_xy_boundary.begin(), ROI_xy_boundary.end());  //把ROI_xy_boundary的内容分配给xy_boundary，xy_boundary的原内容会被替代

  Vec2d vehicle_xy = Vec2d(vehicle_state_.x(), vehicle_state_.y());
  vehicle_xy -= origin_point; //将车辆坐标转换到相对坐标系下
  vehicle_xy.SelfRotate(-origin_heading);
  ADEBUG << "ROI: " << ROI_xy_boundary[0] << " " << ROI_xy_boundary[1] << " " << ROI_xy_boundary[2] << " " << ROI_xy_boundary[3] << " vehicle x: " << vehicle_xy.x() << " y: " << vehicle_xy.y();
  if (vehicle_xy.x() < ROI_xy_boundary[0] ||
      vehicle_xy.x() > ROI_xy_boundary[1] ||
      vehicle_xy.y() < ROI_xy_boundary[2] ||
      vehicle_xy.y() > ROI_xy_boundary[3]) {
    AERROR << "vehicle outside of xy boundary of parking ROI";
    return false;
  }
  return true;
}

bool OpenSpaceRoiDecider::GetPullOverBoundary(
    Frame *const frame, const std::array<common::math::Vec2d, 4> &vertices,
    const hdmap::Path &nearby_path,
    std::vector<std::vector<common::math::Vec2d>> *const roi_parking_boundary) {
  auto left_top = vertices[0];
  auto left_down = vertices[1];
  auto right_down = vertices[2];
  auto right_top = vertices[3];

  const auto &origin_point = frame->open_space_info().origin_point();
  const auto &origin_heading = frame->open_space_info().origin_heading();

  double left_top_s = 0.0;
  double left_top_l = 0.0;
  double right_top_s = 0.0;
  double right_top_l = 0.0;
  if (!(nearby_path.GetProjection(left_top, &left_top_s, &left_top_l) &&
        nearby_path.GetProjection(right_top, &right_top_s, &right_top_l))) {
    AERROR << "fail to get parking spot points' projections on reference line";
    return false;
  }

  left_top -= origin_point;
  left_top.SelfRotate(-origin_heading);
  left_down -= origin_point;
  left_down.SelfRotate(-origin_heading);
  right_top -= origin_point;
  right_top.SelfRotate(-origin_heading);
  right_down -= origin_point;
  right_down.SelfRotate(-origin_heading);

  const double center_line_s = (left_top_s + right_top_s) / 2.0;
  std::vector<Vec2d> left_lane_boundary;
  std::vector<Vec2d> right_lane_boundary;
  std::vector<Vec2d> center_lane_boundary_left;
  std::vector<Vec2d> center_lane_boundary_right;
  std::vector<double> center_lane_s_left;
  std::vector<double> center_lane_s_right;
  std::vector<double> left_lane_road_width;
  std::vector<double> right_lane_road_width;

  GetRoadBoundary(frame, nearby_path, center_line_s, origin_point, origin_heading,
                  &left_lane_boundary, &right_lane_boundary,
                  &center_lane_boundary_left, &center_lane_boundary_right,
                  &center_lane_s_left, &center_lane_s_right,
                  &left_lane_road_width, &right_lane_road_width);

  // Load boundary as line segments in counter-clockwise order
  std::reverse(left_lane_boundary.begin(), left_lane_boundary.end());

  std::vector<Vec2d> boundary_points;
  std::copy(right_lane_boundary.begin(), right_lane_boundary.end(),
            std::back_inserter(boundary_points));
  std::copy(left_lane_boundary.begin(), left_lane_boundary.end(),
            std::back_inserter(boundary_points));

  size_t right_lane_boundary_last_index = right_lane_boundary.size() - 1;
  for (size_t i = 0; i < right_lane_boundary_last_index; i++) {
    std::vector<Vec2d> segment{right_lane_boundary[i],
                               right_lane_boundary[i + 1]};
    roi_parking_boundary->push_back(segment);
  }

  size_t left_lane_boundary_last_index = left_lane_boundary.size() - 1;
  for (size_t i = left_lane_boundary_last_index; i > 0; i--) {
    std::vector<Vec2d> segment{left_lane_boundary[i],
                               left_lane_boundary[i - 1]};
    roi_parking_boundary->push_back(segment);
  }

  // Fuse line segments into convex contraints
  if (!FuseLineSegments(roi_parking_boundary)) {
    return false;
  }
  // Get xy boundary
  auto xminmax = std::minmax_element(
      boundary_points.begin(), boundary_points.end(),
      [](const Vec2d &a, const Vec2d &b) { return a.x() < b.x(); });
  auto yminmax = std::minmax_element(
      boundary_points.begin(), boundary_points.end(),
      [](const Vec2d &a, const Vec2d &b) { return a.y() < b.y(); });
  std::vector<double> ROI_xy_boundary{xminmax.first->x(), xminmax.second->x(),
                                      yminmax.first->y(), yminmax.second->y()};
  auto *xy_boundary =
      frame->mutable_open_space_info()->mutable_ROI_xy_boundary();
  xy_boundary->assign(ROI_xy_boundary.begin(), ROI_xy_boundary.end());

  Vec2d vehicle_xy = Vec2d(vehicle_state_.x(), vehicle_state_.y());
  vehicle_xy -= origin_point;
  vehicle_xy.SelfRotate(-origin_heading);
  if (vehicle_xy.x() < ROI_xy_boundary[0] ||
      vehicle_xy.x() > ROI_xy_boundary[1] ||
      vehicle_xy.y() < ROI_xy_boundary[2] ||
      vehicle_xy.y() > ROI_xy_boundary[3]) {
    AERROR << "vehicle outside of xy boundary of parking ROI";
    return false;
  }
  return true;
}

bool OpenSpaceRoiDecider::GetParkAndGoBoundary(
    Frame *const frame, const hdmap::Path &nearby_path,
    std::vector<std::vector<common::math::Vec2d>> *const roi_parking_boundary) {
  const auto &park_and_go_status =
      PlanningContext::Instance()->planning_status().park_and_go();
  const double adc_init_x = park_and_go_status.adc_init_position().x();
  const double adc_init_y = park_and_go_status.adc_init_position().y();
  const double adc_init_heading = park_and_go_status.adc_init_heading();
  common::math::Vec2d adc_init_position = {adc_init_x, adc_init_y};
  const double adc_length = vehicle_params_.length();
  const double adc_width = vehicle_params_.width();
  // ADC box
  Box2d adc_box(adc_init_position, adc_init_heading, adc_length, adc_width);
  // get vertices from ADC box
  std::vector<common::math::Vec2d> adc_corners;
  adc_box.GetAllCorners(&adc_corners);
  auto left_top = adc_corners[1];
  auto right_top = adc_corners[0];

  const auto &origin_point = frame->open_space_info().origin_point();
  const auto &origin_heading = frame->open_space_info().origin_heading();

  double left_top_s = 0.0;
  double left_top_l = 0.0;
  double right_top_s = 0.0;
  double right_top_l = 0.0;
  if (!(nearby_path.GetProjection(left_top, &left_top_s, &left_top_l) &&
        nearby_path.GetProjection(right_top, &right_top_s, &right_top_l))) {
    AERROR << "fail to get parking spot points' projections on reference line";
    return false;
  }
  left_top -= origin_point;
  left_top.SelfRotate(-origin_heading);
  right_top -= origin_point;
  right_top.SelfRotate(-origin_heading);

  const double center_line_s = (left_top_s + right_top_s) / 2.0;
  std::vector<Vec2d> left_lane_boundary;
  std::vector<Vec2d> right_lane_boundary;
  std::vector<Vec2d> center_lane_boundary_left;
  std::vector<Vec2d> center_lane_boundary_right;
  std::vector<double> center_lane_s_left;
  std::vector<double> center_lane_s_right;
  std::vector<double> left_lane_road_width;
  std::vector<double> right_lane_road_width;

  if (FLAGS_use_road_boundary_from_map) {
    GetRoadBoundaryFromMap(
        nearby_path, center_line_s, origin_point, origin_heading,
        &left_lane_boundary, &right_lane_boundary, &center_lane_boundary_left,
        &center_lane_boundary_right, &center_lane_s_left, &center_lane_s_right,
        &left_lane_road_width, &right_lane_road_width);
  } else {
    GetRoadBoundary(frame, nearby_path, center_line_s, origin_point, origin_heading,
                    &left_lane_boundary, &right_lane_boundary,
                    &center_lane_boundary_left, &center_lane_boundary_right,
                    &center_lane_s_left, &center_lane_s_right,
                    &left_lane_road_width, &right_lane_road_width);
  }

  // Load boundary as line segments in counter-clockwise order
  std::reverse(left_lane_boundary.begin(), left_lane_boundary.end());

  std::vector<Vec2d> boundary_points;
  std::copy(right_lane_boundary.begin(), right_lane_boundary.end(),
            std::back_inserter(boundary_points));
  std::copy(left_lane_boundary.begin(), left_lane_boundary.end(),
            std::back_inserter(boundary_points));

  size_t right_lane_boundary_last_index = right_lane_boundary.size() - 1;
  for (size_t i = 0; i < right_lane_boundary_last_index; i++) {
    std::vector<Vec2d> segment{right_lane_boundary[i],
                               right_lane_boundary[i + 1]};
    ADEBUG << "right segment";
    ADEBUG << "right_road_boundary: [" << std::setprecision(9)
           << right_lane_boundary[i].x() << ", " << right_lane_boundary[i].y()
           << "]";
    ADEBUG << "right_road_boundary: [" << std::setprecision(9)
           << right_lane_boundary[i + 1].x() << ", "
           << right_lane_boundary[i + 1].y() << "]";
    roi_parking_boundary->push_back(segment);
  }

  size_t left_lane_boundary_last_index = left_lane_boundary.size() - 1;
  for (size_t i = left_lane_boundary_last_index; i > 0; i--) {
    std::vector<Vec2d> segment{left_lane_boundary[i],
                               left_lane_boundary[i - 1]};
    roi_parking_boundary->push_back(segment);
  }

  ADEBUG << "roi_parking_boundary size: [" << roi_parking_boundary->size()
         << "]";

  // Fuse line segments into convex contraints
  if (!FuseLineSegments(roi_parking_boundary)) {
    return false;
  }

  ADEBUG << "roi_parking_boundary size: [" << roi_parking_boundary->size()
         << "]";
  // Get xy boundary
  auto xminmax = std::minmax_element(
      boundary_points.begin(), boundary_points.end(),
      [](const Vec2d &a, const Vec2d &b) { return a.x() < b.x(); });
  auto yminmax = std::minmax_element(
      boundary_points.begin(), boundary_points.end(),
      [](const Vec2d &a, const Vec2d &b) { return a.y() < b.y(); });
  std::vector<double> ROI_xy_boundary{xminmax.first->x(), xminmax.second->x(),
                                      yminmax.first->y(), yminmax.second->y()};
  auto *xy_boundary =
      frame->mutable_open_space_info()->mutable_ROI_xy_boundary();
  xy_boundary->assign(ROI_xy_boundary.begin(), ROI_xy_boundary.end());

  Vec2d vehicle_xy = Vec2d(vehicle_state_.x(), vehicle_state_.y());
  vehicle_xy -= origin_point;
  vehicle_xy.SelfRotate(-origin_heading);
  if (vehicle_xy.x() < ROI_xy_boundary[0] ||
      vehicle_xy.x() > ROI_xy_boundary[1] ||
      vehicle_xy.y() < ROI_xy_boundary[2] ||
      vehicle_xy.y() > ROI_xy_boundary[3]) {
    AERROR << "vehicle outside of xy boundary of parking ROI";
    return false;
  }
  return true;
}

bool OpenSpaceRoiDecider::GetParkingSpot(Frame *const frame,
                                         std::array<Vec2d, 4> *vertices,  //获取车位的顶点坐标，并构建可行驶的Path
                                         Path *nearby_path) {
  if (frame == nullptr) {
    AERROR << "Invalid frame, fail to GetParkingSpotFromMap from frame. ";
    return false;
  }

  auto point = common::util::PointFactory::ToPointENU(vehicle_state_);
  LaneInfoConstPtr nearest_lane;
  double vehicle_lane_s = 0.0;
  double vehicle_lane_l = 0.0;
  // Check if last frame lane is available
  const auto &ptr_last_frame = FrameHistory::Instance()->Latest();

  if (ptr_last_frame == nullptr) {
    AERROR << "Last frame failed, fail to GetParkingSpotfrom frame "
              "history.";
    return false;
  }

  const auto &previous_open_space_info = ptr_last_frame->open_space_info();//返回OpenSpaceInfo类
  if (previous_open_space_info.target_parking_lane() != nullptr &&  //应该是避免重复计算？
      previous_open_space_info.target_parking_spot_id() ==
          frame->open_space_info().target_parking_spot_id()) {
    nearest_lane = previous_open_space_info.target_parking_lane();
  } else {  //获取车辆最近的lane
//    int status = HDMapUtil::BaseMap().GetNearestLaneWithHeading(
//        point, 10.0, vehicle_state_.heading(), M_PI / 1.5, &nearest_lane,
//        &vehicle_lane_s, &vehicle_lane_l);
//    if (status != 0) {
//      AERROR
//          << "Getlane failed at OpenSpaceRoiDecider::GetParkingSpotFromMap()";
//      return false;
//    }
      if(frame->local_view().pad_msg->appmode() == 4){  //SUMMON_INPARKING = 4;
        common::PointENU summon_point;
        summon_point.set_x((frame->local_view().pad_msg->parking_space_info().point_left_up().x()  //召唤点设为左上和右上的中点
                            + frame->local_view().pad_msg->parking_space_info().point_right_up().x())/2);
        summon_point.set_y((frame->local_view().pad_msg->parking_space_info().point_left_up().y()
                            + frame->local_view().pad_msg->parking_space_info().point_right_up().y())/2);
        double summon_s = 0.0;
        double summon_l = 0.0;
        int statu = HDMapUtil::BaseMap().GetNearestLane(summon_point, &nearest_lane, &summon_s, &summon_l); //获取离召唤点最近的Lane
        if(statu != 0){
          ADEBUG << "Summon Find Nearest Lane Failed";
        }
      }else{  //PARKING:1, PARKING_NOID:2, SUMMON:3, PARKING_TO_PARKING:5
        for (auto& ref_line_info : *frame->mutable_reference_line_info()){  //返回std::list<ReferenceLineInfo>*
          Vec2d vehicle_point(vehicle_state_.x(), vehicle_state_.y());
          for (const auto& segment : ref_line_info.Lanes()) {   //返回hdmap::RouteSegments lanes_;
            if(segment.lane->IsOnLane(vehicle_point)){
              nearest_lane = hdmap_->GetLaneById(segment.lane->id()); //如果有多条Lane，nearest_lane取最后一条？
              break;
            }
          }
        }
      }
      if(nearest_lane == nullptr){
        int status = HDMapUtil::BaseMap().GetNearestLaneWithHeading(    //搜索车辆当前点附近的Lane
            point, 10.0, vehicle_state_.heading(), M_PI / 1.5, &nearest_lane, //point是车辆当前位置
            &vehicle_lane_s, &vehicle_lane_l);
        if (status != 0) {
          AERROR
              << "Getlane failed at OpenSpaceRoiDecider::GetParkingSpotFromMap()";
          return false;
        }        
      }
  }
  //NEW ADD
  // if(nearest_lane->junctions().size() > 0){
  //   auto junction_id = HDMapUtil::BaseMap().GetJunctionById(nearest_lane->junctions()[0]->id());

  // }
  frame->mutable_open_space_info()->set_target_parking_lane(nearest_lane);  //在本文件第1832行被用到
//  ADEBUG << "START LANE ID:" << nearest_lane->lane().id().id();

  // Find parking spot by getting nearestlane
  ParkingSpaceInfoConstPtr target_parking_spot = nullptr;
  LaneSegment nearest_lanesegment =
      LaneSegment(nearest_lane, nearest_lane->accumulate_s().front(),
                  nearest_lane->accumulate_s().back());
  std::vector<LaneSegment> segments_vector;   //用于保存nearest_lane的前继Lane和后继Lane
  //NEW ADD 如果车位在前继车道上则需要加上前继车道
//  double distance = vehicle_lane_s;
//  auto pre_nearest_lane = nearest_lane;
//  while(distance < 10){
    int pre_lanes_num = nearest_lane->lane().predecessor_id_size(); //前继车道
    if(pre_lanes_num != 0){
      for(int i = 0; i < pre_lanes_num; ++i){ //处理每一条前继Lane
        auto pre_lane_id = nearest_lane->lane().predecessor_id(i);  //前继车道id
        auto pre_lane = hdmap_->GetLaneById(pre_lane_id); //根据id获取前继车道
        LaneSegment pre_lanesegment =
                LaneSegment(pre_lane, pre_lane->accumulate_s().front(),   //accumulate_s()返回std::vector<double>类型
                            pre_lane->accumulate_s().back());
        if(pre_lane->lane().turn() == 1){ //NO_TURN = 1;LEFT_TURN = 2;RIGHT_TURN = 3;U_TURN = 4; 应该是不添加弯道的LaneSegment
          //segments_vector.push_back(pre_lanesegment);
          if(pre_lane->lane().left_neighbor_reverse_lane_id().empty()){ //前继车道不是弯道，且没有对向车道？
            auto pre_pre_lane_id = pre_lane->lane().predecessor_id(0);
            auto pre_pre_lane = hdmap_->GetLaneById(pre_pre_lane_id);
            LaneSegment pre_pre_lanesegment =
                LaneSegment(pre_pre_lane, pre_pre_lane->accumulate_s().front(),
                            pre_pre_lane->accumulate_s().back());
            segments_vector.push_back(pre_pre_lanesegment);
            //break;
          }
          segments_vector.push_back(pre_lanesegment);   //前继车道不是弯道，则保存
//          pre_nearest_lane = pre_lane;
//          distance +=  pre_lane->accumulate_s().back();
          break;
        }else if(i == pre_lanes_num - 1){
          segments_vector.push_back(pre_lanesegment);   //前继车道都是弯道，则保存最后一条
        }
      }
    }
  // if(pre_lanes_num == 0){
  //   break;
  // }
//  }
  // if(segments_vector.size() > 1){
  //   std::reverse(segments_vector.begin(), segments_vector.end());
  // }  

  int next_lanes_num = nearest_lane->lane().successor_id_size();  //后继车道处理
  if (next_lanes_num != 0) {
    for (int i = 0; i < next_lanes_num; ++i) {  //处理每一条后继车道
      auto next_lane_id = nearest_lane->lane().successor_id(i);
      segments_vector.push_back(nearest_lanesegment);       //保存nearest_lane的LaneSegment，获取到有效的后继车道就break了，所以不会多次添加
      auto next_lane = hdmap_->GetLaneById(next_lane_id);
      LaneSegment next_lanesegment =
          LaneSegment(next_lane, next_lane->accumulate_s().front(),
                      next_lane->accumulate_s().back());
      segments_vector.push_back(next_lanesegment);  //添加了第一条next lane
      if(next_lane->total_length() < 18){   //next lane长度小于18，则再添加next next lane
        auto next_next_lane_id = next_lane->lane().successor_id(0);
        auto next_next_lane = hdmap_->GetLaneById(next_next_lane_id);
        LaneSegment next_next_lanesegment =
            LaneSegment(next_next_lane, next_next_lane->accumulate_s().front(),
                      next_next_lane->accumulate_s().back());
        segments_vector.push_back(next_next_lanesegment);
      }
      *nearby_path = Path(segments_vector);     //用LaneSegment构建Path
//      SearchTargetParkingSpotOnPath(*nearby_path, &target_parking_spot);
//      if (target_parking_spot != nullptr) {
        break;
//      }
    }
  } else {
    segments_vector.push_back(nearest_lanesegment);
    *nearby_path = Path(segments_vector);
//    SearchTargetParkingSpotOnPath(*nearby_path, &target_parking_spot);
  }

//  if (target_parking_spot == nullptr) {
//    AERROR << "No such parking spot found after searching all path forward "
//              "possible";
//    return false;
//  }

//NEW ADD 暂时注释
  // if (!CheckDistanceToParkingSpot(*nearby_path, target_parking_spot)) {
  //   AERROR << "target parking spot found, but too far, distance larger than "
  //             "pre-defined distance";
  //   return false;
  // }

  // left or right of the parking lot is decided when viewing the parking spot
  // open upward
  // 金融厂区地图停车位
  //Vec2d left_top = target_parking_spot->polygon().points().at(0);
  //Vec2d left_down = target_parking_spot->polygon().points().at(3);
  //Vec2d right_down = target_parking_spot->polygon().points().at(2);
  //Vec2d right_top = target_parking_spot->polygon().points().at(1);

// 晶众厂区地图停车位
   Vec2d left_top;
   Vec2d left_down;
   Vec2d right_down;
   Vec2d right_top;
//  if(frame->local_view().pad_msg->appmode() != 2){  //NORMAL = 0;PARKING = 1;PARKING_NOID = 2;SUMMON = 3;SUMMON_INPARKING = 4;
    left_top.set_x(frame->local_view().pad_msg->parking_space_info().point_left_up().x());  //流动泊车找到车位前，parking_space_info有信息吗？
    left_top.set_y(frame->local_view().pad_msg->parking_space_info().point_left_up().y());
    left_down.set_x(frame->local_view().pad_msg->parking_space_info().point_left_down().x());
    left_down.set_y(frame->local_view().pad_msg->parking_space_info().point_left_down().y());
    right_down.set_x(frame->local_view().pad_msg->parking_space_info().point_right_down().x());
    right_down.set_y(frame->local_view().pad_msg->parking_space_info().point_right_down().y());
    right_top.set_x(frame->local_view().pad_msg->parking_space_info().point_right_up().x());
    right_top.set_y(frame->local_view().pad_msg->parking_space_info().point_right_up().y());
    ADEBUG << "Slot_det_parking";
    ADEBUG << "target_parking_spot_id_:" << target_parking_spot_id_;
    ADEBUG << std::setprecision(10)<<"LEFT top X:" << left_top.x();
    ADEBUG << std::setprecision(10)<<"LEFT top Y:" << left_top.y();
    ADEBUG << std::setprecision(10)<<"LEFT down X:" << left_down.x();
    ADEBUG << std::setprecision(10)<<"LEFT down Y:" << left_down.y();
    ADEBUG << std::setprecision(10)<<"RIGHT down X:" << right_down.x();
    ADEBUG << std::setprecision(10)<<"RIGHT down Y:" << right_down.y();
    ADEBUG << std::setprecision(10)<<"RIGHT top X:" << right_top.x();
    ADEBUG << std::setprecision(10)<<"RIGHT top Y:" << right_top.y();
    //  }else{
//    for(auto slot : frame->local_view().valid_slots->slotsum()){
//      if(target_parking_spot_id_ == slot.id_v().id()){
//        left_top.set_x(slot.polygon_v().point(0).x());
//        left_top.set_y(slot.polygon_v().point(0).y());
//        left_down.set_x(slot.polygon_v().point(1).x());
//        left_down.set_y(slot.polygon_v().point(1).y());
//        right_down.set_x(slot.polygon_v().point(2).x());
//        right_down.set_y(slot.polygon_v().point(2).y());
//        right_top.set_x(slot.polygon_v().point(3).x());
//        right_top.set_y(slot.polygon_v().point(3).y());
        //left_top(slot.polygon_v().point(0).x(), slot.polygon_v().point(0).y());
        //left_down(slot.polygon_v().point(1).x(), slot.polygon_v().point(1).y());
        //right_down(slot.polygon_v().point(2).x(), slot.polygon_v().point(2).y());
        //right_top(slot.polygon_v().point(3).x(), slot.polygon_v().point(3).y());
//        break;
//      }
//    }
//  }


  std::array<Vec2d, 4> parking_vertices{left_top, left_down, right_down,
                                        right_top};

  *vertices = std::move(parking_vertices);

  //判断是否需要右泊出
//  if(frame->local_view().pad_msg->appmode() == 4){
//    common::PointENU summon_point;
//    summon_point.set_x(left_top.x());
//    summon_point.set_y(left_top.y());

//    double summon_s = 0.0;
//    double summon_l = 0.0;
//    hdmap::LaneInfoConstPtr summon_lane;
//    if (hdmap_->GetNearestLane(summon_point, &summon_lane, &summon_s, &summon_l) == 0) {
//      if(summon_s < 10){
//        right_summon_ = true;
//      }
//    }else{
//      ADEBUG << "summon get nearestlane failed";
//    }
//  }else{
//    right_summon_ = false;
//  }

  return true;
}

bool OpenSpaceRoiDecider::GetPullOverSpot(
    Frame *const frame, std::array<common::math::Vec2d, 4> *vertices,
    hdmap::Path *nearby_path) {
  const auto &pull_over_status =
      PlanningContext::Instance()->planning_status().pull_over();
  if (!pull_over_status.has_position() ||
      !pull_over_status.position().has_x() ||
      !pull_over_status.position().has_y() || !pull_over_status.has_theta()) {
    AERROR << "Pull over position not set in planning context";
    return false;
  }

  if (frame->reference_line_info().size() > 1) {
    AERROR << "Should not be in pull over when changing lane in open space "
              "planning";
    return false;
  }

  *nearby_path =
      frame->reference_line_info().front().reference_line().GetMapPath();

  // Construct left_top, left_down, right_down, right_top points
  double pull_over_x = pull_over_status.position().x();
  double pull_over_y = pull_over_status.position().y();
  const double pull_over_theta = pull_over_status.theta();
  const double pull_over_length_front = pull_over_status.length_front();
  const double pull_over_length_back = pull_over_status.length_back();
  const double pull_over_width_left = pull_over_status.width_left();
  const double pull_over_width_right = pull_over_status.width_right();

  Vec2d center_shift_vec((pull_over_length_front - pull_over_length_back) * 0.5,
                         (pull_over_width_left - pull_over_width_right) * 0.5);
  center_shift_vec.SelfRotate(pull_over_theta);
  pull_over_x += center_shift_vec.x();
  pull_over_y += center_shift_vec.y();

  const double half_length =
      (pull_over_length_front + pull_over_length_back) / 2.0;
  const double half_width =
      (pull_over_width_left + pull_over_width_right) / 2.0;

  const double cos_heading = std::cos(pull_over_theta);
  const double sin_heading = std::sin(pull_over_theta);

  const double dx1 = cos_heading * half_length;
  const double dy1 = sin_heading * half_length;
  const double dx2 = sin_heading * half_width;
  const double dy2 = -cos_heading * half_width;

  Vec2d left_top(pull_over_x - dx1 + dx2, pull_over_y - dy1 + dy2);
  Vec2d left_down(pull_over_x - dx1 - dx2, pull_over_y - dy1 - dy2);
  Vec2d right_down(pull_over_x + dx1 - dx2, pull_over_y + dy1 - dy2);
  Vec2d right_top(pull_over_x + dx1 + dx2, pull_over_y + dy1 + dy2);

  std::array<Vec2d, 4> pull_over_vertices{left_top, left_down, right_down,
                                          right_top};
  *vertices = std::move(pull_over_vertices);

  return true;
}

void OpenSpaceRoiDecider::SearchTargetParkingSpotOnPath(
    const hdmap::Path &nearby_path,
    ParkingSpaceInfoConstPtr *target_parking_spot) {
  // const auto &parking_space_overlaps = nearby_path.parking_space_overlaps();
  // for (const auto &parking_overlap : parking_space_overlaps) {
  //   if (parking_overlap.object_id == target_parking_spot_id_) {
  //     hdmap::Id id;
  //     id.set_id(parking_overlap.object_id);
  //     *target_parking_spot = hdmap_->GetParkingSpaceById(id);
  //   }
  // }
  hdmap::Id id;
  id.set_id(target_parking_spot_id_);
  *target_parking_spot = hdmap_->GetParkingSpaceById(id);
}

//NEW ADD 检测点是否在路口区域
bool OpenSpaceRoiDecider::CheckIsinJunctionByS(
  const hdmap::Path &nearby_path, const double check_point_s){
//  for(const auto & junction : nearby_path.junction_overlaps()){
//    if(check_point_s <= junction.end_s && check_point_s >= junction.start_s){
//      return true;
//    }
//  }
  if(nearby_path.GetRoadLeftWidth(check_point_s) < 1.6){    //路口的宽度更小，由于车辆靠右行驶，RoadLeftWidth会大于一个车道的宽度
    return true;
  }
  return false;
}

//该函数暂未用到
bool OpenSpaceRoiDecider::CheckDistanceToParkingSpot(
    const hdmap::Path &nearby_path,
    const hdmap::ParkingSpaceInfoConstPtr &target_parking_spot) {
    // 金融厂区地图停车位
  //Vec2d left_bottom_point = target_parking_spot->polygon().points().at(3);
  //Vec2d right_bottom_point = target_parking_spot->polygon().points().at(2);


// 晶众厂区地图停车位
   Vec2d left_bottom_point = target_parking_spot->polygon().points().at(1);
   Vec2d right_bottom_point = target_parking_spot->polygon().points().at(2);


  // Vec2d left_bottom_point = target_parking_spot->polygon().points().at(0);
  // Vec2d right_bottom_point = target_parking_spot->polygon().points().at(1);
  double left_bottom_point_s = 0.0;
  double left_bottom_point_l = 0.0;
  double right_bottom_point_s = 0.0;
  double right_bottom_point_l = 0.0;
  double vehicle_point_s = 0.0;
  double vehicle_point_l = 0.0;
  nearby_path.GetNearestPoint(left_bottom_point, &left_bottom_point_s,
                              &left_bottom_point_l);
  nearby_path.GetNearestPoint(right_bottom_point, &right_bottom_point_s,
                              &right_bottom_point_l);
  Vec2d vehicle_vec(vehicle_state_.x(), vehicle_state_.y());
  nearby_path.GetNearestPoint(vehicle_vec, &vehicle_point_s, &vehicle_point_l);
  if (std::abs((left_bottom_point_s + right_bottom_point_s) / 2 -
               vehicle_point_s) <
      config_.open_space_roi_decider_config().parking_start_range()) {
    return true;
  } else {
    return false;
  }
}

bool OpenSpaceRoiDecider::FuseLineSegments(   //作用？？，将本来只包含两个点的段，扩展成能包含多个点的段
    std::vector<std::vector<common::math::Vec2d>> *line_segments_vec) {
  static constexpr double kEpsilon = 1.0e-8;
  auto cur_segment = line_segments_vec->begin();  //返回第一个线段
  while (cur_segment != line_segments_vec->end() - 1) { //遍历每个线段
    auto next_segment = cur_segment + 1;    //下一个线段
    auto cur_last_point = cur_segment->back();    //当前线段最后一个点
    auto next_first_point = next_segment->front();  //后一个段的第一个Vec2d
    // Check if they are the same points
    if (cur_last_point.DistanceTo(next_first_point) > kEpsilon) {
      ++cur_segment;
      continue;
    }
    if (cur_segment->size() < 2 || next_segment->size() < 2) {
      AERROR << "Single point line_segments vec not expected";
      return false;
    }
    size_t cur_segments_size = cur_segment->size();   //应该是2，下面CrossProd运算后size()可能会增加
    auto cur_second_to_last_point = cur_segment->at(cur_segments_size - 2);   //应该是这个段的倒数第二个点
    auto next_second_point = next_segment->at(1);   //下一个段的第二个点
    //公共起点cur_sencond_to_last_point，三个点分别是：当前段的倒数第二个点、当前段的最后一个点、下一个段的第二个点
    if (CrossProd(cur_second_to_last_point, cur_last_point, next_second_point) <  //判断下一个段的第二个点是否在第一个段的右边？
        0.0) {  //crossprod(0,1,2) 小于0说明：(0->1)向量顺时针旋转到(0->2)向量
      cur_segment->push_back(next_second_point);    //本来cur_segment中应该只有两个点，这里又在后面追加了一个点
      next_segment->erase(next_segment->begin(), next_segment->begin() + 2);  //删除两个点
      if (next_segment->empty()) {
        line_segments_vec->erase(next_segment);
      }
    } else {
      ++cur_segment;
    }
  }
  return true;
}

bool OpenSpaceRoiDecider::FormulateBoundaryConstraints(
    const std::vector<std::vector<common::math::Vec2d>> &roi_parking_boundary,  //输入的是根据道路及车位边界构建好的boundary
    Frame *const frame) {
  // Gather vertice needed by warm start and distance approach    osqp 的 warm start?
  if (!LoadObstacleInVertices(roi_parking_boundary, frame)) {
    AERROR << "fail at LoadObstacleInVertices()";
    return false;
  }
  // Transform vertices into the form of Ax>b
  if (!LoadObstacleInHyperPlanes(frame)) {
    AERROR << "fail at LoadObstacleInHyperPlanes()";
    return false;
  }
  return true;
}

bool OpenSpaceRoiDecider::LoadObstacleInVertices(   //初始化了表示障碍物顶点数量的矩阵，包括roi障碍物和环视障碍物
    const std::vector<std::vector<common::math::Vec2d>> &roi_parking_boundary,
    Frame *const frame) {
  auto *mutable_open_space_info = frame->mutable_open_space_info();
  const auto &open_space_info = frame->open_space_info();

  //返回std::vector<std::vector<common::math::Vec2d>> obstacles_vertices_vec_;
  //vector storing the vertices of obstacles in counter-clock-wise order
  auto *obstacles_vertices_vec =
      mutable_open_space_info->mutable_obstacles_vertices_vec();

  //返回Eigen::MatrixXi obstacles_edges_num_;
  //the dimension needed for A and b matrix dimension in H representation
  auto *obstacles_edges_num_vec =
      mutable_open_space_info->mutable_obstacles_edges_num();   //返回 Eigen::MatrixXi类型

  // load vertices for parking boundary (not need to repeat the first
  // vertice to get close hull)
  size_t parking_boundaries_num = roi_parking_boundary.size();
  size_t perception_obstacles_num = 0;

  for (size_t i = 0; i < parking_boundaries_num; ++i) {
    obstacles_vertices_vec->push_back(roi_parking_boundary[i]);
  }

  //typedef Matrix<int, Dynamic, Dynamic> MatrixXi  type:int, row:parking_boundaries_num, column:1
  Eigen::MatrixXi parking_boundaries_obstacles_edges_num(parking_boundaries_num,
                                                         1);
  for (size_t i = 0; i < parking_boundaries_num; i++) {
    CHECK_GT(roi_parking_boundary[i].size(), 1);
    parking_boundaries_obstacles_edges_num(i, 0) =
        static_cast<int>(roi_parking_boundary[i].size()) - 1;
  }

  if (config_.open_space_roi_decider_config().enable_perception_obstacles()) {  //enable_perception_obstacles: true
    if (perception_obstacles_num == 0) {
      ADEBUG << "no obstacle given by perception";
    }

    // load vertices for perception obstacles(repeat the first vertice at the
    // last to form closed convex hull)   convex hull : 凸包？
    const auto &origin_point = open_space_info.origin_point();
    const auto &origin_heading = open_space_info.origin_heading();
    //obstacles_by_frame_返回的vector<Obstacle*>可能在上面的OpenSpaceRoiDecider::Process()/60行已经被初始化了
    for (const auto &obstacle : obstacles_by_frame_->Items()) { //ThreadSafeIndexedObstacles *obstacles_by_frame_; 返回的是vector<Obstacle*>
      if (FilterOutObstacle(*frame, *obstacle)) {   //返回true表示该障碍物不在可行驶区域内，或离车辆和终点的距离超过阈值
        continue;
      }
      ++perception_obstacles_num;   //在可行驶区域内（或离车辆或终点位置的距离在阈值范围内）的障碍物数量 + 1

      //返回的original_box应该是在第60行/obstacles_by_frame_ = frame->GetObstacleList()被初始化了
      Box2d original_box = obstacle->PerceptionBoundingBox(); //返回common::math::Box2d perception_bounding_box_;
      original_box.Shift(-1.0 * origin_point);  //Shifts this box by a given vector，是把障碍物的中心点沿负的origin_point方向移动，旋转在下面代码
      original_box.LongitudinalExtend(  //沿纵向把Box2d扩大
          config_.open_space_roi_decider_config().perception_obstacle_buffer());  //perception_obstacle_buffer: 0.0
      original_box.LateralExtend(   //沿横向把Box2d扩大
          config_.open_space_roi_decider_config().perception_obstacle_buffer());

      // TODO(Jinyun): Check correctness of ExpandByDistance() in polygon
      // Polygon2d buffered_box(original_box);
      // buffered_box = buffered_box.ExpandByDistance(
      //     config_.open_space_roi_decider_config().perception_obstacle_buffer());
      // TODO(Runxin): Rotate from origin instead
      // original_box.RotateFromCenter(-1.0 * origin_heading);
      std::vector<Vec2d> vertices_ccw = original_box.GetAllCorners(); //从右上点逆时针到右下点
      std::vector<Vec2d> vertices_cw;
      while (!vertices_ccw.empty()) {   //将逆时针的点保存为顺时针的点，并把坐标系变换到了相对坐标系下
        auto current_corner_pt = vertices_ccw.back();
        current_corner_pt.SelfRotate(-1.0 * origin_heading);  //旋转
        vertices_cw.push_back(current_corner_pt);   //从右下点顺时针到右上点
        vertices_ccw.pop_back();
      }
      // As the perception obstacle is a closed convex set, the first vertice
      // is repeated at the end of the vector to help transform all four edges
      // to inequality constraint
      vertices_cw.push_back(vertices_cw.front()); //形成闭环，front()应该是box的右下点
      obstacles_vertices_vec->push_back(vertices_cw);
    }

    // obstacle boundary box is used, thus the edges are set to be 4
    Eigen::MatrixXi perception_obstacles_edges_num =
        4 * Eigen::MatrixXi::Ones(perception_obstacles_num, 1); //4表示有4个顶点？

    obstacles_edges_num_vec->resize(    //obstacles_edges_num_vec在本文件的LoadObstacleInHyperPlanes()中被用到
        parking_boundaries_obstacles_edges_num.rows() +
            perception_obstacles_edges_num.rows(),  //重新调整矩阵大小，把障碍物的数量加上去
        1);
    *(obstacles_edges_num_vec) << parking_boundaries_obstacles_edges_num, //MatrixXi的逗号表达式赋值方式
        perception_obstacles_edges_num;

  } else {  //enable_perception_obstacles: false
    obstacles_edges_num_vec->resize(
        parking_boundaries_obstacles_edges_num.rows(), 1);
    *(obstacles_edges_num_vec) << parking_boundaries_obstacles_edges_num;
  }

  mutable_open_space_info->set_obstacles_num(parking_boundaries_num +     
                                             perception_obstacles_num);
  return true;
}

bool OpenSpaceRoiDecider::FilterOutObstacle(const Frame &frame,   //把可行驶区域外的障碍物过滤掉
                                            const Obstacle &obstacle) { //返回true表示该障碍物不在可行驶区域内，或离车辆和终点位置太远
  if (obstacle.IsVirtual()) {
    return true;
  }

  const auto &open_space_info = frame.open_space_info();
  const auto &origin_point = open_space_info.origin_point();
  const auto &origin_heading = open_space_info.origin_heading();
  const auto &obstacle_box = obstacle.PerceptionBoundingBox();  //返回common::math::Box2d perception_bounding_box_;
  auto obstacle_center_xy = obstacle_box.center();  //返回Vec2d，center of the box

  // xy_boundary in xmin, xmax, ymin, ymax.
  const auto &roi_xy_boundary = open_space_info.ROI_xy_boundary();  //可行驶区域的xmin, xmax, ymin, ymax
  obstacle_center_xy -= origin_point; //从大地坐标系转换到相对坐标系
  obstacle_center_xy.SelfRotate(-origin_heading);
  if (obstacle_center_xy.x() < roi_xy_boundary[0] ||    //这是判断了障碍物的中心点是否在可行驶区域外
      obstacle_center_xy.x() > roi_xy_boundary[1] ||
      obstacle_center_xy.y() < roi_xy_boundary[2] ||
      obstacle_center_xy.y() > roi_xy_boundary[3]) {
    return true;
  }

  // Translate the end pose back to world frame with endpose in x, y, phi, v
  const auto &end_pose = open_space_info.open_space_end_pose();
  Vec2d end_pose_x_y(end_pose[0], end_pose[1]);   //从相对坐标转到大地坐标系下
  end_pose_x_y.SelfRotate(origin_heading);
  end_pose_x_y += origin_point;

  // Get vehicle state
  Vec2d vehicle_x_y(vehicle_state_.x(), vehicle_state_.y());

  // Use vehicle position and end position to filter out obstacle
  const double vehicle_center_to_obstacle =
      obstacle_box.DistanceTo(vehicle_x_y);
  const double end_pose_center_to_obstacle =
      obstacle_box.DistanceTo(end_pose_x_y);
  const double filtering_distance =
      config_.open_space_roi_decider_config()
          .perception_obstacle_filtering_distance();  //perception_obstacle_filtering_distance: 1000.0
  if (vehicle_center_to_obstacle > filtering_distance &&
      end_pose_center_to_obstacle > filtering_distance) {
    return true;
  }
  return false;
}

bool OpenSpaceRoiDecider::LoadObstacleInHyperPlanes(Frame *const frame) {
  *(frame->mutable_open_space_info()->mutable_obstacles_A()) =  //Eigen::MatrixXd obstacles_A_;
      Eigen::MatrixXd::Zero(    //返回指定大小的零矩阵
          frame->open_space_info().obstacles_edges_num().sum(), 2); //在LoadObstacleInVertices()/obstacles_edges_num_vec赋值，sum()返回该矩阵所有元素的和
  *(frame->mutable_open_space_info()->mutable_obstacles_b()) =  //Eigen::MatrixXd obstacles_b_;
      Eigen::MatrixXd::Zero(
          frame->open_space_info().obstacles_edges_num().sum(), 1); //obstacles_edges_num()包括roi_parking_boundary的数量和障碍物edge（一个障碍物应该是四条边）的数量
  // vertices using H-representation
  if (!GetHyperPlanes(  //hyper plane : 超平面
          frame->open_space_info().obstacles_num(),     //在LoadObstacleInVertices()/2332行被设置，表示roi障碍物和环视障碍物数量之和
          frame->open_space_info().obstacles_edges_num(),   //在2036行被调用，表示每个roi障碍物顶点数量和每个环视障碍物顶点数量，n1*1矩阵
          frame->open_space_info().obstacles_vertices_vec(),  //在2031行被调用，表示障碍物的坐标（相对坐标系下），std::vector<std::vector<Vec2d>>类型
          frame->mutable_open_space_info()->mutable_obstacles_A(),  //n2*2矩阵
          frame->mutable_open_space_info()->mutable_obstacles_b())) {   //n3*1矩阵
    AERROR << "Fail to present obstacle in hyperplane";
    return false;
  }
  return true;
}

bool OpenSpaceRoiDecider::GetHyperPlanes(   //??
    const size_t &obstacles_num, const Eigen::MatrixXi &obstacles_edges_num,
    const std::vector<std::vector<Vec2d>> &obstacles_vertices_vec,
    Eigen::MatrixXd *A_all, Eigen::MatrixXd *b_all) {
  if (obstacles_num != obstacles_vertices_vec.size()) {
    AERROR << "obstacles_num != obstacles_vertices_vec.size()";
    return false;
  }

  A_all->resize(obstacles_edges_num.sum(), 2);  //所有roi障碍物和环视障碍物顶点数量之和
  b_all->resize(obstacles_edges_num.sum(), 1);

  int counter = 0;
  double kEpsilon = 1.0e-5;
  // start building H representation
  for (size_t i = 0; i < obstacles_num; ++i) {    //遍历每一个障碍物，包括roi障碍物和环视障碍物
    size_t current_vertice_num = obstacles_edges_num(i, 0);   //每个障碍物的顶点数量
    Eigen::MatrixXd A_i(current_vertice_num, 2);
    Eigen::MatrixXd b_i(current_vertice_num, 1);

    // take two subsequent vertices, and computer hyperplane
    for (size_t j = 0; j < current_vertice_num; ++j) {    //遍历障碍物的每一个顶点
      Vec2d v1 = obstacles_vertices_vec[i][j];
      Vec2d v2 = obstacles_vertices_vec[i][j + 1];    //j + 1不会越界吗？obstacles_vertices_vec的最后一个顶点就是第一个顶点，形成了闭环

      Eigen::MatrixXd A_tmp(2, 1), b_tmp(1, 1), ab(2, 1);
      // find hyperplane passing through v1 and v2  v1, v2是障碍物的两个顶点
      if (std::abs(v1.x() - v2.x()) < kEpsilon) {   //表示经过v1, v2点的是垂直于x轴的直线
        if (v2.y() < v1.y()) {
          A_tmp << 1, 0;
          b_tmp << v1.x();
        } else {
          A_tmp << -1, 0;
          b_tmp << -v1.x();
        }
      } else if (std::abs(v1.y() - v2.y()) < kEpsilon) {   //表示经过v1, v2点的是垂直于y轴的直线
        if (v1.x() < v2.x()) {
          A_tmp << 0, 1;
          b_tmp << v1.y();
        } else {
          A_tmp << 0, -1;
          b_tmp << -v1.y();
        }
      } else {
        Eigen::MatrixXd tmp1(2, 2);   //设直线方程是 y=ax+b
        tmp1 << v1.x(), 1, v2.x(), 1;
        Eigen::MatrixXd tmp2(2, 1);
        tmp2 << v1.y(), v2.y();
        ab = tmp1.inverse() * tmp2;   //这里的两个变量就是求a, b
        double a = ab(0, 0);    //a
        double b = ab(1, 0);    //b

        if (v1.x() < v2.x()) {    //为什么要分两种情况，得出的直线方程都是y = ax + b
          A_tmp << -a, 1;
          b_tmp << b;
        } else {
          A_tmp << a, -1;
          b_tmp << -b;
        }
      }

      // store vertices   //block(i,j,p,q)获取矩阵的一个子阵，starting at(i,j)(从0开始)，block size(p,q)
      A_i.block(j, 0, 1, 2) = A_tmp.transpose();
      b_i.block(j, 0, 1, 1) = b_tmp;
    }

    A_all->block(counter, 0, A_i.rows(), 2) = A_i;
    b_all->block(counter, 0, b_i.rows(), 1) = b_i;
    counter += static_cast<int>(current_vertice_num);
  }
  return true;
}

bool OpenSpaceRoiDecider::IsInParkingLot(
    const double adc_init_x, const double adc_init_y,
    const double adc_init_heading, std::array<Vec2d, 4> *parking_lot_vertices) {
  std::vector<ParkingSpaceInfoConstPtr> parking_lots;
  // make sure there is only one parking lot in search range
  const double kDistance = 1.0;
  auto adc_parking_spot =
      common::util::PointFactory::ToPointENU(adc_init_x, adc_init_y, 0);
  ADEBUG << "IsInParkingLot";
  ADEBUG << hdmap_;
  ADEBUG << hdmap_->GetParkingSpaces(adc_parking_spot, kDistance,
                                     &parking_lots);
  if (hdmap_->GetParkingSpaces(adc_parking_spot, kDistance, &parking_lots) ==
      0) {
    GetParkSpotFromMap(parking_lots.front(), parking_lot_vertices);
    return true;
  }
  return false;
}

//该函数暂未用到
void OpenSpaceRoiDecider::GetParkSpotFromMap(
    ParkingSpaceInfoConstPtr parking_lot, std::array<Vec2d, 4> *vertices) {
  // left or right of the parking lot is decided when viewing the parking spot
  // open upward
  // 金融厂区地图停车位
  //Vec2d left_top = parking_lot->polygon().points().at(0);
  //Vec2d left_down = parking_lot->polygon().points().at(3);
  //Vec2d right_down = parking_lot->polygon().points().at(2);
  //Vec2d right_top = parking_lot->polygon().points().at(1);

// 晶众厂区地图停车位
   Vec2d left_top = parking_lot->polygon().points().at(0);
   Vec2d left_down = parking_lot->polygon().points().at(1);
   Vec2d right_down = parking_lot->polygon().points().at(2);
   Vec2d right_top = parking_lot->polygon().points().at(3);


  // Vec2d left_top = parking_lot->polygon().points().at(3);
  // Vec2d left_down = parking_lot->polygon().points().at(0);
  // Vec2d right_down = parking_lot->polygon().points().at(1);
  // Vec2d right_top = parking_lot->polygon().points().at(2);

  std::array<Vec2d, 4> parking_vertices{left_top, left_down, right_down,
                                        right_top};

  *vertices = std::move(parking_vertices);
  Vec2d tmp = (*vertices)[0];
  ADEBUG << "Parking Lot";
  ADEBUG << "parking_lot_vertices: (" << tmp.x() << ", " << tmp.y() << ")";
}

}  // namespace planning
}  // namespace jmc_auto
