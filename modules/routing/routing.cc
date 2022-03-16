/******************************************************************************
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

#include "modules/routing/routing.h"

#include "modules/common/adapters/adapter_manager.h"
#include "modules/map/hdmap/hdmap_util.h"
#include "modules/routing/common/routing_gflags.h"
#include "modules/routing/core/navigator.h"
#include "modules/common/proto/geometry.pb.h"

namespace jmc_auto {
namespace routing {

using jmc_auto::common::adapter::AdapterManager;
using jmc_auto::common::monitor::MonitorMessageItem;
using jmc_auto::common::ErrorCode;

std::string Routing::Name() const { return FLAGS_routing_node_name; }

Routing::Routing()
    : monitor_logger_(jmc_auto::common::monitor::MonitorMessageItem::ROUTING) {}

jmc_auto::common::Status Routing::Init() {
  const auto routing_map_file = jmc_auto::hdmap::RoutingMapFile();
  AINFO << "Use routing topology graph path: " << routing_map_file;
  navigator_ptr_.reset(new Navigator(routing_map_file));
  CHECK(common::util::GetProtoFromFile(FLAGS_routing_conf_file, &routing_conf_))
      << "Unable to load routing conf file: " + FLAGS_routing_conf_file;

  AINFO << "Conf file: " << FLAGS_routing_conf_file << " is loaded.";

  hdmap_ = jmc_auto::hdmap::HDMapUtil::BaseMapPtr();
  CHECK(hdmap_) << "Failed to load map file:" << jmc_auto::hdmap::BaseMapFile();

  AdapterManager::Init(FLAGS_routing_adapter_config_filename);
  //AdapterManager::PublishRoutingRequest()函数触发后，调用该回调函数，
  AdapterManager::AddRoutingRequestCallback(&Routing::OnRoutingRequest, this);  //在哪里被调用？是不是接受到Rostopic信息后就被调用？
  return jmc_auto::common::Status::OK();
}

jmc_auto::common::Status Routing::Start() {
  if (!navigator_ptr_->IsReady()) {
    AERROR << "Navigator is not ready!";
    return jmc_auto::common::Status(ErrorCode::ROUTING_ERROR,
                                  "Navigator not ready");
  }
  AINFO << "Routing service is ready.";

  jmc_auto::common::monitor::MonitorLogBuffer buffer(&monitor_logger_);
  buffer.INFO("Routing started");
  return jmc_auto::common::Status::OK();
}

RoutingRequest Routing::FillLaneInfoIfMissing(
    const RoutingRequest& routing_request) {
  RoutingRequest fixed_request(routing_request);
  for (int i = 0; i < routing_request.waypoint_size(); ++i) {
    const auto& lane_waypoint = routing_request.waypoint(i);
    if (lane_waypoint.has_id()) {   //waypoint有id，好像在frame.cc/PadRerouting()和OpenSpaceRoiDecider::SummonDirection()中会设置id
	  ADEBUG << "point has id.";
      continue;
    }
    ADEBUG << "search point.";
    auto point = common::util::MakePointENU(lane_waypoint.pose().x(),
                                            lane_waypoint.pose().y(),
                                            lane_waypoint.pose().z());

    double s = 0.0;
    double l = 0.0;
    hdmap::LaneInfoConstPtr lane;
    std::vector<hdmap::LaneInfoConstPtr> lanes;
    // FIXME(all): select one reasonable lane candidate for point=>lane
    // is one to many relationship.
    if(0 == i)//起始点
    {
      AdapterManager::Observe();
      auto localization_adapter = AdapterManager::GetLocalization();
      if(localization_adapter->Empty())
      {	
        AINFO << "routing : no localization msg";
        return routing_request;
      }	
      const auto localization_estimate = localization_adapter->GetLatestObserved();
      auto vehicle_heading = localization_estimate.pose().heading();
      ADEBUG << "routing : start point : FillLaneInfoIfMissing() : Vehicle State Heading : " << vehicle_heading;

      if (hdmap_->GetLanesWithHeading(point, 5.0, vehicle_heading, M_PI / 3.0, &lanes) != 0) {
        ADEBUG << "get lane with heading error.";
        AERROR << "Failed to find lane with heading from map at position: "
              << point.DebugString() << " ,heading : " << vehicle_heading;
        return routing_request;
      }

      if(lanes.size() > 1)
      {	
        LaneWaypoint waypoint;
	ADEBUG << "start point, vailid lanes size : " << lanes.size();
        GetProperWaypoint(lanes, point, vehicle_heading, &waypoint);

        if(!waypoint.has_id())
        {
          ADEBUG << "GetProperWaypoint : waypoint is null!";
          return routing_request;
        }
        ADEBUG << "actual start point : " << point.DebugString();
        
	auto waypoint_info = fixed_request.mutable_waypoint(i);
        waypoint_info->mutable_pose()->CopyFrom(waypoint.pose());
        waypoint_info->set_id(waypoint.id());
        waypoint_info->set_s(waypoint.s());
        ADEBUG << "routing : start point : " << point.DebugString() << ", lane id : " << waypoint.id() << ", s = " << s << ", l = " << l;
      }else{
        ADEBUG << "lanes size = 1";
        if(hdmap_->GetNearestLaneWithHeading(point, 5.0, vehicle_heading, M_PI / 3.0, &lane, &s, &l) != 0)
        {
          
          ADEBUG << "get nearest lane with heading error.";
          AERROR << "Failed to find nearest lane heading from map at position: "
                  << point.DebugString() << " ,heading : " << vehicle_heading;
        }
            
          auto start_point_img_enu = lane->GetSmoothPoint(s);
          auto waypoint_info = fixed_request.mutable_waypoint(i);
          waypoint_info->mutable_pose()->CopyFrom(start_point_img_enu);
          waypoint_info->set_id(lane->id().id());
          waypoint_info->set_s(s);
          ADEBUG << "actual start point : " << point.DebugString() << ", "
                << "imagination start point : " << start_point_img_enu.DebugString();
          ADEBUG << "routing : start point : " << point.DebugString() << ", lane id : " << lane->id().id() << ", s = " << s << ", l = " << l;
      }
    }else if((routing_request.waypoint_size() - 1) == i){		//对终点的处理
	ADEBUG << "destination point : waypoint index : " << i;
	std::vector<hdmap::LaneInfoConstPtr> dest_lanes;
	if(hdmap_->GetLanes(point, 1, &dest_lanes) != 0)
	{
		ADEBUG << "get destination lanes error.";
		AERROR << "Failed to find lanes nearest destination:"
			<< point.DebugString();
		return fixed_request;
	}
	ADEBUG << "destination point : candidate lanes size : " << dest_lanes.size();
	double min_total_distance = std::numeric_limits<double>::infinity();
	for(const auto& lane : dest_lanes)
	{
		if(!lane->IsOnLane({point.x(), point.y()}))
		{
			ADEBUG << "destination candidate lane id : " << lane->id().id() << " ---------- is not on lane," << " vehicle point{" << point.x() << ", " << point.y() << "}.";
			continue;
		}else{
			double dest_s = 0.0;
			double dest_l = 0.0;
			lane->GetProjection({point.x(), point.y()}, &dest_s, &dest_l);
		
			ADEBUG << "destination candidate lane id : " << lane->id().id() << " ----------";
			RoutingRequest request_tmp(fixed_request);
			auto waypoint_tmp = request_tmp.mutable_waypoint(i);
			waypoint_tmp->set_id(lane->id().id());
			waypoint_tmp->set_s(s);
			double total_distance_tmp = navigator_ptr_->DistanceRouting(request_tmp);
			ADEBUG << "lane id : " << lane->id().id() << " total distance : " << total_distance_tmp << " s = " << dest_s << ", l = " << dest_l;	
			if(total_distance_tmp < min_total_distance)
			{
				min_total_distance = total_distance_tmp;
				
				auto waypoint_info = fixed_request.mutable_waypoint(i);
				waypoint_info->set_id(lane->id().id());
				waypoint_info->set_s(dest_s);
				ADEBUG << "find min_total_distance : " << min_total_distance << " lane id : " << lane->id().id();
			}	
		}
	}
    }else{	
       if (hdmap_->GetNearestLane(point, &lane, &s, &l) != 0) {
         ADEBUG << "get nearest lane error.";
         AERROR << "Failed to find nearest lane from map at position: "
                << point.DebugString();
          return routing_request;
       }
       auto waypoint_info = fixed_request.mutable_waypoint(i);
       waypoint_info->set_id(lane->id().id());
       waypoint_info->set_s(s);
       ADEBUG << "routing : else points " << i << " : {" << point.x() << " ," << point.y() << "}";
    }
}
  AINFO << "Fixed routing request:" << fixed_request.DebugString();
  return fixed_request;
}

//根据Lane的平均heading和与车辆的距离来选择一个合适的Waypoint
void Routing::GetProperWaypoint(const std::vector<hdmap::LaneInfoConstPtr>& valid_lanes, 
                                const common::PointENU& vehicle_point, 
                                const double vehicle_heading,
                                LaneWaypoint *waypoint)
{
  std::vector<hdmap::LaneInfoConstPtr> lanes_heading_small;
  std::vector<hdmap::LaneInfoConstPtr> lanes_heading_big;
  double s = 0.0;
  for(const auto& lane : valid_lanes)	//std::vector<hdmap::LaneInfoConstPtr>::size_typ
  {
    double ss = 0.0;
    double ll = 0.0;
    lane->GetProjection({vehicle_point.x(), vehicle_point.y()}, &ss, &ll);
    bool is_onlane = lane->IsOnLane({vehicle_point.x(), vehicle_point.y()});
    double lane_heading_avg = 0.0;//lanes[i]->Heading(ss + 2);
    if(!is_onlane)
    {
      ADEBUG << "vehicle not on this lane " << " id : " << lane->id().id();
      continue;
    }

    double s_segment = std::floor((lane->total_length()) / 5.0);
    for(int i = 1; i < 5; ++i)
    {	
      lane_heading_avg += lane->Heading(s_segment * i);
    }
    lane_heading_avg /= 4.0;
    ADEBUG << "lane id : " << lane->id().id() << " avg_heading = " << lane_heading_avg << " vehicle heading : " << vehicle_heading;
    
    double heading_diff = 0.0;
    if((heading_diff = std::fabs(lane_heading_avg - vehicle_heading)) <= ROUTING_HEADING_THRESHOLD)
    {
      lanes_heading_small.push_back(lane);
      s = ss;
      ADEBUG << "lane id : " << lane->id().id() << " heading diff <= 30° : " << heading_diff;
    }else
    {
      lanes_heading_big.push_back(lane);
      ADEBUG << "lane id : " << lane->id().id() << " heading diff > 30° : " << heading_diff;
    }
  }

  if(1 == lanes_heading_small.size())
  {
    waypoint->set_id(lanes_heading_small[0]->id().id());
    waypoint->set_s(s);
    waypoint->mutable_pose()->CopyFrom(lanes_heading_small[0]->GetSmoothPoint(s));
  }else if(lanes_heading_small.size() > 1)
  {
    ADEBUG << "lane_heading_small size() > 1, compare with min distance.";
    double min_distance = std::numeric_limits<double>::infinity();
    for (const auto &lane_small : lanes_heading_small) 
    {
      double s = 0.0;
      double l = 0.0;
      if (!lane_small->GetProjection({vehicle_point.x(), vehicle_point.y()}, &s, &l)) {
        return;
      }
      constexpr double kEpsilon = 0.5;
      if (s > (lane_small->total_length() + kEpsilon) || (s + kEpsilon) < 0.0) {
        continue;
      }
    
      double distance = 0.0;
      common::PointENU map_point =
          lane_small->GetNearestPoint({vehicle_point.x(), vehicle_point.y()}, &distance);
      ADEBUG << "compare with distance, lane id : " << lane_small->id().id() << " distance : " << distance;
      if (distance < min_distance) {
        min_distance = distance;
	      ADEBUG << "min distance , lane id : " << lane_small->id().id() << " distance : " << distance;
        double s = 0.0;
        double l = 0.0;
        if (!lane_small->GetProjection({map_point.x(), map_point.y()}, &s, &l)) {
          AERROR << "Failed to get projection for map_point "
                << map_point.DebugString();
          return;
        }
        waypoint->set_id(lane_small->id().id());
        waypoint->set_s(s);
        waypoint->mutable_pose()->CopyFrom(lane_small->GetSmoothPoint(s));
      }
    }
  }else
  {
    AERROR << "no lane avg heading less than 30° with vehicle heading.";
  }
  
  ADEBUG<< "imagination start point : " << waypoint->pose().DebugString();
  if((0 == lanes_heading_small.size()) && (lanes_heading_big.size() > 0))
  {
    ADEBUG << "all lanes avg heading are bigger than 30°!";
  }
}

void Routing::OnRoutingRequest(const RoutingRequest& routing_request) {
  AINFO << "Get new routing request:" << routing_request.DebugString();
  RoutingResponse routing_response;
  AERROR<< "routing 1.";
  AERROR << "outing 1";
  jmc_auto::common::monitor::MonitorLogBuffer buffer(&monitor_logger_);
  AERROR<< "routing 2.";
  AERROR << "routing 2.";
  const auto& fixed_request = FillLaneInfoIfMissing(routing_request);
  if (!navigator_ptr_->SearchRoute(fixed_request, &routing_response)) {
    AERROR << "Failed to search route with navigator.";

    buffer.WARN("Routing failed! " + routing_response.status().msg());
    return;
  }
  buffer.INFO("Routing success!");
  AINFO << "routing_response:" << routing_response.DebugString();
  AdapterManager::PublishRoutingResponse(routing_response);
  return;
}

void Routing::Stop() {}

}  // namespace routing
}  // namespace jmc_auto
