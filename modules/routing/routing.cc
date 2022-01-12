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
  AdapterManager::AddRoutingRequestCallback(&Routing::OnRoutingRequest, this);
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

//测试 20220111
RoutingRequest Routing::FillLaneInfoIfMissing(
    const RoutingRequest& routing_request) {
  RoutingRequest fixed_request(routing_request);
  for (int i = 0; i < routing_request.waypoint_size(); ++i) {
    const auto& lane_waypoint = routing_request.waypoint(i);
    if (lane_waypoint.has_id()) {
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
    if(0 == i)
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
        int lane_index = 0;
        double min_heading_diff = std::numeric_limits<double>::infinity();
	ADEBUG << "lanes size : " << lanes.size();
        for(std::vector<hdmap::LaneInfoConstPtr>::size_type i_lanes_count = 0; i_lanes_count < lanes.size(); ++i_lanes_count)	//std::vector<hdmap::LaneInfoConstPtr>::size_typ
        {
       		double ss = 0.0;
		double ll = 0.0;
		lanes[i_lanes_count]->GetProjection({point.x(), point.y()}, &ss, &ll);
		bool is_onlane = lanes[i_lanes_count]->IsOnLane({point.x(), point.y()});
		double lane_heading_avg = 0.0;//lanes[i]->Heading(ss + 2);
		if(!is_onlane)
		{
			ADEBUG << "vehicle not on this lane " << i_lanes_count << " id : " << lanes[i_lanes_count]->id().id();
			continue;
		}		

		double s_segment = std::floor((lanes[i_lanes_count]->total_length()) / 5.0);
		for(int i_lane_segment = 1; i_lane_segment < 5; ++i_lane_segment)
		{	
			lane_heading_avg += lanes[i_lanes_count]->Heading(s_segment * i_lane_segment);
		}
		lane_heading_avg /= 4.0;
		
		double min_heading_diff_temp = 0.0;
		ADEBUG << "candidata lane " << i_lanes_count << " id : " << lanes[i_lanes_count]->id().id() << " ss = " << ss << ", ll =  " << ll << " total length : " << lanes[i_lanes_count]->total_length() << " heading_avg : " << lane_heading_avg 	<< " isOnlane : " << is_onlane << " vehicle heading : " << vehicle_heading;
		if((min_heading_diff_temp = std::fabs(lane_heading_avg - vehicle_heading)) < min_heading_diff)
		{
	  	  min_heading_diff = min_heading_diff_temp;
		  lane_index = i_lanes_count;
		  if(ss >= lanes[i_lanes_count]->total_length())
		  {
			ADEBUG << "ss larger than total_length : ss = " << ss << ", total_length : " << lanes[i_lanes_count]->total_length();
			ss = lanes[i_lanes_count]->total_length();
		  }else if(ss < 0)
		  {
			ADEBUG << "ss less than zero : ss = " << ss;
			ss = 0;	
		  }
		  s = ss;
		  l = ll;
		  ADEBUG << "find minheadingdiff : lane " << i_lanes_count << " minheadingdiff : " << min_heading_diff << " lane id : " << lanes[i_lanes_count]->id().id();
		}
        }

        auto start_point_img_enu = lanes[lane_index]->GetSmoothPoint(s);
        auto waypoint_info = fixed_request.mutable_waypoint(i);
        waypoint_info->mutable_pose()->CopyFrom(start_point_img_enu);
        waypoint_info->set_id(lanes[lane_index]->id().id());
        waypoint_info->set_s(s);
        ADEBUG << "actual start point : " << point.DebugString() << ", "
               << "imagination start point : " << start_point_img_enu.DebugString();
        ADEBUG << "routing : start point : " << point.DebugString() << ", lane id : " << lanes[lane_index]->id().id() << ", s = " << s << ", l = " << l;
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
    }else
    {	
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
