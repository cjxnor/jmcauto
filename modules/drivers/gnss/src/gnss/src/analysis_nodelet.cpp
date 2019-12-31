#include <ros/ros.h>
#include <std_msgs/String.h>
#include <pluginlib/class_list_macros.h>
#include <nodelet/nodelet.h>

#include "../include/jmc_gnss/parser.h"
#include "data_parser.h"

namespace jmc_auto {
namespace drivers{
namespace gnss {

class AnalysisNodelet : public nodelet::Nodelet {
public:
    AnalysisNodelet() {}
    ~AnalysisNodelet() {}

private:
    virtual void onInit();

    std::unique_ptr<DataParser> _data_parser; //创建一个智能指针，指向数据解析器
};
//定义解析器的数据topic(stream_nodelet节点从原始数据流获得消息，然后发布消息到某TOPIC,然后解析器从此topic订阅，然后再发送到下面定义的topic中)
void AnalysisNodelet::onInit() {
    ros::NodeHandle& nh = getPrivateNodeHandle();
    std::string jmc_auto_gnss_conf;
    std::string raw_data_topic;
    std::string gpgga_topic;
   // std::string corr_imu_topic;
    std::string odometry_topic;
    std::string raw_imu_topic;
    std::string gnss_status_topic;
    std::string ins_status_topic; 
    std::string gnssbestpos_topic; 

    //  nh.param("jmc_auto_gnss_conf", jmc_auto_gnss_conf, std::string("./conf/jmc_auto_gnss_conf.txt"));
    nh.param("jmc_auto_gnss_conf", jmc_auto_gnss_conf, std::string("/catkin_ws3/src/jmc_auto_gnss/conf/jmc_auto_gnss_conf.txt"));
    nh.param("raw_data_topic", raw_data_topic, std::string("/jmc_auto/sensor/gnss/raw_data"));
    nh.param("gpgga_topic", gpgga_topic, std::string("/jmc_auto/sensor/gnss/gpgga"));
   // nh.param("corr_imu_topic", corr_imu_topic, std::string("/jmc_auto/sensor/gnss/corrected_imu"));
    nh.param("odometry_topic", odometry_topic, std::string("/jmc_auto/sensor/gnss/odometry"));
    nh.param("raw_imu_topic", raw_imu_topic, std::string("/jmc_auto/sensor/gnss/raw_imu"));
    nh.param("gnssbestpos_topic", gnssbestpos_topic, std::string("/jmc_auto/sensor/gnss/gnssbestpos"));
    nh.param("gnss_status_topic", gnss_status_topic, std::string("/jmc_auto/sensor/gnss/gnss_status"));
    nh.param("ins_status_topic", ins_status_topic, std::string("/jmc_auto/sensor/gnss/ins_status"));

    _data_parser.reset(new DataParser(
                                nh,
                                raw_data_topic,
                                gpgga_topic,
                                //corr_imu_topic,
                                odometry_topic,
                                raw_imu_topic,
                                gnssbestpos_topic,
                                gnss_status_topic,
                                ins_status_topic));
    if (!_data_parser->init(jmc_auto_gnss_conf)) {
        ROS_ERROR("Init analysis nodelet failed.");
        ROS_ERROR_STREAM("Init analysis nodelet failed.");
        return;
    }
    ROS_INFO("Init analysis nodelet success.");
}

}
}
}

// Register this plugin with pluginlib.  Names must match nodelet_gnss.xml.
//
// parameters: package, class name, class type, base class type

PLUGINLIB_EXPORT_CLASS(jmc_auto::drivers::gnss::AnalysisNodelet, nodelet::Nodelet) 

// PLUGINLIB_DECLARE_CLASS(jmc_auto_gnss, AnalysisNodelet, jmc_auto::drivers::gnss::AnalysisNodelet, nodelet::Nodelet);
