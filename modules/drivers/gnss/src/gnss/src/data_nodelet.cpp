#include <ros/ros.h>
#include <pluginlib/class_list_macros.h>
#include <nodelet/nodelet.h>
#include <signal.h>
#include "../include/jmc_gnss/stream.h"
#include "raw_stream.h"

namespace {

void init_signal(void) {
    signal(SIGPIPE, SIG_IGN); //ignore SIGPIPE
    signal(SIGSYS, SIG_IGN); //ignore SIGSYS
}

}

namespace jmc_auto {
namespace drivers{
namespace gnss {

class DataNodelet : public nodelet::Nodelet {
public:
    DataNodelet() {}
    ~DataNodelet() {}

private:
    virtual void onInit();
    std::unique_ptr<RawStream> _raw_stream; //创建一个智能指针原始数据流（指向原始数据流）

};
//初始化节点topic
void DataNodelet::onInit() {
    ros::NodeHandle& nh = getPrivateNodeHandle(); //创建句柄
    std::string jmc_auto_gnss_conf;
    std::string raw_data_topic;
    std::string rtcm_data_topic;
    std::string stream_status_topic;

//在参数服务器的空间（即节点本身）获取名字为"file_name"的参数放到std::string file_name中，默认参数为后面那个。
    // nh.param("jmc_auto_gnss_conf", jmc_auto_gnss_conf, std::string("./conf/jmc_auto_gnss_conf.txt"));
    nh.param("jmc_auto_gnss_conf", jmc_auto_gnss_conf, std::string("/catkin_ws3/src/jmc_auto_gnss/conf/jmc_auto_gnss_conf.txt"));
    nh.param("raw_data_topic", raw_data_topic, std::string("/jmc_auto/sensor/gnss/raw_data"));
    nh.param("rtcm_data_topic", rtcm_data_topic, std::string("/jmc_auto/sensor/gnss/rtcm_data"));
    nh.param("stream_status_topic", stream_status_topic, std::string("/jmc_auto/sensor/gnss/stream_status"));

    ROS_INFO_STREAM("jmc_auto_gnss conf: " << jmc_auto_gnss_conf);
    ROS_INFO_STREAM("raw data topic: " << raw_data_topic);

    init_signal();
    _raw_stream.reset(new RawStream(nh, getName(), raw_data_topic, rtcm_data_topic, stream_status_topic));
    if (!_raw_stream->init(jmc_auto_gnss_conf)) {
        ROS_ERROR("Init data nodelet failed.");
        ROS_ERROR_STREAM("Init data nodelet failed.");
        return;
    }
    ROS_INFO("Init data nodelet success.");
}

} // namespace gnss
} // namespace drivers
} // namespace jmc_auto

// Register this plugin with pluginlib.  Names must match nodelet_gnss.xml.
//
// parameters: package, class name, class type, base class type
PLUGINLIB_EXPORT_CLASS(jmc_auto::drivers::gnss::DataNodelet, nodelet::Nodelet);

