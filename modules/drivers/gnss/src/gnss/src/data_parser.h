#ifndef DRIVERS_GNSS_DATA_PARSER_H
#define DRIVERS_GNSS_DATA_PARSER_H

#include <memory>

#include <ros/ros.h>
#include <std_msgs/String.h>
#include <proj_api.h>

#include "../include/jmc_gnss/parser.h"
#include "../proto/config.pb.h"

#include "../proto/gnss.pb.h"
#include "../proto/imu.pb.h"
#include "../proto/ins.pb.h"
#include "../proto/gnss_best_pose.pb.h"

#include "../proto/gnss_status.pb.h"

namespace jmc_auto {
namespace drivers{
namespace gnss {

class DataParser {
public:
    DataParser(ros::NodeHandle& nh, const std::string &raw_data_topic,
               const std::string &gpgga_topic,
               //const std::string &corr_imu_topic, 
               const std::string &odometry_topic,
               const std::string &raw_imu_topic, const std::string &gnssbestpos_topic,
               const std::string &gnss_status_topic, const std::string &ins_status_topic);
    ~DataParser() {}
    bool init(const std::string &cfg_file);
private:
    void raw_data_callback(const std_msgs::String::ConstPtr& msg);
    void dispatch_message(Parser::MessageType type, MessagePtr message);
    void PublishBestpos(const MessagePtr message);
    void publish_odometry_pb_message(const MessagePtr message);
    //void publish_corrimu_pb_message(const MessagePtr message);
    void publish_imu_pb_message(const MessagePtr message);
    void check_ins_status(::jmc_auto::drivers::gnss::Ins *ins);
    void check_gnss_status(::jmc_auto::drivers::gnss::Gnss *gnss);

    bool _inited_flag = false;
    std::unique_ptr<Parser> _data_parser;  //创建一个指向Parser解析器的智能指针

    const ros::Subscriber _raw_data_sub;
    const ros::Publisher _gpgga_publisher;
   // const ros::Publisher _corrimu_publisher;
    const ros::Publisher _nav_odometry_publisher;
    const ros::Publisher _imu_publisher;
    const ros::Publisher _gnssbestpos_publisher;
    const ros::Publisher _gnss_status_publisher;
    const ros::Publisher _ins_status_publisher;

    boost::shared_ptr<jmc_auto::common::gnss_status::GnssStatus> _gnss_status;
    boost::shared_ptr<jmc_auto::common::gnss_status::InsStatus> _ins_status;
    uint32_t _ins_status_record = static_cast<uint32_t>(0);
    projPJ _wgs84pj_source;
    projPJ _utm_target;
    uint32_t seq_num_ = 0;
};

} // namespace gnss
} // namespace drivers
} // namespace jmc_auto

#endif
