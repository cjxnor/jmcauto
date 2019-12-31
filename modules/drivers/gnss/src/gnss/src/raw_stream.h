#ifndef DRIVERS_GNSS_RAW_STREAM_H
#define DRIVERS_GNSS_RAW_STREAM_H

#include <memory>
#include <thread>

#include <ros/ros.h>
#include <std_msgs/String.h>

#include "../include/jmc_gnss/stream.h"
#include "../proto/config.pb.h"
#include "../proto/gnss_status.pb.h"

namespace jmc_auto {
namespace drivers{
namespace gnss {

class RawStream {
public:
    RawStream(ros::NodeHandle& nh, const std::string &name,
              const std::string &raw_topic, const std::string &rtcm_topic,
              const std::string &stream_status_topic);
    ~RawStream();
    bool init(const std::string &cfg_file);

    struct Status {
        bool filter[Stream::NUM_STATUS] = {false};
        Stream::Status status;
    };
private:
    void data_spin();
    void ntrip_spin();
    bool connect();
    bool disconnect();
    bool login();
    bool logout();
    void stream_status_check();
    std::string status_string(Stream::Status status);

    static constexpr size_t BUFFER_SIZE = 2048;
    uint8_t _buffer[BUFFER_SIZE];
    uint8_t _buffer_ntrip[BUFFER_SIZE];

    std::shared_ptr<Stream> _data_stream;
    std::shared_ptr<Stream> _command_stream;
    std::shared_ptr<Stream> _in_rtk_stream;
    std::shared_ptr<Stream> _out_rtk_stream;

    std::shared_ptr<Status> _data_stream_status;
    std::shared_ptr<Status> _command_stream_status;
    std::shared_ptr<Status> _in_rtk_stream_status;
    std::shared_ptr<Status> _out_rtk_stream_status;

    bool _rtk_software_solution = false;
    bool _is_healthy = true;
    config::Config _config;

    const std::string _raw_data_topic;
    const std::string _rtcm_data_topic;
    const ros::Publisher _raw_data_publisher;
    const ros::Publisher _rtcm_data_publisher;
    const ros::Publisher _stream_status_publisher;

    boost::shared_ptr<jmc_auto::common::gnss_status::StreamStatus> _stream_status;
    std::unique_ptr<std::thread> _data_thread_ptr;
    std::unique_ptr<std::thread> _ntrip_thread_ptr;
};

}
}
}
#endif
