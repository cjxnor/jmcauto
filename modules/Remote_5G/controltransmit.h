#include "std_msgs/Float32MultiArray.h"
#include "std_msgs/Float32.h"
#include "std_msgs/Bool.h"
#include "std_msgs/Int32.h"
#include "std_msgs/Int32MultiArray.h"
#include "ros/ros.h"
#include <iostream> 
#include <sys/socket.h>
#include <sys/types.h> 
#include <netinet/in.h>
#include <unistd.h>
#include <arpa/inet.h>
#include "proto/remote_control.pb.h"
#include "proto/vehicle_chassis.pb.h"


class Control_Transmit{
    private:
    ros::NodeHandle n;
    ros::Subscriber Steer_sub;
    ros::Subscriber Pedal_brake_sub;
    ros::Subscriber Pedal_throttle_sub;
    ros::Subscriber Gear_sub;
    ros::Subscriber No_Data_sub;
    ros::Subscriber stop_tele_sub;
    ros::Publisher tele_result_pub;
    //ros::Publisher Qt_pub;
    ros::Publisher Vehicle_pub;
    bool Remote_ok;
    int socket_fd,fd;
    std_msgs::Bool Result;
    char buffer[1024];
    char Buf[1024];
    int count;
    struct sockaddr_in addr, client;
    socklen_t len;

    jmc_auto::remote::RemoteControl control_data;
    jmc_auto::canbus::Vehicle_Chassis vehicle_data;
    public:
    Control_Transmit();
    void UDP_connect(const char *IP_Address, int PORT);
    void Pub_And_Sub();
    void Control_Callback(const std_msgs::Int32MultiArray::ConstPtr &msg);
    void Steer_Callback(const std_msgs::Float32MultiArray::ConstPtr &msg);
    void brake_Callback(const std_msgs::Float32 &msg);
    //void No_Data_Callback(const std_msgs::Bool &msg);
    void throttle_Callback(const std_msgs::Float32 &msg);
    void Gear_Callback(const std_msgs::Int32::ConstPtr &msg);
    void Data_Clean(){control_data.Clear();}
    void Add_Stamp(){control_data.set_stamp(ros::Time::now().toSec());}
    //void Add_Brake(){tcp_data.set_pedal_brake_percent(40);}
    //void Add_Model(){tcp_data.set_mode_apply(JMC_AUTO::TCP::REMOTE_MODE);}
    bool Back_Remote_ok(){return Remote_ok;}
    void Write(int Size);
    void Read();
    int Proto_Serialize();
    void Remote_Apply();
    void Stop_Apply();
    void Reset_Apply();
    std::string getCurrentSystemTime();
};