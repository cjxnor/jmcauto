#include "ros/ros.h"
#include "std_msgs/Float32.h"
#include "std_msgs/Float32MultiArray.h"
#include "std_msgs/Int32.h"

class SteerWheel_Data{
    private:
    float last_brake;
    float last_throttle;
    double time;
    float last_angle;
    int last_Gear;
    ros::NodeHandle n;
    ros::Subscriber SteerWheel_Pedal_sub;
    ros::Publisher Pedal_brake_pub;
    ros::Publisher Pedal_throttle_pub;
    ros::Subscriber SteerWheel_Steer_sub;
    ros::Publisher SteerWheel_Steer_pub;
    ros::Subscriber SteerWheel_Gear_sub;
    ros::Publisher SteerWheel_Gear_pub;
    public:
    SteerWheel_Data();
    void Pub_And_Sub();
    void Pedal_Callback(const std_msgs::Float32MultiArray::ConstPtr& msg);
    void Steer_Callback(const std_msgs::Float32MultiArray::ConstPtr& msg);
    void Gear_Callback(const std_msgs::Int32::ConstPtr& msg);
    bool Chioce_Gear(int usb_data);
    float Speed(double diftime, double difangel);
};