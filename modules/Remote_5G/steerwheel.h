#include "ros/ros.h"
#include "std_msgs/Int32.h"
#include "std_msgs/Bool.h"
#include "std_msgs/Int32MultiArray.h"
#include "std_msgs/Float32MultiArray.h"
#include "libusb-1.0/libusb.h"
#include <iostream>


class SteerWheel{
    private:
    ros::NodeHandle n;
    ros::Publisher SteerWheel_pub_Stop_Tele_Reset;
    ros::Publisher SteerWheel_pub_Steer;
    ros::Publisher SteerWheel_pub_Pedal;
    ros::Publisher SteerWheel_pub_Gear;
    ros::Publisher SteerWheel_pub;
    ros::Subscriber Tele_Control_sub;
    libusb_device_handle *handle;
    bool Status;
    
    public:
    SteerWheel();
    void Open_USB();
    void Pub_And_Sub();
    int Read_SteerWheel_data(unsigned char *report_buffer);
    void display_buffer_hex(unsigned char *buffer, unsigned size);
    bool back_Status(){return Status;}
    void set_Status(bool status){Status = status;}
    void Publish_Stop_Tele_Reset(int &stop, int &tele, int &reset);
    void Publish_Steer(int High, int Low, double time);
    void Publish_Pedal(int High_brake, int Low_brake, int High_throttle, int Low_throttle);
    void Publish_Gear(int gear);
    //void Publish_No_Data();
    int High_To_Low(int High, int Low);
    float Pedal_Covert(int High, int Low);
    float Angel_Covert(int High, int Low);
    void tele_result_Callback(const std_msgs::Bool& msg);
};