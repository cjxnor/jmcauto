#include "ros/ros.h"
#include "steerwheel_data.h"
#include <iostream>

int main(int argc, char** argv){
    ros::init(argc, argv, "SteerWheel_Data");
    SteerWheel_Data steerwheel_data;
    steerwheel_data.Pub_And_Sub();
    ros::spin();
    return 0;
}
