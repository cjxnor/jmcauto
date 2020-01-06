#include "ros/ros.h"
#include "std_msgs/Float32.h"
#include "std_msgs/Float32MultiArray.h"
#include "std_msgs/Int32.h"
#include "steerwheel_data.h"
#include <iostream>
#include <math.h>

//初始化
SteerWheel_Data::SteerWheel_Data(){
    //last_brake = 0;
    //last_throttle = 0;
    time = ros::Time::now().toSec();
    //last_angle = 0;
    last_Gear = 0;
}

//发布和订阅消息
void SteerWheel_Data::Pub_And_Sub(){
    SteerWheel_Steer_pub = n.advertise<std_msgs::Float32MultiArray>("Steer_Data", 1000);
    SteerWheel_Steer_sub = n.subscribe("SteerWheel_steer", 1000, &SteerWheel_Data::Steer_Callback,this);
    Pedal_brake_pub = n.advertise<std_msgs::Float32>("brake_Data", 1000);
    Pedal_throttle_pub = n.advertise<std_msgs::Float32>("throttle_Data", 1000);
    SteerWheel_Pedal_sub = n.subscribe("SteerWheel_Pedal", 1000, &SteerWheel_Data::Pedal_Callback,this);
    SteerWheel_Gear_pub = n.advertise<std_msgs::Int32>("Gear_Data", 1000);
    SteerWheel_Gear_sub = n.subscribe("SteerWheel_gear", 1000, &SteerWheel_Data::Gear_Callback, this);
}

//踏板回调函数
void SteerWheel_Data::Pedal_Callback(const std_msgs::Float32MultiArray::ConstPtr& msg){
        //if(last_brake != msg->data.at(0)){
            float brake = msg->data.at(0) * 1.5;
            std_msgs::Float32 Brake_Data;
            if(brake < 100){
                Brake_Data.data = brake;
                Pedal_brake_pub.publish(Brake_Data);
            }
            else{
                Brake_Data.data = 100;
                Pedal_brake_pub.publish(Brake_Data);
            } 
        //}
        //if(last_throttle != msg->data.at(1)){
            std_msgs::Float32 Throttle_Data;
            //设置油门最高15
            if(msg->data.at(1) < 15){
                Throttle_Data.data = msg->data.at(1);
            }
            else{
                Throttle_Data.data = 15;
            }
            //Throttle_Data.data = msg->data.at(1);
            Pedal_throttle_pub.publish(Throttle_Data);
        //}
        //last_brake = msg->data.at(0);
        //last_throttle = msg->data.at(1);
}

//方向盘回调函数
void SteerWheel_Data::Steer_Callback(const std_msgs::Float32MultiArray::ConstPtr& msg){
        std_msgs::Float32MultiArray steerwheel_Data;
        //判断数据是否有变化
        //if(last_angle != msg->data.at(1)){
            double diftime = msg->data.at(0) - time;
            double difangel = msg->data.at(1) - last_angle;
            steerwheel_Data.data.push_back(msg->data.at(1));
            steerwheel_Data.data.push_back(Speed(diftime, difangel));
            std::cout << steerwheel_Data.data.at(0) << std::endl;
            //将结果发布到控制节点
            SteerWheel_Steer_pub.publish(steerwheel_Data);
        //}
        time = msg->data.at(0);
        //last_angle = msg->data.at(1);
}

//档位回调函数
void SteerWheel_Data::Gear_Callback(const std_msgs::Int32::ConstPtr& msg){
        std_msgs::Int32 gear;
        //std::cout << "hello " << msg->data << std::endl;
        //ROS_INFO("Gear数据：%d",msg->data);
        if(Chioce_Gear(msg->data)){
            gear.data = last_Gear;
            //将结果发布到控制节点
            SteerWheel_Gear_pub.publish(gear);
        }
}

//计算档位并判断档位是否发生变化
bool SteerWheel_Data::Chioce_Gear(int usb_data){
    if(usb_data != 8){
        int current_gear;
        switch(usb_data){
            case 72: current_gear = 0; break;
            case 136: current_gear = 1; break;
            case 40: current_gear = 2; break;
            case 24: current_gear = 3; break;
        }
        //if(last_Gear != current_gear){
            last_Gear = current_gear;
            //return true;
        //}
        // else{
        //     return false;
        // }
    }
    return true;
    // else{
    //     return false;
    // }
}

//求方向盘的转速
float SteerWheel_Data::Speed(double diftime, double difangel){
    float speed = fabs(difangel)/diftime;
    return speed;
}
