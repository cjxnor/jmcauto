#include "ros/ros.h"
#include <iostream> 
#include "controltransmit.h"
using namespace std;

//typedef message_filters::sync_policies::ApproximateTime<std_msgs::Float64MultiArray, std_msgs::Float64MultiArray, std_msgs::Int32>  MySyncPolicy;
#define PORT                 8000
//#define IP_Address       "192.168.43.168"
//#define IP_Address     "192.168.0.100"
#define IP_Address     "10.89.82.248"

int main(int argc, char** argv){
    ros::init(argc, argv, "Control_Transmit");
    Control_Transmit control_transmit;
    control_transmit.UDP_connect(IP_Address, PORT);
    control_transmit.Pub_And_Sub();
    //tcp_steer.Read();
    while(ros::ok()){
        control_transmit.Data_Clean();
        control_transmit.Read();
        ros::spinOnce();
        //if(tcp_steer.Back_Remote_ok()){
            //判断是否有数据
            int size = control_transmit.Proto_Serialize();
            cout << "zijie:" << size << endl;
            if(size > 0){
                control_transmit.Add_Stamp();
                int Size = control_transmit.Proto_Serialize();
                control_transmit.Write(Size);
            }
            //tcp_steer.Write(Size);
        //}
    }
    //close(fd);
    return 0;
}
