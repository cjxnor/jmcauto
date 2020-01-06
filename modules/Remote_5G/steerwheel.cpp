
#include "ros/ros.h"
#include "std_msgs/Int32.h"
#include "std_msgs/Bool.h"
#include "std_msgs/Int32MultiArray.h"
#include "std_msgs/Float32MultiArray.h"
#include "std_msgs/Float32.h"
#include "libusb-1.0/libusb.h"
#include <iostream> 
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <stdarg.h>
#include "steerwheel.h"
using namespace std;


#define USB_VID                  0x046d          //USB设备的产商ID
#define USB_PID                  0xc260          //USB设备的产品ID
#define endpoint_in              0x84            //USB设备的输入端口
#define Angle_Rate               0.0137           //方向盘转角率
#define SteerWheel_Init_data     32768           //方向盘初始值
#define Pedal_Max                65535           //脚踏板高/低位最大值

SteerWheel::SteerWheel(){
        Status = false;
}

//打开USB设备
void SteerWheel::Open_USB(){
        libusb_context *context;
        //unsigned char report_buffer[64] = {0};
        int ret = libusb_init(&context);
        if(ret != LIBUSB_SUCCESS){ 
                cout << "init failure" << endl;
        }
        handle = libusb_open_device_with_vid_pid(context, USB_VID, USB_PID);
        if(libusb_kernel_driver_active(handle, 0) == 1)                //查看当前的接口是否被占用
        {
                cout << "接口被占用" << endl;
                if(libusb_detach_kernel_driver(handle, 0) == 0)        //被占用则解除
                {
                        cout << "解除接口占用" << endl;
                }
        }
        int error = libusb_claim_interface(handle, 0);
        if(error < 0){
                cout << "接口申请失败" << endl;
        }
}

//发布和订阅消息
void SteerWheel::Pub_And_Sub(){
        SteerWheel_pub_Stop_Tele_Reset = n.advertise<std_msgs::Int32MultiArray>("Stop_Tele", 1000);
        //SteerWheel_pub = n.advertise<std_msgs::Bool>("No_Data", 1000);
        SteerWheel_pub_Steer = n.advertise<std_msgs::Float32>("SteerWheel_steer", 1000);
        SteerWheel_pub_Pedal = n.advertise<std_msgs::Float32>("SteerWheel_Pedal", 1000);
        SteerWheel_pub_Gear = n.advertise<std_msgs::Int32>("SteerWheel_gear", 1000);
        Tele_Control_sub = n.subscribe("tele_result", 1000, &SteerWheel::tele_result_Callback, this);
}

//打印USB原始数据
void SteerWheel::display_buffer_hex(unsigned char *buffer, unsigned size){
        unsigned i, j, k;
        for (i=0; i<size; i+=16) {
                printf("\n  %08x  ", i);
                for(j=0,k=0; k<16; j++,k++) {
                        if (i+j < size) {
                                printf("%02x", buffer[i+j]);
                        } else {
                                printf("  ");
                        }
                        printf(" ");
                }
                printf(" ");
                for(j=0,k=0; k<16; j++,k++) {
                        if (i+j < size) {
                                if ((buffer[i+j] < 32) || (buffer[i+j] > 126)) {
                                        printf(".");
                                } else {
                                        printf("%c", buffer[i+j]);
                                }
                        }
                }
        }
        printf("\n" );
}

//读取USB数据
int SteerWheel::Read_SteerWheel_data(unsigned char *report_buffer){
        int size = 0;
        int r = libusb_bulk_transfer(handle, endpoint_in, report_buffer, 64, &size, 500);
        return r;
}

//发布急停或申请消息
void SteerWheel::Publish_Stop_Tele_Reset(int &stop, int &tele, int &reset){
        std_msgs::Int32MultiArray stop_tele_reset;
        stop_tele_reset.data.push_back(stop);
        stop_tele_reset.data.push_back(tele);
        stop_tele_reset.data.push_back(reset);
        SteerWheel_pub_Stop_Tele_Reset.publish(stop_tele_reset);
}

//发布方向盘角度消息
void SteerWheel::Publish_Steer(int High, int Low, double time){
        std_msgs::Float32MultiArray SteerAngel;
        SteerAngel.data.push_back(time);
        SteerAngel.data.push_back(Angel_Covert(High,Low));
        SteerWheel_pub_Steer.publish(SteerAngel);
}

//发布脚踏板百分比消息
void SteerWheel::Publish_Pedal(int High_brake, int Low_brake, int High_throttle, int Low_throttle){
        std_msgs::Float32MultiArray Pedal_percent;
        Pedal_percent.data.push_back(Pedal_Covert(High_brake, Low_brake));
        Pedal_percent.data.push_back(Pedal_Covert(High_throttle, Low_throttle));
        SteerWheel_pub_Pedal.publish(Pedal_percent);
}    

//发布档位消息
void SteerWheel::Publish_Gear(int gear){
        std_msgs::Int32 Gear;
        //cout << gear << endl;
        Gear.data = gear;
        SteerWheel_pub_Gear.publish(Gear);
} 

//定时发布数据
// void SteerWheel::Publish_No_Data(){
//         std_msgs::Bool temp;
//         cout << "fabu" << endl;
//         temp.data = true;
//         SteerWheel_pub.publish(temp);
// } 

//高位合并成低位
int SteerWheel::High_To_Low(int High, int Low){
        return High*16*16 + Low;
}  

//踏板百分比转换
float SteerWheel::Pedal_Covert(int High, int Low){
        int total = High_To_Low(High, Low);
        return floor(((Pedal_Max - (double) total)/Pedal_Max)*100);
}

//方向盘弧度转换
float SteerWheel::Angel_Covert(int High, int Low){
        int total = High_To_Low(High, Low);
        //return floor(((((SteerWheel_Init_data - total) * Angle_Rate)/15)/57.3) * 1000.000f + 0.5)/1000.000f;  //计算弧度并保留三位小数
        return (((SteerWheel_Init_data - total) * Angle_Rate)/450)*100;
}

void SteerWheel::tele_result_Callback(const std_msgs::Bool& msg){
        Status = msg.data;
        if(Status){
                cout << "远程模式开启" << endl;
        }
        else if(!Status){
                cout << "远程模式关闭" << endl;
                std_msgs::Int32 gear;
                gear.data = 0;
                SteerWheel_pub_Gear.publish(gear);
        }
}
