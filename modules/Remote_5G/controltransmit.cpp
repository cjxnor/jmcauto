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
#include "controltransmit.h"
#include <chrono>
using namespace std;

#define _GLIBCXX_USE_CXX11_ABI 0

//初始化
Control_Transmit::Control_Transmit(){
        count = 0;
        Result.data = false;
        Remote_ok = false;
}

//建立TCP连接
void Control_Transmit::UDP_connect(const char *IP_Address, int PORT){
        socket_fd = socket(AF_INET, SOCK_DGRAM, 0);
        //socket_fd = socket(AF_INET, SOCK_STREAM, 0);
        if(socket_fd < 0){
            cout << "socket创建失败" << endl;
            exit(1);
        }
        addr.sin_family = AF_INET;
        addr.sin_port = htons(PORT);
        addr.sin_addr.s_addr = inet_addr(IP_Address);
        int res = bind(socket_fd, (struct sockaddr*)&addr, sizeof(addr));
        if(res < 0){
            cout << "bind创建失败" << endl;
            exit(1);
        }
        cout << "bind ok 等待客户端的连接" << endl;
        len = sizeof(addr);
        // listen(socket_fd, 30);
        //len = sizeof(client);
        // fd = accept(socket_fd, (struct sockaddr*)&client, &len);
        // if(fd < 0){
        //     cout << "accept错误" << endl;
        //     exit(1);
        // }
        // cout << "连接成功" << endl;
}

//发布和订阅消息
void Control_Transmit::Pub_And_Sub(){
    //Qt_pub = n.advertise<jmc_auto::canbus::Vehicle_Chassis>("QT_data", 1000);
    tele_result_pub = n.advertise<std_msgs::Bool>("tele_result", 1000);
    stop_tele_sub = n.subscribe("Stop_Tele", 1000, &Control_Transmit::Control_Callback, this);
    Steer_sub = n.subscribe("SteerWheel_steer", 1000, &Control_Transmit::Steer_Callback, this);
    //No_Data_sub = n.subscribe("No_Data", 1000, &Control_Transmit::No_Data_Callback, this);
    Pedal_brake_sub = n.subscribe("SteerWheel_brake", 1000, &Control_Transmit::brake_Callback, this);
    Pedal_throttle_sub = n.subscribe("SteerWheel_throttle", 1000, &Control_Transmit::throttle_Callback, this);
    Gear_sub = n.subscribe("SteerWheel_gear", 1000, &Control_Transmit::Gear_Callback, this);
}

//控制模块回调函数
void Control_Transmit::Control_Callback(const std_msgs::Int32MultiArray::ConstPtr &msg){
    if(msg->data.at(0) == 1){
            bool stop_ok = false;
            control_data.set_emergency_stop(true);
            int Size = control_data.ByteSize();
            control_data.SerializeToArray(Buf,Size);
            while(!stop_ok){
                Write(Size);
                //确认急停完成
                Read();
                if(vehicle_data.speed_mps() <= 0.01){
                    cout << "急停完成" << endl;
                    stop_ok = true;
                }
            }
            if(Remote_ok){
                Result.data = false;
                tele_result_pub.publish(Result);
            }
    }
    else if(msg->data.at(1) == 1){
        //cout << "shenqing" << endl;
        //cout << "remote" << Remote_ok << endl;
        if(!Remote_ok){
            if(vehicle_data.speed_mps() > 0.01){
                Stop_Apply();
                Remote_Apply();
            }
            else{
                Remote_Apply();
            }
        }
        else if(Remote_ok){
            if(vehicle_data.speed_mps() > 0.01){
                cout << "请先停车" << endl;
            }
            else if(vehicle_data.speed_mps() < 0.01){
                Stop_Apply();
                Result.data = false;
                tele_result_pub.publish(Result);
            }
        }
    }
    else if(msg->data.at(2) == 32){
        //if(vehicle_data.driving_mode() == jmc_auto::canbus::EMERGENCY_MODE){
            Reset_Apply();
        //}
    }
}

//接收无数据的回调函数
// void Control_Transmit::No_Data_Callback(const std_msgs::Bool &msg){
//     if(msg.data){
//         control_data.set_stamp(ros::Time::now().toSec());
//     }
// }

//接收方向盘数据的回调函数
void Control_Transmit::Steer_Callback(const std_msgs::Float32MultiArray::ConstPtr &msg){
    if(Remote_ok){
        //cout << "方向盘" << endl;
        control_data.set_steerwheel_angle(msg->data.at(0));
        //control_data.set_steerwheel_speed(msg->data.at(1));
    }
}

//接收刹车数据
void Control_Transmit::brake_Callback(const std_msgs::Float32 &msg){
    if(Remote_ok){
        //cout << "刹车" << endl;
        control_data.set_pedal_brake_percent(msg.data);
    }
}

//接收油门数据
void Control_Transmit::throttle_Callback(const std_msgs::Float32 &msg){
    if(Remote_ok){
        control_data.set_pedal_throttle_percent(msg.data);
    }
}

//接收档位数据
void Control_Transmit::Gear_Callback(const std_msgs::Int32::ConstPtr &msg){
    if(Remote_ok){
        switch(msg->data){
        case 0 : control_data.set_gear_data(jmc_auto::remote::GEAR_NEUTRAL); break;
        case 1 : control_data.set_gear_data(jmc_auto::remote::GEAR_DRIVE); break;
        case 2 : control_data.set_gear_data(jmc_auto::remote::GEAR_REVERSE); break;
        case 3 : control_data.set_gear_data(jmc_auto::remote::GEAR_PARKING); break;
        default: break;
        }
    }
}

//发布数据
void Control_Transmit::Write(int Size){
    // if(control_data.has_emergency_stop()){
    //     cout << "急停" << endl;
    // }
    // if(control_data.has_steerwheel_angle()){
    //     cout << "方向：" << control_data.steerwheel_angle() << endl;
    // }
    // if(control_data.has_pedal_brake_percent()){
    //     cout << "刹车：" << control_data.pedal_brake_percent() << endl;
    // }
    // if(control_data.has_gear_data()){
    //     cout << "档位: " << control_data.gear_data() << endl;
    // }
    // if(control_data.has_stamp()){
    //     cout << "shijian" << control_data.stamp() << endl;
    // }
    cout << getCurrentSystemTime() << ": " << control_data.ShortDebugString() << endl;

    //添加报头
    // char* Buf_data = new char[2+Size];
    // Buf_data[0] = '0xAA';
    // Buf_data[1] = (char)(Size + '0');
    // strcat(Buf_data, Buf);
    //int ret = send(fd, Buf_data, sizeof(Buf_data),0);
    int ret = sendto(socket_fd, Buf, Size, 0, (struct sockaddr*)&client,(socklen_t) sizeof(client));
    if(ret < 0){
        cout << "发送失败" << endl;
    }
}

//读取数据
void Control_Transmit::Read(){
    int ret_1 = recvfrom(socket_fd, buffer, sizeof(buffer),0,(struct sockaddr*)&client,(socklen_t*)&len);
    //cout << "ret_1" << ret_1 << endl;
    if(ret_1 > 0){
        //count = 0;
        vehicle_data.ParseFromArray(buffer,ret_1);
        //Qt_pub.publish(vehicle_data);
        cout << getCurrentSystemTime() << ": " << "model->";
        switch(vehicle_data.driving_mode()){
            case 0: cout << "手动 "; break;
            case 1: cout << "自动 "; break;
            case 3: cout << "停止 "; break;
            case 4: cout << "紧急 "; break;
            case 5: cout << "远程 "; break;
        }
        cout << "速度->" << vehicle_data.speed_mps() << " 档位->";
        switch(vehicle_data.gear_location()){
            case 0: cout << "空档 "; break;
            case 1: cout << "前进 "; break;
            case 2: cout << "后退 "; break;
            case 3: cout << "驻车 "; break;
        }
        cout << "error：" << vehicle_data.error_code() << endl;
        if(vehicle_data.driving_mode() == jmc_auto::canbus::REMOTE_MODE){
            Remote_ok = true;
        }
        else{
            Remote_ok = false;
            if(Result.data){
                Result.data = false;
                tele_result_pub.publish(Result);
            }
        }
    }
    // else{
    //     count++;
    //     cout << "接收失败" << endl;
    //     if(count > 20){
    //         Remote_ok = false;
    //         cout << "通信断开，请重新连接" << endl;
    //         if((fd = accept(socket_fd, (struct sockaddr*)&client, &len)) == -1){
    //             cout << "accept错误" << endl;
    //             exit(1);
    //         }
    //         else{
    //             cout << "连接成功" << endl;
    //         }
    //     }
    // }
}

//proto序列化
int Control_Transmit::Proto_Serialize(){
    int Size = control_data.ByteSize();
    control_data.SerializeToArray(Buf,Size);
    return Size;
}

//切换远程模式
void Control_Transmit::Remote_Apply(){
    control_data.set_mode_apply(jmc_auto::remote::REMOTE_MODE);
    int Size = Proto_Serialize();
    while(!Remote_ok){
        Write(Size);
        Read();
    }
    Result.data = true;
    tele_result_pub.publish(Result);
}

//切换暂停状态
void Control_Transmit::Stop_Apply(){
    control_data.set_mode_apply(jmc_auto::remote::STOP_MODE);
    int Size = Proto_Serialize();
    while(vehicle_data.speed_mps() > 0.01){
        Write(Size);
        Read();
    }
}

//重置状态
void Control_Transmit::Reset_Apply(){
    cout << "Reset"<< endl;
    control_data.set_mode_apply(jmc_auto::remote::COMPLETE_MANUAL);
    int Size = Proto_Serialize();
    while(vehicle_data.driving_mode() != jmc_auto::canbus::COMPLETE_MANUAL){
        Write(Size);
        Read();
    }
}

//获取当前系统时间
string Control_Transmit::getCurrentSystemTime()
{
	auto tt = chrono::system_clock::to_time_t
		(chrono::system_clock::now());
	struct tm* ptm = localtime(&tt);
	char date[60] = { 0 };
	sprintf(date, "%d-%02d-%02d-%02d.%02d.%02d",
		(int)ptm->tm_year + 1900, (int)ptm->tm_mon + 1, (int)ptm->tm_mday,
		(int)ptm->tm_hour, (int)ptm->tm_min, (int)ptm->tm_sec);
	return string(date);
}
