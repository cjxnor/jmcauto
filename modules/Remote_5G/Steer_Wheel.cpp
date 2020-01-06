//#include "ros/ros.h"
#include "ros/ros.h"
#include <iostream> 
#include "steerwheel.h"
using namespace std;

int main(int argc, char **argv)
{
        ros::init(argc, argv, "SteerWheel");
        SteerWheel steerwheel;
        steerwheel.Open_USB();
        steerwheel.Pub_And_Sub();
        unsigned char report_buffer[64] = {0};
        while (ros::ok())
        {
                int r = steerwheel.Read_SteerWheel_data(report_buffer);
                //std::cout << r << std::endl;
                // if(r < 0){
                //         steerwheel.Publish_No_Data();
                // }
                // else{
                        steerwheel.display_buffer_hex(report_buffer,64);
                        int Stop = report_buffer[54];
                        int Tele_Control = report_buffer[7];
                        int Reset_Control = report_buffer[6];
                        if(Stop || Tele_Control || Reset_Control){
                                if(Stop == 1){
                                        steerwheel.set_Status(false);
                                }
                                steerwheel.Publish_Stop_Tele_Reset(Stop, Tele_Control, Reset_Control);
                        }
                        cout << steerwheel.back_Status() << endl;
                        if(steerwheel.back_Status()){
                                double time = ros::Time::now().toSec();
                                steerwheel.Publish_Steer(report_buffer[44], report_buffer[43], time);
                                steerwheel.Publish_Pedal(report_buffer[48], report_buffer[47], report_buffer[46], report_buffer[45]);
                                steerwheel.Publish_Gear(report_buffer[5]); 
                        }
                //}
                ros::spinOnce();
        }
        //libusb_exit(context);
        return 0;
}
