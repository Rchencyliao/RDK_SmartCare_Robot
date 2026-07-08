
#ifndef __WHEELTEC_ROBOT_H_
#define __WHEELTEC_ROBOT_H_

#include <iostream>
#include <string.h>
#include <string>
#include <iostream>
#include <math.h>
#include <stdlib.h>
#include <unistd.h>

#include "rclcpp/rclcpp.hpp"
#include <rcl/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <stdbool.h>

#include <sys/types.h>

#include <serial/serial.h>


#include <tf2_ros/transform_broadcaster.h>
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "std_msgs/msg/string.hpp"
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/bool.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include "wheeltec_robot_msg/msg/data.hpp"
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include <std_msgs/msg/int8.hpp>

using namespace std;

#define RESET   string("\033[0m")
#define RED     "\033[31m"
#define GREEN   "\033[32m"
#define YELLOW  "\033[33m"
#define BLUE    "\033[34m"
#define PURPLE  "\033[35m"
#define CYAN    "\033[36m"

//Macro definition
//宏定义
#define SEND_DATA_CHECK   1          //Send data check flag bits //发送数据校验标志位
#define READ_DATA_CHECK   0          //Receive data to check flag bits //接收数据校验标志位
#define FRAME_HEADER      0X7B       //Frame head //帧头
#define FRAME_TAIL        0X7D       //Frame tail //帧尾
#define RECEIVE_DATA_SIZE 24         //The length of the data sent by the lower computer //下位机发送过来的数据的长度
#define SEND_DATA_SIZE    11         //The length of data sent by ROS to the lower machine //ROS向下位机发送的数据的长度
#define PI                3.1415926f //PI //圆周率

//Relative to the range set by the IMU gyroscope, the range is ±500°, corresponding data range is ±32768
//The gyroscope raw data is converted in radian (rad) units, 1/65.5/57.30=0.00026644
#define GYROSCOPE_RATIO   0.00026644f
//Relates to the range set by the IMU accelerometer, range is ±2g, corresponding data range is ±32768
//Accelerometer original data conversion bit m/s^2 units, 32768/2g=32768/19.6=1671.84
#define ACCEl_RATIO       1671.84f

//Covariance matrix for speedometer topic data for robt_pose_ekf feature pack
const double odom_pose_covariance[36]   = {1e-3,    0,    0,   0,   0,    0,
                                              0, 1e-3,    0,   0,   0,    0,
                                              0,    0,  1e6,   0,   0,    0,
                                              0,    0,    0, 1e6,   0,    0,
                                              0,    0,    0,   0, 1e6,    0,
                                              0,    0,    0,   0,   0,  1e9 };

const double odom_pose_covariance2[36]  = {1e-9,    0,    0,   0,   0,    0,
                                              0, 1e-3, 1e-9,   0,   0,    0,
                                              0,    0,  1e6,   0,   0,    0,
                                              0,    0,    0, 1e6,   0,    0,
                                              0,    0,    0,   0, 1e6,    0,
                                              0,    0,    0,   0,   0, 1e-9 };

const double odom_twist_covariance[36]  = {1e-3,    0,    0,   0,   0,    0,
                                              0, 1e-3,    0,   0,   0,    0,
                                              0,    0,  1e6,   0,   0,    0,
                                              0,    0,    0, 1e6,   0,    0,
                                              0,    0,    0,   0, 1e6,    0,
                                              0,    0,    0,   0,   0,  1e9 };

const double odom_twist_covariance2[36] = {1e-9,    0,    0,   0,   0,    0,
                                              0, 1e-3, 1e-9,   0,   0,    0,
                                              0,    0,  1e6,   0,   0,    0,
                                              0,    0,    0, 1e6,   0,    0,
                                              0,    0,    0,   0, 1e6,    0,
                                              0,    0,    0,   0,   0, 1e-9 };

//Data structure for speed and position
typedef struct __Vel_Pos_Data_
{
    float X;
    float Y;
    float Z;
}Vel_Pos_Data;

//IMU data structure
typedef struct __MPU6050_DATA_
{
    short accele_x_data;
    short accele_y_data;
    short accele_z_data;
    short gyros_x_data;
    short gyros_y_data;
    short gyros_z_data;

}MPU6050_DATA;

//The structure of the ROS to send data to the down machine
typedef struct _SEND_DATA_
{
        uint8_t tx[SEND_DATA_SIZE];
        float X_speed;
        float Y_speed;
        float Z_speed;
        unsigned char Frame_Tail;
}SEND_DATA;

//The structure in which the lower computer sends data to the ROS
typedef struct _RECEIVE_DATA_
{
        uint8_t rx[RECEIVE_DATA_SIZE];
        uint8_t Flag_Stop;
        unsigned char Frame_Header;
        float X_speed;
        float Y_speed;
        float Z_speed;
        float Power_Voltage;
        unsigned char Frame_Tail;
}RECEIVE_DATA;

//The robot chassis class
class turn_on_robot : public rclcpp::Node
{
    public:
        turn_on_robot();
        ~turn_on_robot();
        void Control();
        serial::Serial Stm32_Serial;
    private:
        rclcpp::Time _Now, _Last_Time;
        float Sampling_Time;

        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr Cmd_Vel_Sub;

        //Initialize the topic publisher
        rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher;
        rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr voltage_publisher;
        rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher;

        //底盘安全等级设置
        rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr Security_Sub;
        //灯带设置
        rclcpp::Subscription<std_msgs::msg::UInt8MultiArray>::SharedPtr SetRgb_Sub;
        //蜂鸣器控制
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr Buzzer_Sub;

        void Cmd_Vel_Callback(const geometry_msgs::msg::Twist::SharedPtr twist_aux);
        void Security_Callback(const std_msgs::msg::Int8 &Security_Flag);
        void Set_LightRgb_Callback(const std_msgs::msg::UInt8MultiArray::SharedPtr msg);
        void Buzzer_Callback(const std_msgs::msg::Bool::SharedPtr msg);

        void Publish_Odom();
        void Publish_ImuSensor();
        void Publish_Voltage();

        bool Get_Sensor_Data_New();
        unsigned char Check_Sum(unsigned char Count_Number,unsigned char mode);
        short IMU_Trans(uint8_t Data_High,uint8_t Data_Low);
        float Odom_Trans(uint8_t Data_High,uint8_t Data_Low);

        string car_mode;
        string usart_port_name, robot_frame_id, gyro_frame_id, odom_frame_id;
        string cmd_vel;
        int serial_baud_rate;
        RECEIVE_DATA Receive_Data;
        SEND_DATA Send_Data;
        Vel_Pos_Data Robot_Pos;
        Vel_Pos_Data Robot_Vel;
        MPU6050_DATA Mpu6050_Data;

        float Power_voltage;
        float odom_x_scale,odom_y_scale,odom_z_scale_positive,odom_z_scale_negative;
        float cmd_angular_scale;
};
#endif
