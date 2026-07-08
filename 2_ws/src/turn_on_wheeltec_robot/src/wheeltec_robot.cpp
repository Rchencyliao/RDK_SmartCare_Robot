/**
 * @file wheeltec_robot.cpp
 * @brief 机器人控制主文件，实现底盘控制、传感器数据处理功能
 * @date January 28, 2021
 * @version 1.0
 * @author WheelTec
 *
 * 该文件是机器人控制的核心实现，包含以下功能：
 * 1. 串口通信与下位机数据交互
 * 2. IMU数据处理与姿态解算
 * 3. 里程计数据计算与发布
 * 4. 各种ROS话题的发布与订阅
 */

#include "turn_on_wheeltec_robot/wheeltec_robot.h"
#include "turn_on_wheeltec_robot/Quaternion_Solution.h"
#include "wheeltec_robot_msg/msg/data.hpp"

using std::placeholders::_1;
using namespace std;
rclcpp::Node::SharedPtr node_handle = nullptr;

//底盘安全等级设置位
bool SecurityPLY = 0;

/**************************************
Date: January 28, 2021
Function: The main function, ROS initialization, creates the Robot_control object through the Turn_on_robot class and automatically calls the constructor initialization
功能: 主函数，ROS初始化，通过turn_on_robot类创建Robot_control对象并自动调用构造函数初始化
***************************************/
int main(int argc, char** argv)
{
  rclcpp::init(argc, argv); //ROS初始化 并设置节点名称
  turn_on_robot Robot_Control; //实例化一个对象
  Robot_Control.Control(); //循环执行数据采集和发布话题等操作
  return 0;
}

/**************************************
Date: January 28, 2021
Function: Data conversion function
功能: 数据转换函数
***************************************/
/**
 * @brief IMU数据转换函数
 * @param Data_High 数据高8位
 * @param Data_Low 数据低8位
 * @return 转换后的16位短整型数据
 * 功能：将两个8位数据合并为一个16位短整型数据
 */
short turn_on_robot::IMU_Trans(uint8_t Data_High,uint8_t Data_Low)
{
  short transition_16;
  transition_16 = 0;
  transition_16 |=  Data_High<<8;   //将高8位移到高位
  transition_16 |=  Data_Low;       //将低8位保持在低位
  return transition_16;             //返回合并后的16位数据
}

/**
 * @brief 里程计数据转换函数
 * @param Data_High 数据高8位
 * @param Data_Low 数据低8位
 * @return 转换后的浮点型数据
 * 功能：将两个8位数据合并为一个16位短整型，然后转换为浮点型并进行单位换算
 */
float turn_on_robot::Odom_Trans(uint8_t Data_High,uint8_t Data_Low)
{
  float data_return;
  short transition_16;
  transition_16 = 0;
  transition_16 |=  Data_High<<8;  //获取数据的高8位
  transition_16 |=  Data_Low;      //获取数据的低8位
  data_return   =  (transition_16 / 1000)+(transition_16 % 1000)*0.001; // 速度单位从mm/s转换为m/s
  return data_return;
}

/**
 * @brief 设置灯带颜色的回调函数
 * @param msg 包含RGB颜色数据的消息
 * 功能：接收RGB颜色数据，设置灯带颜色并通过串口发送给下位机
 */
void turn_on_robot::Set_LightRgb_Callback(const std_msgs::msg::UInt8MultiArray::SharedPtr msg)
{
    // 检查数据长度是否为 4
    if (msg->data.size() != 4) {
      RCLCPP_ERROR(this->get_logger(), "Data length error. It must be 4. Got %zu elements.", msg->data.size());
      return;
    }

  // 解析数据：索引 0 为 bool (0 或 1)，索引 1-3 为 uint8
  uint8_t en_flag = (msg->data[0] == 1); // 使能标志位
  uint8_t r = msg->data[1]; // 红色分量
  uint8_t g = msg->data[2]; // 绿色分量
  uint8_t b = msg->data[3]; // 蓝色分量

  // 构建发送数据包
  Send_Data.tx[0] = FRAME_HEADER;           // 帧头
  Send_Data.tx[1] = 04;                     // 04代表本帧的功能为设置灯带
  Send_Data.tx[2] = en_flag;                // 设置使能位
  Send_Data.tx[3] = r;                      // 红色值
  Send_Data.tx[4] = g;                      // 绿色值
  Send_Data.tx[5] = b;                      // 蓝色值
  Send_Data.tx[6] = 0; Send_Data.tx[7] = 0; Send_Data.tx[8] = 0; // 预留位
  Send_Data.tx[9] = Check_Sum(9, SEND_DATA_CHECK); // BCC校验位
  Send_Data.tx[10] = FRAME_TAIL;            // 帧尾0X7D

  try
  {
    Stm32_Serial.write(Send_Data.tx, sizeof(Send_Data.tx)); // 通过串口向下位机发送数据
  }
  catch (serial::IOException& e)
  {
    RCLCPP_ERROR(this->get_logger(), ("Unable to send data through serial port")); // 如果发送数据失败，打印错误信息
  }
}

/**************************************
Date: January 28, 2021
Function: The speed topic subscription Callback function, according to the subscribed instructions through the serial port command control of the lower computer
功能: 速度话题订阅回调函数Callback，根据订阅的指令通过串口发指令控制下位机
***************************************/
/**
 * @brief 蜂鸣器控制回调函数
 * @param msg true=响 false=停
 * 功能：通过串口发送指令控制STM32蜂鸣器
 */
void turn_on_robot::Buzzer_Callback(const std_msgs::msg::Bool::SharedPtr msg)
{
  // 构建发送数据包
  Send_Data.tx[0] = FRAME_HEADER;           // 帧头0X7B
  Send_Data.tx[1] = 05;                     // 05代表本帧的功能为设置蜂鸣器
  Send_Data.tx[2] = msg->data ? 1 : 0;      // 蜂鸣器开关
  Send_Data.tx[3] = 0; Send_Data.tx[4] = 0;
  Send_Data.tx[5] = 0; Send_Data.tx[6] = 0;
  Send_Data.tx[7] = 0; Send_Data.tx[8] = 0;
  Send_Data.tx[9] = Check_Sum(9, SEND_DATA_CHECK); // BCC校验位
  Send_Data.tx[10] = FRAME_TAIL;            // 帧尾0X7D

  try
  {
    Stm32_Serial.write(Send_Data.tx, sizeof(Send_Data.tx)); // 通过串口向下位机发送数据
  }
  catch (serial::IOException& e)
  {
    RCLCPP_ERROR(this->get_logger(), ("Unable to send data through serial port"));
  }
}

/**
 * @brief 速度话题订阅回调函数
 * @param ori_twist_aux 原始速度指令消息
 * 功能：接收速度指令，通过串口发送给下位机
 */
void turn_on_robot::Cmd_Vel_Callback(const geometry_msgs::msg::Twist::SharedPtr ori_twist_aux)
{
  short  transition;  //中间变量

  // 构建发送数据包
  Send_Data.tx[0] = FRAME_HEADER; // 帧头0X7B
  Send_Data.tx[1] = 0;            // 预留位
  Send_Data.tx[2] = SecurityPLY;  // 安全等级标志位

  geometry_msgs::msg::Twist cmd_twist = *ori_twist_aux;

  // 机器人x轴的目标线速度
  transition = 0;
  transition = cmd_twist.linear.x * 1000; // 将浮点数放大一千倍，简化传输
  Send_Data.tx[4] = transition;     // 取数据的低8位
  Send_Data.tx[3] = transition >> 8;  // 取数据的高8位

  // 机器人y轴的目标线速度
  transition = 0;
  transition = cmd_twist.linear.y * 1000;
  Send_Data.tx[6] = transition;
  Send_Data.tx[5] = transition >> 8;

  // 机器人z轴的目标角速度
  transition = 0;
  transition = cmd_twist.angular.z * cmd_angular_scale * 1000;
  Send_Data.tx[8] = transition;
  Send_Data.tx[7] = transition >> 8;

  // 计算BCC校验位
  Send_Data.tx[9] = Check_Sum(9, SEND_DATA_CHECK); // BCC校验位
  Send_Data.tx[10] = FRAME_TAIL; // 帧尾0X7D

  try
  {
    Stm32_Serial.write(Send_Data.tx, sizeof(Send_Data.tx)); // 通过串口向下位机发送数据
  }
  catch (serial::IOException& e)
  {
    RCLCPP_ERROR(this->get_logger(), ("Unable to send data through serial port")); // 如果发送数据失败，打印错误信息
  }
}
/**************************************
Date: January 28, 2021
Function: Publish the IMU data topic
功能: 发布IMU数据话题
***************************************/
/**
 * @brief 发布IMU数据话题
 * 功能：将IMU传感器数据发布到ROS话题，包括姿态、角速度和线性加速度
 */
void turn_on_robot::Publish_ImuSensor()
{
  sensor_msgs::msg::Imu Imu_Data_Pub; // 实例化IMU话题数据
  Imu_Data_Pub.header.stamp = rclcpp::Node::now(); // 设置时间戳
  Imu_Data_Pub.header.frame_id = gyro_frame_id; // IMU对应TF坐标，使用robot_pose_ekf功能包需要设置此项

  // 四元数表达三轴姿态
  Imu_Data_Pub.orientation.x = Mpu6050.orientation.x;
  Imu_Data_Pub.orientation.y = Mpu6050.orientation.y;
  Imu_Data_Pub.orientation.z = Mpu6050.orientation.z;
  Imu_Data_Pub.orientation.w = Mpu6050.orientation.w;

  // 三轴姿态协方差矩阵
  Imu_Data_Pub.orientation_covariance[0] = 1e6;
  Imu_Data_Pub.orientation_covariance[4] = 1e6;
  Imu_Data_Pub.orientation_covariance[8] = 1e-6; // 仅Z轴姿态可信

  // 三轴角速度
  Imu_Data_Pub.angular_velocity.x = Mpu6050.angular_velocity.x;
  Imu_Data_Pub.angular_velocity.y = Mpu6050.angular_velocity.y;
  Imu_Data_Pub.angular_velocity.z = Mpu6050.angular_velocity.z;

  // 三轴角速度协方差矩阵
  Imu_Data_Pub.angular_velocity_covariance[0] = 1e6;
  Imu_Data_Pub.angular_velocity_covariance[4] = 1e6;
  Imu_Data_Pub.angular_velocity_covariance[8] = 0.01; // 仅Z轴角速度可信

  // 三轴线性加速度
  Imu_Data_Pub.linear_acceleration.x = Mpu6050.linear_acceleration.x;
  Imu_Data_Pub.linear_acceleration.y = Mpu6050.linear_acceleration.y;
  Imu_Data_Pub.linear_acceleration.z = Mpu6050.linear_acceleration.z;

  imu_publisher->publish(Imu_Data_Pub); // 发布IMU话题
}
/**************************************
Date: January 28, 2021
Function: Publish the odometer topic, Contains position, attitude, triaxial velocity, angular velocity about triaxial, TF parent-child coordinates, and covariance matrix
功能: 发布里程计话题，包含位置、姿态、三轴速度、绕三轴角速度、TF父子坐标、协方差矩阵
***************************************/
/**
 * @brief 发布里程计话题
 * 功能：将机器人的位置、姿态、速度等信息发布到ROS话题
 */
void turn_on_robot::Publish_Odom()
{
    // 把Z轴转角转换为四元数进行表达
    tf2::Quaternion q;
    q.setRPY(0, 0, Robot_Pos.Z); // 只考虑Z轴旋转
    geometry_msgs::msg::Quaternion odom_quat = tf2::toMsg(q);

    nav_msgs::msg::Odometry odom; // 实例化里程计话题数据
    odom.header.stamp = rclcpp::Node::now(); // 设置时间戳
    odom.header.frame_id = odom_frame_id; // 里程计TF父坐标

    // 位置信息
    odom.pose.pose.position.x = Robot_Pos.X; // X坐标
    odom.pose.pose.position.y = Robot_Pos.Y; // Y坐标
    odom.pose.pose.position.z = Robot_Pos.Z; // Z坐标（通常为0）
    odom.pose.pose.orientation = odom_quat; // 姿态，通过Z轴转角转换的四元数

    odom.child_frame_id = robot_frame_id; // 里程计TF子坐标

    // 速度信息
    odom.twist.twist.linear.x = Robot_Vel.X; // X方向速度
    odom.twist.twist.linear.y = Robot_Vel.Y; // Y方向速度
    odom.twist.twist.angular.z = Robot_Vel.Z; // 绕Z轴角速度

    // 协方差矩阵设置
    // 这个矩阵有两种，分别在机器人静止和运动的时候使用
    if(Robot_Vel.X == 0 && Robot_Vel.Y == 0 && Robot_Vel.Z == 0)
    {
      // 如果速度为零，说明编码器的误差会比较小，认为编码器数据更可靠
      memcpy(&odom.pose.covariance, odom_pose_covariance2, sizeof(odom_pose_covariance2));
      memcpy(&odom.twist.covariance, odom_twist_covariance2, sizeof(odom_twist_covariance2));
    }
    else
    {
      // 如果小车速度非零，考虑到运动中编码器可能带来的滑动误差，认为IMU的数据更可靠
      memcpy(&odom.pose.covariance, odom_pose_covariance, sizeof(odom_pose_covariance));
      memcpy(&odom.twist.covariance, odom_twist_covariance, sizeof(odom_twist_covariance));
    }

    odom_publisher->publish(odom); // 发布里程计话题
}
/**************************************
Date: January 28, 2021
Function: Publish voltage-related information
功能: 发布电压相关信息
***************************************/
/**
 * @brief 发布电压相关信息
 * 功能：周期性发布机器人的电池电压信息
 */
void turn_on_robot::Publish_Voltage()
{
    std_msgs::msg::Float32 voltage_msgs; // 定义电源电压发布话题的数据类型
    static float Count_Voltage_Pub = 0;

    // 每10次调用发布一次电压信息，降低发布频率
    if(Count_Voltage_Pub++ > 10)
    {
        Count_Voltage_Pub = 0;
        voltage_msgs.data = Power_voltage; // 电源供电的电压获取
        voltage_publisher->publish(voltage_msgs); // 发布电源电压话题，单位：V、伏特
    }
}

//底盘安全开启或关闭的标志位
void turn_on_robot::Security_Callback(const std_msgs::msg::Int8 &Security_Flag)
{
  SecurityPLY = Security_Flag.data;

  //新版本协议
  Send_Data.tx[0] = FRAME_HEADER; //frame head 0x7B //帧头0X7B
  Send_Data.tx[1] = 0;

  if( SecurityPLY!=0 ) Send_Data.tx[2] = 0xB1;
  else Send_Data.tx[2] = 0xB0;

  Send_Data.tx[3] = 0;Send_Data.tx[4] = 0;
  Send_Data.tx[5] = 0;Send_Data.tx[6] = 0;
  Send_Data.tx[7] = 0;Send_Data.tx[8] = 0;
  Send_Data.tx[9]=Check_Sum(9,SEND_DATA_CHECK); //For the BCC check bits, see the Check_Sum function //BCC校验位，规则参见Check_Sum函数
  Send_Data.tx[10]=FRAME_TAIL; //frame tail 0x7D //帧尾0X7D
  try
  {
    Stm32_Serial.write(Send_Data.tx,sizeof (Send_Data.tx)); //Sends data to the downloader via serial port //通过串口向下位机发送数据
  }
  catch (...)
  {
    RCLCPP_ERROR(this->get_logger(),("Unable to send data through serial port")); //If sending data fails, an error message is printed //如果发送数据失败，打印错误信息
  }

  //旧版本协议
  Send_Data.tx[0] = FRAME_HEADER; //frame head 0x7B //帧头0X7B
  Send_Data.tx[1] = 0; //set aside //预留位
  Send_Data.tx[2] = SecurityPLY; //set aside //预留位
  Send_Data.tx[3] = 0;Send_Data.tx[4] = 0;
  Send_Data.tx[5] = 0;Send_Data.tx[6] = 0;
  Send_Data.tx[7] = 0;Send_Data.tx[8] = 0;
  Send_Data.tx[9]=Check_Sum(9,SEND_DATA_CHECK); //For the BCC check bits, see the Check_Sum function //BCC校验位，规则参见Check_Sum函数
  Send_Data.tx[10]=FRAME_TAIL; //frame tail 0x7D //帧尾0X7D
  try
  {
    Stm32_Serial.write(Send_Data.tx,sizeof (Send_Data.tx)); //Sends data to the downloader via serial port //通过串口向下位机发送数据
  }
  catch (...)
  {
    RCLCPP_ERROR(this->get_logger(),("Unable to send data through serial port")); //If sending data fails, an error message is printed //如果发送数据失败，打印错误信息
  }
}


/**************************************
Date: January 28, 2021
Function: Serial port communication check function, packet n has a byte, the NTH -1 byte is the check bit, the NTH byte bit frame end.Bit XOR results from byte 1 to byte n-2 are compared with byte n-1, which is a BCC check
Input parameter: Count_Number: Check the first few bytes of the packet
功能: 串口通讯校验函数，数据包n有个字节，第n-1个字节为校验位，第n个字节位帧尾。第1个字节到第n-2个字节数据按位异或的结果与第n-1个字节对比，即为BCC校验
输入参数： Count_Number：数据包前几个字节加入校验   mode：对发送数据还是接收数据进行校验
***************************************/
unsigned char turn_on_robot::Check_Sum(unsigned char Count_Number,unsigned char mode)
{
  unsigned char check_sum=0,k;

  if(mode==0) //Receive data mode //接收数据模式
  {
   for(k=0;k<Count_Number;k++)
    {
     check_sum=check_sum^Receive_Data.rx[k]; //By bit or by bit //按位异或
     }
  }
  if(mode==1) //Send data mode //发送数据模式
  {
   for(k=0;k<Count_Number;k++)
    {
     check_sum=check_sum^Send_Data.tx[k]; //By bit or by bit //按位异或
     }
  }
  return check_sum; //Returns the bitwise XOR result //返回按位异或结果
}


/**************************************
Date: November 18, 2021
Function: Read and verify the data sent by the lower computer frame by frame through the serial port, and then convert the data into international units
功能: 通过串口读取并逐帧校验下位机发送过来的数据，然后数据转换为国际单位
***************************************/
/**
 * @brief 读取并处理串口数据
 * @return 数据读取成功返回true，失败返回false
 * 功能：通过串口读取下位机发送的数据，进行校验和解析，转换为国际单位
 */
bool turn_on_robot::Get_Sensor_Data_New()
{
  short transition_16 = 0; // 中间变量
  uint8_t check = 0, error = 1, Receive_Data_Pr[1]; // 临时变量，保存下位机数据
  static int count; // 静态变量，用于计数
  static uint8_t Last_Receive;

  // 通过串口读取下位机发送过来的数据
  Stm32_Serial.read(Receive_Data_Pr, sizeof(Receive_Data_Pr));

  // 串口数据填入数组
  Receive_Data.rx[count] = Receive_Data_Pr[0];

  // 数据的第一位是帧头0X7B
  Receive_Data.Frame_Header = Receive_Data.rx[0];
  // 数据的最后一位是帧尾0X7D
  Receive_Data.Frame_Tail = Receive_Data.rx[23];

  // 基础数据包接收(帧尾+帧头)
  if( (Last_Receive == FRAME_TAIL && Receive_Data_Pr[0] == FRAME_HEADER) ||
        count > 0 )
    count++;
  else
    count = 0;

  Last_Receive = Receive_Data_Pr[0]; // 保存本次接收到的数据

  // 基础数据包处理
  if(count == 24) // 验证数据包的长度
  {
    count = 0;  // 为串口数据重新填入数组做准备
    if(Receive_Data.Frame_Tail == FRAME_TAIL) // 验证数据包的帧尾
    {
      check = Check_Sum(22, READ_DATA_CHECK);  // BCC校验

      if(check == Receive_Data.rx[22])
      {
        error = 0;  // 异或位校验成功
      }
      if(error == 0)
      {
        // 解析速度数据
        Receive_Data.Flag_Stop = Receive_Data.rx[1]; // 预留位
        Robot_Vel.X = Odom_Trans(Receive_Data.rx[2], Receive_Data.rx[3]); // 获取运动底盘X方向速度

        Robot_Vel.Y = Odom_Trans(Receive_Data.rx[4], Receive_Data.rx[5]); // 获取运动底盘Y方向速度，Y速度仅在全向移动机器人底盘有效
        Robot_Vel.Z = Odom_Trans(Receive_Data.rx[6], Receive_Data.rx[7]); // 获取运动底盘Z方向速度

        // 解析IMU数据
        // Mpu6050仅代表IMU，不指代特定型号，既可以是MPU6050也可以是MPU9250
        Mpu6050_Data.accele_x_data = IMU_Trans(Receive_Data.rx[8], Receive_Data.rx[9]);   // 获取IMU的X轴加速度
        Mpu6050_Data.accele_y_data = IMU_Trans(Receive_Data.rx[10], Receive_Data.rx[11]); // 获取IMU的Y轴加速度
        Mpu6050_Data.accele_z_data = IMU_Trans(Receive_Data.rx[12], Receive_Data.rx[13]); // 获取IMU的Z轴加速度
        Mpu6050_Data.gyros_x_data = IMU_Trans(Receive_Data.rx[14], Receive_Data.rx[15]);  // 获取IMU的X轴角速度
        Mpu6050_Data.gyros_y_data = IMU_Trans(Receive_Data.rx[16], Receive_Data.rx[17]);  // 获取IMU的Y轴角速度
        Mpu6050_Data.gyros_z_data = IMU_Trans(Receive_Data.rx[18], Receive_Data.rx[19]);  // 获取IMU的Z轴角速度

        // 线性加速度单位转化，和STM32的IMU初始化的时候的量程有关,这里量程±2g=19.6m/s^2
        Mpu6050.linear_acceleration.x = Mpu6050_Data.accele_x_data / ACCEl_RATIO;
        Mpu6050.linear_acceleration.y = Mpu6050_Data.accele_y_data / ACCEl_RATIO;
        Mpu6050.linear_acceleration.z = Mpu6050_Data.accele_z_data / ACCEl_RATIO;

        // 陀螺仪单位转化，和STM32的IMU初始化的时候的量程有关，这里IMU的陀螺仪的量程是±500°/s
        // 因为机器人一般Z轴速度不快，降低量程可以提高精度
        Mpu6050.angular_velocity.x = Mpu6050_Data.gyros_x_data * GYROSCOPE_RATIO;
        Mpu6050.angular_velocity.y = Mpu6050_Data.gyros_y_data * GYROSCOPE_RATIO;
        Mpu6050.angular_velocity.z = Mpu6050_Data.gyros_z_data * GYROSCOPE_RATIO;

        // 获取电池电压
        transition_16 = 0;
        transition_16 |= Receive_Data.rx[20] << 8;
        transition_16 |= Receive_Data.rx[21];
        Power_voltage = transition_16 / 1000 + (transition_16 % 1000) * 0.001; // 单位转换毫伏(mv)->伏(v)

        return true;
      }
    }
  }
  return false;
}
/**************************************
Date: January 28, 2021
Function: Loop access to the lower computer data and issue topics
功能: 循环获取下位机数据与发布话题
***************************************/
/**
 * @brief 控制循环函数
 * 功能：循环获取下位机数据，计算机器人位置，发布各种传感器话题
 */
void turn_on_robot::Control()
{
  _Last_Time = rclcpp::Node::now(); // 记录初始时间

  while(rclcpp::ok()) // ROS节点运行正常时循环
  {
    try
    {
      _Now = rclcpp::Node::now(); // 获取当前时间
      // 获取时间间隔，用于积分速度获得位移(里程)
      Sampling_Time = (_Now - _Last_Time).seconds();

      // 通过串口读取并校验下位机发送过来的数据，然后数据转换为国际单位
      if (true == Get_Sensor_Data_New())
      {
        // 里程计误差修正
        Robot_Vel.X = Robot_Vel.X * odom_x_scale;
        Robot_Vel.Y = Robot_Vel.Y * odom_y_scale;
        if( Robot_Vel.Z >= 0 )
          Robot_Vel.Z = Robot_Vel.Z * odom_z_scale_positive;
        else
          Robot_Vel.Z = Robot_Vel.Z * odom_z_scale_negative;

        // 计算机器人位置
        // 计算X方向的位移，单位：m
        Robot_Pos.X += (Robot_Vel.X * cos(Robot_Pos.Z) - Robot_Vel.Y * sin(Robot_Pos.Z)) * Sampling_Time;
        // 计算Y方向的位移，单位：m
        Robot_Pos.Y += (Robot_Vel.X * sin(Robot_Pos.Z) + Robot_Vel.Y * cos(Robot_Pos.Z)) * Sampling_Time;
        // 绕Z轴的角位移，单位：rad
        Robot_Pos.Z += Robot_Vel.Z * Sampling_Time;

        // 通过IMU绕三轴角速度与三轴加速度计算三轴姿态
        Quaternion_Solution(Mpu6050.angular_velocity.x, Mpu6050.angular_velocity.y, Mpu6050.angular_velocity.z,\
                  Mpu6050.linear_acceleration.x, Mpu6050.linear_acceleration.y, Mpu6050.linear_acceleration.z);

        // 发布各种话题
        Publish_Odom();      // 发布里程计话题
        Publish_ImuSensor(); // 发布IMU话题
        Publish_Voltage();   // 发布电源电压话题

        _Last_Time = _Now; // 记录时间，用于计算时间间隔

      }

      // 循环等待回调函数
      rclcpp::spin_some(this->get_node_base_interface());
    }

    catch (const rclcpp::exceptions::RCLError & e )
    {
      RCLCPP_ERROR(this->get_logger(), "unexpectedly failed whith %s", e.what());
    }
  }
}
/**************************************
Date: January 28, 2021
Function: Constructor, executed only once, for initialization
功能: 构造函数, 只执行一次，用于初始化
***************************************/
/**
 * @brief 构造函数
 * 功能：初始化机器人控制节点，设置参数，创建发布者和订阅者，打开串口
 */
turn_on_robot::turn_on_robot():rclcpp::Node("wheeltec_robot")
{
  // 初始化变量
  Sampling_Time = 0;
  Power_voltage = 0;

  // 清空数据
  memset(&Robot_Pos, 0, sizeof(Robot_Pos));
  memset(&Robot_Vel, 0, sizeof(Robot_Vel));
  memset(&Receive_Data, 0, sizeof(Receive_Data));
  memset(&Send_Data, 0, sizeof(Send_Data));
  memset(&Mpu6050_Data, 0, sizeof(Mpu6050_Data));

  // 声明参数
  this->declare_parameter<int>("serial_baud_rate", 114200);
  this->declare_parameter<std::string>("usart_port_name", "/dev/wheeltec_controller");
  this->declare_parameter<std::string>("odom_frame_id", "odom");
  this->declare_parameter<std::string>("robot_frame_id", "base_footprint");
  this->declare_parameter<std::string>("gyro_frame_id", "gyro_link");
  this->declare_parameter<std::string>("car_mode", "mini_mec");
  this->declare_parameter<double>("odom_x_scale", 1.0);
  this->declare_parameter<double>("odom_y_scale", 1.0);
  this->declare_parameter<double>("odom_z_scale_positive", 1.0);
  this->declare_parameter<double>("odom_z_scale_negative", 1.0);
  this->declare_parameter<double>("cmd_angular_scale", 0.714);

  // 获取参数
  this->get_parameter("serial_baud_rate", serial_baud_rate); // 和下位机通信波特率
  this->get_parameter("usart_port_name", usart_port_name); // 固定串口号
  this->get_parameter("odom_frame_id", odom_frame_id); // 里程计话题对应父TF坐标
  this->get_parameter("robot_frame_id", robot_frame_id); // 里程计话题对应子TF坐标
  this->get_parameter("gyro_frame_id", gyro_frame_id); // IMU话题对应TF坐标
  this->get_parameter("car_mode", car_mode);
  this->get_parameter("odom_x_scale", odom_x_scale);
  this->get_parameter("odom_y_scale", odom_y_scale);
  this->get_parameter("odom_z_scale_positive", odom_z_scale_positive);
  this->get_parameter("odom_z_scale_negative", odom_z_scale_negative);
  this->get_parameter("cmd_angular_scale", cmd_angular_scale);

  // 将car_mode转换为小写，便于后续判断车型模式
  std::transform(car_mode.begin(), car_mode.end(), car_mode.begin(),
                [](unsigned char c) { return std::tolower(c); });

  // 创建发布者
  odom_publisher = create_publisher<nav_msgs::msg::Odometry>("odom", 2); // 创建里程计话题发布者
  imu_publisher = create_publisher<sensor_msgs::msg::Imu>("imu/data_raw", 2); // 创建IMU话题发布者
  voltage_publisher = create_publisher<std_msgs::msg::Float32>("PowerVoltage", 1); // 创建电池电压话题发布者

  // 灯带颜色订阅者
  SetRgb_Sub = create_subscription<std_msgs::msg::UInt8MultiArray>(
      "set_rgb_color", 5, std::bind(&turn_on_robot::Set_LightRgb_Callback, this, std::placeholders::_1));

  // 蜂鸣器控制订阅 (跌倒报警等)
  Buzzer_Sub = create_subscription<std_msgs::msg::Bool>(
      "buzzer_control", 5, std::bind(&turn_on_robot::Buzzer_Callback, this, std::placeholders::_1));

  // 速度控制命令订阅回调函数设置
  cmd_vel = "/cmd_vel";

  // 速度控制订阅者
  Cmd_Vel_Sub = create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel, 2, std::bind(&turn_on_robot::Cmd_Vel_Callback, this, _1));

  // 底盘安全防护关闭话题订阅
  Security_Sub = create_subscription<std_msgs::msg::Int8>("chassis_security", 2, std::bind(&turn_on_robot::Security_Callback, this, std::placeholders::_1));

  RCLCPP_INFO(this->get_logger(), "wheeltec_robot Data ready"); // 提示信息

  try
  {
    // 尝试初始化与开启串口
    Stm32_Serial.setPort(usart_port_name); // 选择要开启的串口号
    Stm32_Serial.setBaudrate(serial_baud_rate); // 设置波特率
    serial::Timeout _time = serial::Timeout::simpleTimeout(2000); // 超时等待
    Stm32_Serial.setTimeout(_time);
    Stm32_Serial.open(); // 开启串口
    Stm32_Serial.flushInput();
  }
  catch (serial::IOException& e)
  {
    RCLCPP_ERROR(this->get_logger(), "wheeltec_robot can not open serial port,Please check the serial port cable! "); // 如果开启串口失败，打印错误信息
  }
  if(Stm32_Serial.isOpen())
  {
    RCLCPP_INFO(this->get_logger(), "wheeltec_robot serial port opened"); // 串口开启成功提示
  }
}
/**************************************
Date: January 28, 2021
Function: Destructor, executed only once and called by the system when an object ends its life cycle
功能: 析构函数，只执行一次，当对象结束其生命周期时系统会调用这个函数
***************************************/
turn_on_robot::~turn_on_robot()
{
  //Sends the stop motion command to the lower machine before the turn_on_robot object ends
  //对象turn_on_robot结束前向下位机发送停止运动命令
  Send_Data.tx[0]=FRAME_HEADER;
  Send_Data.tx[1] = 0;
  Send_Data.tx[2] = 0;

  //The target velocity of the X-axis of the robot //机器人X轴的目标线速度
  Send_Data.tx[4] = 0;
  Send_Data.tx[3] = 0;

  //The target velocity of the Y-axis of the robot //机器人Y轴的目标线速度
  Send_Data.tx[6] = 0;
  Send_Data.tx[5] = 0;

  //The target velocity of the Z-axis of the robot //机器人Z轴的目标角速度
  Send_Data.tx[8] = 0;
  Send_Data.tx[7] = 0;
  Send_Data.tx[9]=Check_Sum(9,SEND_DATA_CHECK); //Check the bits for the Check_Sum function //校验位，规则参见Check_Sum函数
  Send_Data.tx[10]=FRAME_TAIL;
  try
  {
    Stm32_Serial.write(Send_Data.tx,sizeof (Send_Data.tx)); //Send data to the serial port //向串口发数据
  }
  catch (serial::IOException& e)
  {
    RCLCPP_ERROR(this->get_logger(),"Unable to send data through serial port"); //If sending data fails, an error message is printed //如果发送数据失败,打印错误信息
  }
  Stm32_Serial.close(); //Close the serial port //关闭串口
  RCLCPP_INFO(this->get_logger(),"Shutting down"); //Prompt message //提示信息
}
