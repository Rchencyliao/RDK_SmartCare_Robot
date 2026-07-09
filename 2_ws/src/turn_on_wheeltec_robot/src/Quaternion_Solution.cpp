/**
 * @file Quaternion_Solution.cpp
 * @brief 四元数姿态解算实现文件
 * @date May 31, 2020
 * @version 1.0
 * @author WheelTec
 * 
 * 该文件实现了基于四元数的姿态解算算法，用于将IMU传感器采集的加速度和角速度数据
 * 转换为机器人的三维姿态信息（四元数表示）。
 */

#include "turn_on_wheeltec_robot/Quaternion_Solution.h"
#define SAMPLING_FREQ 20.0f // 采样频率
sensor_msgs::msg::Imu Mpu6050;//Instantiate an IMU object //实例化IMU对象 

/**************************************
 * @brief 平方根倒数函数，用于四元数归一化
 * @param number 输入数值
 * @return 输入数值的平方根倒数
 * @date May 31, 2020
 * 
 * 采用快速平方根倒数算法（Fast Inverse Square Root），
 * 比标准库函数sqrt()更快，适用于实时计算。
 ***************************************/
float InvSqrt(float number)
{
  volatile long i;
    volatile float x, y;
    volatile const float f = 1.5F;
    x = number * 0.5F;
    y = number;
    i = * (( long * ) &y);
    i = 0x5f375a86 - ( i >> 1 );  // 魔术数字，加速收敛
    y = * (( float * ) &i);
    y = y * ( f - ( x * y * y ) );  // 牛顿迭代法提高精度

  return y;
}
/**************************************
 * @brief 四元数姿态解算函数
 * @param gx 陀螺仪X轴角速度 (rad/s)
 * @param gy 陀螺仪Y轴角速度 (rad/s)
 * @param gz 陀螺仪Z轴角速度 (rad/s)
 * @param ax 加速度计X轴加速度 (m/s²)
 * @param ay 加速度计Y轴加速度 (m/s²)
 * @param az 加速度计Z轴加速度 (m/s²)
 * @date May 31, 2020
 * 
 * 该函数实现了基于Mahony滤波算法的四元数姿态解算，
 * 融合陀螺仪和加速度计数据，计算出机器人的三维姿态。
 ***************************************/
volatile float twoKp = 1.0f;     // 2 * 比例增益 (Kp)
volatile float twoKi = 0.0f;     // 2 * 积分增益 (Ki)
volatile float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;  // 四元数表示的姿态
volatile float integralFBx = 0.0f, integralFBy = 0.0f, integralFBz = 0.0f; // 积分误差项

volatile uint8_t imu_freeze = 0;  // IMU数据冻结标志

void Quaternion_Solution(float gx, float gy, float gz, float ax, float ay, float az)
{
  float recipNorm;      // 向量模的倒数
  float halfvx, halfvy, halfvz;  // 估计的重力向量
  float halfex, halfey, halfez;  // 误差向量
  float qa, qb, qc;     // 四元数临时变量
  
  if(imu_freeze){
    printf("imu data freeze\n");
    return;
  }
  
  // 仅当加速度计数据有效时才计算反馈（避免归一化时出现NaN）
  if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
    // 1. 将加速度计数据归一化为单位向量
    recipNorm = InvSqrt(ax * ax + ay * ay + az * az);
    ax *= recipNorm;
    ay *= recipNorm;
    az *= recipNorm;      
    
    // 2. 从四元数计算估计的重力向量
    halfvx = q1 * q3 - q0 * q2;
    halfvy = q0 * q1 + q2 * q3;
    halfvz = q0 * q0 - 0.5f + q3 * q3;
    
    // 3. 计算误差向量（估计重力与测量重力的叉积）
    halfex = (ay * halfvz - az * halfvy);
    halfey = (az * halfvx - ax * halfvz);
    halfez = (ax * halfvy - ay * halfvx);
    
    // 4. 计算并应用积分反馈（如果启用）
    if(twoKi > 0.0f) {
      integralFBx += twoKi * halfex * (1.0f / SAMPLING_FREQ);  // 积分误差乘以Ki
      integralFBy += twoKi * halfey * (1.0f / SAMPLING_FREQ);
      integralFBz += twoKi * halfez * (1.0f / SAMPLING_FREQ);
      gx += integralFBx;        // 应用积分反馈
      gy += integralFBy;
      gz += integralFBz;
    }
    else {
      integralFBx = 0.0f;       // 防止积分饱和
      integralFBy = 0.0f;
      integralFBz = 0.0f;
    }
    
    // 5. 应用比例反馈
    gx += twoKp * halfex;
    gy += twoKp * halfey;
    gz += twoKp * halfez;
  }
  
  // 6. 积分四元数的变化率
  gx *= (0.5f * (1.0f / SAMPLING_FREQ));   // 预乘公共因子
  gy *= (0.5f * (1.0f / SAMPLING_FREQ));
  gz *= (0.5f * (1.0f / SAMPLING_FREQ));
  qa = q0;
  qb = q1;
  qc = q2;
  q0 += (-qb * gx - qc * gy - q3 * gz);
  q1 += (qa * gx + qc * gz - q3 * gy);
  q2 += (qa * gy - qb * gz + q3 * gx);
  q3 += (qa * gz + qb * gy - qc * gx); 
  
  // 7. 归一化四元数
  recipNorm = InvSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 *= recipNorm;
  q1 *= recipNorm;
  q2 *= recipNorm;
  q3 *= recipNorm;
  
  // 8. 更新IMU对象的姿态数据
  Mpu6050.orientation.w = q0;
  Mpu6050.orientation.x = q1;
  Mpu6050.orientation.y = q2;
  Mpu6050.orientation.z = q3;
}
