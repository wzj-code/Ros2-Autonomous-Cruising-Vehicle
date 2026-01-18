#ifndef __KINEMATICS_H__
#define __KINEMATICS_H__

#include "Arduino.h"

//定义一个结构体用于储存电动机的参数
typedef struct
{
    float per_pulse_distance;   // 每个脉冲的前进的距离
    int16_t motor_speed;        // 当前电机的速度，单位用mm/s
    int64_t last_encoder_ticks; // 上一次点击的编码器的脉冲数
} motor_param_t;

// 里程计数据结构体
typedef struct {
    float x; //x坐标
    float y; //y坐标
    float angle; //当前朝向角度
    float linear_speed; //当前线速度
    float angular_speed; //当前角速度
}odom_t;

/**
 * 1. 运动学正逆解（两个轮子的实时速度->当前实时的角速度和线速度 / 当前目标的角速度和线速度->两个轮子的目标速度）
 *
 */
class Kinematics
{
private:
    //数据
    motor_param_t motor_param[2];// 存储左右两个电机的参数
    int16_t delta_ticks[2] = {0, 0}; // 用于存储上一次读取的编码器脉冲数
    uint64_t last_update_time = 0; // 用于存储上一次更新电机速度的时间,计算速度的时候使用
    float wheel_distance = 0.0;    // 两个轮子之间的距离
    odom_t odom; // 用于存储里程计信息
public:
    //构造和析构
    Kinematics()= default;
    ~Kinematics() = default;

    odom_t& get_odom(); //获取当前里程计的数据
    void update_odom(uint16_t dt); //更新里程计的数据
    void TransAngleInPI(float angle,float& out_angle);// 角度归一化到[-π, π]

    void set_wheel_distance(float distance); // 设置轮子的间距

    void set_motor_param(uint8_t id,float per_pluse_distance);// 配置电机参数
    
    // 运动学正解,将左右轮的速度转换成线速度和角速度
    void kinematics_forward(float left_speed,float right_speed,float* out_linear_speed,float* out_angular_speed);

    // 运动学逆解，将线速度和角速度转换成左右轮的速度
    void kinematics_inverse(float linear_speed,float angular_speed,float* out_left_speed,float* out_right_speed);

    // 更新点击速度和编码器数据
    void update_motor_speed(uint64_t current_time,int32_t left_tick,int32_t right_tick);
    
    // 获取电机速度,返回值是速度
    int16_t get_motor_speed(uint8_t id);

};

#endif // __KINEMATICS_H__