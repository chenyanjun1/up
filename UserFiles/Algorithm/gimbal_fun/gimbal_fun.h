#ifndef GIMBAL__FUN__H
#define GIMBAL__FUN__H
#include "dev_motor_dm.h"
#include "bsp_can.h"
#include "alg_pid.h"
#include "bsp_dwt.h"

#define YAW_ZERO 0.0f
#define YAW_HALF M_PI
typedef enum{
	GIMBAL_POSITION_NORMAL = 0,
	GIMBAL_POSITION_VELOCITY_NORMAL = 1,
	GIMBAL_POSITION_UPSIDEDOWN = 2,
}Gimbal_Control_mode_e;

typedef struct {
    DmMotorInitConfig_s gimbal_yaw_motor_config; 
    DmMotorInitConfig_s gimbal_pitch_motor_config;     ///< 电机初始化配置
    float gimbal_pitch_min;                  ///< 云台俯仰最小角度(rad)
    float gimbal_pitch_max;   	///< 云台俯仰最大角度(rad)
    float gimbal_pitch_zero_encoder;
	float gimbal_yaw_zero_encoder;
	float gimbal_yaw_half;
	float coeff_gravity[20];
	float coeff_d_pitch;
	float coeff_Vw;
	PidInitConfig_s yaw_angle_pid;
	PidInitConfig_s yaw_velocity_pid;
}GimbalInitConfig_s;

typedef struct {
	bool Enable;
	float max;
	float min;
    float gimbal_pitch_min;
    float gimbal_pitch_max; 
	float gimbal_pitch_zero_encoder;
	float gimbal_yaw_half;
    float	Set_Yaw_IMU,Set_Pitch_IMU,AUTO_Add_Yaw,AUTO_Add_Pitch;
	float Set_Yaw_Velocity,Set_Pitch_Velocity;
    DmMotorInstance_s *pitch_motor;
    DmMotorInstance_s *yaw_motor;   ///< 云台驱动电机实例数组(1号为主电机)
	PidInstance_s *yaw_angle_pid;
	PidInstance_s *yaw_velocity_pid;
	float *coeff_gravity;
	float coeff_d_pitch;
	float coeff_Vw;
	Gimbal_Control_mode_e mode;
}GimbalInstance_s;
GimbalInstance_s *Gimbal_Register(GimbalInitConfig_s *Gimbal_config);
bool Gimbal_Control(GimbalInstance_s *Gimbal,float yaw,float yaw_speed,float pitch_speed,float pitch,float Set_Yaw_add,float Set_Pitch_add,float Vw,float d_pitch);
void Gimbal_Disable(GimbalInstance_s *Gimbal);
void Gimbal_Enable(GimbalInstance_s *Gimbal);
float Target_Add(uint16_t* cnt_time,float* tar_add, float amp_cos, float Time_cos,float amp_pulse, float Time_pulse);
#endif
