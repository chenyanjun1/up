#include "gimbal_fun.h"
#include "FreeRTOS.h"
#include "gimbal_task.h"

#ifdef GRAVITY
static float feedforward_gravity_calc(GimbalInstance_s *Gimbal,float *coefficient)
{
	float temp_output_ff = 0;

	for (int i =0 ; coefficient[i] != 0 ; i++)
	{
#ifdef POLY
		temp_output_ff = *(coefficient+i)+temp_output_ff*(Gimbal->pitch_motor->message.out_position - 0.46f /0.41);
#else
		temp_output_ff += coefficient[i] * powf(Gimbal->gimbal_motor_pitch->message.out_position,i);
#endif
	}

	Gimbal->pitch_motor->output += temp_output_ff;
	Gimbal->pitch_motor->output = fminf(Gimbal->pitch_motor->parameters.tor_max,fmaxf(Gimbal->pitch_motor->output, -Gimbal->pitch_motor->parameters.tor_max));
	return temp_output_ff;
}
#endif

GimbalInstance_s *Gimbal_Register(GimbalInitConfig_s *Gimbal_config)
{
 // 分配内存并初始化
    GimbalInstance_s *Gimbal_Instance = (GimbalInstance_s *)pvPortMalloc(sizeof(GimbalInstance_s));
    memset(Gimbal_Instance, 0, sizeof(GimbalInstance_s));

    Gimbal_Instance->gimbal_pitch_min =Gimbal_config->gimbal_pitch_min;
	Gimbal_Instance->gimbal_pitch_zero_encoder =Gimbal_config->gimbal_pitch_zero_encoder;
    Gimbal_Instance->gimbal_pitch_max =Gimbal_config->gimbal_pitch_max;  // 初始化云台俯仰零点角度
    Gimbal_Instance->pitch_motor = Motor_DM_Register(&Gimbal_config->gimbal_pitch_motor_config);
    Gimbal_Instance->yaw_motor = Motor_DM_Register(&Gimbal_config->gimbal_yaw_motor_config);
	Gimbal_Instance->coeff_gravity = Gimbal_config->coeff_gravity;
	Gimbal_Instance->coeff_d_pitch = Gimbal_config->coeff_d_pitch;
	Gimbal_Instance->coeff_Vw =Gimbal_config->coeff_Vw;
	Gimbal_Instance->yaw_velocity_pid = Pid_Register(&Gimbal_config->gimbal_yaw_motor_config.velocity_pid_config);
	Gimbal_Instance->yaw_angle_pid = Pid_Register(&Gimbal_config->gimbal_yaw_motor_config.angle_pid_config);
	// 检查初始化是否成功
	if (Gimbal_Instance == NULL||Gimbal_Instance->pitch_motor==NULL||Gimbal_Instance->yaw_motor==NULL) {
        vPortFree(Gimbal_Instance);
        return NULL;
    }
    return Gimbal_Instance;
}
//bool Gimbal_Control(GimbalInstance_s *Gimbal)
//{  
//    Motor_DM_Control(Gimbal->pitch_motor, Gimbal->pitch_motor->target_position);
//    Motor_DM_Control(Gimbal->yaw_motor, Gimbal->yaw_motor->target_position);
//    return true;
//}

void Gimbal_Enable(GimbalInstance_s *Gimbal)
{
    Motor_Dm_Cmd(Gimbal->pitch_motor,DM_CMD_MOTOR_ENABLE);
    Motor_Dm_Cmd(Gimbal->yaw_motor,DM_CMD_MOTOR_ENABLE);
    Pid_Enable(Gimbal->yaw_motor->velocity_pid);
    Pid_Enable(Gimbal->yaw_motor->angle_pid);
    Pid_Enable(Gimbal->pitch_motor->velocity_pid);
    Pid_Enable(Gimbal->pitch_motor->angle_pid);
		Motor_Dm_Transmit(Gimbal->yaw_motor);
		Motor_Dm_Transmit(Gimbal->pitch_motor);

}
void Gimbal_Disable(GimbalInstance_s *Gimbal)
{
	Motor_Dm_Cmd(Gimbal->pitch_motor,DM_CMD_MOTOR_DISABLE);
    Motor_Dm_Cmd(Gimbal->yaw_motor,DM_CMD_MOTOR_DISABLE);
    Pid_Disable(Gimbal->yaw_motor->velocity_pid);
    Pid_Disable(Gimbal->yaw_motor->angle_pid);
    Pid_Disable(Gimbal->pitch_motor->velocity_pid);
    Pid_Disable(Gimbal->pitch_motor->angle_pid);
		Motor_Dm_Transmit(Gimbal->yaw_motor);
	// Dwt_Delay(0.0005);
		Motor_Dm_Transmit(Gimbal->pitch_motor);

}
bool Gimbal_Control(GimbalInstance_s *Gimbal,float yaw,float yaw_speed,float pitch_speed,float pitch,float Set_Yaw_add,float Set_Pitch_add,float Vw,float d_pitch){

	if (Gimbal->mode == GIMBAL_POSITION_NORMAL ||Gimbal->mode == GIMBAL_POSITION_VELOCITY_NORMAL){
		while(Gimbal->Set_Yaw_IMU > 180)
		{
			Gimbal->Set_Yaw_IMU -= 360;
		}
		while(Gimbal->Set_Yaw_IMU < -180)
		{
			Gimbal->Set_Yaw_IMU += 360;
		}
		Gimbal->Set_Pitch_IMU = fminf(fmaxf(Gimbal->Set_Pitch_IMU,Gimbal->min), Gimbal->max);
		float temp_pitch_tar =Gimbal->Set_Pitch_IMU +Set_Pitch_add;
		float temp_yaw_tar =Gimbal->Set_Yaw_IMU +Set_Yaw_add;
		while(temp_yaw_tar > 180)
		{
			temp_yaw_tar -= 360;
		}
		while(temp_yaw_tar< -180)
		{
			temp_yaw_tar += 360;
		}
		temp_pitch_tar = fminf(fmaxf(temp_pitch_tar,Gimbal->min),Gimbal->max);
	if (Gimbal->mode == GIMBAL_POSITION_NORMAL){
		Gimbal->pitch_motor->output = Pid_Calculate(Gimbal->pitch_motor->velocity_pid, d_pitch * Gimbal->coeff_d_pitch+Pid_Calculate(Gimbal->pitch_motor->angle_pid,temp_pitch_tar,pitch),pitch_speed);
		Gimbal->yaw_motor->output = Pid_Calculate(Gimbal->yaw_motor->velocity_pid, Vw * Gimbal->coeff_Vw-Pid_Calculate(Gimbal->yaw_motor->angle_pid,temp_yaw_tar,yaw),yaw_speed);
	}else{
		Gimbal->pitch_motor->output = Pid_Calculate(Gimbal->pitch_motor->velocity_pid, d_pitch * Gimbal->coeff_d_pitch+Pid_Calculate(Gimbal->pitch_motor->angle_pid,temp_pitch_tar,pitch)+Gimbal->Set_Pitch_Velocity,pitch_speed);
		Gimbal->yaw_motor->output = Pid_Calculate(Gimbal->yaw_motor->velocity_pid, Vw * Gimbal->coeff_Vw-Pid_Calculate(Gimbal->yaw_motor->angle_pid,temp_yaw_tar,yaw) - Gimbal->Set_Yaw_Velocity,yaw_speed);
	}
	}else if (Gimbal->mode == GIMBAL_POSITION_UPSIDEDOWN){
		if (fabsf(Gimbal->yaw_motor->message.out_position - YAW_ZERO) >M_PI/2){
			Gimbal->yaw_motor->output = Pid_Calculate(Gimbal->yaw_velocity_pid, -Pid_Calculate(Gimbal->yaw_angle_pid,YAW_HALF,Gimbal->yaw_motor->message.out_position),Gimbal->yaw_motor->message.out_velocity);
		}else{
			Gimbal->yaw_motor->output = Pid_Calculate(Gimbal->yaw_velocity_pid, -Pid_Calculate(Gimbal->yaw_angle_pid,YAW_ZERO,Gimbal->yaw_motor->message.out_position),Gimbal->yaw_motor->message.out_velocity);
		}
		Gimbal->pitch_motor->output = 0 ;
	}else{
	Gimbal->yaw_motor->output = 0;
	Gimbal->pitch_motor->output = 0;
}
#ifdef GRAVITY
	static float feed = 0;
	feed = feedforward_gravity_calc(Gimbal,Gimbal->coeff_gravity);
#endif
	Motor_Dm_Mit_Control(Gimbal->yaw_motor,0,0,Gimbal->yaw_motor->output);
	Motor_Dm_Mit_Control(Gimbal->pitch_motor,0,0,Gimbal->pitch_motor->output);
	return Motor_Dm_Transmit(Gimbal->yaw_motor) &&
		   Motor_Dm_Transmit(Gimbal->pitch_motor);
}
bool Gimbal_Control_Velocity(GimbalInstance_s *Gimbal,float yaw_speed,float pitch_speed,float yaw_speed_target,float pitch_speed_target,float Vw)
{
	if (Gimbal->Set_Pitch_IMU>Gimbal->gimbal_pitch_max && pitch_speed_target > 0){
		pitch_speed_target = 0;
	}
	else if (Gimbal->Set_Pitch_IMU<Gimbal->gimbal_pitch_min && pitch_speed_target < 0){
		pitch_speed_target = 0;
	}
	Gimbal->yaw_motor->output = Pid_Calculate(Gimbal->yaw_motor->velocity_pid, Vw * Gimbal->coeff_Vw+yaw_speed_target,yaw_speed);
	Gimbal->pitch_motor->output = Pid_Calculate(Gimbal->pitch_motor->velocity_pid, pitch_speed_target,pitch_speed);
#ifdef GRAVITY
	feedforward_gravity_calc(Gimbal,Gimbal->coeff_gravity);
#endif
	Motor_Dm_Mit_Control(Gimbal->yaw_motor,0,0,Gimbal->yaw_motor->output);
	Motor_Dm_Mit_Control(Gimbal->pitch_motor,0,0,Gimbal->pitch_motor->output);
	return Motor_Dm_Transmit(Gimbal->yaw_motor) &&
		   Motor_Dm_Transmit(Gimbal->pitch_motor);
}

float Target_Add(uint16_t* cnt_time,float* tar_add, float amp_cos, float Time_cos,float amp_pulse, float Time_pulse) {

	if (*cnt_time % (uint16_t)Time_cos == 0 && *cnt_time % (uint16_t)Time_pulse == 0 && *cnt_time != 0) {
		*cnt_time = 0;
	}
	float tmp_cos = amp_cos * cosf( 2*PI/Time_cos * (*cnt_time));
	float tmp_pulse = amp_pulse * (( (*cnt_time) % (uint16_t)Time_pulse) < (uint16_t)(Time_pulse/2) ? 1.0f : -1.0f );
	*tar_add = tmp_cos + tmp_pulse;
	(*cnt_time)++;

return *tar_add;
}