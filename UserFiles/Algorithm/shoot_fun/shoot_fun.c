#include "shoot_fun.h"
#include "dev_motor_dji.h"
#include "bsp_can.h"
#include "math.h"
#include "FreeRTOS.h"
#include <stdbool.h>
#include <string.h>

static float SlopeSupply(float final_position_target,float position_target,float shoot_add)
{
	if (shoot_add == 0) return final_position_target;
	if (position_target - final_position_target > shoot_add && position_target - final_position_target < M_PI){
		return position_target - shoot_add;
	}else if (position_target - final_position_target < -shoot_add &&position_target - final_position_target > -M_PI){
		return position_target + shoot_add;
	}
	else return final_position_target;

}
static void Shoot_Supply_Once(ShootInstance_s *shoot_instance,float target_add)
{
	shoot_instance->Final_position_target+=target_add;
	shoot_instance->shoot_supply->target_position = SlopeSupply(shoot_instance->Final_position_target,shoot_instance->shoot_supply->target_position,2*M_PI/shoot_instance->shoot_delay/shoot_instance->Paw_number);
	while (shoot_instance->shoot_supply->target_position > M_PI){
		shoot_instance->shoot_supply->target_position -= 2*M_PI;
		shoot_instance->Final_position_target -= 2*M_PI;
	}
	while (shoot_instance->shoot_supply->target_position < -M_PI){
		shoot_instance->Final_position_target += 2*M_PI;
		shoot_instance->shoot_supply->target_position += 2*M_PI;
	}
	if (shoot_instance->shoot_supply->message.out_position <3.141594f && (shoot_instance->shoot_supply->message.out_position != 0.0f || shoot_instance->shoot_supply->message.out_position != 0)){
		Motor_Dji_Control(shoot_instance->shoot_supply,shoot_instance->shoot_supply->target_position);

	}
}

ShootInstance_s *Shoot_Register(ShootConfig_s *Shoot_config)
{
    if(Shoot_config == NULL)
    {
        return NULL;
    }

    ShootInstance_s *shoot_instance = (ShootInstance_s *)pvPortMalloc(sizeof(ShootInstance_s));
    memset(shoot_instance, 0, sizeof(ShootInstance_s));

    shoot_instance->shoot_left = Motor_Dji_Register(&Shoot_config->Shoot_left_config);
    shoot_instance->shoot_right = Motor_Dji_Register(&Shoot_config->Shoot_right_config);
    shoot_instance->Shoot_target = Shoot_config->Shoot_target;
    shoot_instance->Shoot_limit = Shoot_config->Shoot_limit;

    shoot_instance->shoot_freq = Shoot_config->shoot_freq;
    shoot_instance->shoot_supply = Motor_Dji_Register(&Shoot_config->Shoot_supply_config);
    shoot_instance->Shoot_supply_limit = Shoot_config->Shoot_supply_limit;
    shoot_instance->Supply_target = Shoot_config->Shoot_supply_target;
    shoot_instance->Paw_number = Shoot_config->Paw_number;
    shoot_instance->shoot_delay = Shoot_config->shoot_delay;

	if(shoot_instance->shoot_left == NULL || shoot_instance->shoot_right == NULL || shoot_instance->shoot_supply == NULL)
    {
        vPortFree(shoot_instance);
        return NULL;
    }
    return shoot_instance;

}
void Shoot_Start(ShootInstance_s *shoot_instance)
{
	  Motor_Dji_Control(shoot_instance->shoot_left,shoot_instance->Shoot_target);
    Motor_Dji_Control(shoot_instance->shoot_right,-shoot_instance->Shoot_target);
    Motor_Dji_Transmit(shoot_instance->shoot_left);
    Motor_Dji_Transmit(shoot_instance->shoot_right);
}
void Shoot_Stop(ShootInstance_s *shoot_instance)
{   Motor_Dji_Control(shoot_instance->shoot_left,0);
    Motor_Dji_Control(shoot_instance->shoot_right,0);
    Motor_Dji_Transmit(shoot_instance->shoot_left);
    Motor_Dji_Transmit(shoot_instance->shoot_right);
}

void Shoot_Enable(ShootInstance_s *shoot_instance)
{
	  Pid_Enable(shoot_instance->shoot_left->velocity_pid);
	  Pid_Enable(shoot_instance->shoot_right->velocity_pid);
}
void Shoot_Disable(ShootInstance_s *shoot_instance)
{
		Shoot_Stop(shoot_instance);
  		Pid_Disable(shoot_instance->shoot_left->velocity_pid);
		Pid_Disable(shoot_instance->shoot_right->velocity_pid);
} 
void Shoot_Detect(ShootInstance_s *shoot_instance)
{
    if (shoot_instance->shoot_left->target_velocity == 0.0f ){
        shoot_instance->shoot_detect.cnt = 0;
        shoot_instance->shoot_detect.is_enable = false;
        return ;
    }else if (shoot_instance->shoot_left->target_velocity != 0.0f && shoot_instance->shoot_detect.is_enable == false && shoot_instance->shoot_left->message.out_velocity > shoot_instance->Shoot_target && shoot_instance->shoot_right->message.out_velocity < -shoot_instance->Shoot_target){
        shoot_instance->shoot_detect.cnt = 0;
        shoot_instance->shoot_detect.is_enable = true;
    }else if(!shoot_instance->shoot_detect.is_enable){
                   return;
    }
float delta_left =fabsf(shoot_instance->shoot_left->message.out_velocity - shoot_instance->Shoot_target);
float delta_right =fabsf(shoot_instance->shoot_right->message.out_velocity + shoot_instance->Shoot_target);
    if ( delta_left> DELTA_SHOOT && delta_right > DELTA_SHOOT && delta_left <500 && delta_right <500){
        shoot_instance->shoot_detect.cnt++;
        if (shoot_instance->shoot_detect.cnt >= 5){
            shoot_instance->shoot_detect.cnt = 0;
            shoot_instance->shoot_detect.cnt_all_17mm++;
        }
    }else{
        shoot_instance->shoot_detect.cnt = 0;
    }
}


void Shoot_Supply_Position(ShootInstance_s *shoot_instance,uint8_t time_delay,bool Shoot_state,Shoot_t mode){
	if (mode == Shoot_Single || mode == Supply_reverse){
		if (Shoot_state){
			if (shoot_instance->cnt_supply_shoot!=1){
				shoot_instance->cnt_supply_shoot =1;
				if (mode == Shoot_Single)
					Shoot_Supply_Once(shoot_instance,2*M_PI/shoot_instance->Paw_number);
				else{
					shoot_instance->shoot_supply->target_position = shoot_instance->shoot_supply->message.out_position;
					Shoot_Supply_Once(shoot_instance,-2*M_PI/shoot_instance->Paw_number);
				}
			}
			else{
				Shoot_Supply_Once(shoot_instance,0);
			}
		}
		else{
			shoot_instance->cnt_supply_shoot =0;
			Shoot_Supply_Once(shoot_instance,0);
		}
		return;
	}
	if (shoot_instance->shoot_freq == 0 || time_delay == 0){
		Shoot_Supply_Once(shoot_instance,0);
		return;
	}
	float cnt_max = 1000.0f/shoot_instance->shoot_freq * time_delay;
	if (Shoot_state){
		if (!shoot_instance->cnt_supply_shoot) Shoot_Supply_Once(shoot_instance,2*M_PI/shoot_instance->Paw_number);
		else Shoot_Supply_Once(shoot_instance,0);
		shoot_instance->cnt_supply_shoot++;
	}
	else{
		if (shoot_instance->cnt_supply_shoot) shoot_instance->cnt_supply_shoot++;
		Shoot_Supply_Once(shoot_instance,0);
	}
	if (shoot_instance->cnt_supply_shoot >= (uint16_t)cnt_max){
		shoot_instance->cnt_supply_shoot = 0;
	}
}

