#ifndef __SHOOT_FUN_H__
#define __SHOOT_FUN_H__

#include "dev_motor_dji.h"
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>

#define DELTA_SHOOT 200
typedef enum
{
	Supply_Stop  = 0x00, //???
	Shoot_Sustain = 0x01, //????
	Shoot_Plugins = 0x02, //????
	Shoot_Single   = 0x03,
  Supply_reverse = 0x04,
}Shoot_t;

typedef struct{
	bool is_enable;					//检测使能
	uint16_t cnt;					//摩擦轮掉速计数器
	bool now_shoot_state;			//当前射击状态
	uint16_t cnt_all_17mm;			//17mm弹丸总计数器
}shoot_detect_t;

typedef struct 
{
    DjiMotorInitConfig_s Shoot_left_config;
    DjiMotorInitConfig_s Shoot_right_config;
	DjiMotorInitConfig_s Shoot_supply_config;
    float Shoot_target;
    float Shoot_limit;

	float Shoot_supply_target;
	float Shoot_supply_limit;
	float shoot_freq;
	uint8_t shoot_delay;
	uint8_t Paw_number;
}ShootConfig_s;

typedef struct 
{
    DjiMotorInstance_s *shoot_left;
    DjiMotorInstance_s *shoot_right;
    float Shoot_target;
    float Shoot_limit;

	DjiMotorInstance_s *shoot_supply;
	uint16_t cnt_supply_shoot;
	uint16_t cnt_supply_stuck;
	float shoot_freq;
	float Supply_target;
	float Final_position_target;
	float Position_target;
	uint8_t Paw_number;
	uint8_t shoot_delay;
	float Shoot_supply_limit;
	shoot_detect_t shoot_detect;
}ShootInstance_s;

ShootInstance_s *Shoot_Register(ShootConfig_s *config);
void Shoot_Stop(ShootInstance_s *shoot_instance);
void Shoot_Start(ShootInstance_s *shoot_instance);
void Shoot_Enable(ShootInstance_s *shoot_instance);
void Shoot_Disable(ShootInstance_s *shoot_instance);
void Shoot_Detect(ShootInstance_s *shoot_instance);
void Shoot_Supply_Position(ShootInstance_s *shoot_instance,uint8_t time_delay,bool Shoot_state,Shoot_t mode);
#endif