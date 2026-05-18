#ifndef __ROBOT_APP_TASK_H__
#define __ROBOT_APP_TASK_H__

#include "stdbool.h"
#include "alg_chassis_calc.h"
#include "shoot_fun.h"
#include "vtm.h"
#include "alg_fliter.h"

#define L_MAX 28
#define L_MIN 13

typedef enum
{
    ROBOT_MODE_DISABLED = 0,
    ROBOT_MODE_DT7 = 1,
    ROBOT_MODE_KEYBOARD = 2,
} robot_control_t;

typedef enum{
    ROBOT_MODE_DOG = 0,
    ROBOT_MODE_BALANCE,
}ChassisMode_e;

// typedef enum {
//     off = 0x00,
//     fire = 0x01,
// }ShootState;
typedef struct{
    float Vx;
    float Vw;
}chassis_vel;
typedef enum{
    Disable = 0,
    Already = 1,
}Start_t;
typedef struct
{
    robot_control_t robot_control_mode;
    Start_t Start_mode;
    Shoot_t shoot_type;
    bool balance_enable;
    bool shoot_state;
    bool gyro_state;
    bool supercap_state;
    bool frc_alive;
    bool ui_flash;
    uint8_t target_l0;
    chassis_vel Chassis_velocity;
} robot_state_t;



#endif