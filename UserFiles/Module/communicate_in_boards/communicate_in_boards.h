#ifndef COMMUNICATE_IN_BOARDS_H
#define COMMUNICATE_IN_BOARDS_H
#include "bsp_can.h"
#include "robot_config.h"
#include "shoot_fun.h"
#include "robot_app_task.h"
#include "shoot_fun.h"
#include "app_ins_task.h"

#pragma pack(1)
typedef enum{
    CHASSIS_DISABLE = 0,
    CHASSIS_SHUTDOWN = 1,
    CHASSIS_STANDUP = 2,
    CHASSIS_STANDING = 3,
    CHASSIS_FLYING = 4,
    CHASSIS_UPSTEP = 5,
}ChassisState_e;
typedef struct {
    float Vw;                   //角速度[0:15]
    uint8_t shoot_limit;        //射速上限[32:39]
    uint8_t cooling_value;      // 冷却[40:47]
    uint8_t current_shoot_value;  //当前热量[48:55]
    //裁判系统数据
    ChassisState_e chassis_state;//[56:58]
}processed_receive_data;
typedef struct {
    bool robot_state;           //使能状态[0：0]
    bool supercap_state;         //超电[1:1]
    bool gyro_state;       //小陀螺状态[2:2]
    uint8_t target_l0;        //目标腿长[8:15]
    float Vx;                   //前后速度[16:31]
    float Vw_gimbal;        //云台角速度[32:47]

    bool ui_flash;
    bool FRC_alive_left;
    bool FRC_alive_right;
    bool FRC_open;
    bool supply_open;
    bool auto_aim_fu;
    bool auto_aim_outpost;
    bool find_bool ;
    //UI数据[48:55]
}processed_send_data;

#pragma pack()

typedef struct {
    char* topic_name;
    CanInstance_s *can_instance;


    processed_receive_data receive_data;
    processed_send_data send_data;

    void *parent_ptr_shoot;
    void *parent_ptr_state;
}communicateInstance_s;

typedef struct {

    char* topic_name;
    CanInitConfig_s can_config;

    void *parent_ptr_shoot;
    robot_state_t *parent_ptr_state;
}communicateInitConfig_s;


communicateInstance_s *Communicate_Register(communicateInitConfig_s *communicate_config);

bool Communicate_Transmit(communicateInstance_s *instance);






#endif //COMMUNICATE_IN_BOARDS_H
