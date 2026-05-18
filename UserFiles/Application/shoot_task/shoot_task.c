#include "shoot_task.h"
#include "dvc_minipc.h"
#include "math.h"
#define SHOOT_TASK_DELAY 1
ShootInstance_s *shoot;
extern robot_state_t *robot_state;

extern Computer_Rx_Message_t Computer_Rx_Message;

ShootConfig_s shoot_config =
{
    .Shoot_target = 1200.0f,//6500.0f
    .Shoot_limit =6500.0f,
    .Shoot_left_config=
    {
        .type = M3508,
        .reduction_ratio = 1.0f,
        .control_mode = DJI_VELOCITY,
        .topic_name = "shoot_left",
        .velocity_pid_config =
        {
            .kp = 40.0f,//200.0f,
            .ki = 0.50f,//1.2f,
            .kd = 0.0f,//90.0f,
            .i_max = 1000.0f,
            .out_max = 16384.0f
        },
        .can_config =
        {
            .rx_id =0X201,
            .tx_id =0X200,
            .can_number = 2,
        }
    },
    .Shoot_right_config =
    {
        .type = M3508,
        .control_mode = DJI_VELOCITY,
        .reduction_ratio = 1.0f,
        .topic_name = "shoot_right",
        .velocity_pid_config =
        {
            .kp = 40.0f,//200.0f,
            .ki = 0.5f,//1.2f,
            .kd = 0.0f,//90.0f,
            .i_max = 1000.0f,
            .out_max = 16384.0f
        },
        .can_config =
        {
            .rx_id =0X202,
            .tx_id =0X200,
            .can_number = 2
        }
    },
    .shoot_freq = 4.0f,
    .Paw_number = 9,
    .shoot_delay = 66,
    .Shoot_supply_config ={
        .control_mode = DJI_POSITION,
        .reduction_ratio = 45.0f,
        .type = M2006,
        .topic_name = "shoot_supply",
        .velocity_pid_config ={
            .kp = 300.0f,//7.0f,
            .ki = 0.0f,//0.01f,
            .kd = 30.0f,//90.0f,
            .i_max = 1000.0f,
            .out_max = 10000.0f,//0.0f
        },
        .angle_pid_config = {
            .kp = 400.0f,
            .ki = 0.0f,
            .kd = 0.0f,
            .angle_max = 6.283185f,
            .i_max = 10.0f,
            .out_max = 400.0f,
        },
        .can_config ={
            .rx_id =0X205,
            .tx_id =0X1FF,
            .can_number = 1,
        }
    }
};
int16_t left_vel,right_vel;
int32_t delta_vel;

Shoot_t type = Supply_Stop;
bool state__ = false;

void Shoot_Task(void const * argument){
  shoot = Shoot_Register(&shoot_config);
    while(shoot->shoot_supply->message.rotor_position == 0 || shoot->shoot_supply->message.rotor_last_position == 0){
        osDelay(1 );
    }
    osDelay(5000);
    shoot->Final_position_target = shoot->shoot_supply->message.out_position;
    shoot->shoot_supply->target_position = shoot->shoot_supply->message.out_position;
    TickType_t xLastWakeTime;
    xLastWakeTime = xTaskGetTickCount();
for(;;){
    left_vel = shoot->shoot_left->message.out_velocity;
    right_vel = -shoot->shoot_right->message.out_velocity;
    delta_vel = left_vel - right_vel;
    if (delta_vel >9000){
        delta_vel = 0 ;
    }
    Shoot_Enable(shoot);
    if(type !=Supply_Stop){
        Shoot_Start(shoot);
    }
    else{
        Shoot_Stop(shoot);
    }
    Shoot_Detect(shoot);
    static uint16_t cnt_shoot = 0;
    if (shoot->shoot_left->can_instance->cnt ==cnt_shoot){
        robot_state->frc_alive = false;
    }else robot_state->frc_alive = true;
    cnt_shoot = shoot->shoot_left->can_instance->cnt;
    if (type != Supply_Stop) {
        Shoot_Supply_Position(shoot,SHOOT_TASK_DELAY,state__,type);
    }
    else{
        shoot->shoot_supply->output = 0.0f;
        shoot->Final_position_target = shoot->shoot_supply->message.out_position;
        shoot->shoot_supply->target_position = shoot->shoot_supply->message.out_position;
    }
    Motor_Dji_Transmit(shoot->shoot_supply);
    vTaskDelayUntil(&xLastWakeTime, SHOOT_TASK_DELAY);
  }
}