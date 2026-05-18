#include "dev_et08a.h"
#include  "robot_app_task.h"
#include  "FreeRTOS.h"
#include  "task.h"
#include  "cmsis_os.h"
#include "bsp_log.h"
#include "communicate_in_boards.h"
#include "gimbal_task.h"

#define ROBOT_APP_TASK_DELAY 10

float dpi =6.0f;
uint16_t trigger_jumping;
uint16_t cnt_last_dr16=0;
uint16_t cnt_dr16_lost = 0;

extern  Computer_Rx_Message_t Computer_Rx_Message;


static float chassisSlope(float slope, float now, float target){
    if (target > now){
        if ((target - now) < slope){
            return target;
        }else{
            return (now + slope);
        }
    }else if (target < now){
        if ((now - target) < slope){
            return target;
        }else{
            return (now - slope);
        }
    }
    return target;
}



float Vx,Vw =0.0f;



VtmInstance_s *Vtm ;
VtmConfig kb_cfg ={
    .W= continuous,
    .A= single,
    .S= continuous,
    .D= single,
    .Z = single,
    .X= click,
    .E= click,
    .Q= click,
    .R= click,
    .SHIFT= continuous,
    // .F= single,
    // .G= single,
    .CTRL= single,
    .C= single,
    // .V= single,
    .B= continuous,
    .husart = &huart6,
};

static robot_state_t *State_register(void)
{
    robot_state_t *robot_state_instance = (robot_state_t *)pvPortMalloc(sizeof(robot_state_t));
    if (robot_state_instance == NULL) {
        vPortFree(robot_state_instance);
        return NULL;
    }
    robot_state_instance->robot_control_mode = ROBOT_MODE_DISABLED;
    robot_state_instance->shoot_type = Supply_Stop;
    robot_state_instance->shoot_state = false;
    robot_state_instance->gyro_state = false;
    robot_state_instance->balance_enable = false;
    robot_state_instance->Chassis_velocity.Vx = 0.0f;
    robot_state_instance->Chassis_velocity.Vw = 0.0f;
    return robot_state_instance;
}

float Acc_x,Acc_y =0.0f;
float r = 1800.0f,r1 =5000.0f;

Et08aInstance_s *remote;
robot_state_t *robot_state;
communicateInstance_s *Ccb_up;
extern GimbalInstance_s *Gimbal;
extern ShootInstance_s *shoot;
float initial_speed =0.0f;
void Robot_App_Task(void const * argument)
{
    robot_state = State_register();
    remote = Et08a_Register(&huart3);
    if (remote == NULL) {
        Log_Error("Dr16 died");
            osDelay(100);
    }
    Vtm = Vtm_Register(kb_cfg);
    osDelay(1000);
    communicateInitConfig_s Ccb_Config ={
        .topic_name = "ccb_up",
        .can_config = {
            .can_number = 1,//1111
            .rx_id = 0x91,
            .tx_id = 0x78,
        },
        .parent_ptr_state = robot_state,
        .parent_ptr_shoot = shoot,
    };

    Ccb_up = Communicate_Register(&Ccb_Config);
while (Quater.yaw ==0.0f){osDelay(1);}
    TickType_t xLastWakeTime;
    xLastWakeTime = osKernelSysTick();
    for(;;){
        if (Vtm->keyboard_instance->keys_state.Z.state) robot_state->robot_control_mode = ROBOT_MODE_KEYBOARD;
        else {
        if (cnt_last_dr16 ==remote->uart_instance->rx_cnt && cnt_last_dr16 !=0 && remote->uart_instance->rx_cnt !=0) {
            cnt_dr16_lost ++;
            if (cnt_dr16_lost >= 2000/ROBOT_APP_TASK_DELAY) {
                if (robot_state->robot_control_mode != ROBOT_MODE_KEYBOARD){
                    robot_state->robot_control_mode = ROBOT_MODE_DISABLED;
                    robot_state->shoot_type = Supply_Stop;
                    robot_state->gyro_state = false;
                    robot_state->shoot_state = false;
                    HAL_UART_DMAStop(remote->uart_instance->uart_handle);
                    memset(remote->uart_instance->rx_buff,0,remote->uart_instance->rx_len);
                    vTaskDelayUntil( &xLastWakeTime, ROBOT_APP_TASK_DELAY );
                    HAL_UART_Receive_DMA(remote->uart_instance->uart_handle, remote->uart_instance->rx_buff, remote->uart_instance->rx_len); // 重新启动DMA接收
                }
                cnt_dr16_lost = 0;
            }
        }else{
            cnt_last_dr16 = remote->uart_instance->rx_cnt ;
            cnt_dr16_lost = 0;
                if (remote->sd == 1 && robot_state->robot_control_mode != ROBOT_MODE_DISABLED){
                    robot_state->balance_enable = false;
                }else if (remote->sd == 2 && robot_state->robot_control_mode != ROBOT_MODE_DISABLED){
                    robot_state->balance_enable = true;
                    uint8_t target_l0 = (remote->rd/10) +25;
                    Ccb_up->send_data.target_l0 = fminf(fmaxf(target_l0,L_MIN), L_MAX);
                }
                switch(remote->sb){
                case 1 :
                    robot_state->shoot_type = Supply_Stop;
                    robot_state->shoot_state =false;
                    switch(remote->sc)
                    {
                    case 1:
                        robot_state->robot_control_mode = ROBOT_MODE_DISABLED;
                        break;
                    case 2:
                        robot_state->robot_control_mode = ROBOT_MODE_KEYBOARD;
                        break;
                    case 3:
                        robot_state->robot_control_mode = ROBOT_MODE_DT7;
                        break;
                    default:
                        robot_state->robot_control_mode = ROBOT_MODE_DISABLED;
                        break;
                    }
                    break;
                case 2:
                    if (robot_state->robot_control_mode == ROBOT_MODE_DT7) {
                        switch (remote->sc) {
                        case 1:
                            robot_state->shoot_type = Shoot_Plugins;
                            break;
                        case 2:
                            robot_state->shoot_type = Shoot_Single;
                            break;
                        case 3:
                            robot_state->shoot_type = Shoot_Sustain;
                            break;
                        default:
                            robot_state->shoot_type = Supply_Stop;
                            break;
                        }
                        if (robot_state->shoot_type != Supply_Stop){
                            if(remote->t2>=160)
                            {
                                robot_state->shoot_state =true;
                            }
                            else if(remote->t2 <= - 170){
                                robot_state->shoot_type = Supply_reverse;
                                robot_state->shoot_state = true;
                            }
                            else if (robot_state->shoot_type == Shoot_Plugins && Computer_Rx_Message.fire_bools == '1'){
                                robot_state->shoot_state = false;
                            }
                            else{
                                robot_state->shoot_state = false;
                            }
                        }
                    }
                    break;
                case 3:
                    robot_state->shoot_type = Supply_Stop;
                    robot_state->shoot_state = false;
                    if (robot_state->robot_control_mode == ROBOT_MODE_DT7) {
                        switch (remote->sc) {
                        case 1:
                            robot_state->gyro_state = false;
                            break;
                        case 2:
                            robot_state->gyro_state = true;
                            break;
                        case 3:
                            robot_state->gyro_state =  false;
                            break;
                        default:
                            robot_state->gyro_state = false;
                            break;
                        }
                    }
                    break;
                }
            }
        }
            if (robot_state->robot_control_mode == ROBOT_MODE_DISABLED) {
                robot_state->shoot_type = Supply_Stop;
                robot_state->gyro_state = false;
                robot_state->shoot_state = false;
            }
            else if (robot_state->robot_control_mode == ROBOT_MODE_DT7) {
                if(abs(remote->ry)> 10)    robot_state->Chassis_velocity.Vx = remote->ry*dpi/1320.0f;
                else robot_state->Chassis_velocity.Vx = 0.0f;
                if (abs(remote->rx)> 50)   robot_state->Chassis_velocity.Vw = remote->lx*3.0f/660000.0f*M_PI;
                else robot_state->Chassis_velocity.Vw = 0.0f;
             }
            else{
                if (Vtm->keyboard_instance->keys_state.W.state)
                    robot_state->Chassis_velocity.Vx = chassisSlope(0.1f,robot_state->Chassis_velocity.Vx,dpi);
                else if (Vtm->keyboard_instance->keys_state.S.state)
                    robot_state->Chassis_velocity.Vx = chassisSlope(0.1f,robot_state->Chassis_velocity.Vx,-dpi);
                else
                    robot_state->Chassis_velocity.Vx = 0.0f;
                if (Vtm->keyboard_instance->keys_state.R.state){
                    robot_state->balance_enable = true;
                }else if (Ccb_up->receive_data.chassis_state ==CHASSIS_SHUTDOWN || Ccb_up->receive_data.chassis_state == CHASSIS_DISABLE){
                    robot_state->balance_enable = false;
                }
                // if (Vtm->keyboard_instance->keys_state.A.state)robot_state->Chassis_velocity.Vx = robot_state->Chassis_velocity.Vx * 1.414f;
                // else if (Vtm->keyboard_instance->keys_state.D.state)robot_state->Chassis_velocity.Vx *=1.414f;
                if (Vtm->keyboard_instance->keys_state.C.state) robot_state->supercap_state =true;//开超电
                else robot_state->supercap_state = false;//关超电

                if (Vtm->keyboard_instance->keys_state.CTRL.state){
                    if (Vtm->keyboard_instance->keys_state.RIGHT_MOUSE.state) robot_state->shoot_type = Shoot_Plugins;
                    else robot_state->shoot_type = Shoot_Sustain;
                    if (Vtm->keyboard_instance->keys_state.LEFT_MOUSE.state) robot_state->shoot_state = true;
                    else robot_state->shoot_state = false;
                }else{
                    robot_state->shoot_type = Supply_Stop;
                    robot_state->shoot_state = false;
                }
                if (Vtm->keyboard_instance->keys_state.SHIFT.state) robot_state->gyro_state = true;
                else{
                    robot_state->gyro_state = false;

                    if (Vtm->keyboard_instance->keys_state.A.state){
                        robot_state->target_l0 = 20;
                    }else if (Vtm->keyboard_instance->keys_state.D.state){
                        robot_state->target_l0 = 230;
                    }else{
                        robot_state->target_l0 = 128;
                    }
                }
                if (Vtm->keyboard_instance->keys_state.X.state){
                    Gimbal->Set_Yaw_IMU -= 180.0f;//一键转向
                    Vtm->keyboard_instance->keys_state.X.state =false;
                }else if (Vtm->keyboard_instance->keys_state.Q.state){
                    Gimbal->Set_Yaw_IMU += 90.0f;//一键转向
                    Vtm->keyboard_instance->keys_state.Q.state =false;
                }else if (Vtm->keyboard_instance->keys_state.E.state){
                    Gimbal->Set_Yaw_IMU -= 90.0f;//一键转向
                    Vtm->keyboard_instance->keys_state.E.state =false;
                }
                shoot->Shoot_target += (float)Vtm->keyboard_instance->keys_state.mouse_z * 0.05f;
            }
        if (Vtm->keyboard_instance->keys_state.B.state) robot_state->ui_flash = true;
        else robot_state->ui_flash = false;
        Communicate_Transmit(Ccb_up);
      //  Keyboard_Control_Update(Vtm->keyboard_instance);
        vTaskDelayUntil( &xLastWakeTime, ROBOT_APP_TASK_DELAY );
        Dwt_Delay(0.0005);
    }
}
