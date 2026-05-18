#include "gimbal_task.h"

#include "bsp_dwt.h"
#include "main.h"

#define  GIMBAL_TASK_DELAY 1

float yaw_tar = 0.0f;
float pitch_tar = 0.0f;
uint16_t cnt = 0;
uint8_t flag = 0;
bool state = false;
float dpi_x =10.0f;
float dpi_y =8.0f;

extern robot_state_t *robot_state;
extern communicateInstance_s *Ccb_up;
extern VtmInstance_s *Vtm;
extern Et08aInstance_s *remote;
extern quaternions_struct_t Quater;
extern  Computer_Rx_Message_t Computer_Rx_Message;
float Set_Yaw_add = 0.0f;
float Set_Pitch_add = 0.0f;
GimbalInstance_s *Gimbal;

static GimbalInitConfig_s Gimbal_config={
	.coeff_gravity = { -1.70226329f, 0.61093573f, 2.40233522f, -0.87503491f, -1.18280590f, 0.54674146f, 0.27779713f, -0.09849037f, 0.74864370f},
	.coeff_Vw = -1.06f,
	.gimbal_pitch_max = 34.35f,  // 云台俯仰最大角度(rad),
	.gimbal_pitch_min = -11.0f,
	.gimbal_yaw_motor_config = {
		.control_mode = DM_VELOCITY,
		.topic_name = "yaw_motor",
		.can_config = {
			.can_number = 1,
			.tx_id = 0x09,
			.rx_id = 0x19,
		},
		.angle_pid_config =
		{
			.kp = 0.75f,//0.4f,//0.4f
			.ki = 0.0f,
			.kd = 12.0f,
			.kf = 0.00f,
			.out_max = 45.0f,
			.i_max = 30.0f,
			.angle_max = 360.0f,
	   },
	   .velocity_pid_config =
	   {
	   		.kp = 0.9f,//0.75f,//0.9f,//1.3f,
	   		.ki = 0.030f,//0.015f,//0.02f,
			.kd = 0.0f,
		   //.kf = 0.0f,//10.0f
			.i_variable_min =0.00001f,
		   .i_variable_max = 5.0f,
		   .out_max = 18.0f,
		   .i_max = 2.0f,
	  },
	   .parameters = {
	   	.pos_max=3.141593f,
		   .tor_max=18.0f,
		   .vel_max=45.0f
	   },
   },
   .gimbal_pitch_motor_config = {
   	.control_mode = DM_VELOCITY,
	   .topic_name = "pitch_motor",
	   .can_config = {
	   	.can_number = 1,
		   .tx_id = 0x01,
		   .rx_id = 0x11,
	   },
	   .parameters = {
	   	.pos_max=3.141593f,
		   .tor_max=18.0f,
		   .vel_max=45.0f
	   },
   	.angle_pid_config =
	   {
	   	.kp = 0.8f,//0.8f,
		   .ki = 0.0f,
		   .kd = 12.0f,//8.5f,
		   .kf = 10.0f,
		   .out_max = 45.0f,
		   .i_max = 30.0f,
	   },
	   .velocity_pid_config =
	   {
	   	.kp = 0.70f,//1.1f,
		   .ki = 0.0175f,//0.008f,
		   .kd = 0.0f,
		   .i_variable_min =0.0001f,
		   .i_variable_max = 5.0f,
		   .out_max = 18.0f,
		   .i_max = 4.0f,
	   },
   },
	.yaw_angle_pid = {
		.kp = 0.0f,
	.angle_max =  6.28f,
	},
	.yaw_velocity_pid = {
		.kp = 0.0f,
		.out_max = 10.0f,
	},
};
fliter_config max = {
	.prev_output= 0.0f,
	.freq[0] = 1000.0f,
	.freq[1] = 20.0f,
	.initialized = 0,

};
static void Gimbal_Init(GimbalInstance_s *Gimbal){
	while(Quater.yaw==0)
	{
		 osDelay(1); 
	}
	Gimbal->Set_Yaw_IMU = Quater.yaw;
	Gimbal->Set_Pitch_IMU = 0 ;}
void Gimbal_Task(void const * argument)
{
	Gimbal = Gimbal_Register(&Gimbal_config);
	Gimbal_Init(Gimbal);
	MX_USB_DEVICE_Init();
	Computer_Init();
	TickType_t xLastWakeTime;
	xLastWakeTime = xTaskGetTickCount();
  for(;;)
  {
  	Gimbal->max = Quater.pitch-180.0f/3.141593f*(Gimbal->pitch_motor->message.out_position - PITCH_ZERO_ENCODER)+ Gimbal->gimbal_pitch_max;
  	Lowpass_fliter(&Gimbal->max,&Gimbal->max,&max);
  	Gimbal->min = Gimbal->max - Gimbal->gimbal_pitch_max + Gimbal->gimbal_pitch_min;
  	if ((flag & 0x02) == 0x02) {
  		Set_Pitch_add = Target_Add(&cnt,&Set_Pitch_add,5,2000,2.5,3254)
		  +Target_Add(&cnt,&Set_Pitch_add,4,5420,0,0)
		  +Target_Add(&cnt,&Set_Pitch_add,1,900,0,0)
		  +Target_Add(&cnt,&Set_Pitch_add,0.1f,44,0.025f,3254)
		  +Target_Add(&cnt,&Set_Pitch_add,0.005f,5420,0.5f,300)
		  +Target_Add(&cnt,&Set_Pitch_add,0.04f,90,0,0)
		  ;
  	}
    if(!state){
    do{
	    Gimbal_Disable(Gimbal);
    	vTaskDelayUntil(&xLastWakeTime, GIMBAL_TASK_DELAY);
    }while( Gimbal->pitch_motor->motor_state == DM_ENABLE || Gimbal->yaw_motor->motor_state == DM_ENABLE );
    	Gimbal->Set_Yaw_IMU = Quater.yaw;
}else{
    	while( Gimbal->pitch_motor->motor_state == DM_DISABLE || Gimbal->yaw_motor->motor_state == DM_DISABLE){
    		Gimbal_Enable(Gimbal);
		  	vTaskDelayUntil(&xLastWakeTime, GIMBAL_TASK_DELAY);
    	};
    	if (Computer_Rx_Message.find_bool == '1'||Computer_Rx_Message.find_bool == 1){
    		Ccb_up->send_data.find_bool  = true;
    	}else	Ccb_up->send_data.find_bool = false;
    	if (Ccb_up->receive_data.chassis_state == CHASSIS_SHUTDOWN || Ccb_up->receive_data.chassis_state == CHASSIS_STANDUP){
			Gimbal->mode = GIMBAL_POSITION_UPSIDEDOWN;
		}else if (Ccb_up->send_data.find_bool  == true&&Computer_Rx_Message.start =='s' && (robot_state->shoot_type == Shoot_Plugins || robot_state->shoot_type == Shoot_Single) &&(Computer_Rx_Message.yaw != 0.0000f || Computer_Rx_Message.pitch != 0.000f)) {
			if (Gimbal->mode!= GIMBAL_POSITION_VELOCITY_NORMAL){
				Gimbal->mode = GIMBAL_POSITION_VELOCITY_NORMAL;
			}
			Gimbal->Set_Yaw_Velocity = Computer_Rx_Message.yaw_vel ;
			Gimbal->Set_Pitch_Velocity = Computer_Rx_Message.pitch_vel ;
			Gimbal->Set_Yaw_IMU = Computer_Rx_Message.yaw;
			Gimbal->Set_Pitch_IMU = Computer_Rx_Message.pitch;
			}else if(robot_state->robot_control_mode == ROBOT_MODE_DT7  ){
        	if (Gimbal->mode != GIMBAL_POSITION_NORMAL){
				Gimbal->mode = GIMBAL_POSITION_NORMAL;
				Gimbal->Set_Yaw_IMU = Quater.yaw;
        		Gimbal->Set_Pitch_IMU = Quater.pitch;
        	}
        	if (abs(remote->lx)>10)
            Gimbal->Set_Yaw_IMU -= (float)(remote->lx) *540.0f/660000.0f;
        	if (abs(remote->ly)>10)
            Gimbal->Set_Pitch_IMU += (float)(remote->ly) *180.0f/660000.0f/5.0f;
        }else if(robot_state->robot_control_mode == ROBOT_MODE_KEYBOARD){
        	if (Gimbal->mode != GIMBAL_POSITION_NORMAL){
        		Gimbal->mode = GIMBAL_POSITION_NORMAL;
        		Gimbal->Set_Yaw_IMU = Quater.yaw;
        		Gimbal->Set_Pitch_IMU = Quater.pitch;
        	}
        	if (Vtm->keyboard_instance->keys_state.mouse_y !=256 &&abs(Vtm->keyboard_instance->keys_state.mouse_y)<10000 && abs(Vtm->keyboard_instance->keys_state.mouse_y) >40)    Gimbal->Set_Pitch_IMU += (float)Vtm->keyboard_instance->keys_state.mouse_y * 0.0001f * dpi_y;
        	if (Vtm->keyboard_instance->keys_state.mouse_y !=256 && abs(Vtm->keyboard_instance->keys_state.mouse_x)<10000 && abs(Vtm->keyboard_instance->keys_state.mouse_x)>40)Gimbal->Set_Yaw_IMU -= (float)Vtm->keyboard_instance->keys_state.mouse_x * 0.0001f * dpi_x;
        }
    	if ((flag & 0x01) == 0x01) {
    		Set_Yaw_add = Target_Add(&cnt,&Set_Yaw_add,10,2000,5,3254)
    		+Target_Add(&cnt,&Set_Yaw_add,8,5420,0,0)
    		+Target_Add(&cnt,&Set_Yaw_add,2,900,0,0)
    		+Target_Add(&cnt,&Set_Yaw_add,0.2f,44,0.05,3254)
			+Target_Add(&cnt,&Set_Yaw_add,0.01f,5420,1,300)
			+Target_Add(&cnt,&Set_Yaw_add,0.08f,90,0,0)
    		;
    	}
    	if (fabsf(Gimbal->yaw_motor->message.out_position - YAW_ZERO) <0.4f || fabsf(Gimbal->yaw_motor->message.out_position - YAW_HALF) <0.4f || Ccb_up->receive_data.chassis_state == CHASSIS_STANDING ||Ccb_up->receive_data.chassis_state == CHASSIS_FLYING ||Ccb_up->receive_data.chassis_state == CHASSIS_UPSTEP){
    	robot_state->Start_mode = Already;
    	}else robot_state->Start_mode = Disable;

    Gimbal_Control(Gimbal,Quater.yaw,-Quater.Gyro[2],Quater.Gyro[1],Quater.pitch,Set_Yaw_add,Set_Pitch_add,Ccb_up->receive_data.Vw,0);
    }

		yaw_tar = Gimbal->Set_Yaw_IMU + Set_Yaw_add;
  		pitch_tar = Gimbal->Set_Pitch_IMU + Set_Pitch_add;
  		Computer_Tx();
	  	vTaskDelayUntil(&xLastWakeTime, GIMBAL_TASK_DELAY);
	}
}