//
// Created by supernova on 25-10-12.
//


#include "communicate_in_boards.h"
#include "robot_config.h"
#include <string.h>

static int float_to_uint(const float x_float, const float x_min, const float x_max, const int bits){
    const float span = x_max - x_min;
    const float offset = x_min;
    return (long int)((x_float - offset) * ((float)((1 << bits) - 1)) / span);
}
static float uint_to_float(const int x_int, const float x_min, const float x_max, const int bits){
    const float span = x_max - x_min;
    const float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}

static bool communicate_processing(communicateInstance_s *instance){
    if(instance == NULL){
        return  false;
    }

    robot_state_t *state = (instance->parent_ptr_state);
    if (state == NULL) {
        return false;
    }

    instance->send_data.robot_state = (state->robot_control_mode != ROBOT_MODE_DISABLED)&&state->Start_mode&&state->balance_enable;
    instance->send_data.supercap_state = state->supercap_state;
    instance->send_data.gyro_state = state->gyro_state;
    instance->send_data.target_l0 = state->target_l0;
    instance->send_data.Vx = state->Chassis_velocity.Vx;
    instance->send_data.Vw_gimbal = Quater.Gyro[2];
    instance->send_data.ui_flash = state->ui_flash;
    instance->send_data.FRC_alive_left = state->frc_alive;
    instance->send_data.FRC_alive_right = state->frc_alive;
    instance->send_data.FRC_open = state->frc_alive;
    instance->send_data.supply_open = state->shoot_state;
    instance->send_data.auto_aim_fu = false;
    instance->send_data.auto_aim_outpost = false;

    const uint16_t Vx_tmp = float_to_uint(instance->send_data.Vx, -20,20 , 16);
    const uint16_t Vw_tmp = float_to_uint(instance->send_data.Vw_gimbal, -20, 20, 16);
    const uint8_t ui_flags =
            ((uint8_t)instance->send_data.ui_flash & 0x01) |
            (((uint8_t)instance->send_data.FRC_alive_left & 0x01) << 1) |
            (((uint8_t)instance->send_data.FRC_alive_right & 0x01) << 2) |
            (((uint8_t)instance->send_data.FRC_open & 0x01) << 3) |
            (((uint8_t)instance->send_data.supply_open & 0x01) << 4) |
            (((uint8_t)instance->send_data.auto_aim_fu & 0x01) << 5) |
            (((uint8_t)instance->send_data.auto_aim_outpost & 0x01) << 6) |
            (((uint8_t)instance->send_data.find_bool & 0x01) << 7);

    instance->can_instance->tx_buff[0] = ((uint8_t)instance->send_data.robot_state & 0x01)
                                         | (((uint8_t)instance->send_data.supercap_state & 0x01) << 1)
                                         | (((uint8_t)instance->send_data.gyro_state & 0x01) << 3);
    instance->can_instance->tx_buff[1] = (uint8_t)(instance->send_data.target_l0);
    instance->can_instance->tx_buff[2] = (uint8_t)(Vx_tmp >> 8);
    instance->can_instance->tx_buff[3] = (uint8_t)Vx_tmp;
    instance->can_instance->tx_buff[4] = (uint8_t)(Vw_tmp >> 8);
    instance->can_instance->tx_buff[5] = (uint8_t)Vw_tmp;
    instance->can_instance->tx_buff[6] = ui_flags;
    instance->can_instance->tx_buff[7] = 0x00;

    return true;
}
static void communicate_decode(CanInstance_s *can_instance) {
    if (can_instance == NULL) {
        return;
    }
    const uint8_t *rx_buff = can_instance->rx_buff;
    communicateInstance_s *instance = can_instance->parent_ptr;
    if (instance == NULL) {
        return;
    }

    const uint16_t Vw_tmp =
            ((uint16_t)rx_buff[0] ) |
            ((uint16_t)rx_buff[1] << 8);
    instance->receive_data.Vw = uint_to_float(Vw_tmp, -20.0f, 20.0f, 16);
    instance->receive_data.shoot_limit = rx_buff[2];
    instance->receive_data.cooling_value = rx_buff[3];
    instance->receive_data.current_shoot_value = rx_buff[4];
    instance->receive_data.chassis_state = (rx_buff[5]&0x07) ;
}



communicateInstance_s *Communicate_Register(communicateInitConfig_s *communicate_config){
    if(communicate_config == NULL){
        return NULL;
    }
    communicateInstance_s* instance = (communicateInstance_s*)user_malloc(sizeof(communicateInstance_s));
    if(instance == NULL){
        user_free(instance);
        return NULL;
    }

    memset(instance, 0, sizeof(communicateInstance_s));

    instance->topic_name = communicate_config->topic_name;
    communicate_config->can_config.topic_name = communicate_config->topic_name;


    communicate_config->can_config.can_module_callback = communicate_decode;

    communicate_config->can_config.parent_ptr = instance;

    instance->can_instance = Can_Register(&communicate_config->can_config);

    if(instance->can_instance == NULL){
        user_free(instance);
        return NULL;
    }
#ifdef BOARD_UP
    instance->parent_ptr_shoot = communicate_config->parent_ptr_shoot;
    instance->parent_ptr_state = communicate_config->parent_ptr_state;
#elif defined BOARD_DOWN
    instance->parent_ptr_referee = communicate_config->parent_ptr_referee;
    instance->parent_ptr_chassis = communicate_config->parent_ptr_chassis;
    #endif

    return instance;
}

bool Communicate_Transmit(communicateInstance_s *instance){
    if(instance == NULL){
        return false;
    }
    return communicate_processing(instance) && Can_Transmit(instance->can_instance);
}

