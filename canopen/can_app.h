#ifndef __CAN_APP_H
#define __CAN_APP_H

#include <stdint.h>


extern int8_t g_current_mode;
extern uint8_t g_cmd_type;
extern uint8_t g_control_flags;
extern int8_t g_homing_method;
extern int32_t g_target_vel;
extern int32_t g_target_pos;
extern int16_t g_target_trq;


void User_Slave_Init(void);
void CAN_App_Dispatch(void);
void CAN_App_Check_G4_Watchdog(void);


#endif
