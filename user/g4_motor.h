#ifndef __G4_MOTOR_H
#define __G4_MOTOR_H

#include "canfestival.h"
#include "stm32f10x.h"



// G4 控制指令类型定义 (Byte 0)
typedef enum {
    CMD_TYPE_DISABLE    = 0,  
    CMD_TYPE_ENABLE     = 1,  
    CMD_TYPE_QUICKSTOP  = 2,  
    CMD_TYPE_HALT       = 3   
} G4_CmdType;


// G4 控制标志位定义 (Byte 2)
// Bit 0: 新位置触发信号 / 回零开始信号
#define G4_FLAG_TRIGGER    0x01   //bit 0 =1触发, 0不触发
// Bit 1: 相对运动模式标志 
#define G4_FLAG_RELATIVE   0x02   //bit 1 =1相对, 0绝对


extern volatile uint8_t g_g4_fault_status;


void Driver_Send_Command(void);
void Driver_Send_Param(uint8_t param_type, uint8_t subidx, int32_t val);
void Sync_Params_To_G4(void);


#endif
