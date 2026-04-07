#include "g4_motor.h"
#include "TestSlave.h"
#include "can_app.h"



// 引入 can.c 中的发送函数
extern uint8_t canSend(CAN_PORT notused, Message *message);

volatile uint8_t g_g4_fault_status;  // 0=正常, 1=G4报错


#define ID_G4_CMD      0x010   // 从站 -> 电机板 (控制指令)
#define ID_G4_PARAM    0x012   // 参数配置帧


extern int8_t   g_current_mode;
extern uint8_t  g_cmd_type;
extern uint8_t  g_control_flags;
extern int8_t   g_homing_method;
extern int32_t  g_target_vel;
extern int32_t  g_target_pos;
extern int16_t  g_target_trq;



typedef enum {
    G4_PARAM_MAX_TORQUE        = 1,   // 0x6072
    G4_PARAM_MAX_CURRENT       ,   // 0x6073
    G4_PARAM_MAX_PROFILE_VEL   ,   // 0x607F
    G4_PARAM_MAX_MOTOR_SPEED   ,   // 0x6080
    G4_PARAM_PROFILE_VEL       ,   // 0x6081
    G4_PARAM_PROFILE_ACC       ,   // 0x6083
    G4_PARAM_PROFILE_DEC       ,   // 0x6084
    G4_PARAM_QUICKSTOP_DEC     ,   // 0x6085
    G4_PARAM_TORQUE_SLOPE      ,  // 0x6087
    G4_PARAM_HOMING_SPEED      ,  // 0x6099
    G4_PARAM_HOMING_ACC           // 0x609A
} G4_ParamType;




// 下发指令给电机控制板 
void Driver_Send_Command(void)
{
    Message msg;
    int32_t send_val = 0;

    // 1. 根据当前模式决定发送哪个数值
    switch(g_current_mode)
    {
        case 1: // 位置模式 (PP/CP/PR/CR)
            send_val = g_target_pos;
            break;

        case 3: // 速度模式 (PV/CV)
            send_val = g_target_vel;
            break;

        case 4: // 力矩模式 (PT/CT)
            send_val = (int32_t)g_target_trq; 
            break;
		
         case 6: // Homing 模式
		 	send_val = 0; 
		 	break; 

        default:
            send_val = 0; 
            break;	
    }

    // 2. 组装私有协议帧
    msg.cob_id = ID_G4_CMD;
    msg.rtr    = 0;
    msg.len    = 8;

    msg.data[0] = g_cmd_type;      // Byte 0: 0=Stop, 1=Run, 2=QStop, 3=Halt
    msg.data[1] = g_current_mode;  // Byte 1: 模式 
    msg.data[2] = g_control_flags; // Byte 2: 标志位
    msg.data[3] = (uint8_t)g_homing_method; // Byte 3: 回零方法            

    // Byte 4-7: 数值 (位置/速度/力矩)
    msg.data[4] = (uint8_t)(send_val & 0xFF);
    msg.data[5] = (uint8_t)((send_val >> 8) & 0xFF);
    msg.data[6] = (uint8_t)((send_val >> 16) & 0xFF);
    msg.data[7] = (uint8_t)((send_val >> 24) & 0xFF);

    // 3. 发送
    canSend(0, &msg);
}



// 发送参数给电机板 (ID: 0x012)
// param_type: 参数类型 
// val: 参数值
void Driver_Send_Param(uint8_t param_type, uint8_t subidx, int32_t val)
{
    Message msg;
    
    msg.cob_id = ID_G4_PARAM;
    msg.rtr    = 0;
    msg.len    = 8;

    for(int i = 0; i < 8; i++) msg.data[i] = 0;

    msg.data[0] = param_type;  // 参数类型
    msg.data[1] = subidx;      // 子索引, 普通参数填0, 6099填1/2

    msg.data[4] = (uint8_t)(val & 0xFF);
    msg.data[5] = (uint8_t)((val >> 8) & 0xFF);
    msg.data[6] = (uint8_t)((val >> 16) & 0xFF);
    msg.data[7] = (uint8_t)((val >> 24) & 0xFF);

    // 4. 发送
    canSend(0, &msg);
}


// 同步参数到 G4 电机控制板
void Sync_Params_To_G4(void)
{
    extern UNS16 TestSlave_obj6072;
    extern UNS16 TestSlave_obj6073;
    extern UNS32 TestSlave_obj607F;
    extern UNS32 TestSlave_obj6080;
    extern UNS32 TestSlave_obj6081;
    extern UNS32 TestSlave_obj6083;
    extern UNS32 TestSlave_obj6084;
    extern UNS32 TestSlave_obj6085;
    extern UNS32 TestSlave_obj6087;
    extern UNS32 TestSlave_obj6099_speed1;
    extern UNS32 TestSlave_obj6099_speed2;
    extern UNS32 TestSlave_obj609A;

    Driver_Send_Param(G4_PARAM_MAX_TORQUE,      0, (int32_t)TestSlave_obj6072); delay_ms(2);
    Driver_Send_Param(G4_PARAM_MAX_CURRENT,     0, (int32_t)TestSlave_obj6073); delay_ms(2);
    Driver_Send_Param(G4_PARAM_MAX_PROFILE_VEL, 0, (int32_t)TestSlave_obj607F); delay_ms(2);
    Driver_Send_Param(G4_PARAM_MAX_MOTOR_SPEED, 0, (int32_t)TestSlave_obj6080); delay_ms(2);
    Driver_Send_Param(G4_PARAM_PROFILE_VEL,     0, (int32_t)TestSlave_obj6081); delay_ms(2);
    Driver_Send_Param(G4_PARAM_PROFILE_ACC,     0, (int32_t)TestSlave_obj6083); delay_ms(2);
    Driver_Send_Param(G4_PARAM_PROFILE_DEC,     0, (int32_t)TestSlave_obj6084); delay_ms(2);
    Driver_Send_Param(G4_PARAM_QUICKSTOP_DEC,   0, (int32_t)TestSlave_obj6085); delay_ms(2);
    Driver_Send_Param(G4_PARAM_TORQUE_SLOPE,    0, (int32_t)TestSlave_obj6087); delay_ms(2);
    Driver_Send_Param(G4_PARAM_HOMING_SPEED,    1, (int32_t)TestSlave_obj6099_speed1); delay_ms(2);
    Driver_Send_Param(G4_PARAM_HOMING_SPEED,    2, (int32_t)TestSlave_obj6099_speed2); delay_ms(2);
    Driver_Send_Param(G4_PARAM_HOMING_ACC,      0, (int32_t)TestSlave_obj609A); delay_ms(2);
}

