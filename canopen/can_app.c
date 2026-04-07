#include "can_app.h"
#include "canfestival.h"
#include "stm32f10x.h"
#include "TestSlave.h"    
#include "bsp_led.h"
#include "g4_motor.h"


extern CO_Data TestSlave_Data;
extern uint32_t GetTick(void);


// 在 can.c 的接收中断里，每收到一次 0x011，就更新这个时间戳
extern volatile uint32_t g_last_g4_heartbeat_time ; 



// 发送任务标志位
// 0: 无任务
// 1: 有数据更新，需要发送给 G4
volatile uint8_t c_send_g4 = 0; 



/// ================= 全局状态缓存 =================
int8_t   g_current_mode = 0;       // 0x6060
uint8_t  g_cmd_type = CMD_TYPE_DISABLE;           // 控制指令类型
uint8_t  g_control_flags = 0;      // 触发位
int8_t   g_homing_method = 0;      // 回零方法

int32_t  g_target_vel = 0;         // 0x60FF
int32_t  g_target_pos = 0;         // 0x607A
int16_t  g_target_trq = 0;         // 0x6071



// 模式切换回调 (0x6060) 
UNS32 OnOperationModeUpdate(CO_Data* d, const indextable * table, UNS8 bSubindex)
{
	
	//读取主站写进的模式
    g_current_mode = *(INTEGER8*)table->pSubindex[bSubindex].pObject;
	
    
    // 反馈给主站 （0x6061）   主站读取 0x6061 就能确认从站切换成功
    // CiA 402 标准规定：当 0x6060 变了，从站必须把现在的模式填入 0x6061 (Modes of operation display)
    UNS32 size = 1;
    setODentry(d, 0x6061, 0x00, &g_current_mode, &size, 1);
		   
    c_send_g4 = 1;//需要发送控制指令给电机控制板

    return 0;
}

// 目标速度更新 (0x60FF) 
UNS32 OnTargetVelUpdate(CO_Data* d, const indextable * table, UNS8 bSubindex)
{

    g_target_vel = *(INTEGER32*)table->pSubindex[bSubindex].pObject; // 读取主站发来的新速度

    if(g_current_mode == 3) {  // 判断当前模式，只有在速度模式下才发送指令
       c_send_g4 = 1; 
        }
    return 0;
}

// 目标力矩更新 (0x6071) 
UNS32 OnTargetTrqUpdate(CO_Data* d, const indextable * table, UNS8 bSubindex)
{
    g_target_trq = *(INTEGER16*)table->pSubindex[bSubindex].pObject;

    if(g_current_mode == 4) {
        c_send_g4 = 1;
        }
    return 0;
}

// 目标位置更新 (0x607A) 
UNS32 OnTargetPosUpdate(CO_Data* d, const indextable * table, UNS8 bSubindex)
{
    g_target_pos = *(INTEGER32*)table->pSubindex[bSubindex].pObject;

    if(g_current_mode == 1) {
       c_send_g4 = 1; 
        }
    return 0;
}


// 回零方法更新 (0x6098) 
UNS32 OnHomingMethodUpdate(CO_Data* d, const indextable * table, UNS8 bSubindex)
{
    g_homing_method = *(INTEGER8*)table->pSubindex[bSubindex].pObject;

    if(g_current_mode == 6) {
        c_send_g4 = 1;
        }
    return 0;
}


// 控制字更新(0x6040) 
UNS32 OnControlWordUpdate(CO_Data* d, const indextable * table, UNS8 bSubindex)
{
    UNS16 cw = *(UNS16*)table->pSubindex[bSubindex].pObject;     //主站最新写入的控制字
    UNS16 status = 0;    // 准备回写给主站的状态字

    // 检查 CANopen 状态机
    // 如果不是 Operational 状态，禁止发送运行命令
    if (TestSlave_Data.nodeState != Operational) {
        // 可以选择直接返回，或者强制把 cmd_type 改为 STOP
        // 这里强制 Stop，防止未进入操作状态就乱动
        if (g_cmd_type == CMD_TYPE_ENABLE) {
             // 还没到 Operational 状态，不允许 Enable
             return 0; 
        }
    }
	


    // 是不是Quick Stop 
    if ((cw & 0x0004) == 0)  //Bit 2 = 1 代表"正常"，Bit 2 = 0 代表"急停"
    {
        g_cmd_type = CMD_TYPE_QUICKSTOP; // 让电机控制板Quick Stop
        status = 0x0007; // Bit5 = 0  QuickStop 
        // 急停时，把触发标志清零
        g_control_flags = 0;
    }

    // bit 8 = 1 代表 Halt
    else if (cw & 0x0100)
    {
        g_cmd_type = CMD_TYPE_HALT; // 让电机控制板Halt
        status = 0x0437; //Bit10 = 0  一切正常但按要求Halt
    }

    // 是不是正常运行 
    else if ((cw & 0x000F) == 0x000F)  // bit0 1 2 3 = 1  Operation Enabled
    {
        g_cmd_type = CMD_TYPE_ENABLE; 
        status = 0x0037; // bit 0 1 2  4 5 =1  Operation Enabled

		//开始处理具体模式下的特殊动作
        //  位置模式处理 
        if (g_current_mode == 1) {
            g_control_flags = 0;
            if (cw & 0x0010) { // 位置模式下bit4=1代表New Setpoint（新目标触发）
                g_control_flags |= G4_FLAG_TRIGGER;   // bit0 =1 触发
                status |= 0x1000;		   // bit12 = 1  收到新目标
            }
            if (cw & 0x0040){   //bit6 = 1 相对位置  0 绝对位置
			 g_control_flags |= G4_FLAG_RELATIVE;
            } 
        }
        
        // Homing 模式处理 
        if (g_current_mode == 6) {
            if (cw & 0x0010) {   // Homing 模式下bit4=1代表开始回零
                g_control_flags |= G4_FLAG_TRIGGER; // bit0 =1 触发
                
				//刚开始回零要清除bit12 13，告诉主站还没回零完成但也没报错
                status &= ~0x3000;  
            } else {
                g_control_flags &= ~G4_FLAG_TRIGGER;  // bit0 =0 不触发
            }
        }
    }

    // 停机 
    else {
        g_cmd_type = CMD_TYPE_DISABLE;
        status = 0x0231; //  bit0 4 5 9 =1   Ready to Switch On
    }

    // 在最后写入字典前，检查 G4 是否报错
    if (g_g4_fault_status == 1) {
        status |= 0x0008; // 如果有故障，强制设置 Bit 3 (Fault)
        status &= ~0x0004; // 并且清除 Bit 2 (Operation Enabled)，因为故障了不可能还在运行

        // 强制把发给 G4 的命令改成Disable防止意外
         g_cmd_type = CMD_TYPE_DISABLE; 
    }

    // 更新 StatusWord
    UNS32 size = 2;
    setODentry(d, 0x6041, 0x00, &status, &size, 1);

   c_send_g4 = 1;

    return 0;
}





// 注册回调函数
void User_Slave_Init(void)
{
    RegisterSetODentryCallBack(&TestSlave_Data, 0x6060, 0x00, OnOperationModeUpdate);
    RegisterSetODentryCallBack(&TestSlave_Data, 0x6040, 0x00, OnControlWordUpdate);
    RegisterSetODentryCallBack(&TestSlave_Data, 0x60FF, 0x00, OnTargetVelUpdate);
    RegisterSetODentryCallBack(&TestSlave_Data, 0x6071, 0x00, OnTargetTrqUpdate);
    RegisterSetODentryCallBack(&TestSlave_Data, 0x607A, 0x00, OnTargetPosUpdate);
    RegisterSetODentryCallBack(&TestSlave_Data, 0x6098, 0x00, OnHomingMethodUpdate);
}


void CAN_App_Dispatch(void)
{
    if (c_send_g4 == 1)
    {
        Driver_Send_Command();
        // 任务完成，清除标志位，等待下一次中断
        c_send_g4 = 0;
    }
}


void CAN_App_Check_G4_Watchdog(void)
{
    // 看门狗逻辑
    // 如果超过 500ms 没收到 G4 的反馈 (假设 tick 是 1ms)
    if ((GetTick() - g_last_g4_heartbeat_time) > 500)
    {
        // 1. 认为 G4 掉线或故障
        g_g4_fault_status = 1; 
        
        // 2. 强制修改状态字为故障 (Bit 3)
        UNS16 fault_status = 0x0008; 
        UNS32 size = 2;
        setODentry(&TestSlave_Data, 0x6041, 0x00, &fault_status, &size, 1);
    }
		
    else
    {
         // 通信恢复，清除故障标志
         if(g_g4_fault_status == 1) {
             g_g4_fault_status = 0;

             // 告诉主站故障消除
             // 恢复为 "Ready to Switch On" (0x0231) 
             UNS16 status = 0x0231; 
             UNS32 size = 2;
             setODentry(&TestSlave_Data, 0x6041, 0x00, &status, &size, 1);
         }
    }
}

