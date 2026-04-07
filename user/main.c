#include "canfestival.h"
#include "stm32f10x.h"
#include "TestSlave.h"    
#include "bsp_can.h"
#include "bsp_timer.h"
#include "delay.h"
#include "bsp_led.h" 
#include "g4_motor.h"
#include "can_app.h"


extern CO_Data TestSlave_Data;


#define nodeID   0x01          // 从站节点ID


int main(void)
{	

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2); // 设置NVIC中断优先级分组2

    SystemInit();                       // 配置 RCC，更新 SystemCoreClock
    SysTick_Config(SystemCoreClock / 1000); // 开启 1 ms 中断

    
    delay_init();

	bsp_can_init();    // 1Mbps，要和主站一致
	bsp_timer_init();  // TimeDispatch的时间基准
	bsp_led_init();

	
    User_Slave_Init();


	// 3. 初始化 CANopen 从站节点
    setNodeId(&TestSlave_Data, nodeID);          
    setState(&TestSlave_Data, Initialisation);   // 进入初始化
    setState(&TestSlave_Data, Pre_operational);  // 进入 Pre-Op，等待 NMT

    // 把默认值同步给 G4
    Sync_Params_To_G4();
    // 确保 G4 收到
    delay_ms(10);


	while (1)
	{  
        CAN_App_Dispatch();
        CAN_App_Check_G4_Watchdog();
    }
}
