#include "bsp_init.h"
#include "robot.h"
#include "robot_def.h"
#include "robot_task.h"
#include "aircraft_comm.h"
#include "aircraft_comm_test.h"

// 编译warning,提醒开发者修改机器人参数
#ifndef ROBOT_DEF_PARAM_WARNING
#define ROBOT_DEF_PARAM_WARNING
#pragma message "check if you have configured the parameters in robot_def.h, IF NOT, please refer to the comments AND DO IT, otherwise the robot will have FATAL ERRORS!!!"
#endif // !ROBOT_DEF_PARAM_WARNING

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
#include "chassis.h"

#endif

#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
#include "gimbal.h"
#include "shoot.h"
//#include "upper.h"
#include "robot_cmd.h"
#include "airport_decision.h"
#include "airport_cmd.h"
#endif

#ifdef PORT_SELFTEST
/* F407VET6 移植最小自检: 裸板(无 IMU/CAN)上验证时钟/BSP/FreeRTOS/USB 是否正常。
   仅当编译时定义 -DPORT_SELFTEST 时生效, 默认关闭, 不影响正常机器人逻辑。
   现象: PA5 每 500ms 翻转(可外接 LED 或示波器观察), USB CDC 会枚举为一个串口,
        通过 RTT/LOG 可看到 "alive" 打印。 */
#include "cmsis_os.h"
#include "bsp_log.h"
#include "main.h"
static void PortSelfTestTask(void const *argument);
#endif

/* 机场模式下的周期任务: 200Hz 跑机场决策 */
__attribute__((noreturn)) static void StartAirportTask(void const *argument)
{
    (void)argument;
    LOGINFO("[airport] Airport Task Start");
    for (;;)
    {
#if !AIRCRAFT_COMM_TEST
        AirportCmdTask();      // 调度(裁判/派单/开关/飞机状态)
        AirportDecisionTask(); // 电机控制
#else
        AircraftCommTestTask();
#endif
        osDelay(5);            // 200Hz
    }
}

/* 机场电机控制任务(1kHz): 跑 MotorControlTask -> StepMotorControl 闭环 */
__attribute__((noreturn)) static void StartAirportMotorTask(void const *argument)
{
    (void)argument;
    for (;;)
    {
        MotorControlTask();
        osDelay(1);
    }
}

void RobotInit()
{
    // 关闭中断,防止在初始化过程中发生中断
    // 请不要在初始化过程中使用中断和延时函数！
    // 若必须,则只允许使用DWT_Delay()
    __disable_irq();

    BSPInit();

#ifdef PORT_SELFTEST
    /* 最小自检: 跳过依赖外部硬件的应用初始化(INS_Init 会阻塞等待 BMI088),
       只启动心跳任务。便于在未接 IMU/CAN 的裸板上确认移植成功。 */
    {
        __HAL_RCC_GPIOA_CLK_ENABLE();
        GPIO_InitTypeDef g = {0};
        g.Pin = GPIO_PIN_5;
        g.Mode = GPIO_MODE_OUTPUT_PP;
        g.Pull = GPIO_NOPULL;
        g.Speed = GPIO_SPEED_FREQ_LOW;
        HAL_GPIO_Init(GPIOA, &g);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
    }
    osThreadDef(portTest, PortSelfTestTask, osPriorityNormal, 0, 256);
    if (!osThreadCreate(osThread(portTest), NULL)) Error_Handler();
    LOGINFO("[PORT_SELFTEST] minimal bring-up OK, USB CDC will enumerate. Skip robot app init.");
    __enable_irq();
    return;
#else
    /* 机场模式: 只做机场应用初始化(注册 4 台带编码器步进电机 + 裁判感知),
       不再初始化机器人云台/底盘/发射(它们依赖已停用的 SPI1/CAN/TIM1/TIM4)。 */
#if !AIRCRAFT_COMM_TEST
    AirportCmdInit();       // 调度 app
    AirportDecisionInit();  // 电机控制 app
#else
    AircraftCommTestInit();
#endif

    osThreadDef(airport, StartAirportTask, osPriorityAboveNormal, 0, 1024);
    if (!osThreadCreate(osThread(airport), NULL)) Error_Handler();

    /* 电机控制任务(1kHz) */
#if !AIRCRAFT_COMM_TEST
    osThreadDef(airport_motor, StartAirportMotorTask, osPriorityHigh, 0, 512);
    if (!osThreadCreate(osThread(airport_motor), NULL)) Error_Handler();
#endif

    __enable_irq();
#endif // PORT_SELFTEST
}

#ifdef PORT_SELFTEST
static void PortSelfTestTask(void const *argument)
{
    (void)argument;
    uint32_t cnt = 0;
    for (;;)
    {
        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
        LOGINFO("[PORT_SELFTEST] alive cnt=%lu tick=%lu", (unsigned long)cnt++,
                (unsigned long)osKernelSysTick());
        osDelay(500);
    }
}
#endif

void RobotTask()
{
#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
 
    GimbalTask();
    RobotCMDTask();
    AirportDecisionTask();
    ShootTask();
    //UpperTask();
#endif

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
    ChassisTask();



#endif
}