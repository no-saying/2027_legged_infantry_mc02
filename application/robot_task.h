/* 注意该文件应只用于任务初始化,只能被robot.c包含*/
#pragma once

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "gimbal.h"
#include "chassis.h"
#include "robot.h"
#include "robot_cmd.h"
#include "ins_task.h"
#include "motor_task.h"
#include "referee_task.h"
#include "master_process.h"
#include "daemon.h"
#include "HT04.h"
#include "buzzer.h"
#include "dmmotor.h"
#include "bsp_log.h"

osThreadId insTaskHandle;
osThreadId robotTaskHandle;
osThreadId motorTaskHandle;
osThreadId chassisTaskHandle;
osThreadId daemonTaskHandle;
osThreadId uiTaskHandle;

void StartINSTASK(void const *argument);
void StartMOTORTASK(void const *argument);
void StartCHASSISTASK(void const *argument);
void StartDAEMONTASK(void const *argument);
void StartROBOTTASK(void const *argument);
void StartUITASK(void const *argument);

/**
 * @brief 初始化机器人任务,所有持续运行的任务都在这里初始化
 *
 */
void OSTaskInit()
{
    osThreadDef(instask, StartINSTASK, osPriorityAboveNormal, 0, 1024);
    insTaskHandle = osThreadCreate(osThread(instask), NULL); // 由于是阻塞读取传感器,为姿态解算设置较高优先级,确保以1khz的频率执行
    
    osThreadDef(motortask, StartMOTORTASK, osPriorityNormal, 0, 256);
    motorTaskHandle = osThreadCreate(osThread(motortask), NULL);

    osThreadDef(chassistask, StartCHASSISTASK, osPriorityNormal, 0, 1024);
    chassisTaskHandle = osThreadCreate(osThread(chassistask), NULL);

    osThreadDef(daemontask, StartDAEMONTASK, osPriorityNormal, 0, 128);
    daemonTaskHandle = osThreadCreate(osThread(daemontask), NULL);

    osThreadDef(robottask, StartROBOTTASK, osPriorityNormal, 0, 1024);
    robotTaskHandle = osThreadCreate(osThread(robottask), NULL);
#ifdef CHASSIS_BOARD
    osThreadDef(uitask, StartUITASK, osPriorityNormal, 0, 512);
    uiTaskHandle = osThreadCreate(osThread(uitask), NULL);
    //PowerSwitchControlInit();
#endif
    DMMotorControlInit(); // 没有注册DM电机则不会执行
    //HTMotorControlInit(); // 没有注册HT电机则不会执行
}

/* 任务超时日志限频到 1Hz, 且不打印浮点 (日志库的 %f 会输出乱码字节,
 * 加上每拍都触发, 会把 RTT 1KB 缓冲灌满, 遥测就被挤掉了)。 */
static inline void TaskDelayLog(const char *name)
{
    static uint32_t last_ms;
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_ms) < 1000U)
        return;
    last_ms = now;
    LOGERROR("[freeRTOS] %s Task is being DELAY!", name);
}

__attribute__((noreturn)) void StartINSTASK(void const *argument)
{
    static float ins_start;
    static float ins_dt;
    INS_Init(); // 确保BMI088被正确初始化.
    LOGINFO("[freeRTOS] INS Task Start");
    for (;;)
    {
        // 1kHz
        ins_start = DWT_GetTimeline_ms();
        INS_Task();
        ins_dt = DWT_GetTimeline_ms() - ins_start;
        if (ins_dt > 1)
            TaskDelayLog("INS");
        // VisionSend(); // 解算完成后发送视觉数据,但是当前的实现不太优雅,后续若添加硬件触发需要重新考虑结构的组织
        osDelay(1);
    }
}

__attribute__((noreturn)) void StartMOTORTASK(void const *argument)
{
    static float motor_dt;
    static float motor_start;
    LOGINFO("[freeRTOS] MOTOR Task Start");
    for (;;)
    {
        motor_start = DWT_GetTimeline_ms();
        MotorControlTask();
        #ifdef GIMBAL_BOARD
        chassisCANSendCommands();
        #endif
        motor_dt = DWT_GetTimeline_ms() - motor_start;
        if (motor_dt > 1)
            TaskDelayLog("MOTOR");
        osDelay(1);
    }
}

__attribute__((noreturn)) void StartCHASSISTASK(void const *argument)
{
    static float chassis_start;
    static float chassis_dt;
    LOGINFO("[freeRTOS] CHASSIS Task Start (1kHz)");
    for (;;)
    {
        chassis_start = DWT_GetTimeline_ms();
        ChassisTask();
        chassis_dt = DWT_GetTimeline_ms() - chassis_start;
        if (chassis_dt > 1)
            TaskDelayLog("CHASSIS");
        osDelay(1);
    }
}

__attribute__((noreturn)) void StartDAEMONTASK(void const *argument)
{
    static float daemon_dt;
    static float daemon_start;
    BuzzerInit();
    LOGINFO("[freeRTOS] Daemon Task Start");
    for (;;)
    {
        // 100Hz
        daemon_start = DWT_GetTimeline_ms();
        DaemonTask();
        BuzzerTask();
        daemon_dt = DWT_GetTimeline_ms() - daemon_start;
        if (daemon_dt > 10)
            TaskDelayLog("Daemon");
        osDelay(10);
    }
}

__attribute__((noreturn)) void StartROBOTTASK(void const *argument)
{
    static float robot_dt;
    static float robot_start;
#ifdef GIMBAL_BOARD
    LOGINFO("[freeRTOS] ROBOT core Task Start (500Hz gimbal)");
    TickType_t last_wake = xTaskGetTickCount();
    for (;;)
    {
        robot_start = DWT_GetTimeline_ms();
        RobotTask();
        robot_dt = DWT_GetTimeline_ms() - robot_start;
        if (robot_dt > 2)
            TaskDelayLog("ROBOT");
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2));
    }
#else
    LOGINFO("[freeRTOS] ROBOT core Task Start");
    // 200Hz-500Hz,若有额外的控制任务如平衡步兵可能需要提升至1kHz
    for (;;)
    {
        robot_start = DWT_GetTimeline_ms();
        RobotTask();
        robot_dt = DWT_GetTimeline_ms() - robot_start;
        if (robot_dt > 5)
            TaskDelayLog("ROBOT");
        osDelay(5);
    }
#endif
}

__attribute__((noreturn)) void StartUITASK(void const *argument)
{
    LOGINFO("[freeRTOS] UI Task Start");
    MyUIInit();
    LOGINFO("[freeRTOS] UI Init Done, communication with ref has established");
    for (;;)
    {
        
        // 每给裁判系统发送一包数据会挂起一次,详见UITask函数的refereeSend()
        UITask();
        osDelay(1); // 即使没有任何UI需要刷新,也挂起一次,防止卡在UITask中无法切换
    }
}
