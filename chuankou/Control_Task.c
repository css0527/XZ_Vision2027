/**
******************************************************************************
  * @file    Control_Task.c
  * @brief   控制主任务：调度底盘、云台、拨弹
  *
  * 输入来源统一在 rc_input.c：
  *   ET08A 遥控 -> UART5 -> et08_driver.c/et08_port.c
  *   图传键鼠   -> USART1 -> rc_input.c
  *
  * 执行顺序：先云台（yaw 相对角/IMU），再底盘（跟随环用到 yaw 相对角）
  ******************************************************************************
  */
#include "Control_Task.h"
#include "cmsis_os.h"
#include "bsp_uart.h"
#include "rc_input.h"
#include "Motor.h"
#include "Chassis.h"
#include "Gimbal.h"
#include "Gimbal_Yaw.h"
#include "KeyMouse_Ctrl.h"
#include "Telemetry.h"
#include "fdcan.h"
#include "main.h"
#include "pid.h"
#include "usart.h"
#include "INS_Task.h"
#include "Bmi088.h"

#include "Motor.h"
void Control_Task_RUN(void const * argument)
{
    TickType_t tick = osKernelSysTick();
    uint8_t vofa_ticks = 0u;

    (void)argument;

    /* ===== 初始化 ===== */
    KeyMouse_Ctrl_Init();
    Chassis_Control_Init();
    Gimbal_Control_Init();
    Gimbal_Yaw_Init();
    Telemetry_Init();   /* 串口遥测（电控 -> 视觉）：写入默认颜色并清零字段 */

    for(;;)
    {
        osDelayUntil(&tick, 2);   /* 500Hz */
        /* ===== 输入在线监测 + 键鼠超时清零 ===== */
        RC_Input_Update();
        /* 图传键鼠切换（CTRL+Z / CTRL+C / Q / 右键）沿检测 */
        KeyMouse_Ctrl_Update();

        Gimbal_Control_Update((uint8_t)Chassis_Info.Chassis_Mode);
        Chassis_Control_Update();

        /* 串口遥测上行（电控 -> 视觉 MiniPC），随 500Hz 控制循环发送。
         * 如需限流，可改为每 N 个周期发一次。 */
        Telemetry_Update();

        /* 115200 baud 下每 6 ms 发送一帧 44 字节 JustFloat。 */
        if (++vofa_ticks == 3u)
        {
            vofa_ticks = 0u;
            float vx;
            float vy;
            Chassis_Get_Measured_Translation(&vx, &vy);
            /* 自瞄调试通道：ch0~ch4 = 视觉自瞄指令/状态，ch5~ch7 = 实测对比，ch8/ch9 = 底盘 */
            const float channels[] = {
                (float)Gimbal_AutoAim_IsActive(),  /* ch0 自瞄是否激活 (1=是) */
                (float)Telemetry_AutoAim.fire,     /* ch1 视觉 fire 开火标志 */
                Telemetry_AutoAim.distance,        /* ch2 目标距离 m（-1=无目标） */
                Telemetry_AutoAim.pitch_deg,       /* ch3 目标 pitch ° */
                Telemetry_AutoAim.yaw_deg,         /* ch4 目标 yaw ° */
                Gimbal_Pitch2_Get_Imu_Rad() * 57.29578f,   /* ch5 实测 pitch ° */
                DM_4310_Motor[0].Data .Position  * 57.29578f,            /* ch6 实测 yaw ° */
                 Gimbal_Yaw_Get_Target_Rad() * 57.29578f,     /* ch7 yaw 误差 ° */
                Gimbal_Yaw_Get_Imu_Rad()* 57.29578f,  /* ch8 底盘档位 */
                BMI088_Info.Temperature, /* ch9 底盘自转目标 rad/s */
            };
            USART_Vofa_Justfloat_Transmit10(channels);
        }
    }
}
