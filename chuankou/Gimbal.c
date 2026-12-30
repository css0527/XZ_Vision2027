//
// 云台：pitch1 / pitch2（DM4310，MIT 模式）+ 摩擦轮（3508，速度环）
// yaw 在 Gimbal_Yaw.c 里单独实现
//
// 单位：
//   Position : rad
//   Velocity : rad/s
//   Torque   : N·m
//   Friction : 输出轴 RPM / 电流 int16
//
// 当前配置：
//   pitch1：纯折叠/抬升电机（只负责弯腰升起），S0==1 -> 7.0 rad，S0==2 -> 0 rad
//   pitch2：正常云台（IMU 双环，ch2 全程可调，窗口随档位切换）：
//           外环：遥控 ch2 位置累加 -> IMU 俯仰姿态角反馈 -> 目标角速度
//           内环：目标角速度      - IMU 俯仰角速度反馈 -> 力矩
//           MIT 帧 KP=KD=0 纯力矩下发；松手 / 失线 -> 目标冻结、姿态保持
//           换档（IMU 绝对姿态，0°=水平）：
//             S0==1 -> 16°（限幅 0° ~ 40°）
//             S0==2 -> 等 yaw 就位后折叠到 -36°（限幅 -45° ~ -9°，与 pitch1 同时）
//   S0==2 折叠序列：yaw 到 2.0 rad -> 就位后 pitch1 折到 0 与 pitch2 折到 IMU -36° 同时开始
//   摩擦轮：固定 300 输出轴 RPM
//
// 重力补偿：
//   pitch1 / pitch2 用二次模型 τg(q) = a·q² + b·q + c（q 为实测关节角 rad），
//   直接叠进 MIT 帧的 Torque 字段（不改 Motor.c、不动 KP/KD）。
//   a/b/c 与 q 的标定区间在下面的“重力补偿”宏里，标定方法见 修改说明.md。
//

#include "Gimbal.h"
#include "Chassis.h"
#include "Motor.h"
#include "rc_input.h"
#include "Gimbal_Yaw.h"
#include "KeyMouse_Ctrl.h"
#include "Telemetry.h"
#include "PID.h"
#include "INS_Task.h"
#include "fdcan.h"
#include "main.h"

#include <math.h>
#include <string.h>

/*=============================================================================
  参数
  ============================================================================*/

#define GIMBAL_PITCH1_MAX_ANGLE    7.785398f   /* pitch1 ±45° 限幅 */
#define GIMBAL_PITCH1_FIXED_ZERO   0.0f        /* pitch1 固定零点 */

/* ---- pitch1 固定角度（S0 二档） ---- */
#define PITCH1_SA1_ANGLE          (7.0f)      /* S0==1 -> 7.0 rad（升起位） */
#define PITCH1_SA2_ANGLE           0.0f        /* S0==2 -> 0 rad */

 /* ---- pitch2：正常云台（IMU 双环），ch2 全程可调，窗口随档位切换 ---- */
/* S0==1：目标 16°（0.2793 rad），ch2 窗口 0° ~ 40°（0 ~ 0.6981 rad） */
#define PITCH2_SA1_ANGLE            0.0f    /* 16° */
#define PITCH2_SA1_MIN_ANGLE        -0.2793f       /* 0° */
#define PITCH2_SA1_MAX_ANGLE        0.4188f    /* 40° */

/* S0==2：目标 -36°（-0.6283 rad），ch2 窗口 -9° ~ -9°（-0.7854 ~ -0.1571 rad） */
#define PITCH2_SA2_ANGLE           0.0f    /* -0° */
#define PITCH2_SA2_MIN_ANGLE       -0.1571f    /* -9° */
#define PITCH2_SA2_MAX_ANGLE       0.1571f    /* -9° */

/* 摇杆映射：满杆时每秒改变的目标角度（rad/s），小映射、精细 */
#define PITCH2_STICK_RATE          3.0f        /* rad/s，满杆最大目标角速度 */
#define PITCH2_CTRL_DT             0.002f      /* 500Hz 控制周期 */

#define GIMBAL_RC_DEADBAND         0.06f       /* 12% 死区 */
#define GIMBAL_PITCH2_STICK_DIR    (1.0f)      /* 摇杆方向，实车反了改 -1 */

/* ---- 鼠标 Y -> pitch2 位置累加（与 yaw 的鼠标 X 同款手感） ---- */
#define GIMBAL_PITCH2_MOUSE_DIR          (-1.0f)   /* 鼠标上移 -> 抬枪，反了改 +1 */
#define GIMBAL_PITCH2_MOUSE_RAD_PER_CNT  0.0015f   /* 每个鼠标计数 = 0.086° */
#define GIMBAL_PITCH2_MOUSE_MAX_STEP     0.5f      /* 单帧最大转角 rad，防丢帧/坏帧尖峰 */

/* ---- pitch2 外环位置 PID：姿态角 -> 目标角速度 ---- */
#define GIMBAL_PITCH2_POS_KP        12.0f       /* 1/s：1 rad 误差 -> 12 rad/s（JSON position_kp_per_s） */
#define GIMBAL_PITCH2_POS_KI        0.0f       /* 默认纯 P：静差由内环积分吃掉 */
#define GIMBAL_PITCH2_POS_KD        200.0f      /* 每采样：位置误差微分阻尼（JSON position_kd_per_sample，等效连续阻尼≈0.4） 200*/
#define GIMBAL_PITCH2_POS_ALPHA     0.0f
#define GIMBAL_PITCH2_POS_I_LIMIT   200.0f//200
#define GIMBAL_PITCH2_VEL_MAX       1.0471976f  /* 外环输出限幅 = 内环目标角速度上限 rad/s = 60°/s（JSON speed_limit_deg_s）1.0471976 */

/* ---- pitch2 内环速度 PID：角速度 -> 力矩 ---- */
#define GIMBAL_PITCH2_VEL_KP        0.791154f   /* N·m/(rad/s)：1 rad/s 误差 -> 0.791 N·m（JSON speed_pid.mit.pitch.kp）0.791154 */
#define GIMBAL_PITCH2_VEL_KI        0.022318f   /* 离散：JSON ki=11.159（连续）× dt 0.002（原 0.03）0.022318 */
#define GIMBAL_PITCH2_VEL_KD        0.0f
#define GIMBAL_PITCH2_VEL_ALPHA     0.0f
#define GIMBAL_PITCH2_VEL_I_LIMIT   80.0f       //80
#define GIMBAL_PITCH2_TORQUE_MAX    10.0f       /* 内环输出限幅 N·m（JSON mit_torque_limit_nm=10；原 5.0 留半余量）10 */

#define GIMBAL_PITCH2_IMU_DIR       1.0f       /* 整环力矩方向：上电自飞（正反馈）改 -1 */
#define GIMBAL_PITCH2_PI            3.1415926f

/* ---- S0==2 折叠序列：yaw -> 2.0，就位后 pitch1 -> 0 与 pitch2 -> IMU -36° 同时开始 ---- */
#define GIMBAL_S0_SEQ_YAW_TARGET      2.0f      /* yaw 目标电机原始刻度 rad（Vofa 第一通道） */
#define GIMBAL_S0_SEQ_YAW_ARRIVE_TOL  0.05f     /* yaw 到位判据 rad（约 3°） */

#define GIMBAL_ZERO_DELAY_MS       500u       /* 等 CAN 反馈 + IMU 姿态收敛再锁存零位 */
#define M3508_RATIO                (3591.0f / 187.0f)

/* ---- DM3507 拨弹参数 ---- */
#define DM3507_FEED_SPEED     5.0f        /* S2==1 喂弹速度 rad/s */
#define DM3507_FIRE_SPEED     5.0f        /* 拨弹速度 rad/s */
#define DM3507_FIRE_ANGLE     0.6981317f  /* 40° */
#define DM3507_FIRE_CYCLES    ((uint16_t)((DM3507_FIRE_ANGLE / DM3507_FIRE_SPEED) / 0.002f + 0.5f))
#define DM3507_MOUSE_HOLD_MS  500u        /* 左键按住 >500ms 连发 */

/*=============================================================================
  重力补偿（重力前馈）
  ------------------------------------------------------------------------------
  模型（本版）：τg(q) = a·q² + b·q + c        q = 实测关节角 rad

  为什么用二次多项式，而不是 m·g·l·cos：
    1) 力臂不一定是一根杆：四连杆、同步带、线束、弹簧都会让 τg(q) 偏离余弦；
    2) 二次式只有 a/b/c 三个系数，三点实测就能解出来，标定最快；
    3) 500 Hz 下只是一次乘加，开销可忽略。

  怎么加：
    MIT 帧的力矩字段本来就是"前馈 + KP·(目标−反馈) + KD·(目标速度−反馈)"，
    所以把 τg 直接填进 DM_Motor_CAN_TxMessage() 的 Torque 参数即可，
    不用改 Motor.c，也不影响 KP/KD 的调试。
    补偿量用**实测角**算（不是目标角）：目标角可能被限幅或物理不可达，
    只有实测角才对应真实力臂。

  系数从哪来：
    把轴停在若干角度（关掉补偿），读 DM_4310_Motor[x].Data.Torque，
    最小二乘拟合 a/b/c，方法见 修改说明.md 的“云台重力补偿（二次模型）”。
    下面的默认值是上一版保守物理模型（m·g·l·cos）在各自行程上二次拟合出来的
    “起点”，只能算半补偿，**上车必须用实测值替换**。

  q 的限幅：
    多项式在标定区间外会外推成乱力矩（尤其位置过 ±π 回绕以后），
    所以算之前先把 q 夹到 [Q_MIN, Q_MAX]，超出就按边界值算。
  ============================================================================*/

#define GIMBAL_GRAVITY_ENABLE       1       /* 0 = 完全关闭（回滚/对比用） */

/* ---- pitch1（大臂 / 弯腰轴）----
 * 行程按 0 ~ 45° 折算（电机刻度 0 ~ 7.854 rad）；
 * 若你的 pitch1 不是这个折算，先把 a/b/c 置 0，按实测重新拟合 */
#define PITCH1_GRAV_A              (-0.005378f)
#define PITCH1_GRAV_B              (-0.002117f)
#define PITCH1_GRAV_C              ( 1.178753f)
#define PITCH1_GRAV_Q_MIN          ( 0.0f)
#define PITCH1_GRAV_Q_MAX          ( 7.853982f)

/* ---- pitch2（枪管 / 上抬轴）----
 * 系数来自 MuJoCo 部署参数（deployment_parameters.json gravity.pitch），拟合区间 -28.5° ~ 8°。
 * 注意：JSON 的角度定义（pitch_joint）的零位/方向/减速比与固件编码器关节角可能不一致，
 * 上车前必须核对零位与方向；若方向反了，把 a/b/c 同时取反即可。 */
#define PITCH2_GRAV_A              ( -0.635027f)  /* JSON gravity.pitch.coefficients[0] N·m/rad² */
#define PITCH2_GRAV_B              (  0.099627f)  /* JSON coefficients[1] N·m/rad */
#define PITCH2_GRAV_C              (1.318516f)  /* JSON coefficients[2] N·m */
#define PITCH2_GRAV_Q_MIN          (-0.497419f)  /* JSON measured_range_deg -28.5° -> rad */
#define PITCH2_GRAV_Q_MAX          ( 0.139626f)  /* JSON measured_range_deg 8° -> rad */

#define GIMBAL_GRAV_TORQUE_MAX      6.0f     /* N·m：远小于 DM4310 的 T_MAX=10 */
#define GIMBAL_GRAV_SLEW            8.0f     /* N·m/s：上电/切档时慢慢加力，防突加 */
#define GIMBAL_GRAV_CTRL_DT         0.002f   /* 500 Hz，与 Control_Task 一致 */

/*=============================================================================
  全局变量
  ============================================================================*/

Gimbal_Info_Typedef Gimbal_Info;

PID_Info_TypeDef Friction_3508_PID[2];

extern DJI_Motor_Info_Typedef Friction_Motor[2];

static uint8_t s_pitch1_ready = 0;
static uint8_t s_pitch2_ready = 0;

/* pitch2 双环状态（反馈 = IMU 俯仰姿态角） */
static uint8_t s_pitch2_last_s0 = 0xFFu;     /* 上一帧 S0（0xFF=未初始化），用于档位切换边沿 */
static float   s_pitch2_target      = 0.0f;      /* 外环目标姿态角 rad（绝对 IMU 角） */
static uint8_t s_pitch2_imu_align   = 0u;        /* 1 = 下一拍用当前 IMU 姿态重新对齐目标（上电/恢复） */
static uint8_t s_pitch2_last_yaw_arrived = 0u;   /* S0==2：上一拍 yaw 就位标志，用于抓就位沿 */
static PID_Info_TypeDef s_pitch2_pos_pid;        /* 外环：姿态角 -> 目标角速度 */
static PID_Info_TypeDef s_pitch2_vel_pid;        /* 内环：角速度 -> 力矩 */
static uint8_t s_s0_yaw_arrived     = 0u;        /* S0==2 序列：yaw 已就位 */
static uint8_t s_pitch2_ext_active  = 0u;        /* 1 = 外部自瞄接管 pitch2 目标，遥控 ch2 暂停 */

/* 重力补偿：上一拍输出，用于斜率限制 */
static float   s_pitch1_grav       = 0.0f;
static float   s_pitch2_grav       = 0.0f;

/* DM3507 拨弹状态 */
static uint16_t s_dm3507_fire_remain = 0;   /* 剩余拨弹周期 */
static uint8_t  s_dm3507_mouse_last = 0;    /* 左键上一状态 */
static uint32_t s_dm3507_mouse_down = 0;    /* 左键按下 tick */
static uint8_t  s_autoaim_active    = 0u;   /* 1 = 自瞄当前有效接管（有目标且未超时），仅调试观察用 */

/*=============================================================================
  内部函数声明
  ============================================================================*/

static uint8_t Gimbal_4310_Feedback_Ready(uint8_t index);
static void Gimbal_Record_Zero_Position(void);
static void Gimbal_Pitch_Measure_Update(void);
static void Gimbal_Pitch1_Control(const RC_ctrl_t *rc);
static void Gimbal_Pitch2_Control(const RC_ctrl_t *rc);
static void Gimbal_S0_Sequence_Control(const RC_ctrl_t *rc);
static void Gimbal_Send_Pitch_4310(void);
static void Friction_3508_Control(const RC_ctrl_t *rc);
static void DM3507_Trigger_Control(const RC_ctrl_t *rc);

/*=============================================================================
  小工具
  ============================================================================*/

static float Gimbal_Stick_To_Ratio(int16_t value)
{
    float ratio = (float)value / RC_AXIS_FULL_SCALE;

    if (ratio >  1.0f) ratio =  1.0f;
    if (ratio < -1.0f) ratio = -1.0f;

    /* 死区：轻拨不响应 */
    if (fabsf(ratio) < GIMBAL_RC_DEADBAND) return 0.0f;

    /* 二次曲线：小杆量给更小速度，满杆才到满速 */
    ratio = ratio * fabsf(ratio);

    return ratio;
}

static uint8_t Gimbal_Rc_Valid(const RC_ctrl_t *rc)
{
    if (rc == NULL) return 0u;
    if (RC_Input_IsOnline() == 0u) return 0u;
    if (rc->rc.failsafe != 0u) return 0u;

    return 1u;
}

/* 折叠状态：键鼠在线时由 CTRL+C 切换（默认升起），否则用遥控 s0 开关 */
static uint8_t Gimbal_Fold_Active(const RC_ctrl_t *rc)
{
    if (KeyMouse_IsActive() != 0u) return KeyMouse_Get_Fold();

    return (Gimbal_Rc_Valid(rc) != 0u && RC_SW_S0(rc) == 2u) ? 1u : 0u;
}

static uint8_t Gimbal_4310_Feedback_Ready(uint8_t index)
{
    DM_Motor_Info_Typedef *motor = &DM_4310_Motor[index];

    if (motor->Data.State != 0u) return 1u;
    if (motor->Data.Temperature_MOS > 0.0f) return 1u;

    return 0u;
}

/*=============================================================================
  重力补偿：二次模型 + 斜率限制
  ============================================================================*/

/**
  * @brief  重力力矩 τg(q) = a·q² + b·q + c
  * @param  q     实测关节角 rad（相对零位）
  * @param  a     二次项系数 N·m/rad²
  * @param  b     一次项系数 N·m/rad
  * @param  c     常数项 N·m
  * @param  q_min 标定区间下限 rad（超出按端点算，防外推）
  * @param  q_max 标定区间上限 rad
  * @retval 补偿力矩 N·m，已限幅到 ±GIMBAL_GRAV_TORQUE_MAX
  */
static float Gimbal_Gravity_Torque_Calc(float q, float a, float b, float c,
                                        float q_min, float q_max)
{
    float torque;

    VAL_LIMIT(q, q_min, q_max);

    torque = a * q * q + b * q + c;

    VAL_LIMIT(torque, -GIMBAL_GRAV_TORQUE_MAX, GIMBAL_GRAV_TORQUE_MAX);

    return torque;
}

/**
  * @brief  一阶斜率限制：上电/目标突变时不让力矩一步打满
  * @param  now    上一拍输出 N·m
  * @param  target 本拍模型值 N·m
  * @retval 本拍实际输出 N·m
  */
static float Gimbal_Gravity_Slew(float now, float target)
{
    float step = GIMBAL_GRAV_SLEW * GIMBAL_GRAV_CTRL_DT;

    if (target > now + step) return now + step;
    if (target < now - step) return now - step;

    return target;
}

/* pitch1：q 用实测角 */
static float Gimbal_Pitch1_Gravity_Torque(void)
{
    float t = Gimbal_Gravity_Torque_Calc(Gimbal_Info.Pitch1.Measure_Position,
                                         PITCH1_GRAV_A, PITCH1_GRAV_B, PITCH1_GRAV_C,
                                         PITCH1_GRAV_Q_MIN, PITCH1_GRAV_Q_MAX);
    return (GIMBAL_GRAVITY_ENABLE != 0) ? t : 0.0f;
}

/* pitch2：q 用实测角 */
static float Gimbal_Pitch2_Gravity_Torque(void)
{
    float t = Gimbal_Gravity_Torque_Calc(Gimbal_Info.Pitch2.Measure_Position,
                                         PITCH2_GRAV_A, PITCH2_GRAV_B, PITCH2_GRAV_C,
                                         PITCH2_GRAV_Q_MIN, PITCH2_GRAV_Q_MAX);
    return (GIMBAL_GRAVITY_ENABLE != 0) ? t : 0.0f;
}

/*=============================================================================
  pitch2：IMU 姿态读取与双环 PID 小工具
  ============================================================================*/

/* pitch2 IMU 俯仰姿态角 rad（外环反馈，绝对姿态，0°=水平）。
 * IMU 装在枪管上，姿态 = pitch1 + pitch2 叠加；pitch1 折叠会带动它，
 * 但这是「绝对姿态保持」的设计行为：pitch2 内环把 pitch1 的扰动当扰动抑制。 */
static float Gimbal_Pitch2_Read_Imu_Pos(void)
{
    return INS_Info.Pitch_Angle;
}

/* pitch2 IMU 俯仰角速度 rad/s（内环反馈，BMI088 陀螺 pitch 轴） */
static float Gimbal_Pitch2_Read_Imu_Vel(void)
{
    return INS_Info.Gyro[IMU_GYRO_INDEX_PITCH];
}

/* 带「条件积分」抗饱和的 PID 计算（与 Gimbal_Yaw.c 同款）：
 * 输出已顶到限幅、误差还在同一方向推时，回退本拍积分，防止大误差后的过冲 */
static float Gimbal_Pitch2_PID_Calc(PID_Info_TypeDef *pid, float target,
                                    float measure, float out_limit)
{
    float integral_before = pid->Integral;
    float out = PID_Calculate(pid, target, measure);
    float err = target - measure;

    if ((out >= out_limit && err > 0.0f) || (out <= -out_limit && err < 0.0f))
    {
        pid->Integral = integral_before;
        pid->Iout     = pid->Param.KI * pid->Integral;
        pid->Output   = out;
    }

    return out;
}

/* 清两个环的积分/历史，切档、重新对齐目标时用 */
static void Gimbal_Pitch2_PID_Reset(void)
{
    s_pitch2_pos_pid.PID_Calc_Clear(&s_pitch2_pos_pid);
    s_pitch2_vel_pid.PID_Calc_Clear(&s_pitch2_vel_pid);
}

/*=============================================================================
  初始化
  ============================================================================*/

void Gimbal_Control_Init(void)
{
    memset(&Gimbal_Info, 0, sizeof(Gimbal_Info_Typedef));

    s_pitch1_ready = 0;
    s_pitch2_ready = 0;

    s_pitch2_target    = 0.0f;
    s_pitch1_grav     = 0.0f;
    s_pitch2_grav     = 0.0f;
    s_pitch2_last_s0  = 0xFFu;
    s_pitch2_imu_align = 0u;
    s_pitch2_last_yaw_arrived = 0u;
    s_s0_yaw_arrived  = 0u;
    s_pitch2_ext_active = 0u;

    float friction_param[7] = { 18.0f, 0.5f, 0.9f, 0.0f, 0.0f, 3000.0f, 16384.0f };
    PID_Init(&Friction_3508_PID[0], PID_VELOCITY, friction_param);
    PID_Init(&Friction_3508_PID[1], PID_VELOCITY, friction_param);

    float pitch2_pos_param[PID_PARAMETER_NUM] = {
        GIMBAL_PITCH2_POS_KP, GIMBAL_PITCH2_POS_KI, GIMBAL_PITCH2_POS_KD,
        GIMBAL_PITCH2_POS_ALPHA, 0.0f,
        GIMBAL_PITCH2_POS_I_LIMIT, GIMBAL_PITCH2_VEL_MAX
    };
    float pitch2_vel_param[PID_PARAMETER_NUM] = {
        GIMBAL_PITCH2_VEL_KP, GIMBAL_PITCH2_VEL_KI, GIMBAL_PITCH2_VEL_KD,
        GIMBAL_PITCH2_VEL_ALPHA, 0.0f,
        GIMBAL_PITCH2_VEL_I_LIMIT, GIMBAL_PITCH2_TORQUE_MAX
    };
    PID_Init(&s_pitch2_pos_pid, PID_POSITION, pitch2_pos_param);
    PID_Init(&s_pitch2_vel_pid, PID_POSITION, pitch2_vel_param);

    Gimbal_Info.Init_Done = false;

    Gimbal_Yaw_Init();
}

/*=============================================================================
  记录零位
  ============================================================================*/

static void Gimbal_Record_Zero_Position(void)
{
    if (HAL_GetTick() < GIMBAL_ZERO_DELAY_MS) return;

    if (s_pitch1_ready == 0u &&
        Gimbal_4310_Feedback_Ready(GIMBAL_PITCH1) != 0u)
    {
        Gimbal_Info.Pitch1.Zero_Position   = GIMBAL_PITCH1_FIXED_ZERO;
        Gimbal_Info.Pitch1.Target_Position = 0.0f;
        s_pitch1_ready = 1u;
    }

    if (s_pitch2_ready == 0u &&
        Gimbal_4310_Feedback_Ready(GIMBAL_PITCH2) != 0u)
    {
        /* 反馈改成 IMU 俯仰姿态角（绝对，0°=水平），上电先停在当前姿态，不甩头；
         * IMU 未收敛（NaN/Inf）就继续等下一拍 */
        float imu_pos = Gimbal_Pitch2_Read_Imu_Pos();

        if (!isnan(imu_pos) && !isinf(imu_pos))
        {
            Gimbal_Info.Pitch2.Zero_Position   = imu_pos;   /* 仅记录，控制不再使用 */
            Gimbal_Info.Pitch2.Target_Position = imu_pos;
            s_pitch2_target = imu_pos;
            s_pitch2_ready  = 1u;

            Gimbal_Pitch2_PID_Reset();
        }
    }

    Gimbal_Info.Init_Done = (s_pitch1_ready != 0u) || (s_pitch2_ready != 0u);
}

/*=============================================================================
  反馈
  ============================================================================*/

static void Gimbal_Pitch_Measure_Update(void)
{
    if (s_pitch1_ready != 0u)
    {
        Gimbal_Info.Pitch1.Measure_Position =
            DM_4310_Motor[GIMBAL_PITCH1].Data.Position - Gimbal_Info.Pitch1.Zero_Position;
        Gimbal_Info.Pitch1.Measure_Velocity =
            DM_4310_Motor[GIMBAL_PITCH1].Data.Velocity;
    }

    if (s_pitch2_ready != 0u)
    {
        /* pitch2 闭环反馈是 IMU；编码器保持电机绝对刻度（0xFE 已标零），
         * 重力前馈按关节角算，所以这里不减 Zero_Position
         * （它现在存的是 IMU 姿态零位，不再是电机零位） */
        Gimbal_Info.Pitch2.Measure_Position =
            DM_4310_Motor[GIMBAL_PITCH2].Data.Position;
        Gimbal_Info.Pitch2.Measure_Velocity =
            DM_4310_Motor[GIMBAL_PITCH2].Data.Velocity;
    }
    else
    {
        Gimbal_Info.Pitch2.Measure_Position = 0.0f;
        Gimbal_Info.Pitch2.Measure_Velocity = 0.0f;
    }
}

/*=============================================================================
  pitch1：S0==1 -> 7.0 rad，S0==2 -> 0 rad
  ============================================================================*/

static void Gimbal_Pitch1_Control(const RC_ctrl_t *rc)
{
    float final_target;

    if (KeyMouse_IsActive() == 0u && Gimbal_Rc_Valid(rc) == 0u)
    {
        /* 无有效输入：保持当前位置 */
        final_target = Gimbal_Info.Pitch1.Measure_Position;
    }
    else if (Gimbal_Fold_Active(rc) == 0u)
    {
        final_target = PITCH1_SA1_ANGLE;      /* 升起（s0==1） */
    }
    else /* 折叠（s0==2） */
    {
        /* 折叠序列：yaw 到 2.0 就位后 pitch1 折叠到 0（与 pitch2 折叠同时开始） */
        final_target = (s_s0_yaw_arrived != 0u)
                       ? PITCH1_SA2_ANGLE
                       : Gimbal_Info.Pitch1.Measure_Position;
    }

    if (final_target >  GIMBAL_PITCH1_MAX_ANGLE)
        final_target =  GIMBAL_PITCH1_MAX_ANGLE;
    if (final_target < -GIMBAL_PITCH1_MAX_ANGLE)
        final_target = -GIMBAL_PITCH1_MAX_ANGLE;

    Gimbal_Info.Pitch1.Target_Position +=
        (final_target - Gimbal_Info.Pitch1.Target_Position) * 0.3f;

    /* 位置环在电机 MIT 内部完成（KP/KD 在发送函数里），Output 留 0；
       重力力矩作为前馈直接叠加，用实测角算（目标角可能不可达） */
    Gimbal_Info.Pitch1.Output_Torque = 0.0f;

    s_pitch1_grav = Gimbal_Gravity_Slew(s_pitch1_grav,
                                        Gimbal_Pitch1_Gravity_Torque());
    Gimbal_Info.Pitch1.Gravity_Torque = s_pitch1_grav;
    Gimbal_Info.Pitch1.Send_Torque    = Gimbal_Info.Pitch1.Output_Torque +
                                        Gimbal_Info.Pitch1.Gravity_Torque;
}

/*=============================================================================
  S0==2 折叠序列：yaw 到 2.0，就位后 pitch1 与 pitch2 同时折叠
  ============================================================================*/

static void Gimbal_S0_Sequence_Control(const RC_ctrl_t *rc)
{
    if (Gimbal_Fold_Active(rc) == 0u)
    {
        /* 未折叠：退出序列，yaw 交还遥控（目标航向保持不动） */
        s_s0_yaw_arrived = 0u;
        Gimbal_Yaw_Cmd_Clear();
        return;
    }

    /* 折叠（s0==2） */
    if (Gimbal_Yaw_Info.Init_Done == 0u) return;   /* yaw 还没就绪，先不动 */

    if (s_s0_yaw_arrived == 0u)
    {
        float err = Gimbal_Yaw_Get_Raw_Position() - GIMBAL_S0_SEQ_YAW_TARGET;

        if (fabsf(err) > GIMBAL_S0_SEQ_YAW_ARRIVE_TOL)
        {
            /* 持续下命令：每拍按当前航向重算，IMU 恢复也能自愈 */
            Gimbal_Yaw_Goto_Raw(GIMBAL_S0_SEQ_YAW_TARGET);
        }
        else
        {
            /* yaw 就位：pitch1 折到 0 与 pitch2 折到 IMU -36° 同时开始 */
            s_s0_yaw_arrived = 1u;
        }
    }
}

/*=============================================================================
  pitch2：IMU 双环 PID（正常云台）
    外环（位置环）：遥控 ch2 位置累加 -> IMU 俯仰姿态角反馈 -> 目标角速度
    内环（速度环）：目标角速度      - IMU 俯仰角速度反馈 -> 力矩
    MIT 帧 KP=KD=0，纯力矩下发（重力前馈照旧叠加）
    窗口随档位切换：
      S0==1 -> 16°（限幅 0° ~ 40°）
      S0==2 -> yaw 未就位时保持不动，yaw 就位沿 -> 折叠到 -36°（限幅 -45° ~ -9°）
              （与 pitch1 折叠同时开始，不再等 pitch2 就位）
  ============================================================================*/

static void Gimbal_Pitch2_Control(const RC_ctrl_t *rc)
{
    /* 反馈 = IMU 俯仰姿态角 / 俯仰角速度（装在枪管上，绝对姿态，0°=水平）。
     * pitch1 折叠会改变 IMU 姿态，但这是「绝对姿态保持」的设计行为：
     * pitch2 内环把 pitch1 的扰动当扰动抑制，最终停在目标姿态。 */
    float measure = Gimbal_Pitch2_Read_Imu_Pos();
    float vel     = Gimbal_Pitch2_Read_Imu_Vel();

    /* ---- IMU 出 NaN/Inf（初始化瞬间、EKF 发散）：力矩清零，下一拍重新对齐 ---- */
    if (isnan(measure) || isinf(measure) || isnan(vel) || isinf(vel))
    {
        s_pitch2_imu_align = 1u;
        Gimbal_Info.Pitch2.Imu_Position    = measure;
        Gimbal_Info.Pitch2.Imu_Velocity    = vel;
        Gimbal_Info.Pitch2.Target_Velocity = 0.0f;
        Gimbal_Info.Pitch2.Output_Torque   = 0.0f;
        Gimbal_Info.Pitch2.Send_Torque     = 0.0f;
        return;
    }

    /* 重新对齐：刚上电 / IMU 恢复后，目标 = 当前姿态，不甩头 */
    if (s_pitch2_imu_align != 0u)
    {
        s_pitch2_target    = measure;
        s_pitch2_imu_align = 0u;
        Gimbal_Pitch2_PID_Reset();
    }

    /* ---- 外环目标：外部自瞄优先，否则档位基准角 + 遥控 ch2 / 鼠标 Y 位置累加 ---- */
    if (s_pitch2_ext_active == 0u &&
        (Gimbal_Rc_Valid(rc) != 0u || KeyMouse_IsActive() != 0u))
    {
        uint8_t fold = Gimbal_Fold_Active(rc);

        float base, min_a, max_a;
        if (fold == 0u)
        {
            base  = PITCH2_SA1_ANGLE;      /* 升起 */
            min_a = PITCH2_SA1_MIN_ANGLE;
            max_a = PITCH2_SA1_MAX_ANGLE;
        }
        else /* 折叠 */
        {
            base  = PITCH2_SA2_ANGLE;
            min_a = PITCH2_SA2_MIN_ANGLE;
            max_a = PITCH2_SA2_MAX_ANGLE;
        }

        /* 档位切换：套用该档固定角（折叠且 yaw 未就位 -> 保持当前位置） */
        if (s_pitch2_last_s0 != fold)
        {
            s_pitch2_last_s0 = fold;

            if (fold == 0u)
            {
                s_pitch2_target = base;            /* 升起 */
            }
            else if (s_s0_yaw_arrived != 0u)
            {
                s_pitch2_target = base;            /* 折叠 */
            }
            else
            {
                s_pitch2_target = measure;         /* yaw 未就位：不动 */
            }

            VAL_LIMIT(s_pitch2_target, min_a, max_a);
            Gimbal_Pitch2_PID_Reset();
        }

        /* yaw 就位沿（折叠）：枪管折叠（与 pitch1 折叠同时开始） */
        if (fold != 0u && s_pitch2_last_yaw_arrived == 0u && s_s0_yaw_arrived != 0u)
        {
            s_pitch2_target = base;
            VAL_LIMIT(s_pitch2_target, min_a, max_a);
            Gimbal_Pitch2_PID_Reset();
        }
        s_pitch2_last_yaw_arrived = (fold != 0u) ? s_s0_yaw_arrived : 0u;

        /* ch2 摇杆 + 鼠标 Y：位置累加，限幅到当前档位窗口 */
        float stick = GIMBAL_PITCH2_STICK_DIR *
                      Gimbal_Stick_To_Ratio(RC_CH_PITCH2(rc));

        float mouse_y_step = 0.0f;
        if (KeyMouse_IsActive() != 0u && rc->mouse.y != 0)
        {
            mouse_y_step = GIMBAL_PITCH2_MOUSE_DIR * (float)rc->mouse.y *
                           GIMBAL_PITCH2_MOUSE_RAD_PER_CNT;
            if (mouse_y_step >  GIMBAL_PITCH2_MOUSE_MAX_STEP) mouse_y_step =  GIMBAL_PITCH2_MOUSE_MAX_STEP;
            if (mouse_y_step < -GIMBAL_PITCH2_MOUSE_MAX_STEP) mouse_y_step = -GIMBAL_PITCH2_MOUSE_MAX_STEP;
        }

        if (fabsf(stick) > 0.0f || fabsf(mouse_y_step) > 0.0f)
        {
            float new_target = s_pitch2_target + stick * PITCH2_STICK_RATE * PITCH2_CTRL_DT
                                             + mouse_y_step;

            VAL_LIMIT(new_target, min_a, max_a);
            s_pitch2_target = new_target;
        }
    }
    /* RC 无效：目标冻结，姿态保持 */

    /* 目标离实测超过 ±180°：只可能是 IMU 跳变 / 枪管被外力掰过，重新对齐，防反打 */
    if (s_pitch2_ext_active == 0u && fabsf(s_pitch2_target - measure) > GIMBAL_PITCH2_PI)
    {
        s_pitch2_target = measure;
        s_pitch2_pos_pid.PID_Calc_Clear(&s_pitch2_pos_pid);
    }

    /* ---- 外环：姿态角 -> 目标角速度 ---- */
    float vel_target = Gimbal_Pitch2_PID_Calc(&s_pitch2_pos_pid, s_pitch2_target,
                                              measure, GIMBAL_PITCH2_VEL_MAX);

    /* ---- 内环：角速度 -> 力矩 ---- */
    float torque = Gimbal_Pitch2_PID_Calc(&s_pitch2_vel_pid, vel_target,
                                          vel, GIMBAL_PITCH2_TORQUE_MAX);

    /* ---- 信息记录（Imu_* 字段存 IMU 姿态角 / 姿态角速度） ---- */
    Gimbal_Info.Pitch2.Imu_Position    = measure;
    Gimbal_Info.Pitch2.Imu_Velocity    = vel;
    Gimbal_Info.Pitch2.Target_Position = s_pitch2_target;
    Gimbal_Info.Pitch2.Target_Velocity = vel_target;
    Gimbal_Info.Pitch2.Output_Torque   = torque;

    s_pitch2_grav = Gimbal_Gravity_Slew(s_pitch2_grav,
                                        Gimbal_Pitch2_Gravity_Torque());
    Gimbal_Info.Pitch2.Gravity_Torque = s_pitch2_grav;
    Gimbal_Info.Pitch2.Send_Torque    = GIMBAL_PITCH2_IMU_DIR * torque + s_pitch2_grav;
}

/*=============================================================================
  外部自瞄：接管 / 交还 pitch2 目标
  ============================================================================*/

void Gimbal_Pitch2_Goto_Imu(float imu_rad)
{
    s_pitch2_target     = imu_rad;
    s_pitch2_ext_active = 1u;
}

void Gimbal_Pitch2_Cmd_Clear(void)
{
    s_pitch2_ext_active = 0u;
}

/*=============================================================================
  发送 pitch1 / pitch2
  ============================================================================*/

static void Gimbal_Send_Pitch_4310(void)
{
    if (s_pitch1_ready != 0u)
    {
        DM_Motor_CAN_TxMessage(&FDCAN3_TxFrame,
                               &DM_4310_Motor[GIMBAL_PITCH1],
                               Gimbal_Info.Pitch1.Target_Position,
                               0.0f,                 /* 速度前馈 0 */
                               12.0f,                /* KP */
                               1.5f,                 /* KD */
                               Gimbal_Info.Pitch1.Send_Torque);   /* 重力前馈 */
    }

    if (s_pitch2_ready != 0u)
    {
        /* 双环在 MCU 里跑（IMU 姿态反馈），MIT 帧 KP=KD=0 纯力矩下发，
         * 位置字段不参与运算，填编码器刻度即可 */
        DM_Motor_CAN_TxMessage(&FDCAN3_TxFrame,
                               &DM_4310_Motor[GIMBAL_PITCH2],
                               Gimbal_Info.Pitch2.Measure_Position,
                               0.0f,
                               0.0f,
                               0.0f,
                               Gimbal_Info.Pitch2.Send_Torque);
    }
}

/*=============================================================================
  摩擦轮：S2（SC 三档）1/3 -> 固定 RPM 转，2 -> 停
  ============================================================================*/

/*=============================================================================
  摩擦轮：S2（SC 三档）!= 2 -> 固定速度转，== 2 -> 停（单位：原始转子 RPM）
  ============================================================================*/

static void Friction_3508_Control(const RC_ctrl_t *rc)
{
    /* 1. 测量：原始转子速度 RPM（ID 7 = Friction_Motor[0]，ID 8 = Friction_Motor[1]） */
    float measure_1 = (float)Friction_Motor[0].Data.Velocity;
    float measure_2 = (float)Friction_Motor[1].Data.Velocity;

    /* 2. 目标：键鼠在线用 CTRL+Z 切换状态，否则用 S2 拨杆；关 -> 停 */
    float target_1;
    float target_2;

    uint8_t friction_on;
    if (KeyMouse_IsActive() != 0u)
        friction_on = KeyMouse_Get_FrictionOn();
    else
        friction_on = (Gimbal_Rc_Valid(rc) != 0u && RC_SW_S2(rc) != 2u) ? 1u : 0u;

    if (friction_on != 0u)
    {
        target_1 =  6750.f;
        target_2 = -6750.f;
    }
    else
    {
        target_1 = 0.0f;
        target_2 = 0.0f;
    }

    /* 3. PID */
    float out_1 = PID_Calculate(&Friction_3508_PID[0], target_1, measure_1);
    float out_2 = PID_Calculate(&Friction_3508_PID[1], target_2, measure_2);

    /* 4. 电流限幅 */
    if (out_1 >  16384.0f) out_1 =  16384.0f;
    if (out_1 < -16384.0f) out_1 = -16384.0f;
    if (out_2 >  16384.0f) out_2 =  16384.0f;
    if (out_2 < -16384.0f) out_2 = -16384.0f;

    Friction_Motor[0].Data.Current = (int16_t)out_1;
    Friction_Motor[1].Data.Current = (int16_t)out_2;

    /* 存结构体，供 Vofa 显示 */
    Gimbal_Info.Friction[0].Target_RPM     = target_1;
    Gimbal_Info.Friction[0].Measure_RPM    = measure_1;
    Gimbal_Info.Friction[0].Output_Current = out_1;
    Gimbal_Info.Friction[0].Send_Current   = Friction_Motor[0].Data.Current;

    Gimbal_Info.Friction[1].Target_RPM     = target_2;
    Gimbal_Info.Friction[1].Measure_RPM    = measure_2;
    Gimbal_Info.Friction[1].Output_Current = out_2;
    Gimbal_Info.Friction[1].Send_Current   = Friction_Motor[1].Data.Current;
    /* 6. 发送：0x1FF 广播，ID7 槽3、ID8 槽4 */
    DJI_M3508_Send_Friction_Currents(&FDCAN3_TxFrame,
                                     Friction_Motor[0].Data.Current,
                                     Friction_Motor[1].Data.Current);
}

/*=============================================================================
  DM3507 拨弹：S2==1 喂弹 5rad/s；S3==1 自瞄档由视觉 fire 自动拨弹；非自瞄档鼠标左键点射/按住连发
  ============================================================================*/

static void DM3507_Trigger_Control(const RC_ctrl_t *rc)
{
    float vel_cmd = 0.0f;
    uint8_t fire_trigger = 0u;

    /* 1. S2==1 -> 喂弹连续转 5 rad/s */
    uint8_t feed = (Gimbal_Rc_Valid(rc) != 0u && RC_SW_S2(rc) == 1u) ? 1u : 0u;

    /* 2. 自瞄开关：S3==1 自瞄开（视觉 fire 自动拨弹），S3==2 手动（左键点射/连发） */
    uint8_t rc_ok  = Gimbal_Rc_Valid(rc);
    uint8_t s3     = (rc_ok != 0u) ? RC_SW_S3(rc) : 2u;
    uint8_t aim_on = (rc_ok != 0u && s3 == 1u);

    /* 3. 自瞄自动开火：自瞄有效接管且视觉 fire==1 时拨弹（拨弹周期结束后自动拨下一颗） */
    if (s_autoaim_active != 0u && Telemetry_AutoAim.fire == 1u) {
        fire_trigger = 1u;
    }

    /* 4. 手动开火（仅非自瞄档）：鼠标左键按下沿点射一颗，按住>500ms 连发 */
    if (!aim_on)
    {
        uint8_t mouse_l = 0u;
        if (rc != NULL && RC_Input_IsKeyMouseOnline() != 0u) {
            mouse_l = (rc->mouse.press_l != 0u) ? 1u : 0u;
        }
        if (mouse_l == 1u && s_dm3507_mouse_last == 0u) {
            fire_trigger = 1u;                       /* 按下沿：点射一颗 */
            s_dm3507_mouse_down = HAL_GetTick();
        } else if (mouse_l == 1u && s_dm3507_mouse_last == 1u) {
            if (HAL_GetTick() - s_dm3507_mouse_down > DM3507_MOUSE_HOLD_MS) {
                fire_trigger = 1u;                   /* 按住 >500ms：连发 */
            }
        }
        s_dm3507_mouse_last = mouse_l;
    }

    /* 5. 触发：启动一个 40° 转动（速度环开环，按时间） */
    if (fire_trigger != 0u && s_dm3507_fire_remain == 0u) {
        s_dm3507_fire_remain = DM3507_FIRE_CYCLES;
    }

    /* 6. 输出速度 */
    if (s_dm3507_fire_remain > 0u) {
        vel_cmd = DM3507_FIRE_SPEED;
        s_dm3507_fire_remain--;
    } else if (feed != 0u) {
        vel_cmd = DM3507_FEED_SPEED;
    }

    /* 7. 下发速度模式（0x200+ID） */
    DM_3507_Send_Velocity(&FDCAN1_TxFrame, &DM_3507_Motor, vel_cmd);
}

/*=============================================================================
  视觉自瞄（0xEC）：接管 / 交还 yaw、pitch2 目标
  ============================================================================*/

#define GIMBAL_AUTOAIM_TIMEOUT_MS   100u
#define GIMBAL_DEG2RAD              (3.1415926f / 180.0f)

static void Gimbal_AutoAim_Update(const RC_ctrl_t *rc)
{
    static uint32_t s_last_tick = 0u;
    uint8_t active;
    uint8_t fold;

    if (Telemetry_AutoAim.updated != 0u)
    {
        Telemetry_AutoAim.updated = 0u;
        s_last_tick = HAL_GetTick();
    }

    /* 自瞄开关：遥控 S3==1 或键鼠右键切换，任一开启即接管；折叠档优先，自瞄不接管 */
    uint8_t aim_on = 0u;
    if (Gimbal_Rc_Valid(rc) != 0u && RC_SW_S3(rc) == 1u)
        aim_on = 1u;
    else if (KeyMouse_IsActive() != 0u)
        aim_on = KeyMouse_Get_AutoAimOn();
    else
        aim_on = 0u;

    fold = Gimbal_Fold_Active(rc);

    /* 视觉 250Hz 发；>100ms 没新有效帧即失去目标，交还遥控 */
    active = aim_on && (!fold) &&
             (Telemetry_AutoAim.distance >= 0.0f) &&
             ((HAL_GetTick() - s_last_tick) <= GIMBAL_AUTOAIM_TIMEOUT_MS);

    s_autoaim_active = active;   /* 供 DM3507 自动开火判断 */

    if (active)
    {
        Gimbal_Yaw_Goto_Imu(Telemetry_AutoAim.yaw_deg * GIMBAL_DEG2RAD);
        Gimbal_Pitch2_Goto_Imu(Telemetry_AutoAim.pitch_deg * GIMBAL_DEG2RAD);
    }
    else
    {
        Gimbal_Yaw_Cmd_Clear();
        Gimbal_Pitch2_Cmd_Clear();
    }
}

/* 自瞄是否当前有效接管（供 Vofa/调试观察） */
uint8_t Gimbal_AutoAim_IsActive(void)
{
    return s_autoaim_active;
}

/*=============================================================================
  一步更新（500Hz）
  ============================================================================*/

void Gimbal_Control_Update(uint8_t chassis_mode)
{
    const RC_ctrl_t *rc = RC_Input_Get();

    /* yaw 现在是「IMU 位置外环 + IMU 速度内环」：
     *   · 外环目标由遥控 ch0 / 鼠标 X 累加，松杆就保持当前航向；
     *   · 底盘在不在自转（普通/跟随/小陀螺）都不影响 yaw：底盘自转对云台只是一个
     *     扰动量，由内环速度环拿 IMU 角速度抑制掉。所以这里不再需要底盘 ω 前馈，
     *     也不再需要按档位决定「要不要航向保持」。
     *   形参 chassis_mode 保留只是为了不改上层调用接口。 */
    (void)chassis_mode;

    /* 视觉自瞄（0xEC）：先接管目标，S0==2 折叠序列随后可覆盖 */
    Gimbal_AutoAim_Update(rc);

    /* S0==2 折叠序列：yaw -> 2.0 就位 -> pitch1 折叠 0（先于 yaw 一步更新，指令当拍生效） */
    Gimbal_S0_Sequence_Control(rc);

    Gimbal_Yaw_Control_Update();

    Gimbal_Record_Zero_Position();

    /* 摩擦轮 3508 与 DM4310 云台无关，随时控制（不受 Init_Done 限制） */
    Friction_3508_Control(rc);
    DM3507_Trigger_Control(rc);   /* DM3507 拨弹 */

    if (!Gimbal_Info.Init_Done)
    {
        return;
    }

    Gimbal_Pitch_Measure_Update();

    if (s_pitch1_ready != 0u)
    {
        Gimbal_Pitch1_Control(rc);
    }

    if (s_pitch2_ready != 0u)
    {
        Gimbal_Pitch2_Control(rc);
    }

    Gimbal_Send_Pitch_4310();
}

/*=============================================================================
  关闭
  ============================================================================*/

void Gimbal_Control_OFF(void)
{
    Gimbal_Info.Pitch1.Send_Torque = 0.0f;
    Gimbal_Info.Pitch2.Send_Torque = 0.0f;

    /* 重力补偿也清零，下次使能从 0 慢慢加 */
    s_pitch1_grav = 0.0f;
    s_pitch2_grav = 0.0f;

    /* pitch2 双环状态复位：下次使能时重新套用该档固定角 */
    s_pitch2_last_s0          = 0xFFu;
    s_pitch2_imu_align        = 0u;
    s_pitch2_last_yaw_arrived = 0u;
    s_pitch2_ext_active       = 0u;
    Gimbal_Pitch2_PID_Reset();

    /* S0==2 折叠序列状态复位 */
    s_s0_yaw_arrived = 0u;

    if (s_pitch1_ready != 0u)
    {
        DM_Motor_CAN_TxMessage(&FDCAN3_TxFrame,
                               &DM_4310_Motor[GIMBAL_PITCH1],
                               Gimbal_Info.Pitch1.Measure_Position,
                               0.0f, 0.0f, 0.0f, 0.0f);
    }

    if (s_pitch2_ready != 0u)
    {
        DM_Motor_CAN_TxMessage(&FDCAN3_TxFrame,
                               &DM_4310_Motor[GIMBAL_PITCH2],
                               Gimbal_Info.Pitch2.Measure_Position,
                               0.0f, 0.0f, 0.0f, 0.0f);
    }

    Gimbal_Yaw_Control_OFF();

    DJI_M3508_Send_Friction_Currents(&FDCAN3_TxFrame, 0, 0);
}

/*=============================================================================
  pitch2 调试量（Vofa）：Imu_* 字段存的是 IMU 姿态角 / 姿态角速度（rad、rad/s）
  ============================================================================*/

float Gimbal_Pitch2_Get_Imu_Rad(void)
{
    return Gimbal_Info.Pitch2.Imu_Position;
}

float Gimbal_Pitch2_Get_Imu_Rate(void)
{
    return Gimbal_Info.Pitch2.Imu_Velocity;
}

float Gimbal_Pitch2_Get_Torque(void)
{
    return Gimbal_Info.Pitch2.Send_Torque;
}
