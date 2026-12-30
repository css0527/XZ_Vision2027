//
// 步兵串口遥测协议（上行：电控->视觉；下行：视觉->电控）
// 依据：《Infantry 串口遥测对接（电控侧）》md，逐字节对齐，勿改动帧格式。
//
// 发送规则：115200、8N1、无流控；每帧 16 字节，0x78 开头、0x88 结尾，不附加 CRC、不附加换行。
// 视觉链路走 UART7（物理 TTL，PE7/PE8，115200 8N1），字节流与 md 协议一致。
//
// 帧格式（16 字节，偏移从 0 开始，多字节值小端序）：
//   [0]      0x78        上行帧头
//   [1]      color       0x00 未开始 / 0x01 红 / 0x02 蓝
//   [2..5]   pitch       float32（IEEE-754），实测俯仰角，单位 °
//   [6..9]   yaw         float32（IEEE-754），实测航向角，单位 °
//   [10..11] current_hp  uint16，当前血量，低字节在前
//   [12]     game_progress 比赛阶段原始值（不重新编号）
//   [13]     hurt_type     受伤类型原始值（不重新编号）
//   [14]     0x00        保留；仅收到诊断帧后短时回显序号和测试位
//   [15]     0x88        上行帧尾
//
// 注意：电控上行不预先转弧度、不预先对 pitch 取反（那是视觉端生成 TF 时的转换）。
//

#ifndef TELEMETRY_H
#define TELEMETRY_H

#include "stdint.h"

/* ===== 帧常量（与 md 协议一致，勿改） ===== */
#define TELEMETRY_FRAME_LEN     16U     /* 固定帧长 */
#define TELEMETRY_SOF           0x78U   /* 上行帧头 [0] */
#define TELEMETRY_EOF           0x88U   /* 上行帧尾 [15] */

/* ===== 字段偏移（从 0 开始） ===== */
#define TELEMETRY_OFF_COLOR           1U   /* uint8   本机颜色/状态 */
#define TELEMETRY_OFF_PITCH           2U   /* float32 实测 pitch，4 字节 */
#define TELEMETRY_OFF_YAW             6U   /* float32 实测 yaw，4 字节 */
#define TELEMETRY_OFF_HP             10U   /* uint16 当前血量，小端 */
#define TELEMETRY_OFF_GAME_PROGRESS  12U   /* uint8  比赛阶段原始值 */
#define TELEMETRY_OFF_HURT_TYPE      13U   /* uint8  受伤类型原始值 */
#define TELEMETRY_OFF_RESERVED       14U   /* uint8  正常为 0，诊断回执见下文 */

/* 本机颜色/状态 [1] */
typedef enum
{
    TELEMETRY_COLOR_NONE = 0x00,   /* 未开始 */
    TELEMETRY_COLOR_RED  = 0x01,   /* 红方 */
    TELEMETRY_COLOR_BLUE = 0x02,   /* 蓝方 */
} Telemetry_Color_e;

/* 本机颜色。对接时按实际阵营改为 TELEMETRY_COLOR_RED / TELEMETRY_COLOR_BLUE。
 * 该值在 Telemetry_Init() 时写入 Telemetry_Info.color，运行中也可直接改 Telemetry_Info.color。 */
#define TELEMETRY_ROBOT_COLOR   TELEMETRY_COLOR_NONE

/* 遥测数据源（电控填写） */
typedef struct
{
    uint8_t  color;          /* [1]      本机颜色/状态 */
    float    pitch_deg;      /* [2..5]   实测 pitch，单位 ° */
    float    yaw_deg;        /* [6..9]   实测 yaw，单位 ° */
    uint16_t current_hp;     /* [10..11] 当前血量 */
    uint8_t  game_progress;  /* [12]     比赛阶段原始值 */
    uint8_t  hurt_type;      /* [13]     受伤类型原始值 */
} Telemetry_Info_Typedef;

extern Telemetry_Info_Typedef Telemetry_Info;

/* 初始化：写入默认颜色并清零各字段 */
void Telemetry_Init(void);

/* 组帧：按 md 协议逐字节填写 16 字节帧。
 * 小端序、float32 用 memcpy 拷贝，不发送 C 结构体的内存镜像（编译器可能在首个 float 前补字节）。 */
void Telemetry_Build_Frame(uint8_t frame[TELEMETRY_FRAME_LEN], const Telemetry_Info_Typedef *info);

/* 发送一帧（UART7 物理 TTL -> 视觉），返回 HAL_UART_Transmit_DMA 的结果 */
uint8_t Telemetry_Transmit(const uint8_t frame[TELEMETRY_FRAME_LEN]);

/* 采集 pitch/yaw/hp/阶段/受伤 -> 组帧 -> 发送，一次调用完成。
 * 在控制任务里按固定周期调用即可（例如 500Hz 控制循环内）。 */
void Telemetry_Update(void);

/* 手动设置比赛状态字段（血量 / 阶段 / 受伤类型）。
 * 裁判系统未接入、或想用自测值时，用本函数直接填入即可。 */
void Telemetry_Set_GameState(uint16_t current_hp, uint8_t game_progress, uint8_t hurt_type);

/* 离线验收样本：生成 md 第三节的固定测试帧（pitch=+1.0°、yaw=-2.0°、hp=300、阶段=0、受伤=0）。
 * 期望字节（每组两位是一个字节）：78 00 00 00 80 3F 00 00 00 C0 2C 01 00 00 00 88 */
void Telemetry_SelfTest_Sample(uint8_t frame[TELEMETRY_FRAME_LEN]);

/* ==================== 下行（视觉 -> 电控） ====================
 * 16 字节，0xFF 开头、0x0D 结尾；[1] 是功能码（不是颜色）。
 * 0xEC 自瞄、0xED 底盘导航、0xD2 隔离接收测试。未知码只记录、不触发动作。 */
#define TELEMETRY_DOWNLINK_SOF         0xFFU
#define TELEMETRY_DOWNLINK_EOF         0x0DU
#define TELEMETRY_DOWNLINK_OFF_FUNC    1U    /* 下行功能码 */
#define TELEMETRY_DOWNLINK_OFF_PAYLOAD 2U    /* 载荷 [2..14]，共 13 字节 */

#define TELEMETRY_FUNC_CHASSIS_NAV     0xEDU /* 底盘导航数据 */

/* 接收诊断：测试位 [2] 为 0/1，[3..6] 为 "TEST"，[7] 为 1..127 的序号。
 * 不更新任何控制指令。上行 [14] 在 100 ms 内回显 (序号 << 1) | 解析出的测试位。 */
#define TELEMETRY_FUNC_RX_TEST         0xD2U

typedef struct
{
    uint8_t          function_code;             /* [1] 下行功能码 */
    uint8_t          raw[TELEMETRY_FRAME_LEN];  /* 完整 16 字节下行帧 */
    volatile uint8_t updated;                   /* 1 = 有新帧（读后请清零） */
} Telemetry_Downlink_Typedef;

extern Telemetry_Downlink_Typedef Telemetry_Downlink;

/* 字节流组帧入口：内部做 16 字节下行帧组帧 + 按功能码分发。运行在中断上下文，请保持短小。 */
void Telemetry_OnRx(const uint8_t *data, uint16_t len);

/* UART7（视觉物理 TTL）IDLE+DMA 接收回调：由 bsp_uart.c 的 HAL_UARTEx_RxEventCallback 转发进来。 */
void Telemetry_OnUart7Rx(uint16_t size);

/* 取走最新下行帧：有新帧则拷贝到 frame（并回填 function_code）、清零标志，返回 1；否则返回 0。 */
uint8_t Telemetry_Downlink_Get(uint8_t frame[TELEMETRY_FRAME_LEN], uint8_t *function_code);

/* ==================== 视觉底盘导航指令（下行 0xED 解析结果） ==================== */
typedef struct
{
    float    vx;               /* 车体系前后速度 m/s（前正） */
    float    vy;               /* 车体系左右速度 m/s（左正） */
    float    vw;               /* 自转角速度 rad/s（CCW 正） */
    uint8_t  flags;            /* bit0 = 指令有效（1=控制，0=停车） */
    volatile uint8_t updated;  /* 1 = 有新指令（消费方读后清零） */
} Telemetry_ChassisNav_Typedef;

extern Telemetry_ChassisNav_Typedef Telemetry_ChassisNav;

/* ==================== 视觉自瞄指令（下行 0xEC 解析结果） ====================
 * [2] fire；[3..6] pitch float °；[7..10] yaw float °；[11..14] distance float m。
 * 无目标时视觉以 250Hz 发 pitch=0/yaw=0/distance=-1：distance<0 必须忽略，勿拉云台到 0°。
 * pitch/yaw/distance 出现 NaN/Inf 时同样按无目标处理，只清除 fire、不更新姿态。 */
#define TELEMETRY_FUNC_AUTO_AIM     0xECU

typedef struct
{
    uint8_t  fire;               /* 1 = 建议开火 */
    float    pitch_deg;          /* 目标绝对俯仰角 °（0°=水平） */
    float    yaw_deg;            /* 目标绝对航向角 ° */
    float    distance;           /* 目标距离 m（<0 = 无目标） */
    volatile uint8_t updated;    /* 1 = 有新有效指令（消费方读后清零） */
} Telemetry_AutoAim_Typedef;

extern Telemetry_AutoAim_Typedef Telemetry_AutoAim;

#endif /* TELEMETRY_H */
