//
// 步兵串口遥测协议实现（上行：电控->视觉；下行：视觉->电控）
// 完全按《Infantry 串口遥测对接（电控侧）》md 编写。
//
// 帧格式（16 字节，小端序，无 CRC、无换行）：
//   [0]      0x78        帧头
//   [1]      color       0x00 未开始 / 0x01 红 / 0x02 蓝
//   [2..5]   pitch       float32，实测俯仰角，单位 °
//   [6..9]   yaw         float32，实测航向角，单位 °
//   [10..11] hp          uint16，当前血量，低字节在前
//   [12]     game_progress 比赛阶段原始值
//   [13]     hurt_type     受伤类型原始值
//   [14]     0x00        保留，接收诊断期间短时回显测试结果
//   [15]     0x88        帧尾
//
// 数据来源（可在 Telemetry_Update 里按需更换）：
//   pitch : Gimbal_Pitch2_Get_Imu_Rad()   -> IMU 俯仰姿态角（0°=水平），rad -> °
//   yaw   : INS_Get_Yaw_Angle()           -> IMU 航向角（回绕 [-π,π]），rad -> °
//   hp / game_progress / hurt_type : 裁判系统 Referee_System_Info
//
// 注意：
//   1) 不预先转弧度、不预先对 pitch 取反（视觉端生成 TF 时自己做）。
//   2) 用字节数组 + memcpy 组帧，不发送 C 结构体内存镜像。
//

#include "Telemetry.h"
#include <math.h>
#include <string.h>

#include "Gimbal.h"
#include "Gimbal_Yaw.h"
#include "Referee_System.h"
#include "usart.h"
#include "INS_Task.h"

/* 是否从裁判系统读取 hp/阶段/受伤类型。
 * 若裁判接收尚未接入（bsp_uart.c 中裁判接收被注释、huart3 未启用），
 * 可置 0，改用 Telemetry_Set_GameState() 手动填入，或用 Telemetry_SelfTest_Sample() 自测。 */
#define TELEMETRY_USE_REFEREE   1U

#define TELEMETRY_RAD_TO_DEG    (180.0f / 3.14159265358979323846f)

_Static_assert(sizeof(float) == 4, "expected 4-byte float");

Telemetry_Info_Typedef Telemetry_Info;

/* ===== 下行（视觉 -> 电控）接收状态 ===== */
Telemetry_Downlink_Typedef Telemetry_Downlink;
Telemetry_ChassisNav_Typedef Telemetry_ChassisNav;
Telemetry_AutoAim_Typedef Telemetry_AutoAim;
static uint8_t s_rx_buf[TELEMETRY_FRAME_LEN];   /* 下行组帧缓冲 */
static uint8_t s_rx_count = 0u;                 /* 已收字节数（0 = 等帧头 0xFF） */
static volatile uint8_t s_test_ack;
static volatile uint32_t s_test_tick_ms;

/* ===== UART7（视觉物理 TTL，PE7/PE8，115200 8N1）DMA 收发缓冲 ===== */
#define TELEMETRY_RX_BUF_SIZE   64u

__attribute__((section(".RAM_D2"), aligned(32)))
static uint8_t s_uart7_rx_buf[TELEMETRY_RX_BUF_SIZE];   /* UART7 IDLE+DMA 接收 */
static uint16_t s_rx_last_pos = 0u;   /* UART7 环形 DMA 上次处理到的写位置 */

__attribute__((section(".RAM_D2"), aligned(32)))
static uint8_t s_uart7_tx_buf[TELEMETRY_FRAME_LEN];     /* UART7 DMA 发送 */

static void Telemetry_Uart_StartRx(void)
{
    if (huart7.hdmarx == NULL) return;

    s_rx_last_pos = 0u;   /* DMA 从头开始写 */
    SCB_CleanInvalidateDCache_by_Addr((uint32_t *)s_uart7_rx_buf, TELEMETRY_RX_BUF_SIZE);
    (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart7, s_uart7_rx_buf, TELEMETRY_RX_BUF_SIZE);
    __HAL_DMA_DISABLE_IT(huart7.hdmarx, DMA_IT_HT);
}

/* UART7 IDLE+DMA 接收回调（由 bsp_uart.c 的 HAL_UARTEx_RxEventCallback 转发进来）。
 * DMA 是环形模式：size 是 DMA 当前的写位置（从缓冲首累计、会回绕），不是本次新增字节数。
 * 所以记住上次处理位置，只把"新到的那一段"交给解析器，避免旧数据被反复解析、帧对齐被打乱。 */
void Telemetry_OnUart7Rx(uint16_t size)
{
    if (size > TELEMETRY_RX_BUF_SIZE) return;

    SCB_InvalidateDCache_by_Addr((uint32_t *)s_uart7_rx_buf, TELEMETRY_RX_BUF_SIZE);

    if (size > s_rx_last_pos)
    {
        /* 正常前进：处理 [s_rx_last_pos, size) */
        Telemetry_OnRx(&s_uart7_rx_buf[s_rx_last_pos], size - s_rx_last_pos);
    }
    else if (size < s_rx_last_pos)
    {
        /* 回绕：先处理尾段 [s_rx_last_pos, 缓冲尾)，再处理头段 [0, size) */
        Telemetry_OnRx(&s_uart7_rx_buf[s_rx_last_pos], TELEMETRY_RX_BUF_SIZE - s_rx_last_pos);
        Telemetry_OnRx(s_uart7_rx_buf, size);
    }
    /* size == s_rx_last_pos：没有新数据，跳过 */

    /* 写位置到缓冲末尾时等价于回绕到 0 */
    s_rx_last_pos = (size == TELEMETRY_RX_BUF_SIZE) ? 0u : size;
}

void Telemetry_Init(void)
{
    Telemetry_Info.color         = TELEMETRY_ROBOT_COLOR;
    Telemetry_Info.pitch_deg     = 0.0f;
    Telemetry_Info.yaw_deg       = 0.0f;
    Telemetry_Info.current_hp    = 0u;
    Telemetry_Info.game_progress = 0u;
    Telemetry_Info.hurt_type     = 0u;

    /* 下行接收复位 */
    s_rx_count = 0u;
    s_test_ack = 0u;
    memset(&Telemetry_Downlink, 0, sizeof(Telemetry_Downlink));
    memset(&Telemetry_ChassisNav, 0, sizeof(Telemetry_ChassisNav));
    memset(&Telemetry_AutoAim, 0, sizeof(Telemetry_AutoAim));

    /* 启动 UART7 视觉下行接收（IDLE + DMA 循环） */
    Telemetry_Uart_StartRx();
}

void Telemetry_Build_Frame(uint8_t frame[TELEMETRY_FRAME_LEN], const Telemetry_Info_Typedef *info)
{
    memset(frame, 0, TELEMETRY_FRAME_LEN);

    frame[TELEMETRY_OFF_COLOR]   = info->color;

    /* float32 用 memcpy 逐字节拷贝（小端、IEEE-754），不做非对齐 float* 写入 */
    memcpy(&frame[TELEMETRY_OFF_PITCH], &info->pitch_deg, sizeof(float));
    memcpy(&frame[TELEMETRY_OFF_YAW],   &info->yaw_deg,   sizeof(float));

    /* 血量：低字节在前 */
    frame[TELEMETRY_OFF_HP]         = (uint8_t)(info->current_hp & 0xFFu);
    frame[TELEMETRY_OFF_HP + 1u]    = (uint8_t)(info->current_hp >> 8);

    frame[TELEMETRY_OFF_GAME_PROGRESS] = info->game_progress;
    frame[TELEMETRY_OFF_HURT_TYPE]     = info->hurt_type;
    frame[TELEMETRY_OFF_RESERVED]      = 0x00u;

    frame[0]  = TELEMETRY_SOF;
    frame[15] = TELEMETRY_EOF;
}

uint8_t Telemetry_Transmit(const uint8_t frame[TELEMETRY_FRAME_LEN])
{
    /* UART7 物理 TTL -> 视觉（115200 8N1）。
     * 上一帧 DMA 还没发完就跳过，避免覆盖发送缓冲。 */
    if (huart7.gState != HAL_UART_STATE_READY) return 0u;

    memcpy(s_uart7_tx_buf, frame, TELEMETRY_FRAME_LEN);
    SCB_CleanDCache_by_Addr((uint32_t *)s_uart7_tx_buf, TELEMETRY_FRAME_LEN);
    return HAL_UART_Transmit_DMA(&huart7, s_uart7_tx_buf, TELEMETRY_FRAME_LEN);
}

void Telemetry_Set_GameState(uint16_t current_hp, uint8_t game_progress, uint8_t hurt_type)
{
    Telemetry_Info.current_hp    = current_hp;
    Telemetry_Info.game_progress = game_progress;
    Telemetry_Info.hurt_type     = hurt_type;
}

void Telemetry_Update(void)
{
    /* 实测 pitch：IMU 俯仰姿态角（0°=水平），rad -> °，不取反 */
    Telemetry_Info.pitch_deg = Gimbal_Pitch2_Get_Imu_Rad() * TELEMETRY_RAD_TO_DEG;

    /* 实测 yaw：IMU 航向角（回绕 [-π,π]），rad -> °。
     * 用 INS_Get_Yaw_Angle() 取回绕值给视觉；若视觉要连续累计角再改回 Gimbal_Yaw_Get_Imu_Rad()。 */
    // Telemetry_Info.yaw_deg = Gimbal_Yaw_Get_Imu_Rad() * TELEMETRY_RAD_TO_DEG;
    Telemetry_Info.yaw_deg = INS_Get_Yaw_Angle() * TELEMETRY_RAD_TO_DEG;   // 回绕 IMU 航向
#if TELEMETRY_USE_REFEREE
    /* 血量 / 比赛阶段 / 受伤类型：来自裁判系统原始值，不重新编号 */
    Telemetry_Info.current_hp    = Referee_System_Info.robot_status.current_HP;
    Telemetry_Info.game_progress = Referee_System_Info.game_status.game_progress;
    Telemetry_Info.hurt_type     = Referee_System_Info.hurt_data.HP_deduction_reason;
#endif

    uint8_t frame[TELEMETRY_FRAME_LEN];
    Telemetry_Build_Frame(frame, &Telemetry_Info);
    if (s_test_ack != 0u && (uint32_t)(HAL_GetTick() - s_test_tick_ms) < 100u)
    {
        frame[TELEMETRY_OFF_RESERVED] = s_test_ack;
    }
    (void)Telemetry_Transmit(frame);
}

void Telemetry_SelfTest_Sample(uint8_t frame[TELEMETRY_FRAME_LEN])
{
    /* 固定测试样本，只生成内存里的遥测帧，用于逐字节比对。
     * 期望字节：78 00 00 00 80 3F 00 00 00 C0 2C 01 00 00 00 88
     * 解码：pitch=+1.0°、yaw=-2.0°、hp=300（>255，可验证高低字节顺序）、阶段=0、受伤=0 */
    const Telemetry_Info_Typedef sample = {
        .color         = TELEMETRY_COLOR_NONE,
        .pitch_deg     = 1.0f,
        .yaw_deg       = -2.0f,
        .current_hp    = 300u,
        .game_progress = 0u,
        .hurt_type     = 0u,
    };

    Telemetry_Build_Frame(frame, &sample);
}

/* ==================== 下行（视觉 -> 电控） ====================
 * 帧格式：16 字节，[0]=0xFF、[15]=0x0D、[1]=功能码（不是颜色）。
 * md：做遥测验收时只记录下行，未知功能码丢弃、不触发动作。
 * Telemetry_OnRx 由 UART7 的 IDLE+DMA 回调（Telemetry_OnUart7Rx）转发调用，务必短小、无阻塞。 */

/* 解析 0xED 底盘导航载荷（13 字节 [2..14]，小端 float32）。
 * 布局待与视觉确认，改这里即可：
 *   [2..5]   vx   float32 m/s    车体系前后（前正）
 *   [6..9]   vy   float32 m/s    车体系左右（左正）
 *   [10..13] vw   float32 rad/s  自转（CCW 正）
 *   [14]     flags uint8         bit0 = 有效指令
 */
static void Telemetry_ChassisNav_Parse(const uint8_t frame[TELEMETRY_FRAME_LEN])
{
    memcpy(&Telemetry_ChassisNav.vx, &frame[2],  sizeof(float));
    memcpy(&Telemetry_ChassisNav.vy, &frame[6],  sizeof(float));
    memcpy(&Telemetry_ChassisNav.vw, &frame[10], sizeof(float));
    Telemetry_ChassisNav.flags   = frame[14];
    Telemetry_ChassisNav.updated = 1u;
}

/**
 * @brief 解码自瞄载荷；无目标时仅清除建议位，不覆盖原有姿态。
 * @param frame 已组好的 16 字节下行帧。
 * @param out 解析结果。诊断帧必须使用独立的临时对象。
 */
static void Telemetry_AutoAim_Parse(const uint8_t frame[TELEMETRY_FRAME_LEN],
                                    Telemetry_AutoAim_Typedef* out)
{
    float pitch, yaw, distance;

    memcpy(&pitch,    &frame[3],  sizeof(float));
    memcpy(&yaw,      &frame[7],  sizeof(float));
    memcpy(&distance, &frame[11], sizeof(float));

    if (!isfinite(pitch) || !isfinite(yaw) || !isfinite(distance) || distance < 0.0f)
    {
        /* 无目标或非法数值（NaN/Inf）：整帧忽略，并清掉 fire，避免残留"建议开火"导致误打 */
        out->fire = 0u;
        return;
    }

    out->fire      = frame[2];
    out->pitch_deg = pitch;
    out->yaw_deg   = yaw;
    out->distance  = distance;
    out->updated   = 1u;
}

static void Telemetry_Downlink_Accept(const uint8_t frame[TELEMETRY_FRAME_LEN])
{
    /* 在写入通用下行缓存之前分流，确保诊断数据不会被任何控制任务消费。 */
    if (frame[TELEMETRY_DOWNLINK_OFF_FUNC] == TELEMETRY_FUNC_RX_TEST)
    {
        if (frame[2] <= 1u && memcmp(&frame[3], "TEST", 4u) == 0
            && frame[7] > 0u && frame[7] <= 127u)
        {
            Telemetry_AutoAim_Typedef sample = {0};
            Telemetry_AutoAim_Parse(frame, &sample);
            if (sample.updated != 0u)
            {
                s_test_tick_ms = HAL_GetTick();
                s_test_ack = (uint8_t)((frame[7] << 1) | sample.fire);
            }
        }
        return;
    }

    Telemetry_Downlink.function_code = frame[TELEMETRY_DOWNLINK_OFF_FUNC];
    memcpy(Telemetry_Downlink.raw, frame, TELEMETRY_FRAME_LEN);
    Telemetry_Downlink.updated = 1u;

    switch (Telemetry_Downlink.function_code)
    {
    case TELEMETRY_FUNC_CHASSIS_NAV:   /* 0xED 底盘导航数据 */
        Telemetry_ChassisNav_Parse(frame);
        break;

    case TELEMETRY_FUNC_AUTO_AIM:      /* 0xEC 自瞄指令 */
        Telemetry_AutoAim_Parse(frame, &Telemetry_AutoAim);
        break;

    default:
        break;   /* 未知功能码：只记录，不动作 */
    }
}

void Telemetry_OnRx(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0u) return;

    for (uint16_t i = 0u; i < len; i++)
    {
        const uint8_t b = data[i];

        if (s_rx_count == 0u)
        {
            /* 等下行帧头 0xFF */
            if (b != TELEMETRY_DOWNLINK_SOF) continue;
            s_rx_buf[0] = b;
            s_rx_count = 1u;
        }
        else
        {
            s_rx_buf[s_rx_count++] = b;

            if (s_rx_count == TELEMETRY_FRAME_LEN)
            {
                /* 收满 16 字节：按帧尾 0x0D 判有效，无效也重新同步 */
                if (s_rx_buf[TELEMETRY_FRAME_LEN - 1u] == TELEMETRY_DOWNLINK_EOF)
                {
                    Telemetry_Downlink_Accept(s_rx_buf);
                }
                s_rx_count = 0u;
            }
        }
    }
}

uint8_t Telemetry_Downlink_Get(uint8_t frame[TELEMETRY_FRAME_LEN], uint8_t *function_code)
{
    if (Telemetry_Downlink.updated == 0u) return 0u;

    memcpy(frame, Telemetry_Downlink.raw, TELEMETRY_FRAME_LEN);
    if (function_code != NULL) *function_code = Telemetry_Downlink.function_code;
    Telemetry_Downlink.updated = 0u;
    return 1u;
}
