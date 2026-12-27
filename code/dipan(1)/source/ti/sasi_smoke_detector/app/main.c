/**
 * ===========================================================================
 * NRF24L01 无线通信测试程序
 * ===========================================================================
 * 功能说明：
 *   两台设备各装载一个 NRF24L01 模块，运行本程序。
 *   设备上电后自动互相发送/接收数据包。
 *   当两个 NRF24L01 成功建立通信后（收发数据成功），
 *   用户 LED（PB.22）会持续闪烁，表示已连接。
 *
 * 使用方法：
 *   1. 两个 MSPM0G3507 开发板各插上一个 NRF24L01 模块
 *   2. 分别烧录本程序
 *   3. 上电后，若 LED 常灭 → 等待连接中
 *              若 LED 持续闪烁 → 已连接成功！
 *
 * 硬件连接（参考 SysConfig 配置）：
 *   NRF24L01 CE   → PB.23
 *   NRF24L01 CSN  → PA.23
 *   NRF24L01 SCK  → PA.25
 *   NRF24L01 MOSI → PB.25
 *   NRF24L01 MISO → PB.17
 *   用户 LED       → PB.22 (GPIO_GRP_0_PIN_0)
 * ===========================================================================
 */

#include "ti_msp_dl_config.h"
#include "NRF24L01.h"

/* 简单的软件延时（阻塞） */
static void delay_cycles(uint32_t cycles)
{
    for (volatile uint32_t i = 0; i < cycles; i++) {
        __NOP();
    }
}

static void delay_ms(uint32_t ms)
{
    /* CPUCLK_FREQ = 32MHz, 粗略延时：1ms ≈ 32000 cycles */
    for (volatile uint32_t i = 0; i < ms; i++) {
        delay_cycles(32000);
    }
}

/* 用户 LED 引脚定义（GPIO_GRP_0_PIN_0 = PB.22） */
#define USER_LED_PORT    GPIO_GRP_0_PORT      /* GPIOB */
#define USER_LED_PIN     GPIO_GRP_0_PIN_0_PIN /* DL_GPIO_PIN_22 */

/* 连接状态 */
static volatile uint8_t g_connected = 0;      /* 0 = 未连接, 1 = 已连接 */
static uint32_t g_conn_check_ticks = 0;       /* 连接检测计数 */
static uint32_t g_led_toggle_ticks = 0;       /* LED 闪烁计数 */

/**
 * 初始化用户 LED
 */
static void UserLED_Init(void)
{
    /* PB.22 (GPIO_GRP_0_PIN_0) 为板载用户 LED，初始为低电平（LED 灭） */
    DL_GPIO_clearPins(USER_LED_PORT, USER_LED_PIN);
}

/**
 * LED 闪烁任务（在主循环中定期调用）
 * 已连接时：LED 以 ~200ms 周期闪烁
 * 未连接时：LED 灭
 */
static void UserLED_Task(void)
{
    g_led_toggle_ticks++;
    if (g_led_toggle_ticks >= 100)           /* 约 100ms 翻转一次 → 200ms 周期 */
    {
        g_led_toggle_ticks = 0;
        if (g_connected)
        {
            DL_GPIO_togglePins(USER_LED_PORT, USER_LED_PIN);
        }
        else
        {
            DL_GPIO_clearPins(USER_LED_PORT, USER_LED_PIN);
        }
    }
}

/**
 * 尝试与另一台设备进行通信
 * 发送一个数据包并检查是否有收到的数据
 */
static void NRF24L01_CommTask(void)
{
    uint8_t sendResult;
    uint8_t recvResult;

    /* ----- 发送测试 -----
       每 50ms 尝试发送一次数据包 */
    if (g_conn_check_ticks % 50 == 0)
    {
        /* 填充发送数据（简单递增计数器） */
        static uint8_t txCounter = 0;
        NRF24L01_TxPacket[0] = 0xAA;         /* 同步头 */
        NRF24L01_TxPacket[1] = 0x55;         /* 同步头 */
        NRF24L01_TxPacket[2] = txCounter++;  /* 计数器 */
        NRF24L01_TxPacket[3] = 0xFF;         /* 填充 */

        sendResult = NRF24L01_Send();

        if (sendResult == 1)                 /* 发送成功 = 收到 ACK */
        {
            g_connected = 1;                 /* 对方在线，标记已连接 */
        }
        else if (sendResult == 2 || sendResult == 3 || sendResult == 4)
        {
            /* 发送失败，可能对方不在线 */
            /* g_connected 保持之前的状态，不会立即断连 */
        }
    }

    /* ----- 接收检查 -----
       每次都检查是否有数据收到 */
    recvResult = NRF24L01_Receive();

    if (recvResult == 1)                     /* 成功接收到一个数据包 */
    {
        g_connected = 1;                     /* 收到对方发来的数据，标记已连接 */
    }
    else if (recvResult == 2 || recvResult == 3)
    {
        /* 接收出错，重新初始化会自动在 Receive 中处理 */
    }
}

int main(void)
{
    /* 1. 系统初始化（GPIO、时钟等，由 SysConfig 生成） */
    SYSCFG_DL_init();

    /* 2. 用户 LED 初始化 */
    UserLED_Init();

    /* 3. 启动指示：LED 快闪 3 次表示程序开始运行 */
    for (int i = 0; i < 3; i++)
    {
        DL_GPIO_setPins(USER_LED_PORT, USER_LED_PIN);
        delay_ms(100);
        DL_GPIO_clearPins(USER_LED_PORT, USER_LED_PIN);
        delay_ms(100);
    }

    /* 4. NRF24L01 初始化（默认进入接收模式） */
    NRF24L01_Init();

    /* 5. 主循环 */
    while (1)
    {
        g_conn_check_ticks++;

        /* 通信任务：发送数据包 + 检查接收 */
        NRF24L01_CommTask();

        /* LED 任务：连接成功则闪烁 */
        UserLED_Task();

        /* 约 1ms 的循环间隔 */
        delay_cycles(32000);
    }
}
