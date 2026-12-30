#include "AIHMI.h"
#include "cmsis_os.h"
#include "QR_code.h"
#include "usart.h"
#include "actionInit.h"
#include <stdarg.h>
#include <stdio.h>

#define AIHMI_TX_TIMEOUT_MS       100U
#define AIHMI_TEST_START_DELAY_MS 1000U
#define AIHMI_QR_POLL_MS            10U

static volatile uint8_t s_obstacle_pending;
static uint8_t s_obstacle_count;
static uint8_t s_obstacle_ids[2];
static const char *volatile s_route_message;

void AIHMI_SetRouteMessage(const char *message)
{
    s_route_message = message;
}

void AIHMI_SetObstacleGrids(uint8_t count, const uint8_t *grid_ids)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_obstacle_count = count;
    /* page0 现有两个格号栏，依雷达回包顺序保存前两个。 */
    if (count > 0U) s_obstacle_ids[0] = grid_ids[0];
    if (count > 1U) s_obstacle_ids[1] = grid_ids[1];
    s_obstacle_pending = 1U;
    __set_PRIMASK(primask);
}

static void AIHMI_RefreshObstacleGrids(void)
{
    uint32_t primask;
    uint8_t count, first, second;
    if (!s_obstacle_pending) return;

    /* 只在临界区复制任务间的数据，实际串口发送放在临界区外。 */
    primask = __get_PRIMASK();
    __disable_irq();
    count = s_obstacle_count;
    first = s_obstacle_ids[0];
    second = s_obstacle_ids[1];
    s_obstacle_pending = 0U;
    __set_PRIMASK(primask);

    AIHMI_printf("page0.t9.txt=\"%u\"\xff\xff\xff", (unsigned)count);
    if (count > 0U) AIHMI_printf("page0.t1.txt=\"%u\"\xff\xff\xff", (unsigned)first);
    else AIHMI_printf("page0.t1.txt=\"\"\xff\xff\xff");
    if (count > 1U) AIHMI_printf("page0.t6.txt=\"%u\"\xff\xff\xff", (unsigned)second);
    else AIHMI_printf("page0.t6.txt=\"\"\xff\xff\xff");
}

void AIHMI_printf(const char *format, ...)
{
    char buffer[64];
    va_list args;
    int length;

    /* 格式化指令。超出缓冲时丢弃整条，避免把缺少三个 FF 的半条指令送到屏幕。 */
    va_start(args, format);
    length = vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    if (length <= 0 || (size_t)length >= sizeof(buffer)) {
        return;
    }

    /* 只发指令内容和调用方提供的结束符，末尾的 C 字符串 NUL 不上总线。 */
    (void)HAL_UART_Transmit(&huart1, (uint8_t *)buffer, (uint16_t)length,
                            AIHMI_TX_TIMEOUT_MS);
}

void AIHMI_RunQrTest(void)
{
    uint32_t displayed_frame = 0U;
    uint16_t groups[4];
    const char *displayed_message = NULL;
    uint8_t slot;
    static const uint32_t s_screen_bauds[2] = {9600U, 115200U};

    /* 屏幕收不到数据有两个常见原因：启动比延时慢、波特率不是 115200
     * （TJC 出厂默认 9600，重新下载页面工程后很容易回到默认值）。
     * 这里按两个速率各发一轮完整初始化，能解出哪一轮就用哪一轮。
     */
    for (slot = 0U; slot < 2U; ++slot) {
        huart1.Init.BaudRate = s_screen_bauds[slot];
        (void)HAL_UART_Init(&huart1);
        osDelay(AIHMI_TEST_START_DELAY_MS);
        AIHMI_printf("page page0\xff\xff\xff");
        AIHMI_printf("page0.t0.txt=\"\"\xff\xff\xff");
    AIHMI_printf("page0.t2.txt=\"\"\xff\xff\xff");
    AIHMI_printf("page0.t3.txt=\"\"\xff\xff\xff");
    AIHMI_printf("page0.t4.txt=\"\"\xff\xff\xff");
    AIHMI_printf("page0.t9.txt=\"\"\xff\xff\xff");
    AIHMI_printf("page0.t1.txt=\"\"\xff\xff\xff");
    AIHMI_printf("page0.t6.txt=\"\"\xff\xff\xff");
    /* 本模式跳过所有抓放动作，放置正确次数初始化为零。 */
    AIHMI_printf("page0.t10.txt=\"0\"\xff\xff\xff");

#if APP_ARM_BOOT_TEST_ENABLED
#if ARM_BOOT_TEST_SIMPLE_SPIN
    /* 单轴模式：把上电读到的初始位置直接显示出来，方便标定和对照。
     *   t0 = step：1=进函数；2=已记录初始位置；3=两轴动作发完
     *   t2 = 轴1（横轴）上电时的累计位置
     *   t3 = 轴2（竖轴）上电时的累计位置
     *   t4 = found_mask（十六进制）：1=轴1应答，2=轴2应答，3=两根都应答
     */
    AIHMI_printf("page0.t0.txt=\"%u\"\xff\xff\xff", (unsigned)g_arm_boot_test.step);
    AIHMI_printf("page0.t2.txt=\"%d\"\xff\xff\xff", (int)g_arm_boot_test.count[0]);
    AIHMI_printf("page0.t3.txt=\"%d\"\xff\xff\xff", (int)g_arm_boot_test.count[1]);
    AIHMI_printf("page0.t4.txt=\"%X\"\xff\xff\xff",
                 (unsigned)g_arm_boot_test.found_mask);
#else
    /* 调试用：把上电三轴自检的结果显示在四个任务码栏。
     * 扫到二维码后会被上面的刷新覆盖，不影响正式流程。
     *   t0 = step：0=这段代码根本没执行；1=刚开始；2=扫描完；14=12 条动作全部发完
     *   t2 = found_mask（十六进制）：7=地址1/2/3 都在，21=只有地址1和6，0=无应答
     *   t3 = 片内回环自检：1=USART3 外设能收发，0=MCU 侧有问题
     *   t4 = 已尝试的波特率个数：4=四种都试过，仍无应答
     */
    AIHMI_printf("page0.t0.txt=\"%u\"\xff\xff\xff", (unsigned)g_arm_boot_test.step);
    AIHMI_printf("page0.t2.txt=\"%X\"\xff\xff\xff",
                 (unsigned)g_arm_boot_test.found_mask);
    AIHMI_printf("page0.t3.txt=\"%u\"\xff\xff\xff",
                 (unsigned)g_arm_boot_test.loopback_ok);
    AIHMI_printf("page0.t4.txt=\"%u\"\xff\xff\xff",
                 (unsigned)g_arm_boot_test.baud_tried);
#endif
#endif
    }

    /* 常态固定回 115200。若确认实际屏幕是 9600，把这里改成 9600U 即可，
     * 同时上面 s_screen_bauds 也可以简化成单一速率。 */
    huart1.Init.BaudRate = 115200U;
    (void)HAL_UART_Init(&huart1);

    for (;;) {
        uint32_t frame = QRcode_ReadLatestTask(groups);
        const char *route_message = s_route_message;

        if (frame != displayed_frame) {
            /* 第 1/3 组是两批颜色及取料顺序，第 2/4 组是放置位置。
             * 沿用原 HMI 控件，三个加号由页面本身绘制。
             * 屏幕串口发送在任务中完成，扫码接收中断只负责解包。
             */
            AIHMI_printf("page0.t0.txt=\"%03u\"\xff\xff\xff", (unsigned)groups[0]);
            AIHMI_printf("page0.t2.txt=\"%03u\"\xff\xff\xff", (unsigned)groups[1]);
            AIHMI_printf("page0.t3.txt=\"%03u\"\xff\xff\xff", (unsigned)groups[2]);
            AIHMI_printf("page0.t4.txt=\"%03u\"\xff\xff\xff", (unsigned)groups[3]);
            displayed_frame = frame;
        }
        AIHMI_RefreshObstacleGrids();
        if (route_message != displayed_message) {
            /* 状态提示复用 t8；恢复时按原 HMI 的 GB2312 字符集发送“放置正确次数”。 */
            AIHMI_printf("page0.t8.txt=\"%s\"\xff\xff\xff", route_message != NULL ?
                         route_message : "\xb7\xc5\xd6\xc3\xd5\xfd\xc8\xb7\xb4\xce\xca\xfd");
            displayed_message = route_message;
        }
        osDelay(AIHMI_QR_POLL_MS);
    }
}
