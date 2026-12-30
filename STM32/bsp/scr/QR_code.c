#include "QR_code.h"
#include "AIHMI.h"
#include "cmsis_os.h"
#include "radar_startup.h"
#include <string.h>

#define QR_TASK_GROUP_COUNT 4U
#define QR_TASK_TEXT_LENGTH 15U
#define QR_RX_GAP_MS 100U

static uint8_t s_rx_window[QR_TASK_TEXT_LENGTH];
static uint8_t s_rx_count;
static uint32_t s_last_rx_ms;

uint16_t openmv_shun_xu1;
uint16_t openmv_shun_xu2;
uint16_t openmv_shun_xu3;
uint16_t openmv_shun_xu4;


uint8_t A1, B1, C1;

uint8_t A2, B2, C2;

uint8_t A3, B3, C3;

uint8_t A4, B4, C4;

uint16_t A=1,B=2,C=3;         

volatile uint8_t E = 1U;
volatile uint16_t ErWeiMaData[QR_TASK_GROUP_COUNT];
volatile uint32_t g_qr_valid_frame_count;
volatile uint32_t g_qr_uart_error_count;
volatile int erweima[QR_TASK_TEXT_LENGTH + 1U];
uint8_t ShunXu_Decode(uint16_t shunxu,
                      uint8_t max_num,
                      uint8_t *A,
                      uint8_t *B,
                      uint8_t *C)
{
    *A = shunxu / 100;
    *B = (shunxu / 10) % 10;
    *C = shunxu % 10;

    /* 数字必须在 1 ~ max_num，且三个数字不能重复 */
    if((*A < 1) || (*A > max_num) ||
       (*B < 1) || (*B > max_num) ||
       (*C < 1) || (*C > max_num) ||
       (*A == *B) || (*A == *C) || (*B == *C))
    {
        return 0;   // 数据错误
    }

    return 1;       // 数据正确
}
/*
 * ADL625 通过 USART2 输出扫码后的文本。下面是一条四组任务示例。
 *     642+123+462+321
 *
 * 四组从下标 0、4、8、12 开始。三个 '+' 位于下标 3、7、11。
 * 第 1/3 组是取料颜色（1～6），第 2/4 组是圆环位置（1～3）。
 * 每组三个数字互不重复。两圈颜色集合的校验在工位任务层完成。
 * 接收中断按字节搜索 15 字节正文，兼容无后缀、CR、LF 和 CRLF。
 */
static uint8_t QR_TryDecodeTask(const uint8_t text[QR_TASK_TEXT_LENGTH],
                                uint16_t groups[QR_TASK_GROUP_COUNT])
{
    static const uint8_t max_digit[QR_TASK_GROUP_COUNT] = {6U, 3U, 6U, 3U};
    uint8_t group;

    if (text[3] != '+' || text[7] != '+' || text[11] != '+') {
        return 0U;
    }

    for (group = 0U; group < QR_TASK_GROUP_COUNT; ++group) {
        uint8_t offset = group * 4U;
        uint8_t digit;
        uint8_t a, b, c;
        uint16_t value = 0U;

        // 十进制字符先减去 '0'。每进一位乘 10，再加上该位数字。
        for (digit = 0U; digit < 3U; ++digit) {
            uint8_t ch = text[offset + digit];
            if (ch < '0' || ch > '9') {
                return 0U;
            }
            value = (uint16_t)(value * 10U + (ch - '0'));
        }
        if (!ShunXu_Decode(value, max_digit[group], &a, &b, &c)) {
            return 0U;
        }
        groups[group] = value;
    }

    return 1U;
}

void QRcode_OnUartError(void)
{
    // 串口报错时丢弃正在接收的片段，已提交的上一次任务仍可读取。
    s_rx_count = 0U;
    ++g_qr_uart_error_count;
}

void USART2_IRQHandler_uaer(void)
{
    uint8_t byte = RXbuf2;
    uint32_t now_ms = HAL_GetTick();
    uint16_t groups[QR_TASK_GROUP_COUNT];
    uint8_t i;

    // 接收停顿超过 100 ms 时丢弃残帧，避免上一次断包拼到本次扫码。
    if (s_rx_count != 0U && (uint32_t)(now_ms - s_last_rx_ms) > QR_RX_GAP_MS) {
        s_rx_count = 0U;
    }
    s_last_rx_ms = now_ms;

    // 有尾部换行时，CR 和 LF 各自都能结束一段接收。正文已独立提交。
    if (byte == '\r' || byte == '\n') {
        s_rx_count = 0U;
        return;
    }

    if (s_rx_count == QR_TASK_TEXT_LENGTH) {
        // 固定只保存最近 15 字节。遇到前缀或坏字节时向后滑动，继续找正文。
        memmove(s_rx_window, s_rx_window + 1U, QR_TASK_TEXT_LENGTH - 1U);
    } else {
        ++s_rx_count;
    }
    s_rx_window[s_rx_count - 1U] = byte;

    if (s_rx_count != QR_TASK_TEXT_LENGTH || !QR_TryDecodeTask(s_rx_window, groups)) {
        return;
    }

    // 四组都通过校验后再发布。Watch 中 erweima 保存最近一次有效正文，
    // ErWeiMaData 给出四个组值，g_qr_valid_frame_count 区分连续扫到的帧。
    for (i = 0U; i < QR_TASK_TEXT_LENGTH; ++i) {
        erweima[i] = s_rx_window[i];
    }
    erweima[QR_TASK_TEXT_LENGTH] = '\0';
    for (i = 0U; i < QR_TASK_GROUP_COUNT; ++i) {
        ErWeiMaData[i] = groups[i];
    }
    ++g_qr_valid_frame_count;
    E = 0U;
    s_rx_count = 0U;
}

uint32_t QRcode_ReadLatestTask(uint16_t groups[QR_TASK_GROUP_COUNT])
{
    uint32_t frame_count;
    uint32_t primask;
    uint8_t i;

    /* USART2 中断可能随时发布新任务。短暂屏蔽中断，
     * 保证接收计数和四组数字来自同一帧，复制完立即恢复原中断状态。
     */
    primask = __get_PRIMASK();
    __disable_irq();
    frame_count = g_qr_valid_frame_count;
    for (i = 0U; i < QR_TASK_GROUP_COUNT; ++i) {
        groups[i] = ErWeiMaData[i];
    }
    __set_PRIMASK(primask);

    return frame_count;
}

void QRcode_print_1(void)
{
    uint16_t groups[QR_TASK_GROUP_COUNT];

    while (E)
    {
        osDelay(5);
    }

    (void)QRcode_ReadLatestTask(groups);

    openmv_shun_xu1 = groups[0];  // 范围 1~6
    openmv_shun_xu2 = groups[1];  // 范围 1~3
    openmv_shun_xu3 = groups[2];  // 范围 1~6
    openmv_shun_xu4 = groups[3];  // 范围 1~3

    /* 第一、三组：1~6；第二、四组：1~3 */
    if(ShunXu_Decode(openmv_shun_xu1, 6, &A1, &B1, &C1) == 0)
        return;

    if(ShunXu_Decode(openmv_shun_xu2, 3, &A2, &B2, &C2) == 0)
        return;

    if(ShunXu_Decode(openmv_shun_xu3, 6, &A3, &B3, &C3) == 0)
        return;

    if(ShunXu_Decode(openmv_shun_xu4, 3, &A4, &B4, &C4) == 0)
        return;

    AIHMI_printf("page0.t0.txt=\"%d\"\xff\xff\xff", openmv_shun_xu1);
    osDelay(5);

    AIHMI_printf("page0.t2.txt=\"%d\"\xff\xff\xff", openmv_shun_xu2);
    osDelay(5);

    AIHMI_printf("page0.t3.txt=\"%d\"\xff\xff\xff", openmv_shun_xu3);
    osDelay(5);

    AIHMI_printf("page0.t4.txt=\"%d\"\xff\xff\xff", openmv_shun_xu4);
    osDelay(5);
	
    AIHMI_printf("page0.t0.txt=\"%d\"\xff\xff\xff", openmv_shun_xu1);
    osDelay(5);

    AIHMI_printf("page0.t2.txt=\"%d\"\xff\xff\xff", openmv_shun_xu2);
    osDelay(5);

    AIHMI_printf("page0.t3.txt=\"%d\"\xff\xff\xff", openmv_shun_xu3);
    osDelay(5);

    AIHMI_printf("page0.t4.txt=\"%d\"\xff\xff\xff", openmv_shun_xu4);
    osDelay(5);
		
		AIHMI_printf("page0.t9.txt=\"%d\"\xff\xff\xff", g_radar_startup.grid_count);
    osDelay(5);

    AIHMI_printf("page0.t1.txt=\"%d\"\xff\xff\xff", g_radar_startup.grid_ids[0]);
    osDelay(5);

    AIHMI_printf("page0.t6.txt=\"%d\"\xff\xff\xff", g_radar_startup.grid_ids[1]);
    osDelay(5);
}
