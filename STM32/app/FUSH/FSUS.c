#include "FSUS.h"
#include "user_uart.h"
#include "cmsis_os.h"
#include <math.h>

#define HTS_FRAME_HEADER 0x55U
#define HTS_CMD_SERVO_MOVE 1U
#define HTS_MOVE_LENGTH 7U
#define HTS_CMD_READ_POSITION 0x1CU
#define HTS_READ_REQUEST_LENGTH 3U
#define HTS_READ_REPLY_LENGTH 5U
#define HTS_READ_TIMEOUT_MS 30U
#define HTS_BROADCAST_ID 0xFEU

static volatile uint8_t s_hts_transaction_active;

static uint8_t HTS_TryAcquireBus(void)
{
    uint32_t primask = __get_PRIMASK();
    uint8_t acquired;

    __disable_irq();
    acquired = (s_hts_transaction_active == 0U);
    if (acquired != 0U) {
        s_hts_transaction_active = 1U;
    }
    __set_PRIMASK(primask);
    return acquired;
}

static uint8_t HTS_FrameChecksum(const uint8_t *frame, uint8_t frame_size)
{
    uint8_t checksum = 0U;
    uint8_t index;

    // 从 ID 累加到校验字节之前。uint8_t 保留累加和的低 8 位。
    for (index = 2U; index < frame_size - 1U; ++index) {
        checksum += frame[index];
    }
    return (uint8_t)~checksum;
}

/*
 * 发送一帧 HTS 移动命令。
 * id 为总线舵机地址，angle_deg 为舵机的绝对角度，time_ms 为动作时间。
 * HAL_OK 表示 UART 发送和恢复接收成功，舵机是否执行需在实物上确认。
 *
 * 字节下标   字段
 * 0、1       帧头，固定为 55 55
 * 2          舵机 ID
 * 3          长度字段，固定为 07，对应下标 3～9 共 7 字节
 * 4          移动命令，固定为 01
 * 5、6       目标位置，低字节在前，高字节在后
 * 7、8       动作时间（ms），低字节在前，高字节在后
 * 9          下标 2～8 的累加和取反，只保留低 8 位
 *
 * 例如，ID 1 在 1000 ms 内转到 120°，对应位置值为 500（0x01F4）。
 * 整帧为 55 55 01 07 01 F4 01 E8 03 16。
 */
HAL_StatusTypeDef HTS_Servo_SetAngle(uint8_t id, float angle_deg, uint16_t time_ms)
{
    uint16_t position;

    // 先检查角度是否为有限数，再按旧标准库的规则将角度限制在 0～240°。
    if (!isfinite(angle_deg)) {
        return HAL_ERROR;
    }
    if (angle_deg < 0.0f) {
        angle_deg = 0.0f;
    } else if (angle_deg > HTS_MAX_ANGLE_DEG) {
        angle_deg = HTS_MAX_ANGLE_DEG;
    }

    // 位置值 = 角度 × 1000 / 240。转换为 uint16_t 时截掉小数部分。
    position = (uint16_t)(angle_deg * HTS_MAX_POSITION / HTS_MAX_ANGLE_DEG);
    return HTS_Servo_SetPosition(id, position, time_ms);
}

HAL_StatusTypeDef HTS_Servo_SetPosition(uint8_t id, uint16_t position, uint16_t time_ms)
{
    uint8_t frame[10] = {HTS_FRAME_HEADER, HTS_FRAME_HEADER, id,
                         HTS_MOVE_LENGTH, HTS_CMD_SERVO_MOVE};
    HAL_StatusTypeDef status;

    if (position > HTS_MAX_POSITION) {
        return HAL_ERROR;
    }
    // 直接转成 uint8_t 取低 8 位，右移 8 位后再转换取高字节。
    frame[5] = (uint8_t)position;
    frame[6] = (uint8_t)(position >> 8);
    frame[7] = (uint8_t)time_ms;
    frame[8] = (uint8_t)(time_ms >> 8);

    frame[9] = HTS_FrameChecksum(frame, sizeof(frame));

    // 正在等待位置回包时，让查询先完成，避免方向切换截断回包。
    if (HTS_TryAcquireBus() == 0U) {
        return HAL_BUSY;
    }
    // sizeof(frame) 是实际发送的 10 字节。帧内的 07 是 HTS 长度字段。
    status = User_Uart_Transmit(FSUS_Usart.huartX, frame, sizeof(frame));
    s_hts_transaction_active = 0U;
    return status;
}

static HAL_StatusTypeDef HTS_ReceivePosition(uint8_t id, int16_t *result)
{
    RingBufferTypeDef *rx = FSUS_Usart.recvBuf;
    uint8_t reply[HTS_READ_REPLY_LENGTH + 3U];
    uint8_t index;
    int32_t position;
    uint32_t started_ms = HAL_GetTick();
    int32_t scheduler_running = osKernelRunning();

    while ((uint32_t)(HAL_GetTick() - started_ms) < HTS_READ_TIMEOUT_MS) {
        if (RingBuffer_GetByteUsed(rx) < sizeof(reply)) {
            // 由串口中断继续收包。调度器已启动时让其他任务运行。
            if (scheduler_running > 0) {
                osDelay(1U);
            }
            continue;
        }

        for (index = 0U; index < sizeof(reply); ++index) {
            reply[index] = RingBuffer_PeekByte(rx, index);
        }

        // 同时核对 ID、长度、命令和校验和，只接受本次位置查询的回包。
        if (reply[0] == HTS_FRAME_HEADER && reply[1] == HTS_FRAME_HEADER &&
            reply[2] == id && reply[3] == HTS_READ_REPLY_LENGTH &&
            reply[4] == HTS_CMD_READ_POSITION &&
            reply[7] == HTS_FrameChecksum(reply, sizeof(reply))) {
            RingBuffer_ReadByteArray(rx, reply, sizeof(reply));
            // 两字节为低位在前的有符号位置值，回读可能为负。
            position = (int32_t)reply[5] | ((int32_t)reply[6] << 8);
            if (position >= 0x8000) {
                position -= 0x10000;
            }
            *result = (int16_t)position;
            return HAL_OK;
        }

        // 帧头错位或候选帧有误时只丢一个字节，继续找后面的完整帧。
        (void)RingBuffer_ReadByte(rx);
    }
    return HAL_TIMEOUT;
}

/*
 * 查询舵机实际位置。以 ID 1 为例，请求帧为 55 55 01 03 1C DF。
 * 回包长度字段为 05，整帧共 8 字节。低、高位置字节在下标 5、6。
 * 仅在收到有效回包后写入 position。请在普通代码或任务中调用。
 */
HAL_StatusTypeDef HTS_Servo_ReadPosition(uint8_t id, int16_t *position)
{
    uint8_t request[HTS_READ_REQUEST_LENGTH + 3U] = {
        HTS_FRAME_HEADER, HTS_FRAME_HEADER, id, HTS_READ_REQUEST_LENGTH,
        HTS_CMD_READ_POSITION
    };
    HAL_StatusTypeDef status;

    // 位置查询需要指定单台舵机，广播地址不应等待位置回包。
    if (position == NULL || id >= HTS_BROADCAST_ID) {
        return HAL_ERROR;
    }
    if (HTS_TryAcquireBus() == 0U) {
        return HAL_BUSY;
    }

    request[5] = HTS_FrameChecksum(request, sizeof(request));
    status = User_Uart_Transmit(FSUS_Usart.huartX, request, sizeof(request));
    if (status == HAL_OK) {
        status = HTS_ReceivePosition(id, position);
    }
    s_hts_transaction_active = 0U;
    return status;
}

HAL_StatusTypeDef HTS_Servo_ReadAngle(uint8_t id, float *angle_deg)
{
    int16_t position;
    HAL_StatusTypeDef status;

    if (angle_deg == NULL) {
        return HAL_ERROR;
    }
    status = HTS_Servo_ReadPosition(id, &position);
    if (status == HAL_OK) {
        *angle_deg = (float)position * ((float)HTS_MAX_ANGLE_DEG / HTS_MAX_POSITION);
    }
    return status;
}
