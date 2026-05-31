#include"stm32h7xx_hal.h"
#include "cam_serial.h"

#include <string.h>

#include "usart.h"
// 本文件负责把外部发来的 ASCII 坐标包解析为整数坐标 `coord`，供主控制环（TIM 回调）使用。
// 协议："(x,y)"，x,y 为十进制整数，可带负号，例如 "(-12,34)"。

static Serial_ST serial; // 接收状态机变量：包含 rx_state, rx_flag, idx_x, idx_y, data_x[], data_y[], x_negative, y_negative
static uint32_t last_rx_tick = 0;   // 上次收到完整帧的时间戳
Coord_ST coord = {320, 320, 0, 0};  // 默认在画面中心(320,320)，640×640分辨率

// 逐字节处理接收数据的状态机
static void uart7_process_byte(uint8_t rx_data)
{
    // 状态机看门狗：超过100ms没收到完整帧就强制重置
    static uint32_t last_byte_tick = 0;
    if (HAL_GetTick() - last_byte_tick > 100) {
        serial.rx_state = 0;
        serial.idx_x = 0;
        serial.idx_y = 0;
        serial.x_negative = 0;
        serial.y_negative = 0;
    }
    last_byte_tick = HAL_GetTick();
    
    // 状态 0：等待包头 '('
    if (serial.rx_state == 0) {
        if (rx_data == '(' && serial.rx_flag == 0) {
            // 收到帧头，进入读取 X 部分的状态
            serial.rx_state = 1;
            serial.idx_x = 0;            // X 数字计数清零
            serial.idx_y = 0;            // Y 数字计数清零
            serial.x_negative = 0;       // 负号标志清零
            serial.y_negative = 0;
            memset(serial.data_x, 0, sizeof(serial.data_x));
            memset(serial.data_y, 0, sizeof(serial.data_y));
        }
    }
    // 状态 1：读取 X 数字直到遇到 ','
    else if (serial.rx_state == 1) {
        if (rx_data == ',') {
            // X 结束，切换到读取 Y
            serial.rx_state = 2;
        } else {
            if (rx_data == '-') {
                // X 为负数
                serial.x_negative = 1;
            } else if (rx_data >= '0' && rx_data <= '9') {
                // 记录一位数字（'0'->0）
                if (serial.idx_x < (int)sizeof(serial.data_x))
                    serial.data_x[serial.idx_x++] = rx_data - '0';
            } else {
                // 非法字符：重置状态机，丢弃本帧
                serial.rx_state = 0;
            }
        }
    }
    // 状态 2：读取 Y 数字直到遇到 ')'
    else if (serial.rx_state == 2) {
        if (rx_data == ')') {
            // 一帧完整接收完毕，直接转换并更新coord（中断里直接更新，更快更准）
            serial.rx_state = 0;
            last_rx_tick = HAL_GetTick();  // 记录收到完整帧的时间
            
            // 转换 X
            if (serial.idx_x >= 3)
                coord.x = serial.data_x[0] * 100 + serial.data_x[1] * 10 + serial.data_x[2];
            else if (serial.idx_x == 2)
                coord.x = serial.data_x[0] * 10 + serial.data_x[1];
            else if (serial.idx_x == 1)
                coord.x = serial.data_x[0];
            else
                coord.x = 0;
            if (serial.x_negative) coord.x = -coord.x;
            
            // 转换 Y
            if (serial.idx_y >= 3)
                coord.y = serial.data_y[0] * 100 + serial.data_y[1] * 10 + serial.data_y[2];
            else if (serial.idx_y == 2)
                coord.y = serial.data_y[0] * 10 + serial.data_y[1];
            else if (serial.idx_y == 1)
                coord.y = serial.data_y[0];
            else
                coord.y = 0;
            if (serial.y_negative) coord.y = -coord.y;
            
            // 复位，准备下一帧
            serial.idx_x = 0;
            serial.idx_y = 0;
            serial.x_negative = 0;
            serial.y_negative = 0;
            memset(serial.data_x, 0, sizeof(serial.data_x));
            memset(serial.data_y, 0, sizeof(serial.data_y));
        } else {
            if (rx_data == '-') {
                // Y 为负数
                serial.y_negative = 1;
            } else if (rx_data >= '0' && rx_data <= '9') {
                // 记录一位数字
                if (serial.idx_y < (int)sizeof(serial.data_y))
                    serial.data_y[serial.idx_y++] = rx_data - '0';
            } else {
                // 非法字符：重置状态机，丢弃本帧
                serial.rx_state = 0;
            }
        }
    }
    // 其他未知状态：保护性重置
    else {
        serial.rx_state = 0;
        memset(serial.data_x, 0, sizeof(serial.data_x));
        memset(serial.data_y, 0, sizeof(serial.data_y));
    }
}

// 将 UART7 接收的原始字节数组传入状态机（在 HAL 回调中调用）
void UART7_DataReceived(uint8_t *buf, uint32_t len)
{
    for (uint32_t i = 0; i < len; ++i) {
        uart7_process_byte(buf[i]); // 每字节调用处理函数
    }
}

// coord已由中断直接更新，本函数只保留丢包超时保护
void Serial_Logic(void)
{
    if (HAL_GetTick() - last_rx_tick > 5000) {
        coord.x = 320;
        coord.y = 320;
    }
}

/**
 * @brief 发送 UART7 字节
 *
 * @param Mode 要发送的字节
 */
void UART7_Transmit_t(uint8_t Mode) {
    static uint8_t last_val = 0xFF;
    static uint32_t last_tick = 0;
    if (Mode == last_val) return;
    if (HAL_GetTick() - last_tick < 200) return;
    last_val = Mode;
    last_tick = HAL_GetTick();
    HAL_UART_Transmit(&huart7, &Mode, 1, 100);
}
