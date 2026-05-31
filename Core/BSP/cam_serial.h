#ifndef TENNIS_CAR_CAM_SERIAL_H
#define TENNIS_CAR_CAM_SERIAL_H

#include "main.h"
#include <stdint.h>
#include <string.h>

typedef struct {
    uint8_t rx_flag;
    uint8_t rx_state;
    uint8_t idx_x;
    uint8_t idx_y;
    uint8_t x_negative;
    uint8_t y_negative;
    uint8_t data_x[3];
    uint8_t data_y[3];
} Serial_ST;

typedef struct {
    int16_t x;
    int16_t y;

    uint8_t x_value;
    uint8_t y_value;
} Coord_ST;

extern Coord_ST coord;

// 处理已接收字节的函数（由 USB CDC 接收回调或上层调用）
void UART7_DataReceived(uint8_t *buf, uint32_t len);

// 保持原有接口名称，定时器中依然可调用
void Serial_Logic(void);

void UART7_Transmit_t(uint8_t Mode);

#endif //TENNIS_CAR_CAM_SERIAL_H
