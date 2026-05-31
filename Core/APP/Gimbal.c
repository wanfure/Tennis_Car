#include"stm32h7xx_hal.h"
#include"Gimbal.h"
#include <math.h>
#include "cam_serial.h"
#include "dm_motor_ctrl.h"
#include "pid.h"
#include "usart.h"

/* 经验缩放系数：像素 -> 距离缩放，值越大表示同样像素偏移映射为更小角度 */
double beilv = 600.0;
/* 全局误差变量（像素单位） */
int16_t x_error, y_error;
/* 云台初始化 */
void Gimbal_Init(void)
{

    //清除错误并使能
    dm_motor_clear_err(&motor[Motor1]);
    HAL_Delay(500);
    dm_motor_clear_err(&motor[Motor2]);
    HAL_Delay(500);
    dm_motor_enable(&motor[Motor1]);
    HAL_Delay(500);
    dm_motor_enable(&motor[Motor2]);
    HAL_Delay(500);
}
/*
 * motor_1_limilt
 * 作用：限定 motor[Motor1].ctrl.pos_set 的合理范围（上层期望值保护）
 * 说明：pos_set 在此工程中被当作归一化的期望位置/修正量使用，范围 [-1, +1]
 */
void motor_1_limilt(void)
{
    if (motor[Motor1].ctrl.pos_set > 1.57f) {
        motor[Motor1].ctrl.pos_set = 1.57f;
    } else if (motor[Motor1].ctrl.pos_set < -1.57f) {
        motor[Motor1].ctrl.pos_set = -1.57f;
    }
}

/*
 * motor_2_limilt
 * 同上：为 motor 2 的 pos_set 做归一化保护
 */
void motor_2_limilt(void)
{
    if (motor[Motor2].ctrl.pos_set > 1.44f) {
        motor[Motor2].ctrl.pos_set = 1.44f;
    } else if (motor[Motor2].ctrl.pos_set < -1.70f) {
        motor[Motor2].ctrl.pos_set = -1.70f;
    }
}

/*
 * motor_1_speed_limilt
 * 作用：在位置接近机械极限时禁止进一步的速度命令，避免碰撞
 * 细节：
 * - motor[Motor1].para.pos 为电机当前角度（弧度）
 * - 当位置超过阈值且命令速度朝越界方向时，将 motor[Motor1].ctrl.vel_set 置 0
 * - 阈值根据机械结构调整，示例中使用 +/-1.57 rad（约 +/-90°）
 */
void motor_1_speed_limilt(void)  // x 轴方向保护
{
    float zero = 0.0f;              // 电机1零点位置 (rad)
    float range = 1.57f;            // ±90° (rad)
    float upper = zero + range;     // 上限位置
    float lower = zero - range;     // 下限位置

    if (motor[Motor1].para.pos > upper && motor[Motor1].ctrl.pos_set > motor[Motor1].para.pos) {
        motor[Motor1].ctrl.pos_set = motor[Motor1].para.pos;
    } else if (motor[Motor1].para.pos < lower && motor[Motor1].ctrl.pos_set < motor[Motor1].para.pos) {
        motor[Motor1].ctrl.pos_set = motor[Motor1].para.pos;
    }
}

/*
 * motor_2_speed_limilt
 * 作用：Y 轴（俯仰）方向的速度限幅保护
 * 说明：Y 轴机械行程通常与 X 轴不同，这里使用示例阈值 1.2 / -1.0（弧度）
 */
void motor_2_speed_limilt(void) // y 轴方向保护
{
    float zero = -0.13f;            // 电机2零点位置 (rad)
    float range = 1.57f;            // ±90° (rad)
    float upper = zero + range;     // 上限位置
    float lower = zero - range;     // 下限位置

    if (motor[Motor2].para.pos > upper && motor[Motor2].ctrl.pos_set > motor[Motor2].para.pos) {
        motor[Motor2].ctrl.pos_set = motor[Motor2].para.pos;
    } else if (motor[Motor2].para.pos < lower && motor[Motor2].ctrl.pos_set < motor[Motor2].para.pos) {
        motor[Motor2].ctrl.pos_set = motor[Motor2].para.pos;
    }
}

/*
 * get_x_y_error
 * 作用：计算像素坐标误差（以图像中心为参考）并写入全局变量
 * 约定：图像中心为 (320, 320)
 * 返回：无，结果写入 x_error, y_error
 */
void get_x_y_error(void)
{
    /* 图像分辨率 640×640，中心点 (320, 320) */
    /* 目标在右边(x>320)→err正→角度正(逆时针)→向左 */
    /* 目标在上方(y<320)→err负→角度负(顺时针)→向上 */
    x_error = coord.x - 320;
    y_error = coord.y - 320;
}

/* 偏移点（像素）用于角度映射 */
int16_t pro_x, pro_y;

/*
 * pianyi_point
 * 作用：把 coord 转换为像素偏移 pro_x/pro_y，供角度映射使用
 */
void pianyi_point(void)
{
    pro_x = coord.x - 320;
    pro_y = coord.y - 320;
}

/* 保存计算出的角度（弧度） */
double theta_x, theta_y;

/*
 * get_x_deg
 * 作用：把 X 方向像素偏移映射为角度（弧度）
 * 方法：使用近似模型 theta = atan(pixel / beilv)
 * 说明：beilv 为经验缩放，若已知相机参数，请用精确模型替换
 */
double get_x_deg()
{
    // 计算说明：返回值单位为弧度
    theta_x = atan((double)pro_x / beilv);
    return theta_x;
}

/*
 * get_y_deg
 * 作用：把 Y 方向像素偏移映射为俯仰角（弧度）
 */
double get_y_deg()
{
    theta_y = atan((double)pro_y / beilv);
    return theta_y;
}

/*
 * 下面的注释代码保留为历史参考：如果需要按像素中心或不同分辨率计算，请参考
 */
// double get_x_deg(uint16_t x) { ... }
// double get_y_deg(uint16_t y) { ... }



// 像素误差 → 角度系数
#define PIXEL_TO_ANGLE  0.0049f      // 320像素 → ±1.57 rad（±90°）

// 坐标低通滤波（0.0~1.0，越小越平滑）
#define COORD_FILTER    0.0017f

static float smooth_x = 0.0f;
static float smooth_y = 0.0f;

/* MIT位置控制：像素误差 → pos_set */
void Gimbal_Calculate(void)
{
    get_x_y_error();

    // 对像素误差做低通滤波（消除像素级噪声）
    smooth_x += COORD_FILTER * ((float)x_error - smooth_x);
    smooth_y += COORD_FILTER * ((float)y_error - smooth_y);

    motor[Motor1].ctrl.pos_set = -smooth_x * PIXEL_TO_ANGLE;
    motor[Motor2].ctrl.pos_set = -0.13f + smooth_y * PIXEL_TO_ANGLE;
    motor[Motor1].ctrl.vel_set = 0.0f;
    motor[Motor2].ctrl.vel_set = 0.0f;
}

/* 云台任务函数 - 由TIM3中断每1ms调用 */
void Gimbal_Task(void)
{
    // 计算控制量
    Gimbal_Calculate();
    
    // pos_set 限幅（±1）
    motor_1_limilt();
    motor_2_limilt();
    
    // 速度限幅保护
    motor_1_speed_limilt();
    motor_2_speed_limilt();
    
    // 直接发CAN
    dm_motor_ctrl_send(&motor[Motor1]);
    dm_motor_ctrl_send(&motor[Motor2]);
}