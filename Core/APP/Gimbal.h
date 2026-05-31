#ifndef TENNIS_CAR_DG_H
#define TENNIS_CAR_DG_H
#include <stdint.h>
#include "pid.h"

extern double theta_x,theta_y;

void motor_1_limilt(void);
void motor_2_limilt(void);
void motor_1_speed_limilt(void);
void motor_2_speed_limilt(void);

extern int16_t pro_x,pro_y;
void pianyi_point(void);

extern int16_t x_error,y_error;
void get_x_y_error(void);

double get_x_deg(void);
double get_y_deg(void);

void Gimbal_Init(void);
void Gimbal_Calculate(void);
void Gimbal_Task(void);

#endif //TENNIS_CAR_DG_H
