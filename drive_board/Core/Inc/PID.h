#ifndef PID
#define PID

#include "main.h"
#include "stm32h5xx_hal.h"

typedef struct{
	float kp;
	float ki;
	float kd;

	float Max;
	float Min;

	float integral;
	float prev_error;
} PID_h;

float Update_PID(PID_h *pid, float position, float curent_position, float delta_time);
#endif
