
#ifndef VESCCAN_H
#define VESCCAN_H

#include "main.h"
#include "stm32h5xx_hal.h"

#define CAN_SET_DUTY 0
#define CAN_SET_CURRENT 1
#define CAN_SET_RPM 3
#define CAN_SET_POS 4

typedef struct{
	float kp;
	float ki;
	float kd;

	float Max;
	float Min;

	float integral;
	volatile float prev_error;
} PID_h;

typedef struct {
	FDCAN_HandleTypeDef *fdcan;
	uint8_t can_ID;
	uint8_t PID_enabled;
	uint8_t initialized;
	PID_h *pid;
} VESC_h;

uint8_t VESC_Init(VESC_h *motor, FDCAN_HandleTypeDef *fdcan, uint8_t can_ID);
uint8_t PID_Init(VESC_h *motor, PID_h *PID);

float Update_PID(VESC_h *motor, float position, float curent_position, float delta_time);
void VESC_SetRPM(VESC_h *motor, int32_t rpm);
void VESC_SetCurrent(VESC_h *motor, float current);
void VESC_SetDuty(VESC_h *motor, float duty);

#endif
