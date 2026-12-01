#include "main.h"
#include "stm32h5xx_hal.h"
#include "VescCan.h"

volatile HAL_StatusTypeDef can_tx_status;
volatile uint32_t can_psr_reg;
volatile uint32_t can_txfqs_reg;

uint8_t VESC_Init(VESC_h *motor, FDCAN_HandleTypeDef *fdcan, uint8_t can_ID) {
	motor->fdcan = fdcan;
	motor->can_ID = can_ID;
	motor->PID_enabled = 0;
	motor->initialized = 1;
	return 1;
}

uint8_t PID_Init(VESC_h *motor, PID_h *PID) {
	if (motor->initialized != 1) return 0;
	motor->PID_enabled = 1;
	motor->pid = PID;
	return 1;
}


void VESC_SetRPM(VESC_h *motor, int32_t rpm){
	if (motor->initialized != 1) return;
	FDCAN_TxHeaderTypeDef hdr;
	uint8_t TXdata[4];
	hdr.Identifier = ((uint32_t)CAN_SET_RPM <<8) | motor->can_ID;
	hdr.IdType = FDCAN_EXTENDED_ID;
	hdr.TxFrameType = FDCAN_DATA_FRAME;
	hdr.DataLength = FDCAN_DLC_BYTES_4;
	hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	hdr.BitRateSwitch = FDCAN_BRS_OFF;
	hdr.FDFormat = FDCAN_CLASSIC_CAN;
	hdr.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	hdr.MessageMarker = 0;

	TXdata[0] = (uint8_t)(rpm >> 24);
	TXdata[1] = (uint8_t)(rpm >> 16);
	TXdata[2] = (uint8_t)(rpm >> 8);
	TXdata[3] = (uint8_t)(rpm >> 0);

	HAL_FDCAN_AddMessageToTxFifoQ(motor->fdcan, &hdr, TXdata);




}


void VESC_SetCurrent(VESC_h *motor, float current){
	if (motor->initialized != 1) return;
	FDCAN_TxHeaderTypeDef hdr;
	int32_t current_scaled = (int32_t)(current * 1000.0f);
	uint8_t TXdata[4];
	hdr.Identifier = ((uint32_t)CAN_SET_CURRENT <<8) | motor->can_ID;
	hdr.IdType = FDCAN_EXTENDED_ID;
	hdr.TxFrameType = FDCAN_DATA_FRAME;
	hdr.DataLength = FDCAN_DLC_BYTES_4;
	hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	hdr.BitRateSwitch = FDCAN_BRS_OFF;
	hdr.FDFormat = FDCAN_CLASSIC_CAN;
	hdr.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	hdr.MessageMarker = 0;

	TXdata[0] = (uint8_t)(current_scaled >> 24);
	TXdata[1] = (uint8_t)(current_scaled >> 16);
	TXdata[2] = (uint8_t)(current_scaled >> 8);
	TXdata[3] = (uint8_t)(current_scaled >> 0);

	HAL_FDCAN_AddMessageToTxFifoQ(motor->fdcan, &hdr, TXdata);
}

void VESC_SetDuty(VESC_h *motor, float duty){
	if (motor->initialized != 1) return;
	FDCAN_TxHeaderTypeDef hdr;
	int32_t current_scaled = (int32_t)(duty * 100000.0f);
	uint8_t TXdata[4];
	hdr.Identifier = ((uint32_t)CAN_SET_DUTY <<8) | motor->can_ID;
	hdr.IdType = FDCAN_EXTENDED_ID;
	hdr.TxFrameType = FDCAN_DATA_FRAME;
	hdr.DataLength = FDCAN_DLC_BYTES_4;
	hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	hdr.BitRateSwitch = FDCAN_BRS_OFF;
	hdr.FDFormat = FDCAN_CLASSIC_CAN;
	hdr.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	hdr.MessageMarker = 0;

	TXdata[0] = (uint8_t)(current_scaled >> 24);
	TXdata[1] = (uint8_t)(current_scaled >> 16);
	TXdata[2] = (uint8_t)(current_scaled >> 8);
	TXdata[3] = (uint8_t)(current_scaled >> 0);

	HAL_FDCAN_AddMessageToTxFifoQ(motor->fdcan, &hdr, TXdata);
}

float Update_PID(VESC_h *motor, float position, float curent_position, float delta_time){
	if (motor->PID_enabled != 1 || motor->initialized != 1) return 0;
	float current_error = position-curent_position;
	if (current_error > 180.0f) {
		current_error -= 360.0f;
	} else if (current_error < -180.0f) {
		current_error += 360.0f;
	}
	float p_out = motor->pid->kp * current_error;

	motor->pid->integral += current_error *delta_time;
	float i_out = motor->pid->ki * motor->pid->integral;
	if(i_out>motor->pid->Max){
		i_out = motor->pid->Max;
		motor->pid->integral = i_out/motor->pid->ki;
	}
	else if(i_out<motor->pid->Min){
		i_out = motor->pid->Min;
		motor->pid->integral = i_out/motor->pid->ki;
	}

	float derivative = (current_error-motor->pid->prev_error)/ delta_time;
	float d_out = derivative * motor->pid->kd;

	float output = p_out+i_out+d_out;
	if(output > motor->pid->Max){output = motor->pid->Max;}
	else if(output<motor->pid->Min){output = motor->pid->Min;}

	motor->pid->prev_error =current_error;

	return output;
}
