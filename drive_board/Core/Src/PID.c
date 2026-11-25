#include "main.h"
#include "stm32h5xx_hal.h"
#include "PID.h"

float Update_PID(PID_h *pid, float position, float curent_position, float delta_time){
	float current_error = position-curent_position;
	if (current_error > 180.0f) {
		current_error -= 360.0f;
	} else if (current_error < -180.0f) {
		current_error += 360.0f;
	}
	float p_out = pid->kp * current_error;

	pid->integral += current_error *delta_time;
	float i_out = pid->ki * pid->integral;
	if(i_out>pid->Max){
		i_out = pid->Max;
		pid->integral = i_out/pid->ki;
	}
	else if(i_out<pid->Min){
		i_out = pid->Min;
		pid->integral = i_out/pid->ki;
	}

	float derivative = (current_error-pid->prev_error)/ delta_time;
	float d_out = derivative * pid->kd;

	float output = p_out+i_out+d_out;
	if(output > pid->Max){output = pid->Max;}
	else if(output<pid->Min){output = pid->Min;}

	pid->prev_error =current_error;

	return output;
}
