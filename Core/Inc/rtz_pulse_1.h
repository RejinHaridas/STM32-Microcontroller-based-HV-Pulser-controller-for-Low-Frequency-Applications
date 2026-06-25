/*
 * rt_pulse.h
 *
 *  Created on: Mar 4, 2026
 *      Author: rejin
 */

#ifndef INC_RTZ_PULSE_1_H_
#define INC_RTZ_PULSE_1_H_

#include "main.h"
#include "rtz_pulse_1.h"
#define BURST_MAX		10


void RTZ_Init(void);
void RTZ_SetFrequency(uint32_t prf_hz,uint32_t g_burst_length,uint32_t mode,uint32_t prf,uint32_t Op_Mode);
//void RTZ_Stop(void);
void RTZ_Resume(void);
void RTZ_Update(uint32_t count);

//MODES
typedef enum {
    MODE_RTZ_POS  = 0,  // Return-to-Zero (+HV-0V-HV-0V)
    MODE_RTZ_NEG  = 1,  // Return-to-Zero Neg(+HV-HV continuous)
    MODE_NRZ_POS  = 2,  // Non Return to Zero POS(short trains)
    MODE_NRZ_NEG  = 3   // Non Return to Zero NEG(fixed duty)
} pulse_mode_t;



#endif /* INC_RTZ_PULSE_1_H_ */
