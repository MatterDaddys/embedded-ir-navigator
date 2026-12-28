/*
 * servo_motor.c
 *
 *  Created on: 28.12.2026
 *      Author: LIEDL_S
 */

#include <stdio.h>
#include "board.h"
#include "peripherals.h"
#include "pin_mux.h"
#include "clock_config.h"
#include "fsl_debug_console.h"

/* ---------- Settings for steering ---------- */
#define SERVO_PERIOD_MS    20.0f   // Length of the servos pwm period length (20ms)
#define STEERING_MID_MS    1.50f   // Period for steering straight ahead
#define STEERING_MAX_MS    0.30f   // TODO: Period for max steering angle away from mid
#define STERRING_INVERTED  0       // Turn to 1 if the steering is inverted


/**
 * Configures the current steering angle.
 * @param steering  -1.0 = full left, 0.0 = straight ahead, +1.0 = full right.
 *                 Values outside these ranges are being limited.
 */
void setSteering(float steering) {
    // Limit input value to prevent any servo damages
    if (steering > 1.0f)  steering = 1.0f;
    if (steering < -1.0f) steering = -1.0f;

#if STERRING_INVERTED
    steering = -steering;
#endif

    // Calculate steering value to pulse width
    float pulse_ms = STEERING_MID_MS + steering * STEERING_MAX_MS;

    // Calculate tick per mod
    uint32_t ticks_pro_periode = FTM3_PERIPHERAL->MOD + 1;
    uint32_t cnv = (uint32_t)((pulse_ms / SERVO_PERIOD_MS) * ticks_pro_periode);

    FTM3_PERIPHERAL->CONTROLS[FTM3_FTM_SERVO_CHANNEL].CnV = cnv;
    FTM_SetSoftwareTrigger(FTM3_PERIPHERAL, true);   // Append new value
}
