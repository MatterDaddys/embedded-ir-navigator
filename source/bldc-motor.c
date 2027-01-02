/**
 * @file    bldc-motor.c
 * @brief   BLDC motor control (forced startup & back-EMF free-running)
 */
#include "bldc-motor.h"
#include "MK66F18.h"

/*******************************************************************************
 * Variables (matching the extern declarations in bldc-motor.h)
 ******************************************************************************/

/* Counts 10 us ticks (must be incremented by a separate 10 us hardware timer,
 * because SysTick in control.c remains unchanged and only increments millis) */
volatile uint32_t ticks = 0U;

/* Current phase (0..5) and PWM duty cycle in % */
volatile uint8_t current_phase = 0U;
volatile uint8_t current_duty_cycle = START_DUTY_CYCLE;

/* Ring buffer for ADC values and corresponding timestamps */
volatile int16_t AT_NONCACHEABLE_SECTION_INIT(adc_value_buffer[ADC_BUFSIZE]);
volatile uint32_t AT_NONCACHEABLE_SECTION_INIT(adc_tick_buffer[ADC_BUFSIZE]);
volatile uint16_t adc_bufpos = 0U;
volatile bool adc_write_buf = true;

/* Variables for free-running commutation */
volatile bool enable_dynamic_commute = false;
volatile bool has_prev_value = false;
volatile bool commute_pending = false;
volatile uint32_t previous_value = 0U;
volatile uint32_t last_commute_tick = 0U;
volatile uint32_t step_period_ticks = 0U;
volatile uint32_t commute_due_tick = 0U;

/*******************************************************************************
 * Phase Lookup Tables (internal to bldc-motor.c only)
 ******************************************************************************/

/* Two enabled half-bridges per phase; the third line stays high-impedance for back-EMF */
static const uint32_t motor_enable_gpioa_mask[6] = {
    BOARD_MOTOR_EN_A_PTA6_GPIO_PIN_MASK | BOARD_MOTOR_EN_C_PTA1_GPIO_PIN_MASK,
    BOARD_MOTOR_EN_A_PTA6_GPIO_PIN_MASK | BOARD_MOTOR_EN_B_PTA7_GPIO_PIN_MASK,
    BOARD_MOTOR_EN_C_PTA1_GPIO_PIN_MASK | BOARD_MOTOR_EN_B_PTA7_GPIO_PIN_MASK,
    BOARD_MOTOR_EN_C_PTA1_GPIO_PIN_MASK | BOARD_MOTOR_EN_A_PTA6_GPIO_PIN_MASK,
    BOARD_MOTOR_EN_B_PTA7_GPIO_PIN_MASK | BOARD_MOTOR_EN_A_PTA6_GPIO_PIN_MASK,
    BOARD_MOTOR_EN_B_PTA7_GPIO_PIN_MASK | BOARD_MOTOR_EN_C_PTA1_GPIO_PIN_MASK
};

/* PWM FTM channel per phase (the other enabled channel remains at 0% / Low) */
static const uint32_t motor_direction_ftm_channel[6] = {
    FTM0_MOTOR_A_FTM0_CH0_CHANNEL,
    FTM0_MOTOR_A_FTM0_CH0_CHANNEL,
    FTM0_MOTOR_C_FTM0_CH2_CHANNEL,
    FTM0_MOTOR_C_FTM0_CH2_CHANNEL,
    FTM0_MOTOR_B_FTM0_CH1_CHANNEL,
    FTM0_MOTOR_B_FTM0_CH1_CHANNEL
};

/* ADC channel of the currently open (undriven) motor phase */
static const uint8_t back_emf_adc_channel_number[6] = {
    ADC0_MOTOR_BEMF10_B_IRQ_CHANNEL,
    ADC0_MOTOR_BEMF10_C_IRQ_CHANNEL,
    ADC0_MOTOR_BEMF10_A_IRQ_CHANNEL,
    ADC0_MOTOR_BEMF10_B_IRQ_CHANNEL,
    ADC0_MOTOR_BEMF10_C_IRQ_CHANNEL,
    ADC0_MOTOR_BEMF10_A_IRQ_CHANNEL
};

/*******************************************************************************
 * Functions
 ******************************************************************************/

void wait_microseconds(long microseconds)
{
    if (microseconds <= 0L)
    {
        return;
    }

    uint32_t start_tick = ticks;
    uint32_t wait_ticks = (uint32_t)(microseconds / 10L);

    while ((ticks - start_tick) < wait_ticks)
    {
        /* Busy-wait in 10 us steps */
    }
}

/* ADC0_IRQn interrupt handler (name must match the ADC0 Config Tools setting) */
void motor_bemf_irq_handler(void)
{
    uint32_t status = ADC16_GetChannelStatusFlags(ADC0_PERIPHERAL, ADC0_CH0_CONTROL_GROUP);
    if ((status & kADC16_ChannelConversionDoneFlag) != 0U)
    {
        uint32_t val = ADC16_GetChannelConversionValue(ADC0_PERIPHERAL, ADC0_CH0_CONTROL_GROUP);

        /* Log measurement value and timestamp for back-EMF analysis */
        if (adc_write_buf)
        {
            uint16_t pos = adc_bufpos;
            adc_value_buffer[pos] = (int16_t)val;
            adc_tick_buffer[pos] = ticks;
            adc_bufpos = (uint16_t)((pos + 1U) % ADC_BUFSIZE);
        }

        /* Free-running zero-crossing detection (active only when enable_dynamic_commute == true) */
        if (enable_dynamic_commute && !commute_pending)
        {
            /* 1. Blanking: ignore turn-off transient right after commute() (first 15 deg) */
            if ((ticks - last_commute_tick) >= (step_period_ticks / 4U))
            {
                if (has_prev_value)
                {
                    /* 2. Expected edge direction according to the lookup tables:
                     *    even phases (0,2,4) = falling, odd phases (1,3,5) = rising */
                    bool expected_falling = ((current_phase % 2U) == 0U);
                    bool falling = (previous_value > THRESHOLD) && (val <= THRESHOLD);
                    bool rising  = (previous_value <= THRESHOLD) && (val > THRESHOLD);

                    if ((expected_falling && falling) || (!expected_falling && rising))
                    {
                        /* 3. Commute 30 electrical degrees (= half of a 60 deg step period) later */
                        commute_due_tick = ticks + (step_period_ticks / 2U);
                        commute_pending = true;
                    }
                }

                previous_value = val;
                has_prev_value = true;
            }
        }
    }

    /* Start next ADC conversion on the currently open motor phase */
    ADC16_SetChannelConfig(ADC0_PERIPHERAL, ADC0_CH0_CONTROL_GROUP,
            &ADC0_channelsConfig[back_emf_adc_channel_number[current_phase]]);

    /* ARM errata 838869 (Cortex-M4 / Cortex-M4F) */
#if defined __CORTEX_M && (__CORTEX_M == 4U)
    __DSB();
#endif
}

uint8_t configure_off(void)
{
    uint8_t success = 0U;

    /* Disable all three half-bridges (high-impedance) */
    GPIO_PortClear(BOARD_MOTOR_EN_A_PTA6_GPIO, BOARD_MOTOR_EN_A_PTA6_GPIO_PIN_MASK);
    GPIO_PortClear(BOARD_MOTOR_EN_B_PTA7_GPIO, BOARD_MOTOR_EN_B_PTA7_GPIO_PIN_MASK);
    GPIO_PortClear(BOARD_MOTOR_EN_C_PTA1_GPIO, BOARD_MOTOR_EN_C_PTA1_GPIO_PIN_MASK);

    /* Set all three PWM channels to 0% (Low) */
    if (FTM_UpdatePwmDutycycle(FTM0_PERIPHERAL, FTM0_MOTOR_A_FTM0_CH0_CHANNEL,
            kFTM_EdgeAlignedPwm, 0U) == kStatus_Success)
    {
        if (FTM_UpdatePwmDutycycle(FTM0_PERIPHERAL, FTM0_MOTOR_B_FTM0_CH1_CHANNEL,
                kFTM_EdgeAlignedPwm, 0U) == kStatus_Success)
        {
            if (FTM_UpdatePwmDutycycle(FTM0_PERIPHERAL, FTM0_MOTOR_C_FTM0_CH2_CHANNEL,
                    kFTM_EdgeAlignedPwm, 0U) == kStatus_Success)
            {
                /* Apply shadow registers even if configure_off() is called standalone */
                FTM_SetSoftwareTrigger(FTM0_PERIPHERAL, true);
                success = 1U;
            }
        }
    }

    return success;
}

uint8_t reconfigure_for_phase(uint8_t phase, uint8_t duty_cycle)
{
    uint8_t success = 0U;

    if (phase >= 6U)
    {
        return 0U;
    }

    if (configure_off())
    {
        if (FTM_UpdatePwmDutycycle(FTM0_PERIPHERAL,
                (ftm_chnl_t)motor_direction_ftm_channel[phase],
                kFTM_EdgeAlignedPwm, duty_cycle) == kStatus_Success)
        {
            FTM_SetSoftwareTrigger(FTM0_PERIPHERAL, true);
            GPIO_PortSet(GPIOA, motor_enable_gpioa_mask[phase]);
            success = 1U;
        }
    }

    return success;
}

void commute(void)
{
    uint32_t now = ticks;

    if (enable_dynamic_commute)
    {
        uint32_t dt = now - last_commute_tick;
        if (dt > 0U)
        {
            step_period_ticks = dt;
        }
    }

    last_commute_tick = now;
    has_prev_value = false;
    commute_pending = false;

    current_phase = (uint8_t)((current_phase + 1U) % 6U);
    reconfigure_for_phase(current_phase, current_duty_cycle);

    /* Clear in case the ADC ISR fired during phase reconfiguration */
    has_prev_value = false;
    commute_pending = false;
}
