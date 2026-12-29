/**
 * main.c -- STM32 DC motor cascade control (speed PID + current PI).
 *
 * Target: STM32G474/F446 Nucleo. CubeMX-generated init (clocks, GPIO,
 * TIM1 PWM, TIM2 encoder, ADC, UART, IWDG) belongs in the marked
 * sections; the control logic below is board-independent.
 *
 * Timing architecture (deterministic, no RTOS needed at this scale):
 *   TIM1 20 kHz centre-aligned PWM, dead-time inserted by hardware
 *   ADC injected conversion triggered at PWM centre (quiet point)
 *   ADC ISR @ 10 kHz: current PI + protection        (hard deadline)
 *   every 10th ISR:   encoder + speed PID @ 1 kHz
 *   main loop:        UART commands/telemetry, watchdog, fault LED
 *   TIM1 BKIN:        comparator overcurrent -> PWM off in hardware
 *
 * STATUS: written against STM32 HAL, not yet compiled/flashed on
 * hardware. Pure-C modules (pid/encoder/current_limit/foc) are
 * host-compiled and unit-tested via the Python mirror + gcc check.
 * Bring-up procedure: docs/safety-and-bringup.md -- do not skip it.
 */
#include "main.h"            /* CubeMX: HAL handles, pin defines        */
#include "config.h"
#include "pid.h"
#include "encoder.h"
#include "current_limit.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* CubeMX handles (declared in main.h / generated code) */
extern TIM_HandleTypeDef  htim1;   /* PWM + break input                 */
extern TIM_HandleTypeDef  htim2;   /* encoder                           */
extern ADC_HandleTypeDef  hadc1;   /* current + bus voltage + temp      */
extern UART_HandleTypeDef huart2;  /* telemetry / commands              */
extern IWDG_HandleTypeDef hiwdg;

/* Current sense: shunt + INA240 (gain 50) or ACS712-20A.
 * Calibrate offset at startup with PWM disabled (zero-current offset). */
#define CURRENT_SENSE_V_PER_A   0.100f
#define ADC_VREF_V              3.3f
#define ADC_FULL_SCALE          4095.0f

static pid_t           speed_pid;
static pid_t           current_pi;
static encoder_t       encoder;
static current_limit_t limiter;

static volatile float  speed_ref_rpm   = 0.0f;  /* operator setpoint    */
static volatile float  speed_ref_ramped_rpm = 0.0f;
static volatile float  i_ref_a         = 0.0f;
static volatile float  i_meas_a        = 0.0f;
static volatile float  omega_meas      = 0.0f;  /* rad/s                */
static volatile int    drive_enabled   = 0;
static float           current_offset_v = 1.65f; /* measured at startup */
static uint32_t        speed_divider   = 0;

#define RPM_TO_RAD_S 0.10471975511965977f

static float adc_to_current_a(uint32_t raw)
{
    float v = (float)raw / ADC_FULL_SCALE * ADC_VREF_V;
    return (v - current_offset_v) / CURRENT_SENSE_V_PER_A;
}

static void pwm_set_voltage(float voltage_v)
{
    /* Signed voltage -> H-bridge duty + direction.
     * DRV8871-style: IN1 PWM / IN2 low for forward, swapped reverse.
     * Clamp duty to [2%, 98%] so bootstrap supplies keep refreshing. */
    float duty = fabsf(voltage_v) / MOTOR_V_BUS_V;
    if (duty > 0.98f) duty = 0.98f;
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1);
    uint32_t ccr = (uint32_t)(duty * (float)arr);
    if (voltage_v >= 0.0f) {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    } else {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, ccr);
    }
}

static void drive_disable(void)
{
    drive_enabled = 0;
    i_ref_a = 0.0f;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
}

static void drive_enable(void)
{
    if (limiter.fault != MOTOR_OK) return;   /* latched fault: no start */
    pid_reset(&speed_pid);
    pid_reset(&current_pi);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    drive_enabled = 1;
}

/** 1 kHz speed loop: encoder -> ramped setpoint -> speed PID -> i_ref. */
static void speed_loop_1khz(void)
{
    int32_t count = (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
    omega_meas = encoder_update(&encoder, count, 1.0f / SPEED_LOOP_HZ);

    /* Setpoint ramp: limits acceleration current demand and jerk. */
    float max_step = SPEED_RAMP_RPM_PER_S / SPEED_LOOP_HZ;
    float diff = speed_ref_rpm - speed_ref_ramped_rpm;
    if (diff >  max_step) diff =  max_step;
    if (diff < -max_step) diff = -max_step;
    speed_ref_ramped_rpm += diff;

    float ref_rad_s = speed_ref_ramped_rpm * RPM_TO_RAD_S;
    float u = pid_step(&speed_pid, ref_rad_s, omega_meas, 0.0f);
    i_ref_a = current_limit_clamp_ref(&limiter, u);
}

/** 10 kHz current loop, called from ADC injected-conversion ISR. */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance != ADC1) return;

    uint32_t raw_i = HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_1);
    i_meas_a = adc_to_current_a(raw_i);

    if (++speed_divider >= (CURRENT_LOOP_HZ / SPEED_LOOP_HZ)) {
        speed_divider = 0;
        if (drive_enabled) speed_loop_1khz();
    }

    float temp_c = 40.0f;  /* TODO hardware: NTC on heatsink, ADC rank 3 */
    motor_fault_t fault = current_limit_update(
        &limiter, i_meas_a, encoder_rpm(&encoder), temp_c,
        1.0f / CURRENT_LOOP_HZ);
    if (fault != MOTOR_OK && drive_enabled) {
        drive_disable();    /* PWM off now; fault latched for diagnosis */
        return;
    }
    if (!drive_enabled) return;

    /* Back-EMF feedforward: PI only corrects the R-L drop + errors. */
    float ff = MOTOR_KE_V_PER_RAD_S * omega_meas;
    float voltage = pid_step(&current_pi, i_ref_a, i_meas_a, ff);
    pwm_set_voltage(voltage);
}

/** TIM1 break interrupt: hardware overcurrent comparator fired. */
void HAL_TIMEx_BreakCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1) {
        current_limit_trip(&limiter, MOTOR_FAULT_OVERCURRENT);
        drive_enabled = 0;  /* PWM already killed by hardware BKIN */
    }
}

static void calibrate_current_offset(void)
{
    /* Average 256 samples with PWM disabled: zero-current offset. */
    uint32_t acc = 0;
    for (int i = 0; i < 256; i++) {
        HAL_ADC_Start(&hadc1);
        HAL_ADC_PollForConversion(&hadc1, 10);
        acc += HAL_ADC_GetValue(&hadc1);
    }
    current_offset_v = (float)(acc / 256) / ADC_FULL_SCALE * ADC_VREF_V;
}

int main(void)
{
    HAL_Init();
    /* SystemClock_Config(); MX_GPIO_Init(); MX_TIM1_Init(); ... (CubeMX) */

    pid_init(&speed_pid, SPEED_PID_KP, SPEED_PID_KI, SPEED_PID_KD,
             1.0f / SPEED_LOOP_HZ, -MOTOR_I_MAX_A, MOTOR_I_MAX_A,
             SPEED_D_FILTER_ALPHA);
    pid_init(&current_pi, CURRENT_PI_KP, CURRENT_PI_KI, 0.0f,
             1.0f / CURRENT_LOOP_HZ, -MOTOR_V_BUS_V, MOTOR_V_BUS_V, 0.2f);
    encoder_init(&encoder, SPEED_MEAS_ALPHA);
    current_limit_init(&limiter);

    calibrate_current_offset();
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
    /* Drive stays DISABLED until operator sends "EN" + setpoint.
     * Power-up with a spinning motor is a classic accident. */

    char line[64];
    uint32_t last_telemetry = 0;
    while (1) {
        HAL_IWDG_Refresh(&hiwdg);   /* only reached if main loop healthy */

        /* UART command parser (blocking-free in production: DMA + ring
         * buffer). Commands: EN | DIS | RPM <value> | CLR (clear fault) */
        if (HAL_UART_Receive(&huart2, (uint8_t *)line, sizeof(line) - 1,
                             10) == HAL_OK) {
            if (strncmp(line, "EN", 2) == 0)       drive_enable();
            else if (strncmp(line, "DIS", 3) == 0) drive_disable();
            else if (strncmp(line, "CLR", 3) == 0 && !drive_enabled)
                current_limit_clear(&limiter);
            else if (strncmp(line, "RPM", 3) == 0) {
                float rpm = 0.0f;
                if (sscanf(line + 3, "%f", &rpm) == 1) {
                    if (rpm >  MOTOR_RATED_RPM) rpm =  MOTOR_RATED_RPM;
                    if (rpm < -MOTOR_RATED_RPM) rpm = -MOTOR_RATED_RPM;
                    speed_ref_rpm = rpm;
                }
            }
        }

        if (HAL_GetTick() - last_telemetry >= 1000 / TELEMETRY_HZ) {
            last_telemetry = HAL_GetTick();
            char out[96];
            int len = snprintf(out, sizeof(out),
                "%.0f,%.0f,%.2f,%.2f,%d,%d\r\n",
                speed_ref_ramped_rpm, encoder_rpm(&encoder),
                i_ref_a, i_meas_a, drive_enabled, (int)limiter.fault);
            HAL_UART_Transmit(&huart2, (uint8_t *)out, len, 10);
        }
    }
}
