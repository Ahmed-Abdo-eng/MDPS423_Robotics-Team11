#ifndef DCMOTOR_H
#define DCMOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

#define DCMOTOR_DUTY_MAX   1000      /* duty scale: -1000 .. +1000 */
#define DCMOTOR_PERIOD_MS  10        /* control loop period (100 Hz) */

typedef struct {
    /* --- H-bridge: one PWM pin + two direction pins (L298N / TB6612 style) --- */
    TIM_HandleTypeDef *pwm_tim;
    uint32_t           pwm_ch;
    GPIO_TypeDef      *in1_port;  uint16_t in1_pin;
    GPIO_TypeDef      *in2_port;  uint16_t in2_pin;
    bool               invert_motor;

    /* --- quadrature encoder (timer in encoder mode) --- */
    TIM_HandleTypeDef *enc_tim;
    bool               enc_is32;
    bool               invert_enc;
    uint32_t           enc_last;
    int32_t            enc_pos;        /* accumulated counts */
    float              counts_per_mm;

    /* --- position controller --- */
    float    kp, ki, kd;               /* duty units per mm */
    float    integral, prev_err;
    float    target_mm;                /* where we want to end up */
    float    setpoint_mm;              /* ramped setpoint the PID follows */
    float    max_speed_mm_s;           /* ramp speed */
    float    min_mm, max_mm;           /* soft limits */
    float    tolerance_mm;             /* "arrived" window */
    int16_t  max_duty;                 /* output clamp */
    int16_t  min_duty;                 /* overcomes stiction while moving */
    bool     enabled;
    uint32_t last_ms;

    /* --- stall protection (no rail limit switches needed to avoid cooking the motor) --- */
    int16_t  stall_duty;               /* only counts as stall above this duty */
    uint32_t stall_timeout_ms;
    uint32_t stall_start_ms;
    float    stall_pos;
    bool     fault;
} DCMotor_t;

/* setup */
HAL_StatusTypeDef DCMotor_Init(DCMotor_t *m,
                               TIM_HandleTypeDef *pwm_tim, uint32_t pwm_ch,
                               GPIO_TypeDef *in1_port, uint16_t in1_pin,
                               GPIO_TypeDef *in2_port, uint16_t in2_pin,
                               TIM_HandleTypeDef *enc_tim, float counts_per_mm);
void DCMotor_SetGains(DCMotor_t *m, float kp, float ki, float kd);
void DCMotor_SetLimits(DCMotor_t *m, float min_mm, float max_mm);

/* raw motor (open loop) */
void DCMotor_SetDuty(DCMotor_t *m, int16_t duty);   /* -1000..1000 */
void DCMotor_Coast(DCMotor_t *m);
void DCMotor_Brake(DCMotor_t *m);

/* encoder */
void    DCMotor_EncUpdate(DCMotor_t *m);            /* called inside Update */
int32_t DCMotor_GetCounts(DCMotor_t *m);
float   DCMotor_GetPositionMm(DCMotor_t *m);
void    DCMotor_ZeroPosition(DCMotor_t *m);         /* current spot becomes 0 mm */

/* closed-loop position control */
void DCMotor_SetTargetMm(DCMotor_t *m, float mm);   /* clamped to soft limits */
void DCMotor_Update(DCMotor_t *m);                  /* call every main-loop pass */
bool DCMotor_AtTarget(DCMotor_t *m);
void DCMotor_Stop(DCMotor_t *m);                    /* hold nothing, motor coasts, controller disabled */
void DCMotor_ClearFault(DCMotor_t *m);

#ifdef __cplusplus
}
#endif

#endif /* DCMOTOR_H */
