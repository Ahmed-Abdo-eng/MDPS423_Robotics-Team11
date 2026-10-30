#include <dcmotor.h>
#include <math.h>
#include <stdlib.h>

static float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

/* ------------------------------------------------------------------ */
/* Motor                                                               */
/* ------------------------------------------------------------------ */
static void set_dir(DCMotor_t *m, int8_t dir)
{
    if (m->invert_motor) dir = -dir;
    HAL_GPIO_WritePin(m->in1_port, m->in1_pin, dir > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(m->in2_port, m->in2_pin, dir < 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void set_pulse(DCMotor_t *m, uint32_t duty_abs)
{
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(m->pwm_tim);
    uint32_t pulse = (uint32_t)(((uint64_t)duty_abs * (arr + 1)) / DCMOTOR_DUTY_MAX);
    if (pulse > arr) pulse = arr + 1;       /* >ARR = 100% */
    __HAL_TIM_SET_COMPARE(m->pwm_tim, m->pwm_ch, pulse);
}

void DCMotor_SetDuty(DCMotor_t *m, int16_t duty)
{
    if (duty >  DCMOTOR_DUTY_MAX) duty =  DCMOTOR_DUTY_MAX;
    if (duty < -DCMOTOR_DUTY_MAX) duty = -DCMOTOR_DUTY_MAX;

    set_dir(m, duty > 0 ? 1 : (duty < 0 ? -1 : 0));
    set_pulse(m, (uint32_t)abs(duty));
}

void DCMotor_Coast(DCMotor_t *m)
{
    set_pulse(m, 0);
    HAL_GPIO_WritePin(m->in1_port, m->in1_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(m->in2_port, m->in2_pin, GPIO_PIN_RESET);
}

void DCMotor_Brake(DCMotor_t *m)            /* both inputs high, PWM full */
{
    HAL_GPIO_WritePin(m->in1_port, m->in1_pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(m->in2_port, m->in2_pin, GPIO_PIN_SET);
    set_pulse(m, DCMOTOR_DUTY_MAX);
}

/* ------------------------------------------------------------------ */
/* Encoder                                                             */
/* ------------------------------------------------------------------ */
void DCMotor_EncUpdate(DCMotor_t *m)
{
    uint32_t cnt = __HAL_TIM_GET_COUNTER(m->enc_tim);
    int32_t delta;

    if (m->enc_is32) delta = (int32_t)(cnt - m->enc_last);
    else             delta = (int16_t)(uint16_t)(cnt - m->enc_last);

    m->enc_last = cnt;
    m->enc_pos += m->invert_enc ? -delta : delta;
}

int32_t DCMotor_GetCounts(DCMotor_t *m)
{
    DCMotor_EncUpdate(m);
    return m->enc_pos;
}

float DCMotor_GetPositionMm(DCMotor_t *m)
{
    DCMotor_EncUpdate(m);
    return (float)m->enc_pos / m->counts_per_mm;
}

void DCMotor_ZeroPosition(DCMotor_t *m)
{
    DCMotor_EncUpdate(m);
    m->enc_pos     = 0;
    m->target_mm   = 0;
    m->setpoint_mm = 0;
    m->integral    = 0;
    m->prev_err    = 0;
}

/* ------------------------------------------------------------------ */
/* Setup                                                               */
/* ------------------------------------------------------------------ */
HAL_StatusTypeDef DCMotor_Init(DCMotor_t *m,
                               TIM_HandleTypeDef *pwm_tim, uint32_t pwm_ch,
                               GPIO_TypeDef *in1_port, uint16_t in1_pin,
                               GPIO_TypeDef *in2_port, uint16_t in2_pin,
                               TIM_HandleTypeDef *enc_tim, float counts_per_mm)
{
    HAL_StatusTypeDef st;

    if (counts_per_mm <= 0.0f) return HAL_ERROR;

    *m = (DCMotor_t){0};
    m->pwm_tim = pwm_tim;   m->pwm_ch = pwm_ch;
    m->in1_port = in1_port; m->in1_pin = in1_pin;
    m->in2_port = in2_port; m->in2_pin = in2_pin;
    m->enc_tim = enc_tim;
    m->counts_per_mm = counts_per_mm;
    m->enc_is32 = (__HAL_TIM_GET_AUTORELOAD(enc_tim) > 0xFFFFUL);

    /* sane defaults: tune these on the real rail */
    m->kp = 20.0f;  m->ki = 5.0f;  m->kd = 0.5f;
    m->max_speed_mm_s  = 100.0f;
    m->min_mm          = -1.0e9f;
    m->max_mm          =  1.0e9f;
    m->tolerance_mm    = 0.5f;
    m->max_duty        = 800;
    m->min_duty        = 0;
    m->stall_duty      = 400;
    m->stall_timeout_ms = 700;
    m->enabled         = true;

    DCMotor_Coast(m);
    if ((st = HAL_TIM_PWM_Start(pwm_tim, pwm_ch)) != HAL_OK) return st;
    if ((st = HAL_TIM_Encoder_Start(enc_tim, TIM_CHANNEL_ALL)) != HAL_OK) return st;

    __HAL_TIM_SET_COUNTER(enc_tim, 0);

    m->enc_last = 0;
    m->enc_pos = 0;

    m->target_mm = 0.0f;
    m->setpoint_mm = 0.0f;
    m->prev_err = 0.0f;
    m->integral = 0.0f;

    m->last_ms = HAL_GetTick();
    return HAL_OK;
}

void DCMotor_SetGains(DCMotor_t *m, float kp, float ki, float kd)
{
    m->kp = kp; m->ki = ki; m->kd = kd;
    m->integral = 0;
}

void DCMotor_SetLimits(DCMotor_t *m, float min_mm, float max_mm)
{
    m->min_mm = min_mm;
    m->max_mm = max_mm;
    m->target_mm = clampf(m->target_mm, min_mm, max_mm);
}

/* ------------------------------------------------------------------ */
/* Position control                                                    */
/* ------------------------------------------------------------------ */
void DCMotor_SetTargetMm(DCMotor_t *m, float mm)
{
    m->target_mm = clampf(mm, m->min_mm, m->max_mm);
    m->enabled = true;
}

bool DCMotor_AtTarget(DCMotor_t *m)
{
    return fabsf(m->target_mm - DCMotor_GetPositionMm(m)) <= m->tolerance_mm;
}

void DCMotor_Stop(DCMotor_t *m)
{
    m->enabled  = false;
    m->integral = 0;
    DCMotor_Coast(m);
    /* keep target where we are so re-enabling doesn't lurch */
    m->target_mm = m->setpoint_mm = DCMotor_GetPositionMm(m);
}

void DCMotor_ClearFault(DCMotor_t *m)
{
    m->fault = false;
    m->stall_start_ms = 0;
}

/* ------------------------------------------------------------------ */
/* Speed control: you give a distance, it runs at a speed until there  */
/* ------------------------------------------------------------------ */
/* No PID. Drive at max_duty (set by RAIL_SPD), ramp up gently, slow   */
/* down near the target, brake when within tolerance_mm.               */
/* Tune these three to taste:                                          */
#define RAIL_CREEP_DUTY      250      /* slowest duty that still moves the rail   */
#define RAIL_DECEL_MM        40.0f    /* start slowing down this far from target  */
#define RAIL_ACCEL_PER_S     2000.0f  /* duty units per second (0 -> 800 in 0.4s) */

void DCMotor_Update(DCMotor_t *m)
{
    DCMotor_EncUpdate(m);                   /* every pass: keeps 16-bit wrap safe */

    uint32_t now = HAL_GetTick();
    if ((now - m->last_ms) < DCMOTOR_PERIOD_MS) return;
    float dt = (float)(now - m->last_ms) / 1000.0f;
    m->last_ms = now;

    if (!m->enabled || m->fault) return;

    float pos  = (float)m->enc_pos / m->counts_per_mm;
    float err  = m->target_mm - pos;
    float dist = fabsf(err);

    /* arrived: hold still */
    if (dist <= m->tolerance_mm) {
        m->integral = 0;                    /* integral field = current duty now */
        m->stall_start_ms = 0;
        DCMotor_Brake(m);
        return;
    }

    /* speed limits */
    float top   = (float)m->max_duty;
    float creep = (float)RAIL_CREEP_DUTY;
    if (m->min_duty > creep) creep = (float)m->min_duty;
    if (creep > top) creep = top;

    /* wanted duty: full speed, tapering to creep inside the decel zone */
    float want = top;
    if (dist < RAIL_DECEL_MM) {
        want = top * dist / RAIL_DECEL_MM;
        if (want < creep) want = creep;
    }

    /* ramp up slowly, drop immediately */
    float duty = m->integral;               /* current duty magnitude */
    if (duty < creep) duty = creep;
    if (want > duty) {
        duty += RAIL_ACCEL_PER_S * dt;
        if (duty > want) duty = want;
    } else {
        duty = want;
    }
    m->integral = duty;

    /* stall protection: driving, but not moving -> shut down */
    if (m->stall_start_ms == 0) {
        m->stall_start_ms = now;
        m->stall_pos = pos;
    } else if (fabsf(pos - m->stall_pos) > 0.5f) {
        m->stall_start_ms = now;
        m->stall_pos = pos;
    } else if ((now - m->stall_start_ms) > m->stall_timeout_ms) {
        m->fault = true;
        DCMotor_Coast(m);
        return;
    }

    DCMotor_SetDuty(m, (int16_t)(err > 0 ? duty : -duty));
}
