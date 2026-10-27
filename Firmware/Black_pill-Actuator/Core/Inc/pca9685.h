#ifndef PCA9685_H
#define PCA9685_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"   /* Black Pill: F401CC / F411CE */
#include <stdint.h>

/* 7-bit address 0x40 (A0..A5 low); HAL wants it shifted left by 1 */
#define PCA9685_DEFAULT_ADDR   (0x40 << 1)
#define PCA9685_NUM_CHANNELS   16
#define PCA9685_OSC_HZ         25000000UL   /* internal oscillator, nominal */

typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint8_t  addr;               /* 8-bit (shifted) address */
    uint32_t osc_hz;             /* tweak to calibrate real oscillator */
    float    freq_hz;            /* actual PWM frequency after prescale */
    uint16_t servo_min_us;       /* pulse at 0 deg   (default 500)  */
    uint16_t servo_max_us;       /* pulse at max deg (default 2500) */
    uint16_t servo_range_deg;    /* default 180 */
} PCA9685_t;

HAL_StatusTypeDef PCA9685_Init(PCA9685_t *dev, I2C_HandleTypeDef *hi2c, uint8_t addr);
HAL_StatusTypeDef PCA9685_SetPWMFreq(PCA9685_t *dev, float freq_hz);
HAL_StatusTypeDef PCA9685_SetPWM(PCA9685_t *dev, uint8_t ch, uint16_t on, uint16_t off);
HAL_StatusTypeDef PCA9685_SetPulseUs(PCA9685_t *dev, uint8_t ch, uint16_t us);
HAL_StatusTypeDef PCA9685_SetServoAngle(PCA9685_t *dev, uint8_t ch, float angle_deg);
HAL_StatusTypeDef PCA9685_SetServoLimits(PCA9685_t *dev, uint16_t min_us, uint16_t max_us, uint16_t range_deg);
HAL_StatusTypeDef PCA9685_ChannelOff(PCA9685_t *dev, uint8_t ch);   /* servo goes limp */
HAL_StatusTypeDef PCA9685_AllOff(PCA9685_t *dev);
HAL_StatusTypeDef PCA9685_Sleep(PCA9685_t *dev, uint8_t sleep);

#ifdef __cplusplus
}
#endif

#endif /* PCA9685_H */
