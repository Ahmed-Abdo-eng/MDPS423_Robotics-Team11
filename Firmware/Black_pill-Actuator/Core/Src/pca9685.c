#include "pca9685.h"

/* Registers */
#define REG_MODE1        0x00
#define REG_MODE2        0x01
#define REG_LED0_ON_L    0x06
#define REG_ALL_LED_ON_L 0xFA
#define REG_PRESCALE     0xFE

/* MODE1 bits */
#define MODE1_RESTART    0x80
#define MODE1_AI         0x20   /* register auto-increment */
#define MODE1_SLEEP      0x10
#define MODE1_ALLCALL    0x01

/* MODE2 bits */
#define MODE2_OUTDRV     0x04   /* totem-pole outputs */

/* LEDn_ON_H / LEDn_OFF_H bit 4: force full on / full off */
#define LED_FULL         0x1000

#define I2C_TIMEOUT_MS   20

static HAL_StatusTypeDef wr8(PCA9685_t *d, uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(d->hi2c, d->addr, reg, I2C_MEMADD_SIZE_8BIT,
                             &val, 1, I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef rd8(PCA9685_t *d, uint8_t reg, uint8_t *val)
{
    return HAL_I2C_Mem_Read(d->hi2c, d->addr, reg, I2C_MEMADD_SIZE_8BIT,
                            val, 1, I2C_TIMEOUT_MS);
}

HAL_StatusTypeDef PCA9685_Init(PCA9685_t *dev, I2C_HandleTypeDef *hi2c, uint8_t addr)
{
    HAL_StatusTypeDef st;

    dev->hi2c            = hi2c;
    dev->addr            = addr ? addr : PCA9685_DEFAULT_ADDR;
    dev->osc_hz          = PCA9685_OSC_HZ;
    dev->freq_hz         = 0;
    dev->servo_min_us    = 500;
    dev->servo_max_us    = 2500;
    dev->servo_range_deg = 180;

    st = HAL_I2C_IsDeviceReady(hi2c, dev->addr, 3, I2C_TIMEOUT_MS);
    if (st != HAL_OK) return st;

    if ((st = wr8(dev, REG_MODE2, MODE2_OUTDRV)) != HAL_OK) return st;
    if ((st = wr8(dev, REG_MODE1, MODE1_AI | MODE1_ALLCALL)) != HAL_OK) return st;
    HAL_Delay(1);                       /* oscillator needs >=500 us to settle */

    if ((st = PCA9685_AllOff(dev)) != HAL_OK) return st;
    return PCA9685_SetPWMFreq(dev, 50.0f);   /* standard servo rate */
}

HAL_StatusTypeDef PCA9685_SetPWMFreq(PCA9685_t *dev, float freq_hz)
{
    HAL_StatusTypeDef st;
    uint8_t mode1;

    if (freq_hz < 24.0f)   freq_hz = 24.0f;     /* prescale max 255 */
    if (freq_hz > 1526.0f) freq_hz = 1526.0f;   /* prescale min 3   */

    float pre_f = ((float)dev->osc_hz / (4096.0f * freq_hz)) - 1.0f;
    uint8_t prescale = (uint8_t)(pre_f + 0.5f);
    if (prescale < 3) prescale = 3;

    if ((st = rd8(dev, REG_MODE1, &mode1)) != HAL_OK) return st;

    /* Prescale can only be written while asleep */
    uint8_t sleep = (mode1 & ~MODE1_RESTART) | MODE1_SLEEP;
    if ((st = wr8(dev, REG_MODE1, sleep)) != HAL_OK) return st;
    if ((st = wr8(dev, REG_PRESCALE, prescale)) != HAL_OK) return st;
    if ((st = wr8(dev, REG_MODE1, mode1 & ~MODE1_SLEEP)) != HAL_OK) return st;
    HAL_Delay(1);
    if ((st = wr8(dev, REG_MODE1, (mode1 & ~MODE1_SLEEP) | MODE1_RESTART | MODE1_AI)) != HAL_OK) return st;

    dev->freq_hz = (float)dev->osc_hz / (4096.0f * (float)(prescale + 1));
    return HAL_OK;
}

HAL_StatusTypeDef PCA9685_SetPWM(PCA9685_t *dev, uint8_t ch, uint16_t on, uint16_t off)
{
    if (ch >= PCA9685_NUM_CHANNELS) return HAL_ERROR;

    uint8_t buf[4] = {
        (uint8_t)(on & 0xFF),  (uint8_t)(on >> 8),
        (uint8_t)(off & 0xFF), (uint8_t)(off >> 8)
    };
    return HAL_I2C_Mem_Write(dev->hi2c, dev->addr, REG_LED0_ON_L + 4 * ch,
                             I2C_MEMADD_SIZE_8BIT, buf, 4, I2C_TIMEOUT_MS);
}

HAL_StatusTypeDef PCA9685_SetPulseUs(PCA9685_t *dev, uint8_t ch, uint16_t us)
{
    if (dev->freq_hz <= 0.0f) return HAL_ERROR;

    float ticks_f = (float)us * dev->freq_hz * 4096.0f / 1000000.0f;
    uint16_t ticks = (uint16_t)(ticks_f + 0.5f);
    if (ticks > 4095) ticks = 4095;

    return PCA9685_SetPWM(dev, ch, 0, ticks);
}

HAL_StatusTypeDef PCA9685_SetServoLimits(PCA9685_t *dev, uint16_t min_us, uint16_t max_us, uint16_t range_deg)
{
    if (min_us >= max_us || range_deg == 0) return HAL_ERROR;
    dev->servo_min_us    = min_us;
    dev->servo_max_us    = max_us;
    dev->servo_range_deg = range_deg;
    return HAL_OK;
}

HAL_StatusTypeDef PCA9685_SetServoAngle(PCA9685_t *dev, uint8_t ch, float angle_deg)
{
    if (angle_deg < 0.0f) angle_deg = 0.0f;
    if (angle_deg > (float)dev->servo_range_deg) angle_deg = (float)dev->servo_range_deg;

    float span = (float)(dev->servo_max_us - dev->servo_min_us);
    float us   = (float)dev->servo_min_us + span * angle_deg / (float)dev->servo_range_deg;
    return PCA9685_SetPulseUs(dev, ch, (uint16_t)(us + 0.5f));
}

HAL_StatusTypeDef PCA9685_ChannelOff(PCA9685_t *dev, uint8_t ch)
{
    return PCA9685_SetPWM(dev, ch, 0, LED_FULL);   /* full-off bit set */
}

HAL_StatusTypeDef PCA9685_AllOff(PCA9685_t *dev)
{
    uint8_t buf[4] = { 0x00, 0x00, 0x00, 0x10 };   /* ALL_LED_OFF_H bit 4 */
    return HAL_I2C_Mem_Write(dev->hi2c, dev->addr, REG_ALL_LED_ON_L,
                             I2C_MEMADD_SIZE_8BIT, buf, 4, I2C_TIMEOUT_MS);
}

HAL_StatusTypeDef PCA9685_Sleep(PCA9685_t *dev, uint8_t sleep)
{
    HAL_StatusTypeDef st;
    uint8_t mode1;
    if ((st = rd8(dev, REG_MODE1, &mode1)) != HAL_OK) return st;

    if (sleep) return wr8(dev, REG_MODE1, (mode1 & ~MODE1_RESTART) | MODE1_SLEEP);

    if ((st = wr8(dev, REG_MODE1, mode1 & ~MODE1_SLEEP)) != HAL_OK) return st;
    HAL_Delay(1);
    return wr8(dev, REG_MODE1, (mode1 & ~MODE1_SLEEP) | MODE1_RESTART);
}
