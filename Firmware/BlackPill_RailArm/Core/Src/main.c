/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body - Black Pill Arm & Rail Controller (nRF24L01 RX)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Servo PWM pulse bounds (1 tick = 1 us at 84 MHz / 84) */
#define SERVO_MIN_US            500U
#define SERVO_MAX_US            2500U

/* Rail encoder & motor tuning (adjust COUNTS_PER_CM to your rail pitch/PPR) */
#define COUNTS_PER_CM           40.0f
#define RAIL_MIN_CM             0.0f
#define RAIL_MAX_CM             60.0f
#define RAIL_KP                 18.0f
#define RAIL_KI                 0.5f
#define RAIL_KD                 3.0f
#define RAIL_DEADBAND_CM        0.15f
#define CONTROL_PERIOD_MS       20U     /* 50 Hz rail control loop */

/* Motor PWM channel (update if MOTOR_ENA is moved off TIM4_CH2) */
#define MOTOR_PWM_HTIM          (&htim4)
#define MOTOR_PWM_CHANNEL       TIM_CHANNEL_2
#define MOTOR_PWM_MAX_ARR       19999U  /* matches ARR = 20000-1 on TIM4 */

/* Set to 1 for active-low onboard LED (e.g., PC13 on Black Pill), 0 for active-high */
#define LED_ACTIVE_LOW          1U
#define LINK_TIMEOUT_MS         1500U

/* nRF24L01 command & register definitions */
#define NRF_PAYLOAD_LEN         32U
#define NRF_CMD_R_REGISTER      0x00U
#define NRF_CMD_W_REGISTER      0x20U
#define NRF_CMD_R_RX_PAYLOAD    0x61U
#define NRF_CMD_FLUSH_RX        0xE2U
#define NRF_REG_CONFIG          0x00U
#define NRF_REG_EN_AA           0x01U
#define NRF_REG_EN_RXADDR       0x02U
#define NRF_REG_SETUP_AW        0x03U
#define NRF_REG_SETUP_RETR      0x04U
#define NRF_REG_RF_CH           0x05U
#define NRF_REG_RF_SETUP        0x06U
#define NRF_REG_STATUS          0x07U
#define NRF_REG_RX_PW_P0        0x11U
#define NRF_REG_FIFO_STATUS     0x17U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;

/* USER CODE BEGIN PV */
/* Quadrature encoder state (x4 decoding) */
volatile int32_t encCount = 0;
static volatile uint8_t encPrev = 0;
static const int8_t QUAD_TABLE[16] = {
     0,  1, -1,  0,
    -1,  0,  0,  1,
     1,  0,  0, -1,
     0, -1,  1,  0
};

/* Arm, rail & nRF link state */
static bool directMode = true;
static float railTargetCm = 0.0f;
static float railIntegral = 0.0f;
static float railPrevErr = 0.0f;
static uint32_t lastCtrlTick = 0;
static uint32_t lastNrfRxTick = 0;

/* nRF24L01 RX address (5 bytes) */
static const uint8_t NRF_RX_ADDR[5] = { 'W', 'O', 'N', 'K', '1' };
static char lineBuf[96];
static size_t lineLen = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM4_Init(void);
static void MX_SPI1_Init(void);
/* USER CODE BEGIN PFP */
static void set_link_led(bool connected);
static void update_link_led(uint32_t now_ms);
static uint16_t angle_to_us(float deg);
static void set_servo_angle(TIM_HandleTypeDef *htim, uint32_t ch, float deg);
static void set_rail_motor(int16_t cmd_signed); /* -1000..+1000 */
static void update_rail_pid(void);
static void handle_line(char *line);
static void process_rx_bytes(const uint8_t *data, uint16_t len);

/* Low-level nRF24L01 SPI helpers */
static void nrf_csn_low(void);
static void nrf_csn_high(void);
static void nrf_ce_low(void);
static void nrf_ce_high(void);
static uint8_t nrf_read_reg(uint8_t reg);
static void nrf_write_reg(uint8_t reg, uint8_t val);
static void nrf_write_reg_buf(uint8_t reg, const uint8_t *buf, uint8_t len);
static void nrf_read_payload(uint8_t *buf, uint8_t len);
static void nrf_flush_rx(void);
static void nrf_init_rx(void);
static void nrf_poll_rx(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void set_link_led(bool connected)
{
  GPIO_PinState state;
  if (LED_ACTIVE_LOW != 0U) {
    state = connected ? GPIO_PIN_RESET : GPIO_PIN_SET;
  } else {
    state = connected ? GPIO_PIN_SET : GPIO_PIN_RESET;
  }
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, state);
}

static void update_link_led(uint32_t now_ms)
{
  bool connected = (lastNrfRxTick != 0U) && ((now_ms - lastNrfRxTick) <= LINK_TIMEOUT_MS);
  set_link_led(connected);
}

static uint16_t angle_to_us(float deg)
{
  if (deg < 0.0f) deg = 0.0f;
  if (deg > 180.0f) deg = 180.0f;
  float us = (float)SERVO_MIN_US + (deg / 180.0f) * (float)(SERVO_MAX_US - SERVO_MIN_US);
  return (uint16_t)(us + 0.5f);
}

static void set_servo_angle(TIM_HandleTypeDef *htim, uint32_t ch, float deg)
{
  __HAL_TIM_SET_COMPARE(htim, ch, angle_to_us(deg));
}

static void set_rail_motor(int16_t cmd_signed)
{
  if (cmd_signed > 1000) cmd_signed = 1000;
  if (cmd_signed < -1000) cmd_signed = -1000;

  if (cmd_signed > 0) {
    HAL_GPIO_WritePin(M_IN1_GPIO_Port, M_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(M_IN2_GPIO_Port, M_IN2_Pin, GPIO_PIN_RESET);
  } else if (cmd_signed < 0) {
    HAL_GPIO_WritePin(M_IN1_GPIO_Port, M_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M_IN2_GPIO_Port, M_IN2_Pin, GPIO_PIN_SET);
  } else {
    HAL_GPIO_WritePin(M_IN1_GPIO_Port, M_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M_IN2_GPIO_Port, M_IN2_Pin, GPIO_PIN_RESET);
  }

  uint32_t mag = (uint32_t)((cmd_signed < 0) ? -cmd_signed : cmd_signed);
  uint32_t ccr = (mag * MOTOR_PWM_MAX_ARR) / 1000U;
  __HAL_TIM_SET_COMPARE(MOTOR_PWM_HTIM, MOTOR_PWM_CHANNEL, ccr);
}

static void update_rail_pid(void)
{
  int32_t cnt;
  __disable_irq();
  cnt = encCount;
  __enable_irq();

  float pos_cm = (float)cnt / COUNTS_PER_CM;
  float err = railTargetCm - pos_cm;

  if (fabsf(err) < RAIL_DEADBAND_CM) {
    railIntegral = 0.0f;
    railPrevErr = err;
    set_rail_motor(0);
    return;
  }

  float dt = (float)CONTROL_PERIOD_MS / 1000.0f;
  railIntegral += err * dt;
  if (railIntegral > 200.0f) railIntegral = 200.0f;
  if (railIntegral < -200.0f) railIntegral = -200.0f;

  float deriv = (err - railPrevErr) / dt;
  railPrevErr = err;

  float out = (RAIL_KP * err) + (RAIL_KI * railIntegral) + (RAIL_KD * deriv);
  if (out > 1000.0f) out = 1000.0f;
  if (out < -1000.0f) out = -1000.0f;

  set_rail_motor((int16_t)out);
}

static void handle_line(char *line)
{
  while (*line == ' ' || *line == '\r' || *line == '\n') line++;
  if (*line == '\0') return;

  if (strncmp(line, "DIRECT:", 7) == 0) {
    directMode = (atoi(line + 7) != 0);
    if (!directMode) {
      railIntegral = 0.0f;
      railPrevErr = 0.0f;
    }
  } else if (strncmp(line, "RAIL:", 5) == 0) {
    float cm = strtof(line + 5, NULL);
    if (cm < RAIL_MIN_CM) cm = RAIL_MIN_CM;
    if (cm > RAIL_MAX_CM) cm = RAIL_MAX_CM;
    railTargetCm = cm;
  } else if (strncmp(line, "BASE:", 5) == 0) {
    set_servo_angle(&htim2, TIM_CHANNEL_1, strtof(line + 5, NULL));
  } else if (strncmp(line, "ARM1:", 5) == 0) {
    set_servo_angle(&htim2, TIM_CHANNEL_2, strtof(line + 5, NULL));
  } else if (strncmp(line, "ARM2:", 5) == 0) {
    set_servo_angle(&htim2, TIM_CHANNEL_3, strtof(line + 5, NULL));
  } else if (strncmp(line, "GROT:", 5) == 0) {
    set_servo_angle(&htim2, TIM_CHANNEL_4, strtof(line + 5, NULL));
  } else if (strncmp(line, "GJAW:", 5) == 0) {
    set_servo_angle(&htim4, TIM_CHANNEL_1, strtof(line + 5, NULL));
  } else if (strncmp(line, "MOTOR:", 6) == 0) {
    set_rail_motor((int16_t)atoi(line + 6));
  }
}

static void process_rx_bytes(const uint8_t *data, uint16_t len)
{
  for (uint16_t i = 0; i < len; i++) {
    char c = (char)data[i];
    if (c == '\0') continue;
    if (c == '\n' || c == '\r') {
      lineBuf[lineLen] = '\0';
      if (lineLen > 0U) {
        handle_line(lineBuf);
        lineLen = 0U;
      }
    } else if (lineLen < (sizeof(lineBuf) - 1U)) {
      lineBuf[lineLen++] = c;
    } else {
      lineLen = 0U; /* overflow guard */
    }
  }
}

/* Note: If SPI1 NSS is set to SPI_NSS_SOFT, toggle CSN manually around transfers.
 * If SPI1 NSS is set to SPI_NSS_HARD_OUTPUT, hardware toggles PA4 automatically. */
static void nrf_csn_low(void)
{
#if defined(CSN_GPIO_Port) && defined(CSN_Pin)
  HAL_GPIO_WritePin(CSN_GPIO_Port, CSN_Pin, GPIO_PIN_RESET);
#endif
}

static void nrf_csn_high(void)
{
#if defined(CSN_GPIO_Port) && defined(CSN_Pin)
  HAL_GPIO_WritePin(CSN_GPIO_Port, CSN_Pin, GPIO_PIN_SET);
#endif
}

static void nrf_ce_low(void)
{
  HAL_GPIO_WritePin(CE_GPIO_Port, CE_Pin, GPIO_PIN_RESET);
}

static void nrf_ce_high(void)
{
  HAL_GPIO_WritePin(CE_GPIO_Port, CE_Pin, GPIO_PIN_SET);
}

static uint8_t nrf_read_reg(uint8_t reg)
{
  uint8_t tx[2] = { (uint8_t)(NRF_CMD_R_REGISTER | (reg & 0x1FU)), 0xFFU };
  uint8_t rx[2] = { 0 };
  nrf_csn_low();
  HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2U, 50U);
  nrf_csn_high();
  return rx[1];
}

static void nrf_write_reg(uint8_t reg, uint8_t val)
{
  uint8_t tx[2] = { (uint8_t)(NRF_CMD_W_REGISTER | (reg & 0x1FU)), val };
  uint8_t rx[2] = { 0 };
  nrf_csn_low();
  HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2U, 50U);
  nrf_csn_high();
}

static void nrf_write_reg_buf(uint8_t reg, const uint8_t *buf, uint8_t len)
{
  uint8_t tx[1U + 8U];
  uint8_t rx[1U + 8U] = { 0 };
  if (len > 8U) len = 8U;
  tx[0] = (uint8_t)(NRF_CMD_W_REGISTER | (reg & 0x1FU));
  memcpy(&tx[1], buf, len);
  nrf_csn_low();
  HAL_SPI_TransmitReceive(&hspi1, tx, rx, (uint16_t)(1U + len), 50U);
  nrf_csn_high();
}

static void nrf_read_payload(uint8_t *buf, uint8_t len)
{
  uint8_t tx[1U + NRF_PAYLOAD_LEN] = { 0 };
  uint8_t rx[1U + NRF_PAYLOAD_LEN] = { 0 };
  memset(tx, 0xFF, sizeof(tx));
  tx[0] = NRF_CMD_R_RX_PAYLOAD;
  nrf_csn_low();
  HAL_SPI_TransmitReceive(&hspi1, tx, rx, (uint16_t)(1U + len), 50U);
  nrf_csn_high();
  memcpy(buf, &rx[1], len);
}

static void nrf_flush_rx(void)
{
  uint8_t cmd = NRF_CMD_FLUSH_RX;
  uint8_t rx = 0;
  nrf_csn_low();
  HAL_SPI_TransmitReceive(&hspi1, &cmd, &rx, 1U, 50U);
  nrf_csn_high();
}

static void nrf_init_rx(void)
{
  nrf_ce_low();
  nrf_csn_high();
  HAL_Delay(5U);

  nrf_write_reg(NRF_REG_EN_AA, 0x01U);        /* Auto-ACK on pipe 0 */
  nrf_write_reg(NRF_REG_EN_RXADDR, 0x01U);    /* Enable pipe 0 */
  nrf_write_reg(NRF_REG_SETUP_AW, 0x03U);     /* 5-byte address width */
  nrf_write_reg(NRF_REG_SETUP_RETR, 0x25U);   /* 750 us delay, 5 retries */
  nrf_write_reg(NRF_REG_RF_CH, 76U);          /* Channel 76 (match TX) */
  nrf_write_reg(NRF_REG_RF_SETUP, 0x06U);     /* 1 Mbps, 0 dBm */
  nrf_write_reg(NRF_REG_RX_PW_P0, NRF_PAYLOAD_LEN);
  nrf_write_reg_buf(0x0AU /* RX_ADDR_P0 */, NRF_RX_ADDR, 5U);
  nrf_write_reg_buf(0x10U /* TX_ADDR */, NRF_RX_ADDR, 5U);
  nrf_flush_rx();
  nrf_write_reg(NRF_REG_STATUS, 0x70U);       /* Clear IRQ flags */
  nrf_write_reg(NRF_REG_CONFIG, 0x0FU);       /* Power up, CRC 2-byte, PRIM_RX */

  nrf_ce_high();
  HAL_Delay(2U);
}

static void nrf_poll_rx(void)
{
  uint8_t status = nrf_read_reg(NRF_REG_STATUS);
  if ((status & 0x40U) != 0U) { /* RX_DR */
    uint8_t payload[NRF_PAYLOAD_LEN];
    while ((nrf_read_reg(NRF_REG_FIFO_STATUS) & 0x01U) == 0U) { /* while RX FIFO not empty */
      nrf_read_payload(payload, NRF_PAYLOAD_LEN);
      lastNrfRxTick = HAL_GetTick();
      process_rx_bytes(payload, NRF_PAYLOAD_LEN);
    }
    nrf_write_reg(NRF_REG_STATUS, 0x40U); /* Clear RX_DR */
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
  /* Seed initial quadrature state so first transition isn't lost */
  uint8_t a0 = (HAL_GPIO_ReadPin(E_A_GPIO_Port, E_A_Pin) == GPIO_PIN_SET) ? 1U : 0U;
  uint8_t b0 = (HAL_GPIO_ReadPin(E_B_GPIO_Port, E_B_Pin) == GPIO_PIN_SET) ? 1U : 0U;
  encPrev = (uint8_t)((a0 << 1) | b0);

  /* Start 50 Hz servo PWM channels on TIM2 (CH1..CH4) and TIM4 (CH1..CH2) */
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);

  /* Safe initial center/open angles */
  set_servo_angle(&htim2, TIM_CHANNEL_1, 90.0f);
  set_servo_angle(&htim2, TIM_CHANNEL_2, 90.0f);
  set_servo_angle(&htim2, TIM_CHANNEL_3, 90.0f);
  set_servo_angle(&htim2, TIM_CHANNEL_4, 0.0f);
  set_servo_angle(&htim4, TIM_CHANNEL_1, 90.0f);
  set_rail_motor(0);

  set_link_led(false);
  nrf_init_rx();
  lastCtrlTick = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    nrf_poll_rx();

    uint32_t now = HAL_GetTick();
    update_link_led(now);

    if ((now - lastCtrlTick) >= CONTROL_PERIOD_MS) {
      lastCtrlTick = now;
      if (directMode) {
        update_rail_pid();
      }
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 84;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_HARD_OUTPUT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 84-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 20000-1;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 84-1;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 20000-1;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, CE_Pin|M_IN1_Pin|M_IN2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : LED_Pin */
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : CE_Pin M_IN1_Pin M_IN2_Pin */
  GPIO_InitStruct.Pin = CE_Pin|M_IN1_Pin|M_IN2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : E_A_Pin E_B_Pin */
  GPIO_InitStruct.Pin = E_A_Pin|E_B_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == E_A_Pin || GPIO_Pin == E_B_Pin) {
    uint8_t a = (HAL_GPIO_ReadPin(E_A_GPIO_Port, E_A_Pin) == GPIO_PIN_SET) ? 1U : 0U;
    uint8_t b = (HAL_GPIO_ReadPin(E_B_GPIO_Port, E_B_Pin) == GPIO_PIN_SET) ? 1U : 0U;
    uint8_t state = (uint8_t)((a << 1) | b);
    int8_t step = QUAD_TABLE[(encPrev << 2) | state];
    encPrev = state;
    encCount -= step; /* flip sign if rail position counts opposite to physical travel */
  }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
