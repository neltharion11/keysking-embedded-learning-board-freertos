#include "app_common.h"
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* ========================== Shared Variables ========================== */

/* USART2 (debug) receive buffers */
uint8_t  uart2_rx_buffer[UART2_RX_BUFFER_SIZE];
uint8_t  uart2_rx_frame[UART2_RX_BUFFER_SIZE];
volatile uint16_t uart2_rx_frame_size;
volatile uint8_t  uart2_rx_frame_ready;
volatile uint32_t uart2_rx_overrun_count;

/* USART3 (BT24) receive buffers */
uint8_t  uart3_rx_buffer[UART3_RX_BUFFER_SIZE];
uint8_t  uart3_rx_frame[UART3_RX_BUFFER_SIZE];
volatile uint16_t uart3_rx_frame_size;
volatile uint8_t  uart3_rx_frame_ready;
volatile uint32_t uart3_rx_overrun_count;

/* I2C scan results */
uint8_t i2c_devices[16];
uint8_t i2c_device_count;

/* Button debounce timestamps */
uint32_t key1_last_tick;
uint32_t key2_last_tick;
volatile uint8_t button_event_mask;

/* OLED */
OledPage_t oled_page = OLED_PAGE_STATUS;
CH1116_HandleTypeDef oled;
uint8_t oled_ready;

/* AHT20 */
AHT20_HandleTypeDef aht20;
AHT20_Data_t aht20_data;
uint8_t aht20_ready;

/* BT24 */
DX_BT24_HandleTypeDef bt24;

/* Motor */
DRV8833_HandleTypeDef motor;

/* HC-SR04 */
HCSR04_HandleTypeDef hcsr04;

/* NTC */
NTC_HandleTypeDef ntc;
NTC_Data_t ntc_data;
uint8_t ntc_ready;
uint16_t ntc_raw_last;

/* WS2812 */
WS2812_HandleTypeDef ws2812;

/* Encoder & motor speed */
int16_t encoder_last_count;
int16_t motor_target_speed_percent;
uint32_t motor_boost_until_tick;

/* BT24 stats */
uint32_t bt24_rx_total_bytes;
uint32_t bt24_tx_total_bytes;
char     bt24_last_text[BT24_OLED_TEXT_SIZE];
char     bt24_last_hex[BT24_HEX_TEXT_SIZE];

/* LED running light */
uint32_t led_last_tick;
uint8_t  led_step;

/* ========================== App_Init ========================== */

void App_Init(void)
{
  const NTC_Config_t ntc_config = NTC_DEFAULT_CONFIG;

  HAL_ADCEx_Calibration_Start(&hadc1);
  ConfigureNtcAdcSingleChannel();
  StartPeripherals();
  ScanI2cBus();

  DX_BT24_Init(&bt24, &huart3, DX_BT24_ROLE_SLAVE);
  DRV8833_Init(&motor, &htim2, TIM_CHANNEL_1, TIM_CHANNEL_2);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 1500U);
  HCSR04_Init(&hcsr04, GPIOA, GPIO_PIN_11, GPIOA, GPIO_PIN_10);
  WS2812_Init(&ws2812, &htim3, TIM_CHANNEL_1, WS2812_PIXEL_COUNT);
  WS2812_SetBrightness(&ws2812, 96U);

  encoder_last_count = (int16_t)__HAL_TIM_GET_COUNTER(&htim1);
  motor_target_speed_percent = 0;
  motor_boost_until_tick = 0U;

  NTC_Init(&ntc, &ntc_config);
  ntc_ready = 1U;

  if (AHT20_Init(&aht20, &hi2c1, AHT20_I2C_ADDR_7BIT) == HAL_OK)
  {
    aht20_ready = 1U;
    (void)AHT20_ReadData(&aht20, &aht20_data);
  }

  SampleAdc(&ntc_raw_last);
  UpdateNtc(ntc_raw_last);

  if (CH1116_Init(&oled, &hi2c1, CH1116_I2C_ADDR_7BIT) == HAL_OK)
  {
    oled_ready = 1U;
    CH1116_Clear(&oled);
    CH1116_DrawString(&oled, 0, 0, "keysking_project", CH1116_COLOR_WHITE);
    CH1116_DrawString(&oled, 0, 10, "FreeRTOS ready", CH1116_COLOR_WHITE);
    CH1116_UpdateScreen(&oled);
  }

  DebugPrint("\r\nkeysking_project FreeRTOS boot ok\r\n");
  DebugPrint("USART2 idle interrupt reception enabled\r\n");
  DebugPrintf("AHT20: %s\r\n", aht20_ready ? "ready" : "not ready");
  DebugPrintf("BT24: ready on USART3 %s 9600 8N1 DMA\r\n", GetBt24RoleName(&bt24));
  DebugPrintf("NTC: standalone, Rfixed=%lu ohm\r\n",
              (uint32_t)(ntc.config.series_resistor_ohms + 0.5f));
  DebugPrintf("DRV8833 fan mode: %s %d%%\r\n",
              DRV8833_GetModeName(DRV8833_GetMode(&motor)),
              DRV8833_GetSpeed(&motor));
  DebugPrint("HCSR04: ready\r\n");
  DebugPrintf("WS2812: %s on PB4 TIM3+DMA\r\n", WS2812_GetModeName(WS2812_GetMode(&ws2812)));

  /* Reconfigure PB0/PA6/PA7 as GPIO for RGB LED */
  {
    GPIO_InitTypeDef gpio = {0};
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_0);
    gpio.Pin    = GPIO_PIN_0;
    gpio.Mode   = GPIO_MODE_OUTPUT_PP;
    gpio.Pull   = GPIO_NOPULL;
    gpio.Speed  = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);
    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin    = GPIO_PIN_6 | GPIO_PIN_7;
    HAL_GPIO_Init(GPIOA, &gpio);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_RESET);
    DebugPrint("RGB LED (R=PB0 G=PA6 B=PA7): ready\r\n");
  }

  StartDebugUartReception();
}

/* ========================== Peripheral Init ========================== */

void ConfigureNtcAdcSingleChannel(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  if (HAL_ADC_Init(&hadc1) != HAL_OK) { Error_Handler(); }
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) { Error_Handler(); }
}

void StartPeripherals(void)
{
  HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 1500);
}

void StartDebugUartReception(void)
{
  (void)HAL_UARTEx_ReceiveToIdle_IT(&huart2, uart2_rx_buffer, sizeof(uart2_rx_buffer));
  (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart3, uart3_rx_buffer, sizeof(uart3_rx_buffer));
  __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
}

/* ========================== Debug Print ========================== */

void DebugPrint(const char *text)
{
  HAL_UART_Transmit(&huart2, (uint8_t *)text, (uint16_t)strlen(text), HAL_MAX_DELAY);
}

void DebugPrintf(const char *fmt, ...)
{
  char buffer[192];
  va_list args;
  int length;
  va_start(args, fmt);
  length = vsnprintf(buffer, sizeof(buffer), fmt, args);
  va_end(args);
  if (length <= 0) return;
  if (length > (int)sizeof(buffer)) length = (int)sizeof(buffer) - 1;
  HAL_UART_Transmit(&huart2, (uint8_t *)buffer, (uint16_t)length, HAL_MAX_DELAY);
}

/* ========================== Math Utilities ========================== */

uint32_t TriangleWave(uint32_t tick, uint32_t period_ms, uint32_t amplitude)
{
  uint32_t phase, half_period;
  if ((period_ms == 0U) || (amplitude == 0U)) return 0U;
  phase = tick % period_ms;
  half_period = period_ms / 2U;
  if (half_period == 0U) return amplitude;
  if (phase < half_period)
    return (phase * amplitude) / half_period;
  return ((period_ms - phase) * amplitude) / half_period;
}

uint32_t SmoothLevel(uint32_t linear_level, uint32_t amplitude)
{
  uint64_t x, x2, x3, smooth;
  if (amplitude == 0U) return 0U;
  if (linear_level >= amplitude) return amplitude;
  x = ((uint64_t)linear_level << 16) / amplitude;
  x2 = (x * x) >> 16;
  x3 = (x2 * x) >> 16;
  smooth = (3ULL * x2) - (2ULL * x3);
  return (uint32_t)((smooth * amplitude) >> 16);
}

void ColorWheel(uint32_t hue, uint8_t *red, uint8_t *green, uint8_t *blue)
{
  uint32_t section = (hue / 256U) % 6U;
  uint32_t offset = hue % 256U;
  uint32_t ramp = offset & 0xFFU;
  switch (section) {
    case 0: *red = 255U; *green = (uint8_t)ramp; *blue = 0U; break;
    case 1: *red = (uint8_t)(255U - ramp); *green = 255U; *blue = 0U; break;
    case 2: *red = 0U; *green = 255U; *blue = (uint8_t)ramp; break;
    case 3: *red = 0U; *green = (uint8_t)(255U - ramp); *blue = 255U; break;
    case 4: *red = (uint8_t)ramp; *green = 0U; *blue = 255U; break;
    default: *red = 255U; *green = 0U; *blue = (uint8_t)(255U - ramp); break;
  }
}

/* ========================== ADC ========================== */

static uint16_t ReadAdcChannel(uint32_t channel)
{
  ADC_ChannelConfTypeDef sConfig = {0};
  uint16_t value = 0U;
  uint8_t i;
  sConfig.Channel = channel;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) return 0U;
  for (i = 0U; i < 2U; ++i)
  {
    if (HAL_ADC_Start(&hadc1) != HAL_OK) return 0U;
    if (HAL_ADC_PollForConversion(&hadc1, 10U) == HAL_OK)
      value = (uint16_t)HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
  }
  return value;
}

void SampleAdc(uint16_t *ntc_raw)
{
  *ntc_raw = ReadAdcChannel(ADC_CHANNEL_4);
}

/* ========================== Sensor / Motor Updates ========================== */

void UpdateOutputs(void)
{
  GPIO_PinState line_state = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0U);
  UpdateMotorControl();
  UpdateUltrasonic();
  UpdateWs2812();
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9,
    (line_state == GPIO_PIN_RESET) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void UpdateMotorControl(void)
{
  int16_t encoder_count = (int16_t)__HAL_TIM_GET_COUNTER(&htim1);
  int16_t delta = (int16_t)(encoder_count - encoder_last_count);
  uint32_t now = HAL_GetTick();
  if (delta != 0)
  {
    int16_t next_speed = (int16_t)(motor_target_speed_percent + (delta * MOTOR_SPEED_STEP_PERCENT));
    if (next_speed < -100) next_speed = -100;
    else if (next_speed > 100) next_speed = 100;
    if ((motor_target_speed_percent == 0) && (next_speed > 0))
      motor_boost_until_tick = now + FAN_START_BOOST_MS;
    motor_target_speed_percent = next_speed;
    encoder_last_count = encoder_count;
  }
  if (motor_target_speed_percent == 0)
    DRV8833_Stop(&motor);
  else if ((int32_t)(motor_boost_until_tick - now) > 0)
    DRV8833_SetSpeed(&motor, FAN_START_BOOST_PERCENT);
  else
    DRV8833_SetSpeed(&motor, motor_target_speed_percent);
}

void UpdateUltrasonic(void)
{
  static uint32_t last_trigger_tick;
  uint32_t now = HAL_GetTick();
  HCSR04_Process(&hcsr04);
  if ((hcsr04.waiting_for_echo == 0U) && ((now - last_trigger_tick) >= HCSR04_MEASUREMENT_PERIOD_MS))
  {
    last_trigger_tick = now;
    HCSR04_Trigger(&hcsr04);
  }
}

void UpdateWs2812(void)
{
  static uint32_t last_update_tick;
  uint32_t now = HAL_GetTick();
  uint32_t index;
  if ((now - last_update_tick) < WS2812_UPDATE_MS) return;
  last_update_tick = now;
  WS2812_Clear(&ws2812);
  switch (WS2812_GetMode(&ws2812))
  {
    case WS2812_MODE_RAINBOW:
      for (index = 0U; index < ws2812.pixel_count; ++index) {
        uint8_t r, g, b;
        uint32_t hue = ((now / 8U) + (index * 1536U / ws2812.pixel_count)) % 1536U;
        ColorWheel(hue, &r, &g, &b);
        WS2812_SetPixelRGB(&ws2812, (uint16_t)index, r, g, b);
      }
      break;
    case WS2812_MODE_BREATH: {
      uint8_t level = (uint8_t)((SmoothLevel(TriangleWave(now, 2200U, 255U), 255U) * 180U) / 255U);
      for (index = 0U; index < ws2812.pixel_count; ++index)
        WS2812_SetPixelRGB(&ws2812, (uint16_t)index, level, level, level);
      break;
    }
    case WS2812_MODE_CHASE: {
      uint32_t head = (now / 120U) % ws2812.pixel_count;
      WS2812_SetPixelRGB(&ws2812, (uint16_t)head, 255U, 64U, 0U);
      break;
    }
    case WS2812_MODE_COMET:
    default: {
      uint32_t head = (now / 100U) % ws2812.pixel_count;
      for (index = 0U; index < ws2812.pixel_count; ++index) {
        uint32_t distance = (head + ws2812.pixel_count - index) % ws2812.pixel_count;
        if (distance < 5U) {
          uint8_t level = (uint8_t)((5U - distance) * 48U);
          WS2812_SetPixelRGB(&ws2812, (uint16_t)index, 0U, level / 3U, level);
        }
      }
      break;
    }
  }
  WS2812_Show(&ws2812);
}

void SetFanSpeedPercent(int16_t speed_percent)
{
  uint32_t now = HAL_GetTick();
  if (speed_percent < -100) speed_percent = -100;
  else if (speed_percent > 100) speed_percent = 100;
  if ((motor_target_speed_percent == 0) && (speed_percent > 0))
    motor_boost_until_tick = now + FAN_START_BOOST_MS;
  else if (speed_percent == 0)
    motor_boost_until_tick = 0U;
  motor_target_speed_percent = speed_percent;
  encoder_last_count = (int16_t)__HAL_TIM_GET_COUNTER(&htim1);
}

void UpdateNtc(uint16_t ntc_raw)
{
  if ((ntc_ready == 0U) || (NTC_ConvertRaw(&ntc, ntc_raw, &ntc_data) != HAL_OK))
    ntc_ready = 0U;
}

void UpdateAht20(void)
{
  if (aht20_ready == 0U) return;
  if (AHT20_ReadData(&aht20, &aht20_data) != HAL_OK)
    aht20_ready = 0U;
}

void ScanI2cBus(void)
{
  uint8_t address;
  i2c_device_count = 0;
  for (address = 1; address < 128 && i2c_device_count < sizeof(i2c_devices); ++address)
  {
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(address << 1), 2, 5) == HAL_OK)
      i2c_devices[i2c_device_count++] = address;
  }
}

/* ========================== Status / OLED ========================== */

void ReportStatus(void)
{
  int16_t encoder_count = (int16_t)__HAL_TIM_GET_COUNTER(&htim1);
  uint8_t key1 = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) == GPIO_PIN_RESET);
  uint8_t key2 = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13) == GPIO_PIN_RESET);
  uint8_t key_enc = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET);
  uint8_t line_detected = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14) == GPIO_PIN_RESET);
  uint8_t index;
  int32_t temp_x10 = (int32_t)(aht20_data.temperature_c * 10.0f);
  int32_t humi_x10 = (int32_t)(aht20_data.humidity_rh * 10.0f);
  int32_t ntc_temp_x10 = (int32_t)(ntc_data.temperature_c * 10.0f);
  uint32_t ntc_res_ohm = (uint32_t)(ntc_data.resistance_ohms + 0.5f);
  int32_t distance_x10 = (int32_t)(HCSR04_GetDistanceCm(&hcsr04) * 10.0f);

  DebugPrintf("adc ntc=%u | ntc=%ld.%01ldC %luohm | aht=%ld.%01ldC %ld.%01ld%% | motor=%s %d%% | dist=%ld.%01ldcm | ws=%s | bt=%lu/%lu | enc=%d | key=%u%u%u | line=%u | echo_us=%lu | page=%s | i2c:",
              ntc_raw_last,
              ntc_temp_x10 / 10L, labs(ntc_temp_x10 % 10L), ntc_res_ohm,
              temp_x10 / 10L, labs(temp_x10 % 10L),
              humi_x10 / 10L, labs(humi_x10 % 10L),
              DRV8833_GetModeName(DRV8833_GetMode(&motor)), DRV8833_GetSpeed(&motor),
              distance_x10 / 10L, labs(distance_x10 % 10L),
              WS2812_GetModeName(WS2812_GetMode(&ws2812)),
              bt24_rx_total_bytes, bt24_tx_total_bytes,
              encoder_count, key1, key2, key_enc, line_detected,
              HCSR04_GetPulseWidthUs(&hcsr04), GetOledPageName());

  if (i2c_device_count == 0U) { DebugPrint(" none"); }
  else { for (index = 0; index < i2c_device_count; ++index) DebugPrintf(" 0x%02X", i2c_devices[index]); }
  DebugPrint("\r\n");
}

void UpdateOled(void)
{
  char line[40];
  int16_t encoder_count; uint8_t key1, key2, key_enc, line_detected;
  int32_t temp_x10, humi_x10, ntc_temp_x10, distance_x10;
  uint32_t ntc_res_ohm;

  if (oled_ready == 0U) return;

  encoder_count = (int16_t)__HAL_TIM_GET_COUNTER(&htim1);
  key1 = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) == GPIO_PIN_RESET);
  key2 = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13) == GPIO_PIN_RESET);
  key_enc = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET);
  line_detected = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14) == GPIO_PIN_RESET);
  temp_x10 = (int32_t)(aht20_data.temperature_c * 10.0f);
  humi_x10 = (int32_t)(aht20_data.humidity_rh * 10.0f);
  ntc_temp_x10 = (int32_t)(ntc_data.temperature_c * 10.0f);
  ntc_res_ohm = (uint32_t)(ntc_data.resistance_ohms + 0.5f);
  distance_x10 = (int32_t)(HCSR04_GetDistanceCm(&hcsr04) * 10.0f);

  CH1116_Clear(&oled);

  if (oled_page == OLED_PAGE_STATUS)
  {
    (void)snprintf(line, sizeof(line), "PAGE:%s", GetOledPageName());
    CH1116_DrawString(&oled, 0, 0, line, CH1116_COLOR_WHITE);
    (void)snprintf(line, sizeof(line), "WS:%s BT:%s", WS2812_GetModeName(WS2812_GetMode(&ws2812)), GetBt24RoleName(&bt24));
    CH1116_DrawString(&oled, 0, 8, line, CH1116_COLOR_WHITE);
    if (aht20_ready != 0U)
      (void)snprintf(line, sizeof(line), "AHT:%ld.%01ldC %ld.%01ld%%", temp_x10 / 10L, labs(temp_x10 % 10L), humi_x10 / 10L, labs(humi_x10 % 10L));
    else
      (void)snprintf(line, sizeof(line), "AHT:ERR");
    CH1116_DrawString(&oled, 0, 16, line, CH1116_COLOR_WHITE);
    (void)snprintf(line, sizeof(line), "ADC N:%4u", ntc_raw_last);
    CH1116_DrawString(&oled, 0, 24, line, CH1116_COLOR_WHITE);
    (void)snprintf(line, sizeof(line), "M:%s %4d ENC:%4d", DRV8833_GetModeName(DRV8833_GetMode(&motor)), DRV8833_GetSpeed(&motor), encoder_count);
    CH1116_DrawString(&oled, 0, 32, line, CH1116_COLOR_WHITE);
    (void)snprintf(line, sizeof(line), "US:%ld.%01ldcm %5lu", distance_x10 / 10L, labs(distance_x10 % 10L), HCSR04_GetPulseWidthUs(&hcsr04));
    CH1116_DrawString(&oled, 0, 40, line, CH1116_COLOR_WHITE);
    (void)snprintf(line, sizeof(line), "BT RX:%lu TX:%lu", bt24_rx_total_bytes, bt24_tx_total_bytes);
    CH1116_DrawString(&oled, 0, 48, line, CH1116_COLOR_WHITE);
    CH1116_DrawString(&oled, 0, 56, "PB12:WS PB13:PAGE", CH1116_COLOR_WHITE);
  }
  else if (oled_page == OLED_PAGE_SENSOR)
  {
    (void)snprintf(line, sizeof(line), "PAGE:%s", GetOledPageName());
    CH1116_DrawString(&oled, 0, 0, line, CH1116_COLOR_WHITE);
    if (ntc_ready != 0U) {
      (void)snprintf(line, sizeof(line), "NTC:%ld.%01ldC", ntc_temp_x10 / 10L, labs(ntc_temp_x10 % 10L));
      CH1116_DrawString(&oled, 0, 8, line, CH1116_COLOR_WHITE);
      (void)snprintf(line, sizeof(line), "R:%luohm ADC:%4u", ntc_res_ohm, ntc_raw_last);
      CH1116_DrawString(&oled, 0, 16, line, CH1116_COLOR_WHITE);
    } else { CH1116_DrawString(&oled, 0, 8, "NTC:ERR", CH1116_COLOR_WHITE); }
    if (aht20_ready != 0U)
      (void)snprintf(line, sizeof(line), "AHT:%ld.%01ldC %ld.%01ld%%", temp_x10 / 10L, labs(temp_x10 % 10L), humi_x10 / 10L, labs(humi_x10 % 10L));
    else
      (void)snprintf(line, sizeof(line), "AHT:ERR");
    CH1116_DrawString(&oled, 0, 24, line, CH1116_COLOR_WHITE);
    (void)snprintf(line, sizeof(line), "M:%s %4d ENC:%4d", DRV8833_GetModeName(DRV8833_GetMode(&motor)), DRV8833_GetSpeed(&motor), encoder_count);
    CH1116_DrawString(&oled, 0, 32, line, CH1116_COLOR_WHITE);
    (void)snprintf(line, sizeof(line), "KEY:%u%u%u LINE:%u", key1, key2, key_enc, line_detected);
    CH1116_DrawString(&oled, 0, 40, line, CH1116_COLOR_WHITE);
    (void)snprintf(line, sizeof(line), "BT:%s", bt24_last_text[0] != '\0' ? bt24_last_text : "-");
    CH1116_DrawString(&oled, 0, 48, line, CH1116_COLOR_WHITE);
    CH1116_DrawString(&oled, 0, 56, "PB15:STOP", CH1116_COLOR_WHITE);
  }
  else /* OLED_PAGE_BT24 */
  {
    (void)snprintf(line, sizeof(line), "PAGE:%s", GetOledPageName());
    CH1116_DrawString(&oled, 0, 0, line, CH1116_COLOR_WHITE);
    (void)snprintf(line, sizeof(line), "ROLE:%s %s", GetBt24RoleName(&bt24), GetBt24LinkName());
    CH1116_DrawString(&oled, 0, 8, line, CH1116_COLOR_WHITE);
    (void)snprintf(line, sizeof(line), "WORK:%s", GetBt24WorkName());
    CH1116_DrawString(&oled, 0, 16, line, CH1116_COLOR_WHITE);
    (void)snprintf(line, sizeof(line), "RX:%lu TX:%lu", bt24_rx_total_bytes, bt24_tx_total_bytes);
    CH1116_DrawString(&oled, 0, 24, line, CH1116_COLOR_WHITE);
    (void)snprintf(line, sizeof(line), "LAST:");
    CH1116_DrawString(&oled, 0, 32, line, CH1116_COLOR_WHITE);
    (void)snprintf(line, sizeof(line), "%s", bt24_last_text[0] != '\0' ? bt24_last_text : "-");
    CH1116_DrawString(&oled, 0, 40, line, CH1116_COLOR_WHITE);
    (void)snprintf(line, sizeof(line), "HEX:%s", bt24_last_hex[0] != '\0' ? bt24_last_hex : "-");
    CH1116_DrawString(&oled, 0, 48, line, CH1116_COLOR_WHITE);
    CH1116_DrawString(&oled, 0, 56, "PB12:WS PB13:PAGE", CH1116_COLOR_WHITE);
  }
  CH1116_UpdateScreen(&oled);
}

void CycleOledPage(void) { oled_page = (OledPage_t)(((uint32_t)oled_page + 1U) % 3U); }
void SetOledPage(OledPage_t page) { oled_page = page; }

const char *GetOledPageName(void)
{
  switch (oled_page) {
    case OLED_PAGE_SENSOR: return "SENSOR";
    case OLED_PAGE_BT24:   return "BT24";
    default:               return "STATUS";
  }
}

/* ========================== BT24 Helpers ========================== */

const char *GetBt24RoleName(const DX_BT24_HandleTypeDef *bt24_handle)
{
  if ((bt24_handle != NULL) && (bt24_handle->role == DX_BT24_ROLE_MASTER))
    return "MASTER";
  return "SLAVE";
}

const char *GetBt24LinkName(void)
{
  return DX_BT24_IsConnected(&bt24) ? "LINKED" : "IDLE";
}

const char *GetBt24WorkName(void)
{
  switch (DX_BT24_InferWorkState(&bt24)) {
    case DX_BT24_WORK_NORMAL:    return "NORMAL";
    case DX_BT24_WORK_LOW_POWER: return "LOWPWR";
    case DX_BT24_WORK_HIBERNATE: return "HIBER";
    default:                     return "UNKNOWN";
  }
}

void UpdateBt24LastText(const uint8_t *data, uint16_t size)
{
  uint16_t si = 0U, di = 0U;
  while ((si < size) && (di < (BT24_OLED_TEXT_SIZE - 1U))) {
    uint8_t ch = data[si++];
    if ((ch >= 32U) && (ch <= 126U)) { bt24_last_text[di++] = (char)ch; }
    else if ((ch == '\r') || (ch == '\n') || (ch == '\t'))
    { if ((di > 0U) && (bt24_last_text[di - 1U] != ' ')) bt24_last_text[di++] = ' '; }
    else { bt24_last_text[di++] = '.'; }
  }
  if (di == 0U) { bt24_last_text[0] = '-'; di = 1U; }
  bt24_last_text[di] = '\0';
}

void UpdateBt24LastHex(const uint8_t *data, uint16_t size)
{
  static const char hex[] = "0123456789ABCDEF";
  uint16_t si = 0U, di = 0U;
  while ((si < size) && ((di + 2U) < (BT24_HEX_TEXT_SIZE - 1U))) {
    uint8_t v = data[si++];
    bt24_last_hex[di++] = hex[(v >> 4) & 0x0FU];
    bt24_last_hex[di++] = hex[v & 0x0FU];
    if ((si < size) && (di < (BT24_HEX_TEXT_SIZE - 1U)))
      bt24_last_hex[di++] = ' ';
  }
  if (di == 0U) { bt24_last_hex[0] = '-'; di = 1U; }
  bt24_last_hex[di] = '\0';
}

HAL_StatusTypeDef Bt24SendString(const char *text)
{
  HAL_StatusTypeDef status = DX_BT24_SendString(&bt24, text, HAL_MAX_DELAY);
  if (status == HAL_OK) bt24_tx_total_bytes += (uint32_t)strlen(text);
  return status;
}

void Bt24Reply(const char *fmt, ...)
{
  char buffer[192];
  va_list args;
  int length;
  va_start(args, fmt);
  length = vsnprintf(buffer, sizeof(buffer), fmt, args);
  va_end(args);
  if (length > 0) {
    if (Bt24SendString(buffer) != HAL_OK)
      DebugPrintf("bt24 reply send failed\r\n");
  }
}

/* ========================== UART Frame Processing ========================== */

void ProcessDebugUartFrame(void)
{
  uint16_t frame_size;
  if (uart2_rx_frame_ready == 0U) return;
  __disable_irq();
  frame_size = uart2_rx_frame_size;
  uart2_rx_frame_ready = 0U;
  __enable_irq();
  if (frame_size == 0U) return;
  HAL_UART_Transmit(&huart2, (uint8_t *)"\r\nrx2: ", 7, HAL_MAX_DELAY);
  HAL_UART_Transmit(&huart2, uart2_rx_frame, frame_size, HAL_MAX_DELAY);
  HAL_UART_Transmit(&huart2, (uint8_t *)"\r\n", 2, HAL_MAX_DELAY);
  if (DX_BT24_Send(&bt24, uart2_rx_frame, frame_size, HAL_MAX_DELAY) == HAL_OK)
    bt24_tx_total_bytes += frame_size;
}

/* ========================== BT24 Command Parsing (static helpers) ========== */

static uint8_t TryParseInt32(const char *text, int32_t *value)
{
  char *end = NULL;
  long parsed;
  if ((text == NULL) || (value == NULL) || (*text == '\0')) return 0U;
  parsed = strtol(text, &end, 10);
  if ((end == text) || ((end != NULL) && (*end != '\0'))) return 0U;
  *value = (int32_t)parsed;
  return 1U;
}

static void NormalizeBt24Command(const uint8_t *data, uint16_t size, char *buffer, size_t buffer_size)
{
  size_t si = 0U, di = 0U;
  uint8_t prev_sp = 1U;
  if ((buffer == NULL) || (buffer_size == 0U)) return;
  while ((si < size) && (di < (buffer_size - 1U))) {
    char ch = (char)data[si++];
    if ((ch >= 'A') && (ch <= 'Z')) ch = (char)(ch - 'A' + 'a');
    if ((ch == '\r') || (ch == '\n') || (ch == '\t')) ch = ' ';
    if (ch == ' ') { if (prev_sp != 0U) continue; prev_sp = 1U; buffer[di++] = ' '; }
    else { prev_sp = 0U; buffer[di++] = ch; }
  }
  if ((di > 0U) && (buffer[di - 1U] == ' ')) --di;
  buffer[di] = '\0';
}

static uint8_t CondenseRepeatedBt24Command(const char *command, char *buffer, size_t buffer_size)
{
  size_t cmd_len, bl;
  if ((command == NULL) || (buffer == NULL) || (buffer_size == 0U)) return 0U;
  cmd_len = strlen(command);
  if (cmd_len == 0U) return 0U;
  for (bl = 1U; bl <= (cmd_len / 2U); ++bl) {
    size_t ri;
    if ((cmd_len % bl) != 0U) continue;
    for (ri = bl; ri < cmd_len; ri += bl)
      if (strncmp(command, command + ri, bl) != 0) break;
    if (ri >= cmd_len) {
      size_t cl = bl;
      if (cl >= buffer_size) cl = buffer_size - 1U;
      memcpy(buffer, command, cl);
      buffer[cl] = '\0';
      return 1U;
    }
  }
  return 0U;
}

static int FindBt24CommandBoundary(const char *text, size_t start_index)
{
  static const char *patterns[] = {
    "status", "fan stop", "fan ", "fan", "ws next", "ws rainbow",
    "ws breath", "ws chase", "ws comet", "ws ", "ws",
    "page next", "page status", "page sensor", "page bt24",
    "page bt", "page ", "page", "help", "?"
  };
  size_t text_len, index;
  if (text == NULL) return -1;
  text_len = strlen(text);
  if (start_index >= text_len) return -1;
  for (index = start_index + 1U; index < text_len; ++index) {
    size_t pi;
    for (pi = 0U; pi < (sizeof(patterns) / sizeof(patterns[0])); ++pi) {
      size_t pl = strlen(patterns[pi]);
      if ((pl > 0U) && ((index + pl) <= text_len) &&
          (strncmp(text + index, patterns[pi], pl) == 0))
        return (int)index;
    }
  }
  return -1;
}

static uint8_t HandleBt24Command(const char *command)
{
  char condensed_command[80];
  int32_t value = 0;
  if ((command == NULL) || (*command == '\0')) return 0U;
  if (CondenseRepeatedBt24Command(command, condensed_command, sizeof(condensed_command)) != 0U) {
    DebugPrintf("bt24 cmd condensed: %s -> %s\r\n", command, condensed_command);
    command = condensed_command;
  }
  DebugPrintf("bt24 cmd: %s\r\n", command);

  if ((strcmp(command, "help") == 0) || (strcmp(command, "?") == 0)) {
    Bt24Reply("OK cmds: status, fan <0-100>, fan stop, ws next|rainbow|breath|chase|comet, page next|status|sensor|bt\r\n");
    return 1U;
  }
  if (strcmp(command, "status") == 0) {
    Bt24Reply("OK status fan=%d ws=%s page=%s dist=%.1f ntc=%.1f aht=%.1f/%.1f\r\n",
              motor_target_speed_percent, WS2812_GetModeName(WS2812_GetMode(&ws2812)),
              GetOledPageName(), HCSR04_GetDistanceCm(&hcsr04),
              ntc_data.temperature_c, aht20_data.temperature_c, aht20_data.humidity_rh);
    return 1U;
  }
  if ((strcmp(command, "fan stop") == 0) || (strcmp(command, "fanstop") == 0)) {
    SetFanSpeedPercent(0);
    DebugPrintf("bt24 action: fan=%d\r\n", motor_target_speed_percent);
    Bt24Reply("OK fan=0\r\n");
    return 1U;
  }
  if (strncmp(command, "fan ", 4U) == 0) {
    if (TryParseInt32(command + 4U, &value) != 0U) {
      if ((value >= -100) && (value <= 100)) {
        SetFanSpeedPercent((int16_t)value);
        DebugPrintf("bt24 action: fan=%d\r\n", motor_target_speed_percent);
        Bt24Reply("OK fan=%ld\r\n", value);
      } else Bt24Reply("ERR fan range -100-100\r\n");
    } else Bt24Reply("ERR fan value\r\n");
    return 1U;
  }
  if (strncmp(command, "fan", 3U) == 0) {
    if (TryParseInt32(command + 3U, &value) != 0U) {
      if ((value >= -100) && (value <= 100)) {
        SetFanSpeedPercent((int16_t)value);
        DebugPrintf("bt24 action: fan=%d\r\n", motor_target_speed_percent);
        Bt24Reply("OK fan=%ld\r\n", value);
      } else Bt24Reply("ERR fan range -100-100\r\n");
    } else Bt24Reply("ERR fan value\r\n");
    return 1U;
  }
  if ((strcmp(command, "ws next") == 0) || (strcmp(command, "wsnext") == 0)) {
    WS2812_SetMode(&ws2812, (WS2812_Mode_t)(((uint32_t)WS2812_GetMode(&ws2812) + 1U) % WS2812_MODE_COUNT));
    DebugPrintf("bt24 action: ws=%s\r\n", WS2812_GetModeName(WS2812_GetMode(&ws2812)));
    Bt24Reply("OK ws=%s\r\n", WS2812_GetModeName(WS2812_GetMode(&ws2812)));
    return 1U;
  }
  if (strncmp(command, "ws ", 3U) == 0) {
    const char *mode_name = command + 3U;
    if (strcmp(mode_name, "rainbow") == 0) WS2812_SetMode(&ws2812, WS2812_MODE_RAINBOW);
    else if (strcmp(mode_name, "breath") == 0) WS2812_SetMode(&ws2812, WS2812_MODE_BREATH);
    else if (strcmp(mode_name, "chase") == 0) WS2812_SetMode(&ws2812, WS2812_MODE_CHASE);
    else if (strcmp(mode_name, "comet") == 0) WS2812_SetMode(&ws2812, WS2812_MODE_COMET);
    else { Bt24Reply("ERR ws mode\r\n"); return 1U; }
    Bt24Reply("OK ws=%s\r\n", WS2812_GetModeName(WS2812_GetMode(&ws2812)));
    DebugPrintf("bt24 action: ws=%s\r\n", WS2812_GetModeName(WS2812_GetMode(&ws2812)));
    return 1U;
  }
  if ((strcmp(command, "page next") == 0) || (strcmp(command, "pagenext") == 0)) {
    CycleOledPage();
    DebugPrintf("bt24 action: page=%s\r\n", GetOledPageName());
    Bt24Reply("OK page=%s\r\n", GetOledPageName());
    return 1U;
  }
  if ((strcmp(command, "page status") == 0) || (strcmp(command, "pagestatus") == 0)) {
    SetOledPage(OLED_PAGE_STATUS);
    DebugPrintf("bt24 action: page=%s\r\n", GetOledPageName());
    Bt24Reply("OK page=%s\r\n", GetOledPageName());
    return 1U;
  }
  if ((strcmp(command, "page sensor") == 0) || (strcmp(command, "pagesensor") == 0)) {
    SetOledPage(OLED_PAGE_SENSOR);
    DebugPrintf("bt24 action: page=%s\r\n", GetOledPageName());
    Bt24Reply("OK page=%s\r\n", GetOledPageName());
    return 1U;
  }
  if ((strcmp(command, "page bt") == 0) || (strcmp(command, "page bt24") == 0) ||
      (strcmp(command, "pagebt") == 0) || (strcmp(command, "pagebt24") == 0)) {
    SetOledPage(OLED_PAGE_BT24);
    DebugPrintf("bt24 action: page=%s\r\n", GetOledPageName());
    Bt24Reply("OK page=%s\r\n", GetOledPageName());
    return 1U;
  }
  Bt24Reply("ERR unknown cmd\r\n");
  return 1U;
}

static uint8_t ExecuteBt24CommandStream(const char *command_stream)
{
  char command[80];
  size_t stream_len, start_index = 0U;
  uint8_t handled_any = 0U;
  if ((command_stream == NULL) || (*command_stream == '\0')) return 0U;
  stream_len = strlen(command_stream);
  while (start_index < stream_len) {
    int boundary = FindBt24CommandBoundary(command_stream, start_index);
    size_t cmd_len, copy_len;
    while ((start_index < stream_len) && (command_stream[start_index] == ' ')) ++start_index;
    if (start_index >= stream_len) break;
    if (boundary < 0) cmd_len = stream_len - start_index;
    else cmd_len = (size_t)boundary - start_index;
    while ((cmd_len > 0U) && (command_stream[start_index + cmd_len - 1U] == ' ')) --cmd_len;
    if (cmd_len == 0U) {
      if (boundary < 0) break;
      start_index = (size_t)boundary; continue;
    }
    copy_len = cmd_len;
    if (copy_len >= sizeof(command)) copy_len = sizeof(command) - 1U;
    memcpy(command, command_stream + start_index, copy_len);
    command[copy_len] = '\0';
    if (HandleBt24Command(command) != 0U) handled_any = 1U;
    if (boundary < 0) break;
    start_index = (size_t)boundary;
  }
  return handled_any;
}

void ProcessBt24Frame(void)
{
  char command[80];
  uint16_t frame_size;
  if (uart3_rx_frame_ready == 0U) return;
  __disable_irq();
  frame_size = uart3_rx_frame_size;
  uart3_rx_frame_ready = 0U;
  __enable_irq();
  if (frame_size == 0U) return;
  HAL_UART_Transmit(&huart2, (uint8_t *)"\r\nbt24: ", 8, HAL_MAX_DELAY);
  HAL_UART_Transmit(&huart2, uart3_rx_frame, frame_size, HAL_MAX_DELAY);
  HAL_UART_Transmit(&huart2, (uint8_t *)"\r\n", 2, HAL_MAX_DELAY);
  DebugPrintf("bt24 hex: %s\r\n", bt24_last_hex);
  NormalizeBt24Command(uart3_rx_frame, frame_size, command, sizeof(command));
  if (ExecuteBt24CommandStream(command) != 0U)
    UpdateOled();
}

/* Called from ISR context - copy frame and signal cmdTask */
void ProcessBt24FrameISR(uint16_t size)
{
  uint16_t copy_size = size;
  if (copy_size > sizeof(uart3_rx_frame)) copy_size = sizeof(uart3_rx_frame);
  if (uart3_rx_frame_ready != 0U) { ++uart3_rx_overrun_count; return; }
  memcpy(uart3_rx_frame, uart3_rx_buffer, copy_size);
  uart3_rx_frame_size = copy_size;
  uart3_rx_frame_ready = 1U;
  bt24_rx_total_bytes += copy_size;
  UpdateBt24LastText(uart3_rx_frame, copy_size);
  UpdateBt24LastHex(uart3_rx_frame, copy_size);
  /* Signal cmdTask via queue */
  osMessageQueuePut(cmdQueueHandle, uart3_rx_frame, 0, 0);
  /* Restart DMA reception */
  (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart3, uart3_rx_buffer, sizeof(uart3_rx_buffer));
  __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
}

/* ========================== UART ISR Callback ========================== */

void App_UartRxISR(UART_HandleTypeDef *huart, uint16_t size)
{
  if ((huart->Instance == USART2) && (size > 0U)) {
    uint16_t copy_size = size;
    if (copy_size > sizeof(uart2_rx_frame)) copy_size = sizeof(uart2_rx_frame);
    if (uart2_rx_frame_ready != 0U) ++uart2_rx_overrun_count;
    else {
      memcpy(uart2_rx_frame, uart2_rx_buffer, copy_size);
      uart2_rx_frame_size = copy_size;
      uart2_rx_frame_ready = 1U;
    }
    (void)HAL_UARTEx_ReceiveToIdle_IT(&huart2, uart2_rx_buffer, sizeof(uart2_rx_buffer));
  }
  else if ((huart->Instance == USART3) && (size > 0U)) {
    ProcessBt24FrameISR(size);
  }
}

/* ========================== GPIO EXTI ISR Callback ========================== */

void App_GpioExtiISR(uint16_t gpio_pin)
{
  uint32_t now = HAL_GetTick();
  switch (gpio_pin) {
    case GPIO_PIN_10:
      HCSR04_HandleEchoEdge(&hcsr04, HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10));
      break;
    case GPIO_PIN_12:
      if ((now - key1_last_tick) >= BUTTON_DEBOUNCE_MS) {
        key1_last_tick = now;
        osMessageQueuePut(buttonQueueHandle, &gpio_pin, 0, 0);
      }
      break;
    case GPIO_PIN_13:
      if ((now - key2_last_tick) >= BUTTON_DEBOUNCE_MS) {
        key2_last_tick = now;
        osMessageQueuePut(buttonQueueHandle, &gpio_pin, 0, 0);
      }
      break;
    case GPIO_PIN_15:
      osMessageQueuePut(buttonQueueHandle, &gpio_pin, 0, 0);
      break;
    default: break;
  }
}

/* ========================== LED Running Light ========================== */

void LedRunningLight(void)
{
  uint32_t now = HAL_GetTick();
  if ((now - led_last_tick) < LED_RUNNING_STEP_MS) return;
  led_last_tick = now;
  HAL_GPIO_WritePin(LED_R_PORT, LED_R_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_G_PORT, LED_G_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_B_PORT, LED_B_PIN, GPIO_PIN_RESET);
  switch (led_step) {
    case 0: HAL_GPIO_WritePin(LED_R_PORT, LED_R_PIN, GPIO_PIN_SET); break;
    case 1: HAL_GPIO_WritePin(LED_G_PORT, LED_G_PIN, GPIO_PIN_SET); break;
    case 2: HAL_GPIO_WritePin(LED_B_PORT, LED_B_PIN, GPIO_PIN_SET); break;
    default: break;
  }
  led_step = (led_step + 1U) % 3U;
}
