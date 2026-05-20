#ifndef APP_COMMON_H
#define APP_COMMON_H

#include "stm32f1xx_hal.h"
#include "cmsis_os.h"

/* BSP drivers */
#include "ch1116.h"
#include "aht20.h"
#include "dx_bt24.h"
#include "drv8833.h"
#include "hcsr04.h"
#include "ntc.h"
#include "ws2812.h"

#include <stdarg.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

/* ============================== Enums / Constants ========================== */

typedef enum {
  OLED_PAGE_STATUS = 0,
  OLED_PAGE_SENSOR = 1,
  OLED_PAGE_BT24   = 2
} OledPage_t;

#define UART2_RX_BUFFER_SIZE      256U
#define UART3_RX_BUFFER_SIZE      256U
#define BT24_OLED_TEXT_SIZE       20U
#define BT24_HEX_TEXT_SIZE        20U
#define STATUS_PERIOD_MS          500U
#define I2C_SCAN_PERIOD_MS        3000U
#define AHT20_PERIOD_MS           2000U
#define BUTTON_DEBOUNCE_MS        150U
#define MOTOR_SPEED_STEP_PERCENT  5
#define FAN_START_BOOST_PERCENT   100
#define FAN_START_BOOST_MS        300U
#define WS2812_PIXEL_COUNT        10U
#define WS2812_UPDATE_MS          25U
#define LED_R_PORT                GPIOB
#define LED_R_PIN                 GPIO_PIN_0
#define LED_G_PORT                GPIOA
#define LED_G_PIN                 GPIO_PIN_6
#define LED_B_PORT                GPIOA
#define LED_B_PIN                 GPIO_PIN_7
#define LED_RUNNING_STEP_MS       500U

/* ========================== IPC Handles (from freertos.c) ================== */
extern osMessageQueueId_t cmdQueueHandle;
extern osMessageQueueId_t buttonQueueHandle;
extern osMutexId_t i2c1MutexHandle;
extern osSemaphoreId_t uart3TxSemHandle;

/* ========================== Shared State ================================== */

/* UART receive buffers */
extern uint8_t  uart2_rx_buffer[UART2_RX_BUFFER_SIZE];
extern uint8_t  uart2_rx_frame[UART2_RX_BUFFER_SIZE];
extern volatile uint16_t uart2_rx_frame_size;
extern volatile uint8_t  uart2_rx_frame_ready;
extern volatile uint32_t uart2_rx_overrun_count;

extern uint8_t  uart3_rx_buffer[UART3_RX_BUFFER_SIZE];
extern uint8_t  uart3_rx_frame[UART3_RX_BUFFER_SIZE];
extern volatile uint16_t uart3_rx_frame_size;
extern volatile uint8_t  uart3_rx_frame_ready;
extern volatile uint32_t uart3_rx_overrun_count;

/* I2C scan */
extern uint8_t  i2c_devices[16];
extern uint8_t  i2c_device_count;

/* Button */
extern uint32_t key1_last_tick;
extern uint32_t key2_last_tick;
extern volatile uint8_t button_event_mask;

/* OLED */
extern OledPage_t oled_page;
extern CH1116_HandleTypeDef oled;
extern uint8_t oled_ready;

/* AHT20 */
extern AHT20_HandleTypeDef aht20;
extern AHT20_Data_t aht20_data;
extern uint8_t aht20_ready;

/* BT24 */
extern DX_BT24_HandleTypeDef bt24;

/* Motor */
extern DRV8833_HandleTypeDef motor;

/* HC-SR04 */
extern HCSR04_HandleTypeDef hcsr04;

/* NTC */
extern NTC_HandleTypeDef ntc;
extern NTC_Data_t ntc_data;
extern uint8_t ntc_ready;
extern uint16_t ntc_raw_last;

/* WS2812 */
extern WS2812_HandleTypeDef ws2812;

/* Encoder & motor speed */
extern int16_t encoder_last_count;
extern int16_t motor_target_speed_percent;
extern uint32_t motor_boost_until_tick;

/* BT24 stats */
extern uint32_t bt24_rx_total_bytes;
extern uint32_t bt24_tx_total_bytes;
extern char     bt24_last_text[BT24_OLED_TEXT_SIZE];
extern char     bt24_last_hex[BT24_HEX_TEXT_SIZE];

/* LED running light */
extern uint32_t led_last_tick;
extern uint8_t  led_step;

/* ========================== Function Declarations ========================= */

/* Init */
void App_Init(void);

/* Shared utilities */
uint32_t TriangleWave(uint32_t tick, uint32_t period_ms, uint32_t amplitude);
uint32_t SmoothLevel(uint32_t linear_level, uint32_t amplitude);
void     ColorWheel(uint32_t hue, uint8_t *red, uint8_t *green, uint8_t *blue);

/* Debug */
void DebugPrint(const char *text);
void DebugPrintf(const char *fmt, ...);

/* OLED */
void UpdateOled(void);
const char *GetOledPageName(void);
void CycleOledPage(void);
void SetOledPage(OledPage_t page);

/* BT24 helpers */
HAL_StatusTypeDef Bt24SendString(const char *text);
void Bt24Reply(const char *fmt, ...);
const char *GetBt24RoleName(const DX_BT24_HandleTypeDef *bt24_handle);
const char *GetBt24LinkName(void);
const char *GetBt24WorkName(void);
void UpdateBt24LastText(const uint8_t *data, uint16_t size);
void UpdateBt24LastHex(const uint8_t *data, uint16_t size);

/* Command processing (called from cmdTask) */
void ProcessBt24Frame(void);
void ProcessBt24FrameISR(uint16_t size);

/* Sensor / Motor / WS2812 (called from sensorMotorTask) */
void UpdateOutputs(void);
void UpdateMotorControl(void);
void UpdateUltrasonic(void);
void UpdateWs2812(void);
void ScanI2cBus(void);
void UpdateAht20(void);
void UpdateNtc(uint16_t ntc_raw);
void ReportStatus(void);
void ProcessDebugUartFrame(void);
void LedRunningLight(void);
void SampleAdc(uint16_t *ntc_raw);
void SetFanSpeedPercent(int16_t speed_percent);
void StartPeripherals(void);
void StartDebugUartReception(void);
void ConfigureNtcAdcSingleChannel(void);

/* UART ISR callback (from main.c) */
void App_UartRxISR(UART_HandleTypeDef *huart, uint16_t size);

/* GPIO EXTI callback (from main.c) */
void App_GpioExtiISR(uint16_t gpio_pin);

#endif /* APP_COMMON_H */
