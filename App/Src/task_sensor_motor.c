#include "task_sensor_motor.h"
#include "app_common.h"
#include "cmsis_os.h"
#include "main.h"
#include "tim.h"
#include "gpio.h"

#define BUTTON_EVENT_MASK_KEY1  0x01U
#define BUTTON_EVENT_MASK_KEY2  0x02U
#define BUTTON_EVENT_MASK_ENC   0x04U

void SensorMotorTaskBody(void)
{
  App_Init();

  uint32_t last_status_tick = 0;
  uint32_t last_i2c_scan_tick = 0;
  uint32_t last_aht20_tick = 0;
  uint32_t last_button_tick = 0;

  for (;;)
  {
    uint32_t now = HAL_GetTick();

    /* Poll button queue */
    {
      uint16_t pin;
      while (osMessageQueueGet(buttonQueueHandle, &pin, NULL, 0) == osOK)
      {
        if (pin == GPIO_PIN_12) button_event_mask |= BUTTON_EVENT_MASK_KEY1;
        else if (pin == GPIO_PIN_13) button_event_mask |= BUTTON_EVENT_MASK_KEY2;
        else if (pin == GPIO_PIN_15) button_event_mask |= BUTTON_EVENT_MASK_ENC;
      }
    }

    /* Core per-iteration processing */
    SampleAdc(&ntc_raw_last);
    UpdateNtc(ntc_raw_last);
    UpdateOutputs();
    ProcessDebugUartFrame();
    LedRunningLight();

    /* Periodic: status + OLED (500ms) */
    if ((now - last_status_tick) >= STATUS_PERIOD_MS) {
      last_status_tick = now;
      ReportStatus();
    }

    /* Periodic: I2C scan (3s) */
    if ((now - last_i2c_scan_tick) >= I2C_SCAN_PERIOD_MS) {
      last_i2c_scan_tick = now;
      ScanI2cBus();
    }

    /* Periodic: AHT20 read (2s) — acquire I2C mutex */
    if ((now - last_aht20_tick) >= AHT20_PERIOD_MS) {
      last_aht20_tick = now;
      osMutexAcquire(i2c1MutexHandle, osWaitForever);
      UpdateAht20();
      osMutexRelease(i2c1MutexHandle);
    }

    /* Button debounce & handling */
    if ((button_event_mask != 0U) && ((now - last_button_tick) >= BUTTON_DEBOUNCE_MS)) {
      last_button_tick = now;
      if ((button_event_mask & BUTTON_EVENT_MASK_KEY1) != 0U) {
        WS2812_SetMode(&ws2812, (WS2812_Mode_t)(((uint32_t)WS2812_GetMode(&ws2812) + 1U) % WS2812_MODE_COUNT));
        DebugPrintf("WS2812 mode switched: %s\r\n", WS2812_GetModeName(WS2812_GetMode(&ws2812)));
      }
      if ((button_event_mask & BUTTON_EVENT_MASK_KEY2) != 0U) {
        CycleOledPage();
        DebugPrintf("OLED page switched: %s\r\n", GetOledPageName());
      }
      if ((button_event_mask & BUTTON_EVENT_MASK_ENC) != 0U) {
        SetFanSpeedPercent(0);
        encoder_last_count = (int16_t)__HAL_TIM_GET_COUNTER(&htim1);
        DebugPrintf("fan stop: %s %d%%\r\n",
                    DRV8833_GetModeName(DRV8833_GetMode(&motor)),
                    DRV8833_GetSpeed(&motor));
      }
      button_event_mask = 0U;
    }

    /* UART overflow warnings */
    if (uart2_rx_overrun_count != 0U) {
      DebugPrintf("uart2 rx overrun count=%lu\r\n", uart2_rx_overrun_count);
      uart2_rx_overrun_count = 0U;
    }
    if (uart3_rx_overrun_count != 0U) {
      DebugPrintf("bt24 rx overrun count=%lu\r\n", uart3_rx_overrun_count);
      uart3_rx_overrun_count = 0U;
    }

    osDelay(10);
  }
}
