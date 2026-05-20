#include "task_display.h"
#include "app_common.h"
#include "cmsis_os.h"

void DisplayTaskBody(void)
{
  for (;;)
  {
    osMutexAcquire(i2c1MutexHandle, osWaitForever);
    UpdateOled();
    osMutexRelease(i2c1MutexHandle);
    osDelay(200);
  }
}
