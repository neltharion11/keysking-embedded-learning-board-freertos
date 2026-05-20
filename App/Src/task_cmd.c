#include "task_cmd.h"
#include "app_common.h"
#include "cmsis_os.h"

void CmdTaskBody(void)
{
  uint8_t buf[64];

  for (;;)
  {
    osStatus_t status = osMessageQueueGet(cmdQueueHandle, buf, NULL, osWaitForever);
    if (status == osOK)
    {
      ProcessBt24Frame();
    }
  }
}
