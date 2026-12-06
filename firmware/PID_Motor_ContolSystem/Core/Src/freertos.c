/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "queue.h"
#include "uart_protocol.h"
#include "uart_transport.h"
#include "uart_service.h"
#include <string.h>
#include "motor_model.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  uint16_t length;
  uint8_t data[UART_PROTOCOL_MAX_FRAME];
} UartTxFrame;

/* 整数累计周期数，采满后一次性换算微秒，避免逐轮浮点统计。 */
typedef struct
{
  uint32_t clock_hz;
  uint32_t expected_period_cycles;
  uint32_t target_samples;
  uint32_t sample_count;
  uint32_t period_count;
  uint32_t running_samples;
  uint32_t stopped_samples;
  uint32_t fault_samples;
  uint32_t period_min_cycles;
  uint32_t period_max_cycles;
  uint32_t execution_min_cycles;
  uint32_t execution_max_cycles;
  uint32_t jitter_max_cycles;
  uint32_t execution_overrun_count;
  uint64_t period_total_cycles;
  uint64_t execution_total_cycles;
  float period_min_us;
  float period_max_us;
  float period_mean_us;
  float execution_min_us;
  float execution_max_us;
  float execution_mean_us;
  float jitter_max_us;
  bool ready;
} ControlTimingStats;

/* 任务栈与 FreeRTOS 堆使用观测；仅在 DWT 窗口外更新，供暂停调试读取。 */
typedef struct
{
  uint32_t update_count;
  uint32_t heap_total_bytes;
  uint32_t heap_free_bytes;
  uint32_t heap_min_ever_free_bytes;
  uint32_t heap_max_used_bytes;
  uint32_t control_stack_total_bytes;
  uint32_t control_stack_min_free_bytes;
  uint32_t control_stack_max_used_bytes;
  uint32_t uart_tx_stack_total_bytes;
  uint32_t uart_tx_stack_min_free_bytes;
  uint32_t uart_tx_stack_max_used_bytes;
} SystemResourceStats;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CONTROL_PERIOD_MS 10u
#define CONTROL_TIMING_SAMPLE_COUNT 6000u
#define RESOURCE_SAMPLE_INTERVAL_CYCLES 50u

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static QueueHandle_t tx_queue = NULL;
static uint32_t tx_failure_count = 0;
/* 仅 ControlTask 写入；ready 后冻结，供暂停后的调试器读取。 */
static volatile ControlTimingStats control_timing;
static volatile SystemResourceStats system_resources;
static uint32_t timing_previous_start = 0u;
static bool timing_has_previous_start = false;
/* USER CODE END Variables */
/* Definitions for UartTxTask */
osThreadId_t UartTxTaskHandle;
const osThreadAttr_t UartTxTask_attributes = {
  .name = "UartTxTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for ControlTask */
osThreadId_t ControlTaskHandle;
const osThreadAttr_t ControlTask_attributes = {
  .name = "ControlTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static bool control_timing_init(void);
static void control_timing_record(uint32_t start_cycles, uint32_t end_cycles, MotionState state);
static void system_resources_sample(void);

/* USER CODE END FunctionPrototypes */

void StartUartTxTask(void *argument);
void StartControlTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  tx_queue = xQueueCreate(4, sizeof(UartTxFrame));
  if (tx_queue == NULL)
  {
    Error_Handler();
  }
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of UartTxTask */
  UartTxTaskHandle = osThreadNew(StartUartTxTask, NULL, &UartTxTask_attributes);

  /* creation of ControlTask */
  ControlTaskHandle = osThreadNew(StartControlTask, NULL, &ControlTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* 创建失败时停止初始化，避免只启动部分通信链路。 */
  if (UartTxTaskHandle == NULL || ControlTaskHandle == NULL)
  {
    Error_Handler();
  }
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartUartTxTask */
/**
  * @brief  Function implementing the UartTxTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartUartTxTask */
void StartUartTxTask(void *argument)
{
  /* USER CODE BEGIN StartUartTxTask */
  /* Infinite loop */
  UartTxFrame frame;
  for(;;)
  {
    BaseType_t received = xQueueReceive(tx_queue, &frame, portMAX_DELAY);
    if (received != pdTRUE)
    {
      continue;
    }
    if (frame.length == 0 || frame.length > UART_PROTOCOL_MAX_FRAME)
    {
      tx_failure_count++;
      continue;
    }
    if (uart_transport_send(frame.data, frame.length) != true)
    {
      tx_failure_count++;
      continue;
    }
  }
  /* USER CODE END StartUartTxTask */
}

/* USER CODE BEGIN Header_StartControlTask */
/**
* @brief Function implementing the ControlTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartControlTask */
void StartControlTask(void *argument)
{
  /* USER CODE BEGIN StartControlTask */
  /* Infinite loop */
  PositionControllerConfig config = {
    .kp_position_per_s = 0.5f,
    .kp_speed = 2.0f,
    .ki_speed = 8.0f,
    .speeed_limit_rad_s = 0.8f,
    .voltage_limit_v = 6.0f,
    .dt_s = MOTOR_MODEL_DT_S
  };

  MotionApp app = {0};
  UartService service = {0};
  if (!motion_app_init(&app, &config) || !uart_service_init(&service, 5000u) || !uart_transport_start())
  {
    Error_Handler();
  }
  UartCommandContext context = {
    .measured_position_rad = 0.0f,
    .measured_speed_rad_s = 0.0f,
    .communication_ok = false,
    .max_abs_position_mrad = 10000
  };
  /* 全局计数器只初始化一次，循环内不能清零。 */
  if (!control_timing_init())
  {
    Error_Handler();
  }
  TickType_t last_wake = xTaskGetTickCount();
  MotorModel model = {0};
  uint32_t resource_sample_divider = 0u;
  for(;;)
  {
    uint32_t start_cycles = DWT->CYCCNT;
    uint32_t now_ms = (uint32_t)xTaskGetTickCount();
    bool communication_ok = comm_watchdog_is_healthy(&service.watchdog, now_ms);
    if (app.state == MOTION_RUNNING && !communication_ok)
    {
      motion_app_step(&app, model.position_rad, model.speed_rad_s, false);
    }
    context.measured_position_rad = model.position_rad;
    context.measured_speed_rad_s = model.speed_rad_s;
    for (size_t i = 0; i < 128u; i++)
    {
      if (uxQueueSpacesAvailable(tx_queue) == 0)
      {
        break;
      }
      uint8_t byte;
      if (uart_transport_read(&byte, 1) == 0)
      {
        break;
      }
      uint8_t tx_data[UART_PROTOCOL_MAX_FRAME];
      size_t written = 0;
      UartServiceResult result = uart_service_receive_byte(&service, &app, byte, (uint32_t)xTaskGetTickCount(), &context, tx_data, sizeof tx_data, &written);
      if (result == UART_SERVICE_NO_REPLY)
      {
        continue;
      }
      if (result == UART_SERVICE_ERROR)
      {
        Error_Handler();
      }
      if (result == UART_SERVICE_REPLY_READY)
      {
        /* 在转换长度和复制前确认应答没有超出帧缓存。 */
        if (written == 0 || written > UART_PROTOCOL_MAX_FRAME)
        {
          Error_Handler();
        }
        UartTxFrame frame = {0};
        frame.length = (uint16_t)written;
        memcpy(frame.data, tx_data, written);
        if (xQueueSend(tx_queue, &frame, 0) != pdPASS)
        {
          Error_Handler();
        }
      }
    }
    /* 有效请求可能刚刷新保活，控制前重新查询。 */
    now_ms = (uint32_t)xTaskGetTickCount();
    communication_ok = comm_watchdog_is_healthy(&service.watchdog, now_ms);
    motion_app_step(&app, model.position_rad, model.speed_rad_s, communication_ok);
    if (!motor_model_step(&model, app.voltage_applied_v, 0.0f))
    {
      Error_Handler();
    }
    /* B 点在等待之前；本次处理耗时不包含后面的统计代码。 */
    uint32_t end_cycles = DWT->CYCCNT;
    bool timing_was_ready = control_timing.ready;
    control_timing_record(start_cycles, end_cycles, app.state);
    /* 栈高水位扫描放在 A-B 窗口之外，避免污染控制处理耗时；采满冻结当拍补采一次。 */
    if (resource_sample_divider == 0u || (!timing_was_ready && control_timing.ready))
    {
      system_resources_sample();
    }
    resource_sample_divider++;
    if (resource_sample_divider >= RESOURCE_SAMPLE_INTERVAL_CYCLES)
    {
      resource_sample_divider = 0u;
    }
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
  }
  /* USER CODE END StartControlTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
/* 输入：无。输出：DWT 已启用且计数增长时返回 true。 */
static bool control_timing_init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  if ((DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) != 0u || SystemCoreClock == 0u)
  {
    return false;
  }
  DWT->CTRL &= ~DWT_CTRL_CYCCNTENA_Msk;
  DWT->CYCCNT = 0u;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  __DSB();
  __ISB();
  uint32_t before = DWT->CYCCNT;
  __NOP();
  __NOP();
  __NOP();
  __NOP();
  if (DWT->CYCCNT == before)
  {
    return false;
  }
  control_timing = (ControlTimingStats){
    .clock_hz = SystemCoreClock,
    .expected_period_cycles = (uint32_t)(((uint64_t)SystemCoreClock * CONTROL_PERIOD_MS) / 1000u),
    .target_samples = CONTROL_TIMING_SAMPLE_COUNT,
    .period_min_cycles = UINT32_MAX,
    .execution_min_cycles = UINT32_MAX
  };
  timing_previous_start = 0u;
  timing_has_previous_start = false;
  return true;
}

/* 输入：本轮 A/B 计数及状态。输出：更新统计；采满后冻结并置 ready。 */
static void control_timing_record(uint32_t start_cycles, uint32_t end_cycles, MotionState state)
{
  if (control_timing.ready)
  {
    return;
  }

  /* 无符号减法支持跨一次回绕，相邻读数间隔须小于完整计数范围。
     shortcut: 仅用于固定主频且不进入低功耗的本工程；睡眠/变频后改用独立定时器。 */
  uint32_t execution = end_cycles - start_cycles;
  if (execution < control_timing.execution_min_cycles)
  {
    control_timing.execution_min_cycles = execution;
  }
  if (execution > control_timing.execution_max_cycles)
  {
    control_timing.execution_max_cycles = execution;
  }
  control_timing.execution_total_cycles += execution;
  if (execution >= control_timing.expected_period_cycles)
  {
    /* A 到 B 达到周期预算的次数，不是完整的调度截止期检查。 */
    control_timing.execution_overrun_count++;
  }

  if (timing_has_previous_start)
  {
    uint32_t period = start_cycles - timing_previous_start;
    uint32_t expected = control_timing.expected_period_cycles;
    uint32_t jitter = period >= expected ? period - expected : expected - period;
    if (period < control_timing.period_min_cycles)
    {
      control_timing.period_min_cycles = period;
    }
    if (period > control_timing.period_max_cycles)
    {
      control_timing.period_max_cycles = period;
    }
    if (jitter > control_timing.jitter_max_cycles)
    {
      control_timing.jitter_max_cycles = jitter;
    }
    control_timing.period_total_cycles += period;
    control_timing.period_count++;
  }
  timing_previous_start = start_cycles;
  timing_has_previous_start = true;
  control_timing.sample_count++;
  if (state == MOTION_RUNNING)
  {
    control_timing.running_samples++;
  }
  else if (state == MOTION_STOPPED)
  {
    control_timing.stopped_samples++;
  }
  else
  {
    control_timing.fault_samples++;
  }

  if (control_timing.sample_count >= control_timing.target_samples)
  {
    float us_per_cycle = 1000000.0f / (float)control_timing.clock_hz;
    control_timing.execution_min_us = (float)control_timing.execution_min_cycles * us_per_cycle;
    control_timing.execution_max_us = (float)control_timing.execution_max_cycles * us_per_cycle;
    control_timing.execution_mean_us = ((float)control_timing.execution_total_cycles / (float)control_timing.sample_count) * us_per_cycle;
    if (control_timing.period_count != 0u)
    {
      control_timing.period_min_us = (float)control_timing.period_min_cycles * us_per_cycle;
      control_timing.period_max_us = (float)control_timing.period_max_cycles * us_per_cycle;
      control_timing.period_mean_us = ((float)control_timing.period_total_cycles / (float)control_timing.period_count) * us_per_cycle;
    }
    control_timing.jitter_max_us = (float)control_timing.jitter_max_cycles * us_per_cycle;
    /* 摘要写完再发布标志；不提供运行中的跨任务一致快照。 */
    __DMB();
    control_timing.ready = true;
  }
}

/* 输入：无。输出：更新 FreeRTOS 堆余量与两个业务任务的栈高水位（字节）。 */
static void system_resources_sample(void)
{
  uint32_t heap_total = (uint32_t)configTOTAL_HEAP_SIZE;
  uint32_t heap_free = (uint32_t)xPortGetFreeHeapSize();
  uint32_t heap_min_ever = (uint32_t)xPortGetMinimumEverFreeHeapSize();

  uint32_t control_total = (uint32_t)ControlTask_attributes.stack_size;
  uint32_t control_free = 0u;
  if (ControlTaskHandle != NULL)
  {
    control_free = (uint32_t)uxTaskGetStackHighWaterMark((TaskHandle_t)ControlTaskHandle) * (uint32_t)sizeof(StackType_t);
  }

  uint32_t uart_tx_total = (uint32_t)UartTxTask_attributes.stack_size;
  uint32_t uart_tx_free = 0u;
  if (UartTxTaskHandle != NULL)
  {
    uart_tx_free = (uint32_t)uxTaskGetStackHighWaterMark((TaskHandle_t)UartTxTaskHandle) * (uint32_t)sizeof(StackType_t);
  }

  system_resources.heap_total_bytes = heap_total;
  system_resources.heap_free_bytes = heap_free;
  system_resources.heap_min_ever_free_bytes = heap_min_ever;
  system_resources.heap_max_used_bytes = heap_total >= heap_min_ever ? heap_total - heap_min_ever : 0u;

  system_resources.control_stack_total_bytes = control_total;
  system_resources.control_stack_min_free_bytes = control_free;
  system_resources.control_stack_max_used_bytes = control_total >= control_free ? control_total - control_free : 0u;

  system_resources.uart_tx_stack_total_bytes = uart_tx_total;
  system_resources.uart_tx_stack_min_free_bytes = uart_tx_free;
  system_resources.uart_tx_stack_max_used_bytes = uart_tx_total >= uart_tx_free ? uart_tx_total - uart_tx_free : 0u;

  __DMB();
  system_resources.update_count++;
}

/* USER CODE END Application */

