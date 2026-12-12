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
#include <stdio.h>
#include "gpio.h"
#include "uart_engine.h"
#include "protocol.h"
#include "mpu6050.h"
#include "attitude.h"
#include "flight_ctrl.h"
#include "blackbox.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
  uint32_t free_heap_bytes;
  uint32_t stack_free_imu;
  uint32_t stack_free_parser;
  uint32_t stack_free_heartbeat;
  uint32_t stack_free_monitor;
  uint32_t stack_free_blackbox;
  uint32_t imu_loop_us;
  uint32_t imu_loop_max_us;
  float    roll_filt_deg;
  float    pitch_filt_deg;
  uart_engine_stats_t uart;
  protocol_stats_t    proto;
  mpu6050_status_t    imu;
  ctrl_status_t       ctrl;
  blackbox_stats_t    bb;
} sys_monitor_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static TaskHandle_t s_h_imu       = NULL;
static TaskHandle_t s_h_parser    = NULL;
static TaskHandle_t s_h_heartbeat = NULL;
static TaskHandle_t s_h_monitor   = NULL;
static TaskHandle_t s_h_blackbox  = NULL;
static attitude_state_t s_att;

/* 可在 VS Code GDB / Live Watch 中实时观察的系统体检快照 */
volatile sys_monitor_t g_sys_monitor = {0};
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void Task_ImuCtrl(void *pvParameters);
static void Task_UartParser(void *pvParameters);
static void Task_LedHeartbeat(void *pvParameters);
static void Task_Monitor(void *pvParameters);
static void Task_Blackbox(void *pvParameters);
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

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
  /* uart_engine 内部已自管 TX Mutex */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* 后续云台遥测/控制模块按需添加队列 */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* 创建 5 个不同优先级任务（数字越大优先级越高，按实测栈高水位精确配额） */
  xTaskCreate(Task_ImuCtrl,      "ImuCtrl",  256, NULL, tskIDLE_PRIORITY + 4, &s_h_imu);
  xTaskCreate(Task_UartParser,   "Parser",   256, NULL, tskIDLE_PRIORITY + 3, &s_h_parser);
  xTaskCreate(Task_LedHeartbeat, "LedBeat",   96, NULL, tskIDLE_PRIORITY + 2, &s_h_heartbeat);
  xTaskCreate(Task_Blackbox,     "Blackbox", 144, NULL, tskIDLE_PRIORITY + 1, &s_h_blackbox);
  xTaskCreate(Task_Monitor,      "Monitor",  128, NULL, tskIDLE_PRIORITY + 1, &s_h_monitor);

  /* 初始化板载 RGB 灯、串级 PID 飞控状态机、异步黑匣子与串口双 DMA 引擎 */
  app_rgb_gpio_init();
  flight_ctrl_init();
  blackbox_init(s_h_blackbox);
  uart_engine_init(s_h_parser);
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
static void dwt_cycle_counter_init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/* 将 float 格式化为 2 位小数整数对 (避免 newlib-nano -u _printf_float 占用 6KB Flash) */
static int fmt_f2(char *dst, float v)
{
  int32_t c = (int32_t)(v >= 0.0f ? (v * 100.0f + 0.5f) : (v * 100.0f - 0.5f));
  int neg = (c < 0);
  if (neg) {
    c = -c;
  }
  return sprintf(dst, "%s%ld.%02ld", neg ? "-" : "", (long)(c / 100), (long)(c % 100));
}

/* [最高优先级 +4] 200Hz 实时姿态采集、零偏校准、互补滤波与 VOFA+ 遥测任务 */
static void Task_ImuCtrl(void *pvParameters)
{
  (void)pvParameters;
  uint8_t who = 0U;
  char line[128];
  mpu6050_raw_t raw;
  uint32_t tx_div = 0U;

  dwt_cycle_counter_init();
  attitude_init(&s_att, 0.98f);

  /* 上电略等传感器稳定后再 I2C 握手 */
  vTaskDelay(pdMS_TO_TICKS(100));

  bool ok = mpu6050_init(&who);
  uint32_t consecutive_i2c_errs = ok ? 0U : 5U;
  if (!ok) {
    flight_ctrl_trip_fault(FC_FAULT_IMU_OFFLINE);
  }
  TickType_t last_wake = xTaskGetTickCount();

  for (;;) {
    if (!ok) {
      vTaskDelay(pdMS_TO_TICKS(500));
      ok = mpu6050_init(&who);
      if (ok) {
        consecutive_i2c_errs = 0U;
        attitude_init(&s_att, 0.98f);
      }
      last_wake = xTaskGetTickCount();
      continue;
    }

    /* HIL 模式下跳过物理 I2C1 轮询，仅保留 200Hz Failsafe 断链守护，避免抢占 HIL 控制计算 */
    if (flight_ctrl_get_mode() == CTRL_MODE_HIL_SIM) {
      flight_ctrl_failsafe_check();
      vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(5));
      continue;
    }

    uint32_t cyc_start = DWT->CYCCNT;
    bool read_ok = mpu6050_read_raw(&raw);
    bool att_ready = false;
    if (read_ok) {
      consecutive_i2c_errs = 0U;
      att_ready = attitude_update(&s_att, &raw, 0.005f);
    } else {
      consecutive_i2c_errs++;
    }
    uint32_t loop_us = (DWT->CYCCNT - cyc_start) / 72U;

    g_sys_monitor.imu_loop_us = loop_us;
    if (loop_us > g_sys_monitor.imu_loop_max_us) {
      g_sys_monitor.imu_loop_max_us = loop_us;
    }

    if (att_ready) {
      flight_ctrl_notify_calibrated();
      /* 主姿态估计器切换为展开标量化二状态 1D 卡尔曼滤波 (s_att.roll_kf / pitch_kf) */
      flight_ctrl_check_real_imu_safety(s_att.roll_kf, s_att.pitch_kf, consecutive_i2c_errs);

      g_sys_monitor.roll_filt_deg  = s_att.roll_kf;
      g_sys_monitor.pitch_filt_deg = s_att.pitch_kf;

      /* REAL_IMU 模式下将 200Hz 二状态卡尔曼姿态零阻塞压入黑匣子 RAM 缓冲 */
      if (flight_ctrl_get_mode() == CTRL_MODE_REAL_IMU) {
        uint16_t bb_flags = (flight_ctrl_get_state() == FC_STATE_FAILSAFE) ? BB_FLAG_FAILSAFE : 0U;
        blackbox_push(0.0f, s_att.pitch_kf, s_att.gy_dps, 0.0f, (uint16_t)loop_us, bb_flags);
      }

      /* 仅在 REAL_IMU 模式下，50Hz 输出 VOFA+ FireWater 波形:
       * roll_acc, roll_comp, roll_kf, pitch_acc, pitch_comp, pitch_kf */
      if (flight_ctrl_get_mode() == CTRL_MODE_REAL_IMU && ++tx_div >= 4U) {
        tx_div = 0U;
        char *p = line;
        p += fmt_f2(p, s_att.roll_acc);   *p++ = ',';
        p += fmt_f2(p, s_att.roll_filt);  *p++ = ',';
        p += fmt_f2(p, s_att.roll_kf);    *p++ = ',';
        p += fmt_f2(p, s_att.pitch_acc);  *p++ = ',';
        p += fmt_f2(p, s_att.pitch_filt); *p++ = ',';
        p += fmt_f2(p, s_att.pitch_kf);   *p++ = '\n';
        *p = '\0';

        uart_engine_send_dma((const uint8_t *)line, (uint32_t)(p - line), pdMS_TO_TICKS(10));
      }
    } else if (!read_ok) {
      flight_ctrl_check_real_imu_safety(0.0f, 0.0f, consecutive_i2c_errs);
    }

    /* 200Hz 周期性监控 HIL 通信断链超时保护 (Failsafe) */
    flight_ctrl_failsafe_check();

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(5));
  }
}

/* [高优先级 +3] 串口协议解析任务：平时阻塞睡觉 (0% CPU)，DMA+IDLE 通知一到立刻抢占解包 */
static void Task_UartParser(void *pvParameters)
{
  (void)pvParameters;

  for (;;) {
    /* 等待 DMA+IDLE 中断里的 vTaskNotifyGiveFromISR 唤醒 */
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    /* 用 rb_peek + rb_read 解包所有完整协议帧并校验 CRC16 */
    protocol_process_rx();
  }
}

/* [中优先级 +2] 工业飞控状态 RGB 灯语任务 (20Hz / 50ms 刷新，全程零蜂鸣器静音)：
 *   CALIBRATING -> 蓝灯 (PA6) 5Hz 快闪
 *   DISARMED    -> 绿灯 (PA7) 1Hz 慢闪
 *   ARMED       -> 绿灯 (PA7) 常亮
 *   FAILSAFE    -> 红灯 (PB0) 5Hz 快闪告警 */
static void Task_LedHeartbeat(void *pvParameters)
{
  (void)pvParameters;
  TickType_t last_wake = xTaskGetTickCount();
  uint32_t tick_50ms = 0U;

  for (;;) {
    fc_state_t st = flight_ctrl_get_state();
    GPIO_PinState blue  = GPIO_PIN_RESET;
    GPIO_PinState green = GPIO_PIN_RESET;
    GPIO_PinState red   = GPIO_PIN_RESET;

    switch (st) {
      case FC_STATE_CALIBRATING:
        blue = ((tick_50ms % 4U) < 2U) ? GPIO_PIN_SET : GPIO_PIN_RESET;  /* 100ms ON / 100ms OFF (5Hz) */
        break;
      case FC_STATE_DISARMED:
        green = ((tick_50ms % 20U) < 10U) ? GPIO_PIN_SET : GPIO_PIN_RESET; /* 500ms ON / 500ms OFF (1Hz) */
        break;
      case FC_STATE_ARMED:
        green = GPIO_PIN_SET; /* Solid Green */
        break;
      case FC_STATE_FAILSAFE:
      default:
        red = ((tick_50ms % 4U) < 2U) ? GPIO_PIN_SET : GPIO_PIN_RESET;   /* 100ms ON / 100ms OFF (5Hz) */
        break;
    }

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, blue);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, green);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, red);

    tick_50ms++;
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(50));
  }
}

/* [低优先级 +1] 异步黑匣子落盘任务：仅在后台将 256B 页批量刷入 W25Q64，绝不阻塞高优控制环 */
static void Task_Blackbox(void *pvParameters)
{
  (void)pvParameters;

  /* 延迟 150ms 等待电源稳定后探测 W25Q64 JEDEC ID（未接线时优雅待命不卡死） */
  vTaskDelay(pdMS_TO_TICKS(150));
  (void)blackbox_hw_probe();

  for (;;) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(200));
    blackbox_flush_task_step();
  }
}

/* [低优先级 +1] 系统体检任务：定期刷新 RAM 堆/栈水位与串口 0 丢包统计 */
static void Task_Monitor(void *pvParameters)
{
  (void)pvParameters;
  uart_engine_stats_t stats;
  protocol_stats_t    pstats;

  for (;;) {
    uart_engine_get_stats(&stats);
    protocol_get_stats(&pstats);
    mpu6050_status_t istats;
    mpu6050_get_status(&istats);
    ctrl_status_t cstats;
    flight_ctrl_get_status(&cstats);
    blackbox_stats_t bstats;
    blackbox_get_stats(&bstats);
    g_sys_monitor.free_heap_bytes      = (uint32_t)xPortGetFreeHeapSize();
    g_sys_monitor.stack_free_imu       = (uint32_t)uxTaskGetStackHighWaterMark(s_h_imu);
    g_sys_monitor.stack_free_parser    = (uint32_t)uxTaskGetStackHighWaterMark(s_h_parser);
    g_sys_monitor.stack_free_heartbeat = (uint32_t)uxTaskGetStackHighWaterMark(s_h_heartbeat);
    g_sys_monitor.stack_free_monitor   = (uint32_t)uxTaskGetStackHighWaterMark(s_h_monitor);
    g_sys_monitor.stack_free_blackbox  = (uint32_t)uxTaskGetStackHighWaterMark(s_h_blackbox);
    g_sys_monitor.uart                 = stats;
    g_sys_monitor.proto                = pstats;
    g_sys_monitor.imu                  = istats;
    g_sys_monitor.ctrl                 = cstats;
    g_sys_monitor.bb                   = bstats;

    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}
/* USER CODE END Application */

