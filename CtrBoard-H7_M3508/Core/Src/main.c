/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : M3508 + C620 速度环 PID 控制 (DM-MC-Board02 / STM32H723)
  ******************************************************************************
  * @attention
  *
  * 控制链路:
  *   目标转速 -> 斜率限制 -> 速度 PID -> 电流指令 -> CAN 0x200 -> C620 -> M3508
  *                ^                                              |
  *                +------------- 转速反馈 CAN 0x201 <-------------+
  *
  * 默认测试流程(上电后):
  *   0~1s    目标 0      (等 C620 启动、建立反馈)
  *   1~5s    目标 1500   (转子 rpm)
  *   5~9s    目标 3000
  *   9~12s   目标 1500
  *   12s 后  目标 0      (刹车并保持)
  *
  * 接线:
  *   C620 CAN_H/L -> 板子 CAN1 的 H/L; C620 由 24V 电池供电
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "fdcan.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bsp_fdcan.h"
#include "pid.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
/* ==================== 可调参数 ==================== */
#define M3508_ID            1           /* C620 的 CAN ID(1~4), 反馈帧 = 0x200 + ID */
#define M3508_DIR           (+1)        /* 方向: 若给正电流电机反转/飞车, 改成 -1 */
#define M3508_MAX_CURRENT   6000.0f     /* PID 输出限幅: ±16384 对应 ±20A, 6000≈7.3A */
#define M3508_TARGET_SLEW   4000.0f     /* 目标转速斜率, rpm/s */
#define M3508_FB_TIMEOUT_MS 200u        /* 超过 200ms 没反馈就断流 */

#define SPEED_KP            8.0f        /* 速度环比例 */
#define SPEED_KI            5.0f        /* 速度环积分, 单位 1/s */
#define SPEED_KD            0.0f        /* 速度环微分, 一般给 0 */
/* ================================================== */

#if (M3508_ID < 1) || (M3508_ID > 4)
#error "M3508_ID 只能是 1~4 (本工程只处理 0x200 帧)"
#endif

PID_t g_speed_pid;                      /* 速度环 PID */

volatile float   g_target_rpm  = 0.0f;  /* 当前目标转速(经过斜率限制) */
volatile float   g_actual_rpm  = 0.0f;  /* 当前实际转速 */
volatile float   g_pid_out     = 0.0f;  /* PID 输出(电流指令) */
volatile int16_t g_current_cmd = 0;     /* 实际下发的电流指令 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static float m3508_target_rpm(uint32_t elapsed);
static float target_slew(float current, float target, float dt);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/**
 * @brief  测试用目标转速曲线
 * @param  elapsed 上电(通信正常)后经过的毫秒数
 * @retval 目标转速, 转子 rpm
 */
static float m3508_target_rpm(uint32_t elapsed)
{
    if (elapsed < 1000u)
    {
        return 0.0f;
    }
    if (elapsed < 5000u)
    {
        return 1500.0f;
    }
    if (elapsed < 9000u)
    {
        return 3000.0f;
    }
    if (elapsed < 12000u)
    {
        return 1500.0f;
    }
    return 0.0f;
}

/**
 * @brief  目标转速斜率限制, 避免阶跃给定造成机械冲击
 * @param  current 当前目标
 * @param  target  最终目标
 * @param  dt      采样周期(s)
 * @retval 本拍允许的目标
 */
static float target_slew(float current, float target, float dt)
{
    float step = M3508_TARGET_SLEW * dt;

    if (target > (current + step))
    {
        return current + step;
    }
    if (target < (current - step))
    {
        return current - step;
    }
    return target;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  int16_t  current[4] = {0, 0, 0, 0};
  uint32_t start_tick;
  uint32_t last_tick;
  uint32_t now;
  float    dt;
  float    target;
  float    out;
  /* USER CODE END 1 */

  /* Enable the CPU Cache */
  SCB_EnableICache();
  SCB_EnableDCache();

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
  MX_FDCAN1_Init();
  /* USER CODE BEGIN 2 */
  bsp_can_init();                 /* 启动 CAN1, 开接收中断 */

  PID_Init(&g_speed_pid, SPEED_KP, SPEED_KI, SPEED_KD,
           -M3508_MAX_CURRENT, M3508_MAX_CURRENT);

  last_tick  = HAL_GetTick();
  start_tick = last_tick;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    now = HAL_GetTick();
    dt  = (float)(now - last_tick) * 0.001f;
    last_tick = now;

    if (dt <= 0.0f)
    {
      dt = 0.001f;
    }
    if (dt > 0.01f)
    {
      dt = 0.01f;
    }

    g_actual_rpm = (float)g_m3508[M3508_ID - 1].speed;

    if ((g_m3508[M3508_ID - 1].online == 0u) ||
        ((now - g_m3508[M3508_ID - 1].last_tick) > M3508_FB_TIMEOUT_MS))
    {
      /* 没有反馈: 清 PID, 断流, 并把测试流程重新计时 */
      PID_Reset(&g_speed_pid);
      g_target_rpm = 0.0f;
      out = 0.0f;
      start_tick = now;
    }
    else
    {
      /* 正常闭环: 目标斜率 -> PID -> 电流限幅 */
      target = m3508_target_rpm(now - start_tick);
      g_target_rpm = target_slew(g_target_rpm, target, dt);

      out = PID_Update(&g_speed_pid, g_target_rpm, g_actual_rpm, dt);
      out = out * (float)M3508_DIR;

      if (out > M3508_MAX_CURRENT)
      {
        out = M3508_MAX_CURRENT;
      }
      if (out < -M3508_MAX_CURRENT)
      {
        out = -M3508_MAX_CURRENT;
      }

      /* 目标为 0 且已经基本停住: 清积分, 防止原地蠕动 */
      if ((g_target_rpm == 0.0f) && (g_actual_rpm > -30.0f) && (g_actual_rpm < 30.0f))
      {
        PID_Reset(&g_speed_pid);
        out = 0.0f;
      }
    }

    g_pid_out     = out;
    g_current_cmd = (int16_t)out;
    current[M3508_ID - 1] = g_current_cmd;

    m3508_send_current(&hfdcan1, current);
    HAL_Delay(1);                 /* 约 1kHz 控制/发送周期 */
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 6;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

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

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: line number of the assert_param error
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
