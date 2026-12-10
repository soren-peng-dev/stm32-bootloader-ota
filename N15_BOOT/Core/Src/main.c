/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"     /* 为了拿到 g_boot_rx_cnt（上位机有没有发过数据） */
#include "usbd_core.h"       /* 为了用 USBD_Stop / USBD_DeInit（跳转前要关掉 USB） */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define APP_ADDR  0x08010000U
#define FRAME_BUF_SIZE  512U   /* 传送带长度（字节）。一帧最大 265，512 能装下将近两帧 */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
extern USBD_HandleTypeDef hUsbDeviceFS;   /* USB 设备句柄（定义在 usb_device.c），用来看主机在不在 */
static uint8_t           rxRing[FRAME_BUF_SIZE];  /* 传送带本体：存收到的原始字节 */
static volatile uint16_t rxHead = 0;              /* 写指针：中断往这里放，放完往后挪一格 */
static volatile uint16_t rxTail = 0;              /* 读指针：主循环从这里取，取完往后挪一格 */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static const uint8_t crcTest[9] = {'1','2','3','4','5','6','7','8','9'};   /* 标准测试串 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	uint16_t i;          /* 闪灯计数，16 位（最大 65535） */
	uint16_t idle;       /* 连续多少轮没看到主机（1 轮 = 100 ms） */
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
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
/* CRC32 自检：算错了就直接在这里卡死，用"极快闪"和正常启动区分开 */
  if (CRC32_Calc(crcTest, 9) != 0xCBF43926U)
  {
    while (1)
    {
      HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
      HAL_Delay(50);              /* 50 ms 一闪，比正常快闪快一倍多 */
    }
  }

  for (i = 0; i < 3; i++)              /* 快闪 3 下：boot 的身份标志 */
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);   /* 低电平 = 灯亮 */
    HAL_Delay(120);                                           /* 亮 120 ms */
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);      /* 高电平 = 灯灭 */
    HAL_Delay(380);                                           /* 灭 380 ms，一个周期 500 ms */
  }

  /* ---- 升级模式：主机在就无限期等；主机不在（没插线/插的是充电器）5 s 后跳 App ---- */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);      /* 常亮 = 停在 boot，等上位机 */

  idle = 0;
  while (idle < 50 && g_boot_jump_req == 0)                   /* 50 × 100 ms = 5 s */
  {
    if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED)
    {
      idle = 0;              /* 主机在线（已枚举）：清零，只要线还插着就一直等下去 */
    }
    else
    {
      idle++;                /* 主机不在线：开始倒数 */
    }
    HAL_Delay(100);
  }

  {                          /* 单独一块：变量声明放块首，不和上面的语句混在一起 */
    uint32_t app_sp = *(volatile uint32_t *)(APP_ADDR);        /* 第 1 个字 = 栈顶 */
    uint32_t app_pc = *(volatile uint32_t *)(APP_ADDR + 4U);   /* 第 2 个字 = 复位入口 */
    void   (*app_entry)(void);                                 /* 函数指针：要跳过去的那个函数 */

    if (app_sp >= 0x20000000U && app_sp <= 0x20020000U)        /* 栈顶必须落在 RAM 内 */
    {
      /* ① 先把 USB 彻底关掉。不关的话，主机那头看到的口还"活着"，
            但已经没人处理它的中断了 —— 表现就是 LLCOM 点发送直接卡死 */
      NVIC_DisableIRQ(OTG_FS_IRQn);   /* 摘掉 USB 中断源 */
      NVIC_ClearPendingIRQ(OTG_FS_IRQn);
      USBD_Stop(&hUsbDeviceFS);       /* 停设备：主机立刻看到"USB 被拔了" */
      USBD_DeInit(&hUsbDeviceFS);     /* 释放端点与 FIFO，外设交还 */

      /* ② 再交接 CPU：中断表、栈、跳转 */
      __disable_irq();                /* 关总中断，交接期间不许任何人插队 */
      SCB->VTOR = APP_ADDR;           /* 中断表换成 App 的 */
      __set_MSP(app_sp);              /* 栈指针换成 App 的 */
      __enable_irq();                 /* 开回来 —— 漏了这句 App 必卡死 */
      app_entry = (void (*)(void))app_pc;   /* 把地址转成函数指针 */
      app_entry();                    /* 跳。这一句不会返回 */
    }
    else
    {
      /* 0x08010000 上不是合法镜像（多半还是 0xFF）：快闪 = "没东西可跳" */
      while (1)
      {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        HAL_Delay(100);
      }
    }
  }
  /* 收到过数据：不跳，直接落到下面的 while(1)，灯保持常亮，回显在 USB 中断里继续跑 */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 192;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/**
  * @brief  把 USB 收到的字节放进环形缓冲
  * @param  p  指向收到的数据首字节
  * @param  n  这批有几个字节（USB 一包最多 64）
  */
void Boot_PushBytes(uint8_t *p, uint32_t n)
{
  uint32_t k;                       /* 第几个字节 */
  for (k = 0; k < n; k++)           /* 一个字节一个字节搬 */
  {
    uint16_t next = (uint16_t)(rxHead + 1U);   /* 先算"放完之后指针在哪" */
    if (next >= FRAME_BUF_SIZE) { next = 0; }  /* 走到尽头就绕回开头 —— 这就是"环形" */
    if (next != rxTail)                        /* 绕回来撞上读指针 = 满了，此时丢弃这个字节 */
    {
      rxRing[rxHead] = p[k];                   /* 真正写入 */
      rxHead = next;                           /* 写指针前进 */
    }
  }
}

/**
  * @brief  算一串字节的 CRC32（标准 IEEE 802.3，与 zlib.crc32 结果一致）
  * @param  p  数据首字节地址
  * @param  n  一共几个字节
  * @retval 4 字节指纹
  */
uint32_t CRC32_Calc(const uint8_t *p, uint32_t n)
{
  uint32_t crc = 0xFFFFFFFFU;     /* 初值：全 1。标准规定，不是随便填的 */
  uint32_t k, b;                  /* k = 第几个字节；b = 一个字节里的第几位 */

  for (k = 0; k < n; k++)         /* 一个字节一个字节处理 */
  {
    crc ^= p[k];                  /* 把这个字节异或到 crc 的最低 8 位里 */

    for (b = 0; b < 8; b++)       /* 一个字节 8 位，逐位处理 */
    {
      if ((crc & 1U) != 0U)       /* 看最低位是不是 1 */
      {
        crc = (crc >> 1) ^ 0xEDB88320U;   /* 是 1：右移一位，再异或标准多项式 */
      }
      else
      {
        crc = crc >> 1;           /* 是 0：只右移一位 */
      }
    }
  }

  return ~crc;                    /* 最后取反输出。也是标准规定，少一步结果全错 */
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
