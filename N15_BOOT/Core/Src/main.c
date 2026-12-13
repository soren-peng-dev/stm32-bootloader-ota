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
#define FRAME_MAX  265U   /* 一帧最大：5 字节头 + 256 数据 + 4 校验 */
#define CMD_PING   0x00U    /* 探针：只回 OK，什么都不做。诊断用例专用，零副作用 */
#define CMD_START  0x01U    /* 上位机说：我要开始升级了，去擦 Flash */
#define CMD_DATA   0x02U    /* 上位机说：这 256 字节写进 Flash */
#define CMD_END    0x03U    /* 上位机说：发完了 */
#define CMD_STATUS 0x04U    /* 读状态：把 Flash 里的关键数字回给上位机，排查用 */
#define APP_SIZE   0x30000U   /* App 区大小 = 192 KB，写超过这个界限就拒绝 */
#define FLAG_ADDR   0x0803FF00U   /* 暗号落点：App 区最后一页的开头（在扇区 5 里） */
#define FLAG_OK     0xA5A5A5A5U   /* 暗号内容。这个数没有含义，只要"写进去了"就代表升级走完了 */
#define APP_LIMIT   0x2FF00U      /* 固件能用的最大长度 = 192KB - 256，留出最后一页给暗号 */
#define FLAG_SIZE_ADDR   0x0803FF04U   /* 暗号页第二格：这次到底写进去了多少字节 */
#define BACKUP_ADDR      0x08040000U   /* 备份区起点 = 扇区 6，128 KB */
#define BACKUP_OK        0x5A5A5A5AU   /* 备份区自己的暗号：备份拷完了才写 */
#define BACKUP_SIZE_ADDR 0x08040004U   /* 备份区第二格：这份备份有多大 */
#define BACKUP_DATA      0x08040008U   /* 备份内容从这里开始 */
#define BACKUP_MAX  0x1FFF8U   /* 备份区能装多少固件 = 128KB - 8 字节头部 */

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
static uint8_t  frameBuf[FRAME_MAX];   /* 攒一整帧的地方，按字节顺序排好 */
static uint16_t frameLen   = 0;        /* 已经攒了几个字节 */
static uint16_t frameNeed  = 0;        /* 这一帧总共该有几个字节（读了长度字段才知道） */
static uint16_t frameData  = 0;        /* 数据段占几个字节 */
static uint8_t  parseState = 0;        /* 0 = 找 55；1 = 等 AA；2 = 正在收 */
static uint8_t fw_stage = 0;    /* 升级阶段：0 = 空闲；1 = 已收到开始帧，正在收数据 */
static uint32_t write_addr = 0;   /* 下一帧数据写到哪个地址；收到开始帧时重置为 APP_ADDR */
static uint32_t fw_size = 0;   /* 本次升级累计写入了多少字节；END 时存进暗号页 */

/* 回滚诊断三兄弟：把"进没进回滚、死在哪一步、硬件报了什么错"记在 RAM 里，等上位机来问 */
static uint32_t rb_step = 0;   /* 0=没进回滚 1=App暗号有效直接跳过 2=备份无效 3=擦除失败 4=拷字节失败 5=写暗号失败 6=成功 */
static uint32_t rb_arg  = 0;   /* 附带的一个数：拷字节时死在第几个字节（其他情况填 0） */
static uint32_t rb_sr   = 0;   /* 失败那一刻 FLASH->SR 的原样快照：哪个错误位亮了，一眼看出是写保护还是编程顺序错 */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static uint8_t Flash_EraseSectors(uint32_t sector, uint32_t count);
static uint8_t Flash_WriteApp(uint32_t addr, const uint8_t *p, uint32_t n);
static uint8_t Flash_BackupApp(void);  
static uint8_t Ring_Pop(uint8_t *out);
static void    Frame_Parse(void);
static uint8_t Flash_WriteFlag(uint32_t size);   /* 原来是 Flash_WriteFlag(void) */
static uint8_t Boot_TryRollback(void);
static void    Report_Status(void);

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

    /* 上电自检：App 坏了就试着从备份区救回来 */
  if (Boot_TryRollback() != 0U)
  {
    for (i = 0; i < 5; i++)          /* 5 短闪 = "刚才是从备份恢复的"，和开机的 3 下区分 */
    {
      HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
      HAL_Delay(80);
      HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
      HAL_Delay(200);
    }
    g_boot_jump_req = 1;             /* 已经救回来了，不必再等主机，直接去跳转 */
  }

  /* ---- 升级模式：主机在就无限期等；主机不在（没插线/插的是充电器）5 s 后跳 App ---- */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);      /* 常亮 = 停在 boot，等上位机 */

  idle = 0;
  while (idle < 5000 && g_boot_jump_req == 0)   /* 5000 × 1 ms = 5 秒 */
  {
    if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED) { idle = 0; }
    else { idle++; }
    Frame_Parse();      /* ← 新增：每轮抓一把缓冲里的字节解析 */
    HAL_Delay(1);       /* ← 从 100 ms 改成 1 ms */
  }

  {                          /* 单独一块：变量声明放块首，不和上面的语句混在一起 */
    uint32_t app_sp = *(volatile uint32_t *)(APP_ADDR);        /* 第 1 个字 = 栈顶 */
    uint32_t app_pc = *(volatile uint32_t *)(APP_ADDR + 4U);   /* 第 2 个字 = 复位入口 */
    void   (*app_entry)(void);  	  /* 函数指针：要跳过去的那个函数 */
	  
	uint32_t flag = *(volatile uint32_t *)FLAG_ADDR;           /* 读暗号 */


    /* 给 USB 留点时间把最后那个 OK 发出去。不等的话，上位机会以为结束帧丢了 */
    HAL_Delay(200);

    if (app_sp >= 0x20000000U && app_sp <= 0x20020000U &&        /* ① 栈顶落在 RAM 内 */
        app_pc >= APP_ADDR && app_pc < (APP_ADDR + APP_SIZE) &&   /* ② 复位入口落在 App 区 */
        flag   == FLAG_OK)                                       /* ③ 暗号对得上 = 上次真走完了 */

                                                               /* 两条都过才算"有可用程序"，否则快闪 */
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
/**
  * @brief  擦除指定扇区（连续 count 个）
  * @param  sector  起始扇区号，例如 FLASH_SECTOR_4
  * @param  count   连着擦几个
  * @retval 1 = 成功；0 = 失败
  */
static uint8_t Flash_EraseSectors(uint32_t sector, uint32_t count)
{
  FLASH_EraseInitTypeDef er;
  uint32_t sector_err = 0;
  HAL_StatusTypeDef st;

  er.TypeErase    = FLASH_TYPEERASE_SECTORS;
  er.VoltageRange = FLASH_VOLTAGE_RANGE_3;
  er.Banks        = FLASH_BANK_1;
  er.Sector       = sector;      /* ← 唯一的变化：扇区号从参数来，不再写死 */
  er.NbSectors    = count;       /* ← 擦几个也从参数来 */

  HAL_FLASH_Unlock();

  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP   | FLASH_FLAG_OPERR  |
                         FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR |
                         FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

  st = HAL_FLASHEx_Erase(&er, &sector_err);

  HAL_FLASH_Lock();

  return (st == HAL_OK) ? 1U : 0U;
}

/**
  * @brief  把当前 App 备份到扇区 6，供断电时回滚
  * @note   必须在擦 App 区之前调用。每次都会先清空扇区 6（旧备份标记随之失效）
  * @retval 1 = 可以继续升级；0 = 备份区有问题，应当中止
  */
static uint8_t Flash_BackupApp(void)
{
  uint32_t flag, size, i;
  uint8_t  b;
  uint8_t  need;

  flag = *(volatile uint32_t *)FLAG_ADDR;         /* 读 App 区的暗号 */
  size = *(volatile uint32_t *)FLAG_SIZE_ADDR;    /* 读上一版固件的大小 */

  /* 只有"暗号有效 + 大小合理"才值得备份；否则旧程序不完整，拷了也没用 */
  need = (flag == FLAG_OK && size > 0U && size <= BACKUP_MAX) ? 1U : 0U;

  /* 先清场：擦掉整个扇区 6。不管需不需要备份，旧的 BACKUP_OK 都在这一刻失效，
     避免"这次没备份成功，下次却用上一版更旧的备份把 App 盖回去" */
  if (Flash_EraseSectors(FLASH_SECTOR_6, 1U) == 0U) { return 0U; }

  if (need == 0U) { return 1U; }                  /* 没有可备份的旧程序，清干净就继续 */

  HAL_FLASH_Unlock();

  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP   | FLASH_FLAG_OPERR  |
                         FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR |
                         FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

  for (i = 0; i < size; i++)                      /* 一个字节一个字节搬过去 */
  {
    /* 读 Flash：不需要解锁，直接把地址当指针解引用就行 */
    b = *(volatile uint8_t *)(APP_ADDR + i);

    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_BYTE, BACKUP_DATA + i, (uint64_t)b) != HAL_OK)
    {
      HAL_FLASH_Lock();
      return 0U;                                  /* 拷一半失败，标记不写，备份视为无效 */
    }
  }

  /* 内容全拷完了，才写这两个标记。顺序不能反：标记是"备份完整"的唯一凭证 */
  if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, BACKUP_ADDR, (uint64_t)BACKUP_OK) != HAL_OK)
  {
    HAL_FLASH_Lock();
    return 0U;
  }
  if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, BACKUP_SIZE_ADDR, (uint64_t)size) != HAL_OK)
  {
    HAL_FLASH_Lock();
    return 0U;
  }

  HAL_FLASH_Lock();
  return 1U;
}


/**
  * @brief  把一段字节写进 Flash 指定地址
  * @param  addr  起始地址，必须在 App 区内，且已经擦过（内容为 0xFF）
  * @param  p     要写的数据首字节
  * @param  n     写几个字节
  * @retval 1 = 全部写成功；0 = 中途失败
  */
static uint8_t Flash_WriteApp(uint32_t addr, const uint8_t *p, uint32_t n)
{
  uint32_t i;

  HAL_FLASH_Unlock();                    /* 解锁：允许编程 */

  for (i = 0; i < n; i++)                /* 一个字节一个字节写 */
  {
    /* FLASH_TYPEPROGRAM_BYTE = 每次写 1 字节；addr + i 是这一字节的落点 */
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_BYTE, addr + i, (uint64_t)p[i]) != HAL_OK)
    {
      HAL_FLASH_Lock();                  /* 出错也要记得上锁 */
      return 0U;
    }
  }

  HAL_FLASH_Lock();                      /* 上锁，保护起来 */
  return 1U;
}


/**
  * @brief  把"升级完成"暗号写进 App 区最后一页
  * @note   只能在收到 END 时调。这页在 START 时已被擦成 0xFF，直接写即可
  * @retval 1 = 成功；0 = 失败
  */
static uint8_t Flash_WriteFlag(uint32_t size)
{
  HAL_FLASH_Unlock();                    /* 解锁才允许编程 */

  /* 清掉可能残留的错误标志，否则上次的旧错误会让这次直接失败 */
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP   | FLASH_FLAG_OPERR  |
                         FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR |
                         FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

  /* 第一格：暗号本身，永远写 FLAG_OK，和固件大小无关。
     ⚠️ 这里曾经被误写成 (uint64_t)size，后果 = 暗号格里存的是"大小"，
     跳转检查永远看不到 0xA5A5A5A5 → App 再也跳不进去，而且不报任何错 */
  if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, FLAG_ADDR, (uint64_t)FLAG_OK) != HAL_OK)
  {
    HAL_FLASH_Lock();                    /* 失败也要上锁，别把 Flash 一直敞着 */
    return 0U;
  }

    /* 第二格：把这次写入的总字节数存进去，下次 START 备份时要用它 */
  if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, FLAG_SIZE_ADDR, (uint64_t)size) != HAL_OK)
  {
    HAL_FLASH_Lock();
    return 0U;
  }
  HAL_FLASH_Lock();
  return 1U;
}


/**
  * @brief  上电检查：App 区暗号无效时，尝试从备份区恢复
  * @note   这个动作可以反复重来（幂等）：拷一半失败不写暗号，下次上电接着拷
  * @retval 1 = 确实做了一次回滚；0 = 没回滚（不需要 或 没条件）
  */
static uint8_t Boot_TryRollback(void)
{
  uint32_t flag, bflag, bsize, i;
  uint8_t  b;

  flag = *(volatile uint32_t *)FLAG_ADDR;
  if (flag == FLAG_OK) { rb_step = 1U; return 0U; }        /* App 区是好的，什么都不用做 */

  bflag = *(volatile uint32_t *)BACKUP_ADDR;        /* 备份区暗号 */
  bsize = *(volatile uint32_t *)BACKUP_SIZE_ADDR;   /* 备份有多大 */

  /* 备份必须"标记有效 + 大小合理"两条都满足，才敢往 App 区写。
     只查一条的话，半截备份也会被当成好备份拷回去 */
  if (bflag != BACKUP_OK || bsize == 0U || bsize > BACKUP_MAX) { rb_step = 2U; return 0U; }

  if (Flash_EraseSectors(FLASH_SECTOR_4, 2U) == 0U)          /* 先腾空 App 区 */
  {
    rb_step = 3U;                                            /* 记账：死在擦除 */
    rb_sr   = FLASH->SR;                                     /* 把硬件报的错误快照存下来 */
    return 0U;
  }

  HAL_FLASH_Unlock();

  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP   | FLASH_FLAG_OPERR  |
                         FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR |
                         FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

  for (i = 0; i < bsize; i++)
  {
    b = *(volatile uint8_t *)(BACKUP_DATA + i);      /* 从备份区读 */
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_BYTE, APP_ADDR + i, (uint64_t)b) != HAL_OK)
    {
      rb_step = 4U;                                  /* 记账：死在拷字节 */
      rb_arg  = i;                                   /* 记下死在第几个字节 */
      rb_sr   = FLASH->SR;                           /* 硬件错误快照 */
      HAL_FLASH_Lock();
      return 0U;        /* 拷一半失败：暗号没写，App 区仍被判无效，下次上电再试 */
    }
  }

  HAL_FLASH_Lock();

  /* 拷完了才写暗号，等于给这次回滚盖个"已完成"的章 */
  if (Flash_WriteFlag(bsize) == 0U)
  {
    rb_step = 5U;                                    /* 记账：死在写暗号 */
    rb_sr   = FLASH->SR;
    return 0U;
  }

  rb_step = 6U;                                      /* 6 = 一路走到底，救回来了 */
  return 1U;
}

/**
  * @brief  把 Flash 里的 4 个数字 + 回滚诊断的 3 个数字回读给上位机
  * @note   只读不写。7 组数字各 8 个十六进制字符，正好 64 字节（USB 一次能发满的最大包）
  */
static void Report_Status(void)
{
  static const char HX[] = "0123456789ABCDEF";   /* 十六进制字符表 */
  char     buf[64];                              /* 放结果的临时区：7×9 = 63 字符 + 回车换行 */
  uint32_t v[7];
  uint32_t k, j;

  v[0] = *(volatile uint32_t *)FLAG_ADDR;          /* App 区暗号：A5A5A5A5 = 完好，FFFFFFFF = 无效 */
  v[1] = *(volatile uint32_t *)FLAG_SIZE_ADDR;     /* App 区记下的固件大小 */
  v[2] = *(volatile uint32_t *)BACKUP_ADDR;        /* 备份区暗号：5A5A5A5A = 完好 */
  v[3] = *(volatile uint32_t *)BACKUP_SIZE_ADDR;   /* 备份区记下的固件大小 */
  v[4] = rb_step;                                  /* 回滚走到哪一步：0~6，见 PV 区注释 */
  v[5] = rb_arg;                                   /* 拷字节失败时的字节序号 */
  v[6] = rb_sr;                                    /* 失败瞬间 FLASH->SR 的快照 */

  for (k = 0; k < 7U; k++)                 /* 七组数字逐个转成 8 个字符 */
  {
    for (j = 0; j < 8U; j++)               /* 从最高 4 位开始，一组 32 位 = 8 个十六进制字符 */
    {
      buf[k * 9U + j] = HX[(v[k] >> ((7U - j) * 4U)) & 0xFU];
    }
    buf[k * 9U + 8U] = ' ';                /* 每组后面空一格，方便上位机按空格切开 */
  }

  buf[62] = '\r';                          /* 最后一组后面那个空格换成回车换行 */
  buf[63] = '\n';

  CDC_Transmit_FS((uint8_t *)buf, 64U);    /* 一次发出去（正好 64 字节，一个 USB 包） */
}

/**
  * @brief  从环形缓冲取出一个字节（和 Boot_PushBytes 配对的"取"）
  * @param  out  取到的字节存到这个地址
  * @retval 1 = 取到了；0 = 缓冲是空的
  */
static uint8_t Ring_Pop(uint8_t *out)
{
  if (rxTail == rxHead) { return 0U; }   /* 读写指针撞一起 = 空的，没东西可取 */

  *out = rxRing[rxTail];                 /* 把读指针那一格交出去 */
  rxTail++;                              /* 读指针往前走一格 */
  if (rxTail >= FRAME_BUF_SIZE) { rxTail = 0; }   /* 到头绕回，和写那边对称 */

  return 1U;
}

/**
  * @brief  把缓冲里的字节逐个喂进状态机，攒够一帧就校验并回包
  * @note   在主循环里反复调用，有多少字节就处理多少，没有就立刻返回
  */
static void Frame_Parse(void)
{
  uint8_t  b;                 /* 当前这个字节 */
  uint32_t crcRecv, crcCalc;  /* 收到的指纹 / 自己算的指纹 */

  while (Ring_Pop(&b) != 0U)   /* 只要还能取到字节就继续 */
  {
    /* ---------- 状态 0：找帧头第一个字节 0x55 ---------- */
    if (parseState == 0U)
    {
      if (b == 0x55U) { frameBuf[0] = b; frameLen = 1; parseState = 1; }
      continue;                /* 这个字节处理完了，取下一个 */
    }

    /* ---------- 状态 1：等第二个字节 0xAA ---------- */
    if (parseState == 1U)
    {
      if (b == 0xAAU)      { frameBuf[1] = b; frameLen = 2; parseState = 2; }
      else if (b == 0x55U) { frameLen = 1; }   /* 又来一个 55，当作新的开头 */
      else                 { frameLen = 0; parseState = 0; }   /* 不是，前功尽弃 */
      continue;
    }

    /* ---------- 状态 2：往 frameBuf 里累加，直到够长 ---------- */
    if (frameLen < FRAME_MAX) { frameBuf[frameLen] = b; }   /* 防越界 */
    frameLen++;

    if (frameLen == 5U)        /* 头 5 字节齐了：55 AA 指令 长度低 长度高 */
    {
      frameData = (uint16_t)frameBuf[3] | ((uint16_t)frameBuf[4] << 8);   /* 小端拼出长度 */
      if (frameData > 256U)    /* 长度离谱，这帧作废，重新找头 */
      {
        frameLen = 0; frameNeed = 0; parseState = 0;
        continue;
      }
      frameNeed = (uint16_t)(5U + frameData + 4U);   /* 整帧 = 头 + 数据 + 4 字节校验 */
    }

    if (frameNeed != 0U && frameLen >= frameNeed)     /* 收满了 */
    {
      /* 取出帧尾那 4 字节，按小端拼成 32 位数 */
      crcRecv = ((uint32_t)frameBuf[5U + frameData])
              | ((uint32_t)frameBuf[6U + frameData] << 8)
              | ((uint32_t)frameBuf[7U + frameData] << 16)
              | ((uint32_t)frameBuf[8U + frameData] << 24);

      /* 自己重算：范围是"头 + 数据"，不含帧尾那 4 字节 */
      crcCalc = CRC32_Calc(frameBuf, (uint32_t)(5U + frameData));

      if (crcRecv == crcCalc)                     /* 第一步永远是验指纹 */
      {
        uint8_t ok = 1U;                          /* 1 = 这一帧处理成功；0 = 失败 */

        switch (frameBuf[2])                      /* 第二步看这一帧要我干什么 */
        {
          case CMD_PING:                          /* 探针：不做事，只让下面的 OK 发出去 */
            break;

          case CMD_STATUS:                        /* 读状态：先把 6 个数字回出去，再回 OK */
            Report_Status();
            break;

          case CMD_START:                         /* 开始升级 */
            ok = Flash_BackupApp();               /* 先备份旧程序，1 = 可以继续 */
            if (ok != 0U) { ok = Flash_EraseSectors(FLASH_SECTOR_4, 2U); }   /* 再擦 App 区 */
            if (ok != 0U)
            {
              fw_stage   = 1;
              write_addr = APP_ADDR;
              fw_size    = 0;
            }
            break;

          case CMD_DATA:                          /* 一帧数据 */
            if (fw_stage != 1U)                   /* 没收到开始帧就来数据，拒收 */
            {
              ok = 0U;
            }
            else if ((write_addr + frameData) > (APP_ADDR + APP_LIMIT))   /* 越界保护 */

            {
              ok = 0U;                            /* 写到 App 区外面了，拒绝 */
            }
            else if (Flash_WriteApp(write_addr, &frameBuf[5], frameData) == 0U)
            {
              ok = 0U;                            /* Flash 编程失败 */
            }
            else
            {
              write_addr += frameData;            /* 写成功，指针往前推 */
			  fw_size += frameData;               /* 记账：这一帧又写进去这么多 */

            }
            break;


          case CMD_END:                           /* 发完了 */
            fw_stage = 0;                         /* 回到空闲，允许下一轮升级 */
            ok = Flash_WriteFlag(fw_size);
            if (ok != 0U) { g_boot_jump_req = 1; }
            break;


          default:                                /* 不认识的指令：不理，但仍然回 OK */
            break;
        }

        if (ok != 0U) { CDC_Transmit_FS((uint8_t *)"OK\r\n", 4U); }
        else          { CDC_Transmit_FS((uint8_t *)"REJECT\r\n", 8U); }
      }
      else
      {
        CDC_Transmit_FS((uint8_t *)"CRC FAIL\r\n", 10U);
      }


      frameLen = 0; frameNeed = 0; frameData = 0; parseState = 0;   /* 复位，准备下一帧 */
    }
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
