/* USER CODE BEGIN Header */
/**
******************************************************************************
* @file           : main.c
* @brief          : Main program body
******************************************************************************
* @attention
*
* Copyright (c) 2025 STMicroelectronics.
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
#include "dma.h"
#include "i2c.h"
#include "i2s.h"
#include "spi.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"
#include "cs43l22.h"
#include "math.h"

#include "stm32f4_discovery.h"
#include "stm32f4_discovery_accelerometer.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LINE_BUFFER_SIZE 256

// macros to define the sine signal
#define FAST_SIN_FREQ 1000
#define SLOW_SIN_FREQ 500

#define SAMPLING_RATE 48000
#define AUDIO_BUFFER_LENGTH (SAMPLING_RATE / SLOW_SIN_FREQ)

// BLUE LED blinking and it follows the pwm signal
#define LED_BLUE LED6
// Sends a string literal to the pc. sizeof counts the final '\0', so we remove it.
#define SEND_TEXT(msg)  CDC_Transmit_FS((uint8_t *)(msg), sizeof(msg) - 1)
// number of elements of an array, calculated at compile time
#define TABLE_SIZE(t)  (sizeof(t) / sizeof((t)[0]))
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
const uint8_t ISR_FLAG_RX    = 0x01;  // Received data
const uint8_t ISR_FLAG_TIM10 = 0x02;  // Timer 10 Period elapsed
const uint8_t ISR_FLAG_TIM11 = 0x04;  // Timer 11 Period elapsed

// This is the only variable that we will modify both in the ISR and in the main loop
// It has to be declared volatile to prevent the compiler from optimizing it out.
volatile uint8_t isr_flags = 0;

// Commands that we will receive from the PC
const uint8_t COMMAND_CHANGE_FREQ[] = "changefreq"; // Change the frequency
const uint8_t COMMAND_CHANGE_DUT[] = "changedut"; // Change the duty cycle
const uint8_t COMMAND_STOP[]        = "stop"; // Go to stop mode
const uint8_t COMMAND_LED_PWM[] = "ledpwm"; // LED blink follows the pwm
const uint8_t COMMAND_LED_MAN[] = "ledman"; // LED blink is controlled by commands
const uint8_t COMMAND_LED_ON[]  = "ledon";  // Turn the LED blink on
const uint8_t COMMAND_LED_OFF[] = "ledoff"; // Turn the LED blink off

// Buffer for command
static uint8_t line_ready_buffer[LINE_BUFFER_SIZE]; // Stable buffer for main
static uint8_t led_pwm_mode = 1; // 1: LED blink follows the pwm signal, 0: manual mode (commands and button)

// Possible periods: 0.5 Hz, 1 Hz, 2 Hz (slow, medium, fast)
static const uint32_t pwm_period_table[] = {20000, 10000, 5000};
// Possible duty cycles
static const uint8_t pwm_duty_table[] = {25, 50, 75};

static uint8_t frequency_state_index = 1; // index in pwm_period_table, 1 = 10000 ticks = 1 Hz
static uint8_t duty_state_index = 1; // index in pwm_duty_table, 1 = 50 %

// pwm state. The period is in timer ticks of 0.1 ms (10000 ticks = 1 s = 1 Hz)
static uint8_t pwm_phase_high = 0;         // 1 while the LED is on
static uint32_t pwm_period_ticks = 10000;  // default 1 Hz
static uint8_t pwm_duty_percent = 50;      // default 50 %



// Audio buffer
int16_t buffer_audio[2 * AUDIO_BUFFER_LENGTH];

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

// Interrupt handlers
void handle_new_line();
void handle_timer10();
static void pwm_get_ticks(uint32_t *high, uint32_t *low);
static void pwm_start(void);
static void change_freq(void);
static void change_dut(void);

// Commands
void go_to_stop();

// Helper functions
void init_codec_and_play();

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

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
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_I2S3_Init();
  MX_SPI1_Init();
  MX_USB_DEVICE_Init();
  MX_TIM2_Init();
  MX_TIM10_Init();
  MX_TIM11_Init();
  /* USER CODE BEGIN 2 */
  BSP_LED_Init(LED_BLUE);
  pwm_start();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // We check if that there are NO interrupts pending before going into sleep
    if (isr_flags == 0)
    {
      // Go to sleep, waiting for interrupt (WFI).
      HAL_PWR_EnterSLEEPMode(PWR_MAINREGULATOR_ON,PWR_SLEEPENTRY_WFI);
    }

    // This is needed for the UART transmission
    if (isr_flags & ISR_FLAG_RX)
    {
      isr_flags &= ~ISR_FLAG_RX;
      handle_new_line();
    }
    if (isr_flags & ISR_FLAG_TIM10)
    {
      isr_flags &= ~ISR_FLAG_TIM10;
      handle_timer10();
    }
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
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

// All of this is used to manage commands from serial interface
static uint8_t line_buffer[LINE_BUFFER_SIZE];
static uint32_t line_len = 0;
void CDC_ReceiveCallBack(uint8_t *buf, uint32_t len)
{
  // Prevent overflow, does not handle the command
  if (line_len + len >= LINE_BUFFER_SIZE)
  {
    line_len = 0;
    return;
  }

  // Append received chunk
  memcpy(&line_buffer[line_len], buf, len);
  line_len += len;

  // Process all complete lines
  while (1)
  {
    // Look for '\n' or '\r' inside line_buffer
    uint8_t *line_feed = memchr(line_buffer, '\n', line_len);
    if (line_feed == NULL){
      line_feed = memchr(line_buffer, '\r', line_len);
      if (line_feed == NULL)
      break;
    }

    // Replace \n or \r by terminator
    *line_feed = '\0';

    // Remove optional '\r' in case input was \r\n
    if (line_feed > line_buffer && *(line_feed - 1) == '\r')
    *(line_feed - 1) = '\0';

    uint32_t processed = (line_feed + 1) - line_buffer;

    // Signal the main that there is a new line ready to be checked
    memcpy(line_ready_buffer, line_buffer, processed);
    isr_flags |= ISR_FLAG_RX;

    // Move leftover bytes to start
    line_len -= processed;
    memmove(line_buffer, line_buffer + processed, line_len);
  }
}

/**
* @brief  Handle possible new command
* @retval None
*/
void handle_new_line()
{
  if (memcmp(line_ready_buffer, COMMAND_CHANGE_FREQ, sizeof(COMMAND_CHANGE_FREQ)) == 0)
  {
    change_freq();
  }
  else if (memcmp(line_ready_buffer, COMMAND_CHANGE_DUT, sizeof(COMMAND_CHANGE_DUT)) == 0)
  {
    change_dut();
  }
  else if (memcmp(line_ready_buffer, COMMAND_STOP, sizeof(COMMAND_STOP)) == 0)
  {
    go_to_stop();
  }
  else if (memcmp(line_ready_buffer, COMMAND_LED_PWM, sizeof(COMMAND_LED_PWM)) == 0)
  {
    led_pwm_mode = 1;
    pwm_start();
    SEND_TEXT("LED_BLUE in PWM mode\r\n");
  }
  else if (memcmp(line_ready_buffer, COMMAND_LED_MAN, sizeof(COMMAND_LED_MAN)) == 0)
  {
    led_pwm_mode = 0;
    BSP_LED_Off(LED_BLUE);
    SEND_TEXT("LED_BLUE in manual mode (off)\r\n");
  }
  else if (memcmp(line_ready_buffer, COMMAND_LED_ON, sizeof(COMMAND_LED_ON)) == 0)
  {
    // ledon and ledoff only make sense in manual mode, so they switch to it
    led_pwm_mode = 0;
    BSP_LED_On(LED_BLUE);
    SEND_TEXT("LED_BLUE on (manual mode)\r\n");
  }

  else if (memcmp(line_ready_buffer, COMMAND_LED_OFF, sizeof(COMMAND_LED_OFF)) == 0)
  {
    led_pwm_mode = 0;
    BSP_LED_Off(LED_BLUE);
    SEND_TEXT("LED_BLUE off (manual mode)\r\n");
  }
  else
  {
    // If we receive an unknown command, we send an error message back to the PC
    CDC_Transmit_FS((uint8_t*)"Unknown command\r\n", 17);
  }
}

/**
* @brief how long the high and the low part of the pwm last, in ticks
* @retval None
*/
static void pwm_get_ticks(uint32_t *high, uint32_t *low)
{
  *high = (pwm_period_ticks * pwm_duty_percent) / 100;
  *low = pwm_period_ticks - *high;
}

/**
* @brief (Re)start the pwm: LED on, and timer 10 interrupts at the end of the high part.
*        Every interrupt toggles the LED and loads the length of the next part in ARR,
*        the ratio between the two parts is the duty cycle.
* @retval None
*/
static void pwm_start(void)
{
  uint32_t high, low;
  pwm_get_ticks(&high, &low);

  HAL_TIM_Base_Stop_IT(&htim10);
  pwm_phase_high = 1;
  BSP_LED_On(LED_BLUE);
  __HAL_TIM_SET_AUTORELOAD(&htim10, high -1);
  __HAL_TIM_SET_COUNTER(&htim10, 0);
  // clear the update flag, otherwise we get an interrupt as soon as we enable it
  __HAL_TIM_CLEAR_FLAG(&htim10, TIM_FLAG_UPDATE);
  isr_flags &= ~ISR_FLAG_TIM10;
  HAL_TIM_Base_Start_IT(&htim10);
}

static void change_freq(void)
{
    // next value of the table, after the last one we go back to the first.
    frequency_state_index = (frequency_state_index + 1) % TABLE_SIZE(pwm_period_table);
    pwm_period_ticks = pwm_period_table[frequency_state_index];
    
    if (led_pwm_mode) 
    {
      pwm_start();
    }
    SEND_TEXT("PWM frequency changed\r\n");
}

static void change_dut(void)
{
    duty_state_index = (duty_state_index + 1) % TABLE_SIZE(pwm_duty_table);
    pwm_duty_percent = pwm_duty_table[duty_state_index];

    if (led_pwm_mode)
    {
      pwm_start();
    }
    SEND_TEXT("PWM duty cycle changed\r\n");
}

/** 
* @brief Handle timer 10 elapsed, toggle the LED_BLUE
* @retval None  
*/
void handle_timer10()
{
  if(!led_pwm_mode) return;

  uint32_t high, low;
  pwm_get_ticks(&high, &low);

  pwm_phase_high = !pwm_phase_high;

   if (pwm_phase_high)
  {
    BSP_LED_On(LED_BLUE);
    __HAL_TIM_SET_AUTORELOAD(&htim10, high - 1);
  }
  else
  {
    BSP_LED_Off(LED_BLUE);
    __HAL_TIM_SET_AUTORELOAD(&htim10, low - 1);
  }
  // ARR is not preloaded, so the new value is used at once. We reset the counter so it
  // is below the new ARR, if not it would count up to 65535 and overflow (6.5 s).
  __HAL_TIM_SET_COUNTER(&htim10, 0);
}

void init_codec_and_play()
{
  cs43l22_init();
  // sine signal
  for(int i = 0; i < AUDIO_BUFFER_LENGTH;i++)
  {
    buffer_audio[2 * i] = 10000 * sin(2 * 3.14 * SLOW_SIN_FREQ * i / SAMPLING_RATE);
    buffer_audio[2 * i + 1] = 10000 * sin(2 * 3.14 * SLOW_SIN_FREQ * i / SAMPLING_RATE);
  }
  cs43l22_play(buffer_audio, 2 * AUDIO_BUFFER_LENGTH);
}

/**
* @brief Go to stop mode
* @retval None
*/
void go_to_stop()
{
  // TODO: Make sure all user LEDS are off
  // To avoid noise during stop mode
  cs43l22_stop();

  // Required otherwise the audio wont work after wakeup
  HAL_I2S_DeInit(&hi2s3);

  // We disable the systick interrupt before going to stop (1ms tick)
  // Otherwise we would be woken up every 1ms
  HAL_SuspendTick();

  HAL_PWR_EnterSTOPMode(PWR_MAINREGULATOR_ON, PWR_SLEEPENTRY_WFI);

  // We need to reconfigure the system clock after waking up.
  // After exiting from stop mode, the system clock is reset to the default
  // which is not the same we configure in cubeMx, so we do it as done
  // during the init, by calling SystemClock_Config().
  SystemClock_Config();
  HAL_ResumeTick();

  // Required otherwise the audio wont work after wakeup
  MX_I2S3_Init();

  init_codec_and_play();
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if(htim->Instance == htim10.Instance) {
    isr_flags |= ISR_FLAG_TIM10;  
  } else if (htim->Instance == htim11.Instance) {
    isr_flags |= ISR_FLAG_TIM11;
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
