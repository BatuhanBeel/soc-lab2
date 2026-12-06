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
#include <stdlib.h>

#include "stm32f4_discovery.h"
#include "stm32f4_discovery_accelerometer.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LINE_BUFFER_SIZE 256

// real sample rate of the I2S (48 kHz was requested in CubeMX, the clock dividers give 46.875 kHz)
#define AUDIO_FS_HZ          46875
#define AUDIO_MAX_FRAMES     240     // size of the DMA buffer in stereo frames
#define AUDIO_AMPLITUDE      10000   // sine amplitude, the maximum would be 32767
#define PWM_TO_AUDIO_FACTOR  1000    // 1 Hz of pwm -> 1 kHz of audio
#define TICKS_PER_SECOND     10000   // timer ticks of 0.1 ms in one second

// M_PI is not always defined by math.h
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// BLUE LED blinking and it follows the pwm signal
#define LED_BLUE LED6
// accelerometer LEDs, each one shows the axis with the biggest value
#define LED_ACC_X  LED4   // green
#define LED_ACC_Y  LED5   // red
#define LED_ACC_Z  LED3   // orange

// Sends a string literal to the pc. sizeof counts the final '\0', so we remove it.
#define SEND_TEXT(msg)  CDC_Transmit_FS((uint8_t *)(msg), sizeof(msg) - 1)
// number of elements of an array, calculated at compile time
#define TABLE_SIZE(t)  (sizeof(t) / sizeof((t)[0]))

// pwm period limits in ticks of 0.1 ms
#define PWM_PERIOD_MIN_TICKS   2000    // 0.2 s -> 5 Hz
#define PWM_PERIOD_MAX_TICKS   50000   // 5 s -> 0.2 Hz
#define BUTTON_DEBOUNCE_TICKS  200     // 20 ms, edges closer than this are bounce
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
const uint8_t ISR_FLAG_RX    = 0x01;  // Received data
const uint8_t ISR_FLAG_TIM10 = 0x02;  // Timer 10 Period elapsed
const uint8_t ISR_FLAG_TIM11 = 0x04;  // Timer 11 Period elapsed
const uint8_t ISR_FLAG_BTN_PRESS   = 0x08;  // User button pressed
const uint8_t ISR_FLAG_BTN_RELEASE = 0x10;  // User button released

// This is the only variable that we will modify both in the ISR and in the main loop
// It has to be declared volatile to prevent the compiler from optimizing it out.
volatile uint8_t isr_flags = 0;

// Commands that we will receive from the PC
const uint8_t COMMAND_CHANGE_FREQ[] = "changefreq"; // Change the frequency
const uint8_t COMMAND_CHANGE_DUT[] = "changedut"; // Change the duty cycle
const uint8_t COMMAND_STOP[]        = "stop"; // Go to stop mode
const uint8_t COMMAND_STANDBY[] = "standby"; // Go to standby mode
const uint8_t COMMAND_LED_PWM[] = "ledpwm"; // LED blink follows the pwm
const uint8_t COMMAND_LED_MAN[] = "ledman"; // LED blink is controlled by commands
const uint8_t COMMAND_LED_ON[]  = "ledon";  // Turn the LED blink on
const uint8_t COMMAND_LED_OFF[] = "ledoff"; // Turn the LED blink off
const uint8_t COMMAND_PWM_MAN[] = "pwmman"; // Set the pwm period with the user button
const uint8_t COMMAND_MUTE[]    = "mute";   // Mute the audio
const uint8_t COMMAND_UNMUTE[]  = "unmute"; // Un-mute the audio
const uint8_t COMMAND_ACC_ON[]  = "accon";  // Enable the accelerometer
const uint8_t COMMAND_ACC_OFF[] = "accoff"; // Disable the accelerometer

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

// user button, written in the exti callback and read in the main loop
static volatile uint8_t  btn_down = 0;         // 1 while the button is pressed
static volatile uint32_t btn_last_edge = 0;    // timer 2 value at the last accepted edge
static volatile uint32_t btn_press_stamp = 0;  // timer 2 value when it was pressed
static volatile uint32_t btn_hold_ticks = 0;   // how long it was held, in ticks

// state of the pwmman command (only used in the main loop)
static uint8_t pwmman_waiting = 0;    // command received, waiting for the button
static uint8_t pwmman_measuring = 0;  // button pressed, waiting for the release

// Audio buffer, stereo (left and right samples), so 2 values for each frame
int16_t buffer_audio[2 * AUDIO_MAX_FRAMES];
static uint8_t audio_muted = 0;

// usb handle, it is defined in usb_device.c
extern USBD_HandleTypeDef hUsbDeviceFS;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

// Interrupt handlers
void handle_new_line();
void handle_timer10();
static void pwm_get_ticks(uint32_t *high, uint32_t *low);
static void pwm_start(void);
static void pwm_stop(void);
static void change_freq(void);
static void change_dut(void);
void handle_button_press();
void handle_button_release();
static uint32_t audio_tone_hz(void);
static uint32_t audio_fill_table(uint32_t tone_hz);
static void audio_start(void);
static void audio_update(void);
void handle_timer11();
static void acc_enable(void);
static void acc_disable(void);
// Commands
void go_to_stop();
void go_to_standby();

// Helper functions
void init_codec_and_play();
static void clear_isr_flag(uint8_t mask);
static uint8_t take_isr_flag(uint8_t mask);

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
  // the accelerometer LEDs, they start off
  BSP_LED_Init(LED_ACC_X);
  BSP_LED_Init(LED_ACC_Y);
  BSP_LED_Init(LED_ACC_Z);

  pwm_start();

  // timer 2 is a free running 32 bit counter, we use it to timestamp the button edges
  HAL_TIM_Base_Start(&htim2);

  // start the audio codec and play the sine for the default pwm frequency
  init_codec_and_play();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // Block the interrupts while we check the flags. An interrupt that arrives now stays
    // pending, so it wakes the WFI at once and the flag is never lost before the sleep.
    __disable_irq();
    if (isr_flags == 0)
    {
      // Go to sleep, waiting for interrupt (WFI).
      HAL_PWR_EnterSLEEPMode(PWR_MAINREGULATOR_ON,PWR_SLEEPENTRY_WFI);
    }
    // The pending callback runs here and sets its flag
    __enable_irq();

    // take_isr_flag reads and clears the flag in one step, with the interrupts blocked
    if (take_isr_flag(ISR_FLAG_RX))
    {
      handle_new_line();
    }
    if (take_isr_flag(ISR_FLAG_TIM10))
    {
      handle_timer10();
    }
    if (take_isr_flag(ISR_FLAG_TIM11))
    {
      handle_timer11();
    }
    if (take_isr_flag(ISR_FLAG_BTN_PRESS))
    {
      handle_button_press();
    }
    if (take_isr_flag(ISR_FLAG_BTN_RELEASE))
    {
      handle_button_release();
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

    // Signal the main that there is a new line ready to be checked.
    // An empty line (just Enter) is ignored.
    if (line_buffer[0] != '\0')
    {
      memcpy(line_ready_buffer, line_buffer, processed);
      isr_flags |= ISR_FLAG_RX;
    }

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
  else if (memcmp(line_ready_buffer, COMMAND_STANDBY, sizeof(COMMAND_STANDBY)) == 0)
  {
    go_to_standby();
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
    pwm_stop();
    BSP_LED_Off(LED_BLUE);
    SEND_TEXT("LED_BLUE in manual mode (off)\r\n");
  }
  else if (memcmp(line_ready_buffer, COMMAND_LED_ON, sizeof(COMMAND_LED_ON)) == 0)
  {
    // ledon and ledoff only make sense in manual mode, so they switch to it
    led_pwm_mode = 0;
    pwm_stop();
    BSP_LED_On(LED_BLUE);
    SEND_TEXT("LED_BLUE on (manual mode)\r\n");
  }
  else if (memcmp(line_ready_buffer, COMMAND_LED_OFF, sizeof(COMMAND_LED_OFF)) == 0)
  {
    led_pwm_mode = 0;
    pwm_stop();
    BSP_LED_Off(LED_BLUE);
    SEND_TEXT("LED_BLUE off (manual mode)\r\n");
  }
  else if (memcmp(line_ready_buffer, COMMAND_PWM_MAN, sizeof(COMMAND_PWM_MAN)) == 0)
  {
    // the time of the next button press becomes the pwm period,
    // it is calculated in handle_button_release()
    pwmman_waiting = 1;
    pwmman_measuring = 0;
    SEND_TEXT("Hold the user button, the time will be the PWM period\r\n");
  }
  else if (memcmp(line_ready_buffer, COMMAND_MUTE, sizeof(COMMAND_MUTE)) == 0)
  {
    audio_muted = 1;
    cs43l22_mute();
    SEND_TEXT("Audio muted\r\n");
  }
  else if (memcmp(line_ready_buffer, COMMAND_UNMUTE, sizeof(COMMAND_UNMUTE)) == 0)
  {
    audio_muted = 0;
    cs43l22_unmute();
    SEND_TEXT("Audio un-muted\r\n");
  }
  else if (memcmp(line_ready_buffer, COMMAND_ACC_ON, sizeof(COMMAND_ACC_ON)) == 0)
  {
    acc_enable();
  }
  else if (memcmp(line_ready_buffer, COMMAND_ACC_OFF, sizeof(COMMAND_ACC_OFF)) == 0)
  {
    acc_disable();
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
  __HAL_TIM_SET_AUTORELOAD(&htim10, high - 1);
  __HAL_TIM_SET_COUNTER(&htim10, 0);
  // clear the update flag, otherwise we get an interrupt as soon as we enable it
  __HAL_TIM_CLEAR_FLAG(&htim10, TIM_FLAG_UPDATE);
  clear_isr_flag(ISR_FLAG_TIM10);
  HAL_TIM_Base_Start_IT(&htim10);
}

/**
* @brief Stop the pwm timer, so in manual mode it does not wake the cpu for nothing
* @retval None
*/
static void pwm_stop(void)
{
  HAL_TIM_Base_Stop_IT(&htim10);
  clear_isr_flag(ISR_FLAG_TIM10);
}

static void change_freq(void)
{
    // next value of the table, after the last one we go back to the first.
    frequency_state_index = (frequency_state_index + 1) % TABLE_SIZE(pwm_period_table);
    pwm_period_ticks = pwm_period_table[frequency_state_index];

    // the tone follows the pwm frequency
    audio_update();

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
* @brief Timer 10 elapsed: switch between the high and the low part of the pwm
* @retval None
*/
void handle_timer10()
{
  if (!led_pwm_mode)
  {
    return;
  }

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
  // the sine is made for the current pwm frequency
  audio_start();
}

// The callbacks set the flags and the main loop clears them. A clear is read, change and
// write, so a callback in the middle would be overwritten. We block the interrupts for these
// few instructions. Every interrupt has the same priority, so callbacks never interrupt each
// other and they do not need this protection.
static void clear_isr_flag(uint8_t mask)
{
  __disable_irq();
  isr_flags &= ~mask;
  __enable_irq();
}

// Same, but it also tells if the flag was set
static uint8_t take_isr_flag(uint8_t mask)
{
  __disable_irq();
  uint8_t was_set = isr_flags & mask;
  isr_flags &= ~mask;
  __enable_irq();
  return was_set;
}

/**
* @brief Go to stop mode
* @retval None
*/
void go_to_stop()
{
  // Gpio pins keep their state in stop mode, a LED left on would waste current
  BSP_LED_Off(LED_BLUE);
  BSP_LED_Off(LED_ACC_X);
  BSP_LED_Off(LED_ACC_Y);
  BSP_LED_Off(LED_ACC_Z);

  // To avoid noise during stop mode
  cs43l22_stop();

  // Required otherwise the audio wont work after wakeup
  HAL_I2S_DeInit(&hi2s3);

  // The 48 MHz usb clock stops in stop mode and the usb connection does not survive it.
  // We switch usb off here and start it again after wake up.
  USBD_DeInit(&hUsbDeviceFS);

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

  // Start usb again, it needs the system clock that was restored above
  MX_USB_DEVICE_Init();

  // Required otherwise the audio wont work after wakeup
  MX_I2S3_Init();

  init_codec_and_play();

  // Timer 10 was frozen while the LED was off, so start the pwm again
  if (led_pwm_mode)
  {
    pwm_start();
  }

  // The press that woke the board up is not a command, so we drop it
  clear_isr_flag(ISR_FLAG_BTN_PRESS);
}

/**
* @brief Go to standby mode. The ram and the registers are lost, only the reset button
*        wakes the board and the program starts again from the beginning.
* @retval None
*/
void go_to_standby()
{
  // A pending timer interrupt would make the WFI return without going to sleep
  HAL_TIM_Base_Stop_IT(&htim10);
  HAL_TIM_Base_Stop_IT(&htim11);

  // To avoid noise from the codec, it is a separate chip and keeps running
  cs43l22_stop();

  // The 1 ms tick interrupt could also cancel the sleep
  HAL_SuspendTick();

  // Clear the wake up flag before entering standby
  __HAL_PWR_CLEAR_FLAG(PWR_FLAG_WU);

  HAL_PWR_EnterSTANDBYMode();

  // Never reached: after standby the board restarts with a reset
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if(htim->Instance == htim10.Instance) {
    isr_flags |= ISR_FLAG_TIM10;
  } else if (htim->Instance == htim11.Instance) {
    isr_flags |= ISR_FLAG_TIM11;
  }
}

// EXTI callback of the user button (PA0), called on both edges. The button is high
// when pressed. We read timer 2 here and not in the main loop, so the measured time
// does not depend on how busy the main loop is. Edges too close to the last accepted
// one are contact bounce and are ignored.
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin != B1_Pin)
  {
    return;
  }

  uint32_t now = __HAL_TIM_GET_COUNTER(&htim2);
  if ((uint32_t)(now - btn_last_edge) < BUTTON_DEBOUNCE_TICKS)
  {
    return;
  }
  btn_last_edge = now;

  if (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_SET)
  {
    // pressed
    if (!btn_down)
    {
      btn_down = 1;
      btn_press_stamp = now;
      isr_flags |= ISR_FLAG_BTN_PRESS;
    }
  }
  else
  {
    // released
    if (btn_down)
    {
      btn_down = 0;
      btn_hold_ticks = now - btn_press_stamp;
      isr_flags |= ISR_FLAG_BTN_RELEASE;
    }
  }
}

// The user button was pressed
void handle_button_press()
{
  if (pwmman_waiting)
  {
    // the time was already saved in the exti callback
    pwmman_measuring = 1;
  }
  else if (!led_pwm_mode)
  {
    // in manual mode the button toggles the blink LED
    BSP_LED_Toggle(LED_BLUE);
  }
}

// The user button was released. If pwmman was requested, the time it was held
// is the new pwm period.
void handle_button_release()
{
  if (pwmman_waiting && pwmman_measuring)
  {
    uint32_t period = btn_hold_ticks;

    // keep the pwm in a range that makes sense
    if (period < PWM_PERIOD_MIN_TICKS)
    {
      period = PWM_PERIOD_MIN_TICKS;
    }
    if (period > PWM_PERIOD_MAX_TICKS)
    {
      period = PWM_PERIOD_MAX_TICKS;
    }

    pwmman_waiting = 0;
    pwmman_measuring = 0;

    pwm_period_ticks = period;

    // the tone follows the pwm frequency
    audio_update();

    if (led_pwm_mode)
    {
      pwm_start();
    }
    SEND_TEXT("PWM period set from the button\r\n");
  }
}

// Frequency of the audio tone for the current pwm period: 1 Hz of pwm = 1 kHz of audio,
// so tone = 1000 / period in seconds.
static uint32_t audio_tone_hz(void)
{
  return PWM_TO_AUDIO_FACTOR * TICKS_PER_SECOND / pwm_period_ticks;
}

// Fill buffer_audio with one period of a stereo sine and return the number of frames.
// The DMA plays the buffer in a loop, and one whole period fits exactly, so there is
// no click when it restarts. The number of frames is a whole number, so the tone can
// be a little off (1 kHz gives about 1019 Hz), which is hard to notice by ear.
static uint32_t audio_fill_table(uint32_t tone_hz)
{
  uint32_t frames = AUDIO_FS_HZ / tone_hz;

  for (uint32_t k = 0; k < frames; k++)
  {
    int16_t sample = (int16_t)(AUDIO_AMPLITUDE * sin(2.0 * M_PI * k / frames));
    buffer_audio[2 * k] = sample;      // left
    buffer_audio[2 * k + 1] = sample;  // right
  }
  return frames;
}

// Build the sine for the current pwm frequency and start the DMA playback (circular
// mode), keeping the mute setting.
static void audio_start(void)
{
  uint32_t frames = audio_fill_table(audio_tone_hz());
  cs43l22_play(buffer_audio, 2 * frames);
  if (audio_muted)
  {
    // cs43l22_play un-mutes the codec, so we mute it again
    cs43l22_mute();
  }
}

// The pwm frequency changed: play the new sine. The length of the circular buffer
// changes, so the DMA has to be restarted (cs43l22_stop stops it and cs43l22_play
// starts it again).
static void audio_update(void)
{
  cs43l22_stop();
  audio_start();
}

// Start reading the accelerometer every 10 ms with timer 11
static void acc_enable(void)
{
  BSP_ACCELERO_Init();
  HAL_TIM_Base_Start_IT(&htim11);
  SEND_TEXT("Accelerometer enabled\r\n");
}

// Stop the readings (timer stopped) and turn all the accelerometer LEDs off
static void acc_disable(void)
{
  HAL_TIM_Base_Stop_IT(&htim11);
  clear_isr_flag(ISR_FLAG_TIM11);
  BSP_LED_Off(LED_ACC_X);
  BSP_LED_Off(LED_ACC_Y);
  BSP_LED_Off(LED_ACC_Z);
  SEND_TEXT("Accelerometer disabled\r\n");
}

// Timer 11 elapsed (every 10 ms): read the accelerometer and turn on the LED of the
// axis with the biggest absolute value.
void handle_timer11()
{
  int16_t xyz[3];
  BSP_ACCELERO_GetXYZ(xyz);

  int ax = abs(xyz[0]);
  int ay = abs(xyz[1]);
  int az = abs(xyz[2]);

  BSP_LED_Off(LED_ACC_X);
  BSP_LED_Off(LED_ACC_Y);
  BSP_LED_Off(LED_ACC_Z);

  // all zero: leave all the LEDs off
  if (ax == 0 && ay == 0 && az == 0)
  {
    return;
  }

  if (ax >= ay && ax >= az)
  {
    BSP_LED_On(LED_ACC_X);
  }
  else if (ay >= az)
  {
    BSP_LED_On(LED_ACC_Y);
  }
  else
  {
    BSP_LED_On(LED_ACC_Z);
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
