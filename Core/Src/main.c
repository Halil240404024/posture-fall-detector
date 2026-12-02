/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  *                   Posture & Fall Detector - Step 7: posture + fall + LEDs + OLED + buzzer
  *
  *   Posture : blue USER button saves the upright position; slouching longer
  *             than POSTURE_HOLD_MS gives a warning.
  *   Fall    : free fall -> impact -> lying still with changed orientation
  *             => alarm. The user can cancel within FALL_CANCEL_MS with the
  *             blue button, otherwise it becomes an emergency.
  *   LEDs    : green = normal, yellow = slouching (blinks on warning),
  *             red = fall alarm (blinks) / emergency (solid).
  *   OLED    : 0.96" SSD1306 on the same I2C bus shows the current state.
  *   Buzzer  : D9 (PC7, TIM3 channel 2 PWM). Beeps on posture warning,
  *             beep-beep on fall alarm, siren on emergency.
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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <math.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* One converted IMU reading */
typedef struct
{
  float ax, ay, az;   /* acceleration in g        */
  float gx, gy, gz;   /* angular rate in deg/s    */
} ImuSample;

/* Simple 3D vector */
typedef struct
{
  float x, y, z;
} Vec3;

/* Posture state machine */
typedef enum
{
  POSTURE_UNCALIBRATED = 0,  /* waiting for the user to press the button   */
  POSTURE_GOOD,              /* close to the saved upright position         */
  POSTURE_SLOUCHING,         /* tilted, but not long enough for a warning   */
  POSTURE_WARNING            /* tilted for too long: warn the user          */
} PostureState;

/* Fall detection state machine */
typedef enum
{
  FALL_IDLE = 0,             /* normal activity, watching for a fall        */
  FALL_FREEFALL,             /* |a| close to 0: body is falling             */
  FALL_IMPACT,               /* hit the ground, waiting for vibrations to end */
  FALL_CHECK_STILL,          /* is the person lying still afterwards?       */
  FALL_ALARM,                /* fall confirmed, user can still cancel       */
  FALL_EMERGENCY             /* no response: call for help                  */
} FallState;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* MPU6050 I2C address (AD0 pin left unconnected = 0x68), shifted for HAL */
#define MPU6050_ADDR            (0x68 << 1)

/* MPU6050 registers used in this project */
#define MPU_REG_SMPLRT_DIV      0x19
#define MPU_REG_CONFIG          0x1A
#define MPU_REG_GYRO_CONFIG     0x1B
#define MPU_REG_ACCEL_CONFIG    0x1C
#define MPU_REG_ACCEL_XOUT_H    0x3B
#define MPU_REG_PWR_MGMT_1      0x6B
#define MPU_REG_WHO_AM_I        0x75

/* Sensor scale factors (from the MPU6050 datasheet) */
#define ACCEL_LSB_PER_G         4096.0f   /* +-8 g range: needed for fall impacts */
#define GYRO_LSB_PER_DPS        131.0f    /* +-250 deg/s range */

/* Timing */
#define SAMPLE_PERIOD_MS        10U       /* 100 Hz sensor loop */
#define STATUS_PRINT_MS         500U      /* status line twice per second */
#define LED_BLINK_MS            500U      /* normal heartbeat */
#define LED_WARNING_BLINK_MS    100U      /* posture warning */
#define LED_ALARM_BLINK_MS      50U       /* fall alarm */
#define BUTTON_DEBOUNCE_MS      50U
#define MPU_CHECK_PERIOD_MS     1000U     /* how often the sensor settings are verified */
#define MPU_MAX_READ_ERRORS     5U        /* consecutive errors before a bus/sensor restart */

/* Complementary filter on the gravity direction:
   98 % gyro prediction (smooth) + 2 % accelerometer (no long-term drift) */
#define COMP_ALPHA              0.98f
#define RAD_TO_DEG              57.2957795f
#define DEG_TO_RAD              0.01745329f

/* Posture parameters */
#define POSTURE_THRESHOLD_DEG   20.0f     /* tilt from upright that counts as slouching */
#define POSTURE_HYSTERESIS_DEG  5.0f      /* must come back below 15 deg to be "good" again */
#define POSTURE_HOLD_MS         5000U     /* demo value; about 30000 for real daily use */

/* Fall detection parameters (tune them with the test results) */
#define FREEFALL_G              0.5f      /* |a| below this = free fall                 */
#define FREEFALL_MIN_MS         60U       /* free fall must last at least this long     */
#define IMPACT_G                2.5f      /* |a| above this after a free fall = impact  */
#define IMPACT_DIRECT_G         3.5f      /* very hard hit counts even without free fall */
#define IMPACT_WINDOW_MS        1000U     /* impact must follow the free fall within this */
#define IMPACT_SETTLE_MS        500U      /* ignore the vibrations right after the hit  */
#define STILL_TIME_MS           2000U     /* must lie still this long to confirm        */
#define STILL_WINDOW_MS         6000U     /* ...within this time after the impact       */
#define STILL_ACC_TOL_G         0.3f      /* "still" = |a| within 1 g +- this           */
#define STILL_GYRO_DPS          40.0f     /* "still" = rotation slower than this        */
#define FALL_REQUIRE_ORIENTATION 1        /* 1 = body orientation must change as well   */
#define FALL_ORIENT_CHANGE_DEG  45.0f     /* e.g. upright -> lying is about 90 deg      */
#define FALL_CANCEL_MS          10000U    /* time to press "I am OK"                    */
#define EMERGENCY_REPEAT_MS     2000U     /* emergency message repeat period            */
#define POST_FALL_MUTE_MS       15000U    /* no posture warnings right after a fall     */

/* External status LEDs (each LED with a 330 ohm resistor to GND).
   Configured in user code, so CubeMX does not need to be changed. */
#define LED_GREEN_PORT          GPIOA     /* D7 */
#define LED_GREEN_PIN           GPIO_PIN_8
#define LED_YELLOW_PORT         GPIOB     /* D6 */
#define LED_YELLOW_PIN          GPIO_PIN_10
#define LED_RED_PORT            GPIOA     /* D8 */
#define LED_RED_PIN             GPIO_PIN_9
#define LED_FAST_BLINK_MS       100U

/* External push button (works exactly like the blue USER button).
   One leg to D2, the diagonally opposite leg to GND; internal pull-up. */
#define EXT_BTN_PORT            GPIOA     /* D2 */
#define EXT_BTN_PIN             GPIO_PIN_10

/* Buzzer on D9 = PC7. A passive buzzer needs a tone (PWM from TIM3 CH2);
   an active buzzer only needs on/off. Set to 1 if your buzzer is ACTIVE
   (it beeps by itself when connected to 3.3 V). */
#define BUZZER_IS_ACTIVE        1
#define BUZZER_PORT             GPIOC
#define BUZZER_PIN              GPIO_PIN_7
#define TIM_CLOCK_HZ            84000000U  /* TIM3 clock with this clock setup  */
#define TONE_LOW_HZ             2000U
#define TONE_HIGH_HZ            3000U
#define TONE_BEEP_HZ            2700U

/* OLED display (SSD1306, 128x64, I2C address 0x3C or 0x3D) */
#define OLED_WIDTH              128U
#define OLED_HEIGHT             64U
#define OLED_UPDATE_MS          500U      /* screen refresh period              */
#define OLED_MAX_ERRORS         3U        /* give up on the display after this  */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

/* Idle levels of the I2C lines, read before the I2C peripheral takes the pins */
static GPIO_PinState scl_idle = GPIO_PIN_RESET;
static GPIO_PinState sda_idle = GPIO_PIN_RESET;

/* Gyroscope offset measured at start-up while the sensor is still */
static float gyro_bias_x = 0.0f;
static float gyro_bias_y = 0.0f;
static float gyro_bias_z = 0.0f;

/* Accelerometer scale actually in use [LSB per g]. Starts from the datasheet
   value and is corrected at start-up by measuring gravity (1 g) while still,
   because some MPU6050 modules (clones) do not behave exactly as documented. */
static float accel_lsb_per_g = ACCEL_LSB_PER_G;

/* Estimated direction of gravity in sensor coordinates (unit vector) */
static Vec3 g_est = {0.0f, 0.0f, 1.0f};

/* Gravity direction saved when the user pressed the button (upright posture) */
static Vec3 g_ref = {0.0f, 0.0f, 1.0f};

/* Last gravity direction during calm activity: "orientation before the fall" */
static Vec3 g_stable = {0.0f, 0.0f, 1.0f};

/* Posture tracking */
static PostureState posture_state = POSTURE_UNCALIBRATED;
static uint32_t slouch_start_ms = 0;
static uint32_t time_good_ms    = 0;
static uint32_t time_bad_ms     = 0;

/* Fall detection */
static FallState fall_state       = FALL_IDLE;
static Vec3      g_before_fall    = {0.0f, 0.0f, 1.0f};
static uint8_t   ff_candidate     = 0;     /* |a| just went below FREEFALL_G */
static uint32_t  ff_candidate_ms  = 0;
static uint32_t  fall_phase_ms    = 0;     /* when the current phase started */
static float     ff_min_g         = 1.0f;  /* lowest |a| during free fall    */
static float     impact_peak_g    = 0.0f;  /* highest |a| during impact      */
static uint32_t  still_since_ms   = 0;     /* start of the current still period */
static uint32_t  last_alarm_msg_ms = 0;
static uint32_t  posture_mute_until_ms = 0;  /* posture warnings off until then */
static uint32_t  beep_until_ms = 0;          /* short confirmation beep        */
static uint32_t  buzzer_freq_now = 0;        /* 0 = silent                     */

/* OLED */
static uint8_t  oled_addr = 0;                    /* 0 = no display found */
static uint8_t  oled_errors = 0;
static uint8_t  oled_buf[OLED_WIDTH * OLED_HEIGHT / 8];

/* Classic 5x7 font, ASCII 32 (space) to 126 (~). Each character is 5 columns,
   bit 0 is the top pixel of the column. */
static const uint8_t font5x7[95][5] =
{
  {0x00,0x00,0x00,0x00,0x00}, {0x00,0x00,0x5F,0x00,0x00}, {0x00,0x07,0x00,0x07,0x00},
  {0x14,0x7F,0x14,0x7F,0x14}, {0x24,0x2A,0x7F,0x2A,0x12}, {0x23,0x13,0x08,0x64,0x62},
  {0x36,0x49,0x55,0x22,0x50}, {0x00,0x05,0x03,0x00,0x00}, {0x00,0x1C,0x22,0x41,0x00},
  {0x00,0x41,0x22,0x1C,0x00}, {0x14,0x08,0x3E,0x08,0x14}, {0x08,0x08,0x3E,0x08,0x08},
  {0x00,0x50,0x30,0x00,0x00}, {0x08,0x08,0x08,0x08,0x08}, {0x00,0x60,0x60,0x00,0x00},
  {0x20,0x10,0x08,0x04,0x02}, {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00},
  {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31}, {0x18,0x14,0x12,0x7F,0x10},
  {0x27,0x45,0x45,0x45,0x39}, {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03},
  {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E}, {0x00,0x36,0x36,0x00,0x00},
  {0x00,0x56,0x36,0x00,0x00}, {0x08,0x14,0x22,0x41,0x00}, {0x14,0x14,0x14,0x14,0x14},
  {0x00,0x41,0x22,0x14,0x08}, {0x02,0x01,0x51,0x09,0x06}, {0x32,0x49,0x79,0x41,0x3E},
  {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36}, {0x3E,0x41,0x41,0x41,0x22},
  {0x7F,0x41,0x41,0x22,0x1C}, {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01},
  {0x3E,0x41,0x49,0x49,0x7A}, {0x7F,0x08,0x08,0x08,0x7F}, {0x00,0x41,0x7F,0x41,0x00},
  {0x20,0x40,0x41,0x3F,0x01}, {0x7F,0x08,0x14,0x22,0x41}, {0x7F,0x40,0x40,0x40,0x40},
  {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F}, {0x3E,0x41,0x41,0x41,0x3E},
  {0x7F,0x09,0x09,0x09,0x06}, {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46},
  {0x46,0x49,0x49,0x49,0x31}, {0x01,0x01,0x7F,0x01,0x01}, {0x3F,0x40,0x40,0x40,0x3F},
  {0x1F,0x20,0x40,0x20,0x1F}, {0x3F,0x40,0x38,0x40,0x3F}, {0x63,0x14,0x08,0x14,0x63},
  {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}, {0x00,0x7F,0x41,0x41,0x00},
  {0x02,0x04,0x08,0x10,0x20}, {0x00,0x41,0x41,0x7F,0x00}, {0x04,0x02,0x01,0x02,0x04},
  {0x40,0x40,0x40,0x40,0x40}, {0x00,0x01,0x02,0x04,0x00}, {0x20,0x54,0x54,0x54,0x78},
  {0x7F,0x48,0x44,0x44,0x38}, {0x38,0x44,0x44,0x44,0x20}, {0x38,0x44,0x44,0x48,0x7F},
  {0x38,0x54,0x54,0x54,0x18}, {0x08,0x7E,0x09,0x01,0x02}, {0x0C,0x52,0x52,0x52,0x3E},
  {0x7F,0x08,0x04,0x04,0x78}, {0x00,0x44,0x7D,0x40,0x00}, {0x20,0x40,0x44,0x3D,0x00},
  {0x7F,0x10,0x28,0x44,0x00}, {0x00,0x41,0x7F,0x40,0x00}, {0x7C,0x04,0x18,0x04,0x78},
  {0x7C,0x08,0x04,0x04,0x78}, {0x38,0x44,0x44,0x44,0x38}, {0x7C,0x14,0x14,0x14,0x08},
  {0x08,0x14,0x14,0x18,0x7C}, {0x7C,0x08,0x04,0x04,0x08}, {0x48,0x54,0x54,0x54,0x20},
  {0x04,0x3F,0x44,0x40,0x20}, {0x3C,0x40,0x40,0x20,0x7C}, {0x1C,0x20,0x40,0x20,0x1C},
  {0x3C,0x40,0x30,0x40,0x3C}, {0x44,0x28,0x10,0x28,0x44}, {0x0C,0x50,0x50,0x50,0x3C},
  {0x44,0x64,0x54,0x4C,0x44}, {0x00,0x08,0x36,0x41,0x00}, {0x00,0x00,0x7F,0x00,0x00},
  {0x00,0x41,0x36,0x08,0x00}, {0x10,0x08,0x08,0x10,0x08}
};

/* Statistics for the test table in the report */
static uint32_t fall_count      = 0;
static uint32_t cancel_count    = 0;
static uint32_t emergency_count = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* Redirect printf() to USART2 (ST-Link virtual COM port, 115200 baud) */
int __io_putchar(int ch)
{
  HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
  return ch;
}

/* printf of newlib-nano has no %f by default, so floats are formatted by hand.
   decimals: 1 or 2 */
static const char *fmt_float(float v, int decimals, char *buf, size_t len)
{
  int32_t scale = (decimals == 2) ? 100 : 10;
  int32_t t = (int32_t)(v * (float)scale + ((v >= 0.0f) ? 0.5f : -0.5f));
  const char *sign = (t < 0) ? "-" : "";
  if (t < 0)
  {
    t = -t;
  }
  if (decimals == 2)
  {
    snprintf(buf, len, "%s%ld.%02ld", sign, (long)(t / scale), (long)(t % scale));
  }
  else
  {
    snprintf(buf, len, "%s%ld.%ld", sign, (long)(t / scale), (long)(t % scale));
  }
  return buf;
}

/* ---------------- MPU6050 low-level access ---------------- */

static HAL_StatusTypeDef mpu_write(uint8_t reg, uint8_t value)
{
  return HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                           &value, 1, 100);
}

static HAL_StatusTypeDef mpu_read(uint8_t reg, uint8_t *buf, uint16_t len)
{
  return HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                          buf, len, 100);
}

/* Wake the sensor up and configure ranges / sample rate / filter */
static HAL_StatusTypeDef mpu_init(void)
{
  uint8_t who = 0;

  if (mpu_read(MPU_REG_WHO_AM_I, &who, 1) != HAL_OK)
  {
    return HAL_ERROR;
  }
  printf("MPU6050 WHO_AM_I = 0x%02X (expected 0x68)\r\n", who);

  if (mpu_write(MPU_REG_PWR_MGMT_1, 0x01) != HAL_OK)   /* wake up, clock = gyro X PLL */
  {
    return HAL_ERROR;
  }
  HAL_Delay(100);

  if (mpu_write(MPU_REG_SMPLRT_DIV, 9) != HAL_OK)      /* 1 kHz / (1 + 9) = 100 Hz */
  {
    return HAL_ERROR;
  }
  if (mpu_write(MPU_REG_CONFIG, 0x03) != HAL_OK)       /* digital low-pass ~44 Hz */
  {
    return HAL_ERROR;
  }
  if (mpu_write(MPU_REG_GYRO_CONFIG, 0x00) != HAL_OK)  /* +-250 deg/s */
  {
    return HAL_ERROR;
  }
  if (mpu_write(MPU_REG_ACCEL_CONFIG, 0x10) != HAL_OK) /* +-8 g */
  {
    return HAL_ERROR;
  }

  /* Read the range register back to confirm the setting was accepted */
  uint8_t acfg = 0;
  if (mpu_read(MPU_REG_ACCEL_CONFIG, &acfg, 1) == HAL_OK)
  {
    printf("ACCEL_CONFIG = 0x%02X (expected 0x10 = +-8 g)\r\n", acfg);
  }
  return HAL_OK;
}

/* Read accelerometer + gyroscope in one burst (14 bytes) and convert units */
static HAL_StatusTypeDef mpu_read_sample(ImuSample *s)
{
  uint8_t raw[14];

  if (mpu_read(MPU_REG_ACCEL_XOUT_H, raw, sizeof(raw)) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* Data is big-endian: high byte first. Bytes 6-7 are temperature (unused). */
  int16_t ax = (int16_t)((raw[0]  << 8) | raw[1]);
  int16_t ay = (int16_t)((raw[2]  << 8) | raw[3]);
  int16_t az = (int16_t)((raw[4]  << 8) | raw[5]);
  int16_t gx = (int16_t)((raw[8]  << 8) | raw[9]);
  int16_t gy = (int16_t)((raw[10] << 8) | raw[11]);
  int16_t gz = (int16_t)((raw[12] << 8) | raw[13]);

  s->ax = (float)ax / accel_lsb_per_g;
  s->ay = (float)ay / accel_lsb_per_g;
  s->az = (float)az / accel_lsb_per_g;
  s->gx = (float)gx / GYRO_LSB_PER_DPS - gyro_bias_x;
  s->gy = (float)gy / GYRO_LSB_PER_DPS - gyro_bias_y;
  s->gz = (float)gz / GYRO_LSB_PER_DPS - gyro_bias_z;
  return HAL_OK;
}

/* Sensor calibration, 2 s while still:
   - gyro offset is averaged and later subtracted (otherwise the estimate drifts)
   - the accelerometer must read exactly 1 g at rest: the measured raw value of
     1 g becomes the real scale factor */
static void mpu_calibrate(void)
{
  const int n = 200;
  int ok = 0;
  float sx = 0.0f, sy = 0.0f, sz = 0.0f;
  float s_raw_g = 0.0f;
  ImuSample s;
  char b1[16], b2[16], b3[16];

  gyro_bias_x = 0.0f;
  gyro_bias_y = 0.0f;
  gyro_bias_z = 0.0f;

  printf("Calibrating: keep the sensor still for 2 seconds...\r\n");
  for (int i = 0; i < n; i++)
  {
    if (mpu_read_sample(&s) == HAL_OK)
    {
      sx += s.gx;
      sy += s.gy;
      sz += s.gz;
      /* magnitude in raw LSB = magnitude in g * current scale */
      s_raw_g += sqrtf(s.ax * s.ax + s.ay * s.ay + s.az * s.az) * accel_lsb_per_g;
      ok++;
    }
    HAL_Delay(SAMPLE_PERIOD_MS);
  }

  if (ok > 0)
  {
    gyro_bias_x = sx / (float)ok;
    gyro_bias_y = sy / (float)ok;
    gyro_bias_z = sz / (float)ok;

    float measured = s_raw_g / (float)ok;
    if ((measured > 1000.0f) && (measured < 20000.0f))
    {
      accel_lsb_per_g = measured;
    }
  }

  printf("Gyro bias [deg/s]: x=%s y=%s z=%s\r\n",
         fmt_float(gyro_bias_x, 2, b1, sizeof(b1)),
         fmt_float(gyro_bias_y, 2, b2, sizeof(b2)),
         fmt_float(gyro_bias_z, 2, b3, sizeof(b3)));
  printf("Accel scale: %ld LSB/g (datasheet: 4096 for +-8 g, 16384 for +-2 g)\r\n",
         (long)(accel_lsb_per_g + 0.5f));
}

/* ---------------- Self-recovery ----------------
   A loose wire can cut the sensor's power for a moment. The MPU6050 then
   restarts with its default settings (+-2 g), so every acceleration would read
   about 4x too large. These functions detect that and restore the settings. */

/* Restart the I2C peripheral and re-apply the sensor settings */
static void mpu_recover(void)
{
  printf(">>> Sensor connection lost - restarting I2C and MPU6050...\r\n");
  HAL_I2C_DeInit(&hi2c1);
  MX_I2C1_Init();
  if (mpu_init() == HAL_OK)
  {
    printf(">>> MPU6050 recovered.\r\n");
  }
}

/* Verify that the range register still holds our setting (0x10 = +-8 g) */
static void mpu_check_config(void)
{
  uint8_t acfg = 0;
  if (mpu_read(MPU_REG_ACCEL_CONFIG, &acfg, 1) != HAL_OK)
  {
    return;   /* read errors are handled by the error counter */
  }
  if (acfg != 0x10)
  {
    printf(">>> MPU6050 settings lost (sensor was reset) - re-applying...\r\n");
    (void)mpu_init();
  }
}

/* ---------------- Vector helpers ---------------- */

static Vec3 vec_normalize(Vec3 v)
{
  float n = sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
  if (n > 1e-6f)
  {
    v.x /= n;
    v.y /= n;
    v.z /= n;
  }
  return v;
}

/* Angle in degrees between two unit vectors */
static float vec_angle_deg(Vec3 a, Vec3 b)
{
  float d = a.x * b.x + a.y * b.y + a.z * b.z;
  if (d > 1.0f)
  {
    d = 1.0f;
  }
  if (d < -1.0f)
  {
    d = -1.0f;
  }
  return acosf(d) * RAD_TO_DEG;
}

/* ---------------- Gravity direction estimate ----------------
   Works for any mounting orientation of the sensor on the body.
   1) Prediction: a vector fixed in the world, seen from the rotating sensor,
      changes as  dg/dt = -(w x g). The gyro gives w.
   2) Correction: when the total acceleration is close to 1 g (not shaking,
      not falling), the accelerometer points along gravity: blend it in.   */
static void gravity_update(const ImuSample *s, float dt)
{
  float wx = s->gx * DEG_TO_RAD;
  float wy = s->gy * DEG_TO_RAD;
  float wz = s->gz * DEG_TO_RAD;
  Vec3 g = g_est;

  /* w x g */
  Vec3 c;
  c.x = wy * g.z - wz * g.y;
  c.y = wz * g.x - wx * g.z;
  c.z = wx * g.y - wy * g.x;

  /* gyro prediction */
  Vec3 p;
  p.x = g.x - c.x * dt;
  p.y = g.y - c.y * dt;
  p.z = g.z - c.z * dt;

  /* accelerometer correction, only when it can be trusted */
  float a_mag = sqrtf(s->ax * s->ax + s->ay * s->ay + s->az * s->az);
  if ((a_mag > 0.7f) && (a_mag < 1.3f))
  {
    p.x = COMP_ALPHA * p.x + (1.0f - COMP_ALPHA) * (s->ax / a_mag);
    p.y = COMP_ALPHA * p.y + (1.0f - COMP_ALPHA) * (s->ay / a_mag);
    p.z = COMP_ALPHA * p.z + (1.0f - COMP_ALPHA) * (s->az / a_mag);
  }

  g_est = vec_normalize(p);
}

/* ---------------- Buttons (blue USER button B1 or external button, active low) ----
   Returns 1 once per press of either button, after debouncing. */
static uint8_t button_pressed_event(uint32_t now)
{
  static GPIO_PinState last_read   = GPIO_PIN_SET;
  static GPIO_PinState last_stable = GPIO_PIN_SET;
  static uint32_t last_change_ms   = 0;

  GPIO_PinState r = ((HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_RESET) ||
                     (HAL_GPIO_ReadPin(EXT_BTN_PORT, EXT_BTN_PIN) == GPIO_PIN_RESET))
                    ? GPIO_PIN_RESET : GPIO_PIN_SET;
  if (r != last_read)
  {
    last_read = r;
    last_change_ms = now;
  }
  if (((now - last_change_ms) >= BUTTON_DEBOUNCE_MS) && (r != last_stable))
  {
    last_stable = r;
    if (r == GPIO_PIN_RESET)
    {
      return 1;
    }
  }
  return 0;
}

/* ---------------- Posture logic ---------------- */

static const char *posture_name(PostureState st)
{
  switch (st)
  {
    case POSTURE_GOOD:      return "GOOD";
    case POSTURE_SLOUCHING: return "SLOUCHING";
    case POSTURE_WARNING:   return "WARNING";
    default:                return "NOT CALIBRATED";
  }
}

static void posture_calibrate(void)
{
  g_ref = g_est;
  posture_state = POSTURE_GOOD;
  time_good_ms = 0;
  time_bad_ms = 0;
  printf(">>> Calibrated: current position saved as upright posture.\r\n");
}

/* Called every sample with the tilt from the upright reference */
static void posture_update(float tilt_deg, uint32_t now, uint32_t dt_ms)
{
  if (posture_state == POSTURE_UNCALIBRATED)
  {
    return;
  }

  /* Right after a fall the person is lying down: do not nag about posture */
  if ((int32_t)(now - posture_mute_until_ms) < 0)
  {
    posture_state = POSTURE_GOOD;
    return;
  }

  /* Hysteresis: once slouching, the user must come back below 15 deg */
  float limit = (posture_state == POSTURE_GOOD)
              ? POSTURE_THRESHOLD_DEG
              : (POSTURE_THRESHOLD_DEG - POSTURE_HYSTERESIS_DEG);

  if (tilt_deg <= limit)
  {
    if (posture_state == POSTURE_WARNING)
    {
      printf(">>> Posture corrected. Well done!\r\n");
    }
    posture_state = POSTURE_GOOD;
    time_good_ms += dt_ms;
    return;
  }

  /* tilted */
  time_bad_ms += dt_ms;
  if (posture_state == POSTURE_GOOD)
  {
    posture_state = POSTURE_SLOUCHING;
    slouch_start_ms = now;
  }
  else if ((posture_state == POSTURE_SLOUCHING) &&
           ((now - slouch_start_ms) >= POSTURE_HOLD_MS))
  {
    posture_state = POSTURE_WARNING;
    printf("!!! POSTURE WARNING: please sit up straight !!!\r\n");
  }
}

/* Percentage of tracked time spent in good posture */
static uint32_t upright_percent(void)
{
  uint32_t total = time_good_ms + time_bad_ms;
  if (total == 0U)
  {
    return 100U;
  }
  return (uint32_t)(((uint64_t)time_good_ms * 100U) / total);
}

/* ---------------- Fall detection ----------------
   A typical fall has three phases:
     1) free fall : the body drops, |a| goes close to 0 g
     2) impact    : the body hits the ground, |a| jumps well above 1 g
     3) lying     : the person stays still, body orientation has changed
   Only when all of them happen in this order is it reported as a fall.
   This avoids false alarms from sitting down, jumping or bumping the sensor. */

static const char *fall_name(FallState st)
{
  switch (st)
  {
    case FALL_FREEFALL:    return "FREE FALL";
    case FALL_IMPACT:      return "IMPACT";
    case FALL_CHECK_STILL: return "CHECKING";
    case FALL_ALARM:       return "ALARM";
    case FALL_EMERGENCY:   return "EMERGENCY";
    default:               return "IDLE";
  }
}

static void fall_print_stats(void)
{
  printf("    [stats] falls detected=%lu  cancelled=%lu  emergencies=%lu\r\n",
         (unsigned long)fall_count, (unsigned long)cancel_count,
         (unsigned long)emergency_count);
}

static void fall_enter_impact(float a_mag, uint32_t now)
{
  char b1[16];
  fall_state = FALL_IMPACT;
  fall_phase_ms = now;
  impact_peak_g = a_mag;
  printf("[fall] impact: %s g\r\n", fmt_float(a_mag, 2, b1, sizeof(b1)));
}

/* Called every sample */
static void fall_update(const ImuSample *s, float a_mag, uint32_t now)
{
  char b1[16], b2[16];
  float gyro_mag = sqrtf(s->gx * s->gx + s->gy * s->gy + s->gz * s->gz);

  switch (fall_state)
  {
    case FALL_IDLE:
      /* Remember the orientation during calm activity */
      if (fabsf(a_mag - 1.0f) < 0.1f)
      {
        g_stable = g_est;
      }

      if (a_mag < FREEFALL_G)
      {
        if (!ff_candidate)
        {
          ff_candidate = 1;
          ff_candidate_ms = now;
          ff_min_g = a_mag;
          g_before_fall = g_stable;
        }
        if (a_mag < ff_min_g)
        {
          ff_min_g = a_mag;
        }
        if ((now - ff_candidate_ms) >= FREEFALL_MIN_MS)
        {
          fall_state = FALL_FREEFALL;
          fall_phase_ms = ff_candidate_ms;
          ff_candidate = 0;
          printf("[fall] free fall detected (min %s g)\r\n",
                 fmt_float(ff_min_g, 2, b1, sizeof(b1)));
        }
      }
      else
      {
        ff_candidate = 0;
        if (a_mag > IMPACT_DIRECT_G)
        {
          /* hard hit without a clear free fall (e.g. tripping forward) */
          g_before_fall = g_stable;
          fall_enter_impact(a_mag, now);
        }
      }
      break;

    case FALL_FREEFALL:
      if (a_mag < ff_min_g)
      {
        ff_min_g = a_mag;
      }
      if (a_mag > IMPACT_G)
      {
        fall_enter_impact(a_mag, now);
      }
      else if ((now - fall_phase_ms) > IMPACT_WINDOW_MS)
      {
        printf("[fall] free fall without impact - ignored\r\n");
        fall_state = FALL_IDLE;
      }
      break;

    case FALL_IMPACT:
      /* let the vibrations of the hit fade out, keep the peak value */
      if (a_mag > impact_peak_g)
      {
        impact_peak_g = a_mag;
      }
      if ((now - fall_phase_ms) >= IMPACT_SETTLE_MS)
      {
        printf("[fall] peak impact %s g - checking if the person stays still...\r\n",
               fmt_float(impact_peak_g, 2, b1, sizeof(b1)));
        fall_state = FALL_CHECK_STILL;
        fall_phase_ms = now;
        still_since_ms = now;
      }
      break;

    case FALL_CHECK_STILL:
      /* After a fall the body (or a soft surface) can still bounce or slide
         for a moment. Every movement restarts the still timer; the person must
         stay still for STILL_TIME_MS somewhere inside STILL_WINDOW_MS.       */
      if ((fabsf(a_mag - 1.0f) > STILL_ACC_TOL_G) || (gyro_mag > STILL_GYRO_DPS))
      {
        still_since_ms = now;
      }

      if ((now - still_since_ms) < STILL_TIME_MS)
      {
        if ((now - fall_phase_ms) >= STILL_WINDOW_MS)
        {
          printf("[fall] person kept moving after the impact - no alarm\r\n");
          fall_state = FALL_IDLE;
        }
      }
      else
      {
        float change = vec_angle_deg(g_est, g_before_fall);
        printf("[fall] lying still, orientation change %s deg (limit %s)\r\n",
               fmt_float(change, 1, b1, sizeof(b1)),
               fmt_float(FALL_ORIENT_CHANGE_DEG, 1, b2, sizeof(b2)));

        if ((FALL_REQUIRE_ORIENTATION == 0) || (change >= FALL_ORIENT_CHANGE_DEG))
        {
          fall_state = FALL_ALARM;
          fall_phase_ms = now;
          last_alarm_msg_ms = now;
          fall_count++;
          printf("\r\n!!!!!! FALL DETECTED !!!!!!\r\n");
          printf("Press the blue button within %lu s if you are OK.\r\n",
                 (unsigned long)(FALL_CANCEL_MS / 1000U));
        }
        else
        {
          printf("[fall] orientation did not change - not a fall\r\n");
          fall_state = FALL_IDLE;
        }
      }
      break;

    case FALL_ALARM:
      if ((now - fall_phase_ms) >= FALL_CANCEL_MS)
      {
        fall_state = FALL_EMERGENCY;
        emergency_count++;
        last_alarm_msg_ms = 0;   /* print the emergency message immediately */
      }
      else if ((now - last_alarm_msg_ms) >= 1000U)
      {
        last_alarm_msg_ms = now;
        printf("ALARM - %lu s left to cancel\r\n",
               (unsigned long)((FALL_CANCEL_MS - (now - fall_phase_ms) + 999U) / 1000U));
      }
      break;

    case FALL_EMERGENCY:
      if ((last_alarm_msg_ms == 0U) || ((now - last_alarm_msg_ms) >= EMERGENCY_REPEAT_MS))
      {
        last_alarm_msg_ms = now;
        printf("!!! EMERGENCY: no response after the fall - calling for help !!!\r\n");
      }
      break;

    default:
      fall_state = FALL_IDLE;
      break;
  }
}

/* Blue button during an alarm = "I am OK" */
static void fall_cancel(void)
{
  if (fall_state == FALL_ALARM)
  {
    cancel_count++;
    printf(">>> Alarm cancelled by the user (I am OK).\r\n");
  }
  else
  {
    printf(">>> Emergency stopped by the user.\r\n");
  }
  fall_state = FALL_IDLE;
  posture_mute_until_ms = HAL_GetTick() + POST_FALL_MUTE_MS;
  if (posture_state != POSTURE_UNCALIBRATED)
  {
    posture_state = POSTURE_GOOD;
  }
  fall_print_stats();
}

/* ---------------- External status LEDs ---------------- */

static void leds_init(void)
{
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  g.Mode  = GPIO_MODE_OUTPUT_PP;
  g.Pull  = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;

  g.Pin = LED_GREEN_PIN | LED_RED_PIN;      /* both on port A */
  HAL_GPIO_Init(GPIOA, &g);
  g.Pin = LED_YELLOW_PIN;                   /* port B */
  HAL_GPIO_Init(GPIOB, &g);

  /* external button: input with internal pull-up (pressed = 0) */
  g.Pin  = EXT_BTN_PIN;
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(EXT_BTN_PORT, &g);
}

static void leds_set(GPIO_PinState green, GPIO_PinState yellow, GPIO_PinState red)
{
  HAL_GPIO_WritePin(LED_GREEN_PORT,  LED_GREEN_PIN,  green);
  HAL_GPIO_WritePin(LED_YELLOW_PORT, LED_YELLOW_PIN, yellow);
  HAL_GPIO_WritePin(LED_RED_PORT,    LED_RED_PIN,    red);
}

/* Start-up test: each LED lights up once, so the wiring can be checked */
static void leds_self_test(void)
{
  printf("LED test: green, yellow, red...\r\n");
  leds_set(GPIO_PIN_SET, GPIO_PIN_RESET, GPIO_PIN_RESET);
  HAL_Delay(400);
  leds_set(GPIO_PIN_RESET, GPIO_PIN_SET, GPIO_PIN_RESET);
  HAL_Delay(400);
  leds_set(GPIO_PIN_RESET, GPIO_PIN_RESET, GPIO_PIN_SET);
  HAL_Delay(400);
  leds_set(GPIO_PIN_RESET, GPIO_PIN_RESET, GPIO_PIN_RESET);
}

/* Called every loop: shows the current state on the three LEDs */
static void leds_update(uint32_t now)
{
  GPIO_PinState blink = (((now / LED_FAST_BLINK_MS) % 2U) == 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET;

  if (fall_state == FALL_EMERGENCY)
  {
    leds_set(GPIO_PIN_RESET, GPIO_PIN_RESET, GPIO_PIN_SET);   /* red solid    */
  }
  else if (fall_state == FALL_ALARM)
  {
    leds_set(GPIO_PIN_RESET, GPIO_PIN_RESET, blink);          /* red blinking */
  }
  else if (posture_state == POSTURE_WARNING)
  {
    leds_set(GPIO_PIN_RESET, blink, GPIO_PIN_RESET);          /* yellow blinking */
  }
  else if (posture_state == POSTURE_SLOUCHING)
  {
    leds_set(GPIO_PIN_RESET, GPIO_PIN_SET, GPIO_PIN_RESET);   /* yellow solid */
  }
  else
  {
    leds_set(GPIO_PIN_SET, GPIO_PIN_RESET, GPIO_PIN_RESET);   /* green: all good */
  }
}

/* ---------------- Buzzer ----------------
   TIM3 is set up directly with its registers: 84 MHz / 84 = 1 MHz counter,
   the period (ARR) sets the tone frequency, CCR2 = half period = 50 % duty. */

static void buzzer_init(void)
{
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOC_CLK_ENABLE();
  g.Pin   = BUZZER_PIN;
  g.Pull  = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;

#if BUZZER_IS_ACTIVE
  g.Mode = GPIO_MODE_OUTPUT_PP;
  HAL_GPIO_Init(BUZZER_PORT, &g);
  HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_RESET);
#else
  g.Mode      = GPIO_MODE_AF_PP;
  g.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(BUZZER_PORT, &g);

  RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
  (void)RCC->APB1ENR;                                   /* clock settle   */
  TIM3->PSC   = (TIM_CLOCK_HZ / 1000000U) - 1U;         /* 1 MHz counter  */
  TIM3->ARR   = 1000U;
  TIM3->CCR2  = 0U;                                     /* silent         */
  TIM3->CCMR1 = (TIM3->CCMR1 & ~(TIM_CCMR1_OC2M | TIM_CCMR1_CC2S))
              | (6U << TIM_CCMR1_OC2M_Pos)              /* PWM mode 1     */
              | TIM_CCMR1_OC2PE;
  TIM3->CCER |= TIM_CCER_CC2E;                          /* output enable  */
  TIM3->CR1  |= TIM_CR1_ARPE;
  TIM3->EGR   = TIM_EGR_UG;
  TIM3->CR1  |= TIM_CR1_CEN;
#endif
}

/* freq_hz = 0 -> silent */
static void buzzer_tone(uint32_t freq_hz)
{
  if (freq_hz == buzzer_freq_now)
  {
    return;
  }
  buzzer_freq_now = freq_hz;

#if BUZZER_IS_ACTIVE
  HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, (freq_hz != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
#else
  if (freq_hz == 0U)
  {
    TIM3->CCR2 = 0U;
  }
  else
  {
    uint32_t period = 1000000U / freq_hz;
    TIM3->ARR  = period - 1U;
    TIM3->CCR2 = period / 2U;
  }
#endif
}

/* Short confirmation beep (button press) */
static void buzzer_beep(uint32_t ms)
{
  beep_until_ms = HAL_GetTick() + ms;
}

/* Called every loop: chooses the sound for the current state */
static void buzzer_update(uint32_t now)
{
  uint32_t f = 0U;

  if (fall_state == FALL_EMERGENCY)
  {
    /* siren: alternate two tones every 300 ms */
    f = (((now / 300U) % 2U) == 0U) ? TONE_LOW_HZ : TONE_HIGH_HZ;
  }
  else if (fall_state == FALL_ALARM)
  {
    /* beep-beep: 200 ms on, 200 ms off */
    f = (((now / 200U) % 2U) == 0U) ? TONE_BEEP_HZ : 0U;
  }
  else if (posture_state == POSTURE_WARNING)
  {
    /* gentle reminder: 120 ms beep every 2 s */
    f = ((now % 2000U) < 120U) ? TONE_BEEP_HZ : 0U;
  }

  if ((f == 0U) && ((int32_t)(beep_until_ms - now) > 0))
  {
    f = TONE_HIGH_HZ;
  }
  buzzer_tone(f);
}

/* ---------------- OLED display (SSD1306) ----------------
   The whole 128x64 picture is drawn into oled_buf (1 bit per pixel) and then
   sent to the display in one I2C transfer (1024 bytes, about 25 ms). */

static HAL_StatusTypeDef oled_cmd(uint8_t c)
{
  /* control byte 0x00 = the following byte is a command */
  return HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(oled_addr << 1), 0x00,
                           I2C_MEMADD_SIZE_8BIT, &c, 1, 20);
}

static void oled_clear(void)
{
  memset(oled_buf, 0, sizeof(oled_buf));
}

static void oled_pixel(int x, int y)
{
  if ((x < 0) || (y < 0) || (x >= (int)OLED_WIDTH) || (y >= (int)OLED_HEIGHT))
  {
    return;
  }
  /* each byte is 8 vertical pixels of one column inside a "page" */
  oled_buf[x + (y / 8) * OLED_WIDTH] |= (uint8_t)(1U << (y % 8));
}

/* Draw one character, scale 1 = 5x7 pixels, scale 2 = 10x14 pixels */
static void oled_char(int x, int y, char c, int scale)
{
  if ((c < 32) || (c > 126))
  {
    c = '?';
  }
  for (int col = 0; col < 5; col++)
  {
    uint8_t bits = font5x7[c - 32][col];
    for (int row = 0; row < 7; row++)
    {
      if (bits & (1U << row))
      {
        for (int dx = 0; dx < scale; dx++)
        {
          for (int dy = 0; dy < scale; dy++)
          {
            oled_pixel(x + col * scale + dx, y + row * scale + dy);
          }
        }
      }
    }
  }
}

static void oled_text(int x, int y, const char *str, int scale)
{
  while (*str)
  {
    oled_char(x, y, *str++, scale);
    x += 6 * scale;               /* 5 pixels + 1 pixel spacing */
  }
}

static void oled_text_center(int y, const char *str, int scale)
{
  int w = (int)strlen(str) * 6 * scale - scale;
  oled_text(((int)OLED_WIDTH - w) / 2, y, str, scale);
}

/* Send the picture to the display */
static void oled_flush(void)
{
  if (oled_addr == 0U)
  {
    return;
  }
  HAL_StatusTypeDef st = HAL_OK;
  const uint8_t win[6] = {0x21, 0, OLED_WIDTH - 1, 0x22, 0, 7};  /* full screen */
  for (int i = 0; (i < 6) && (st == HAL_OK); i++)
  {
    st = oled_cmd(win[i]);
  }
  if (st == HAL_OK)
  {
    /* control byte 0x40 = the following bytes are pixel data */
    st = HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(oled_addr << 1), 0x40,
                           I2C_MEMADD_SIZE_8BIT, oled_buf, sizeof(oled_buf), 100);
  }

  if (st == HAL_OK)
  {
    oled_errors = 0;
  }
  else if (++oled_errors >= OLED_MAX_ERRORS)
  {
    printf(">>> OLED not responding - continuing without display.\r\n");
    oled_addr = 0;
  }
}

static void oled_init(void)
{
  static const uint8_t init_seq[] =
  {
    0xAE,             /* display off                         */
    0xD5, 0x80,       /* clock divider                       */
    0xA8, 0x3F,       /* multiplex: 64 rows                  */
    0xD3, 0x00,       /* no vertical offset                  */
    0x40,             /* start line 0                        */
    0x8D, 0x14,       /* internal charge pump on             */
    0x20, 0x00,       /* horizontal addressing mode          */
    0xA1,             /* mirror columns (module orientation) */
    0xC8,             /* scan rows from bottom               */
    0xDA, 0x12,       /* COM pins layout for 128x64          */
    0x81, 0xCF,       /* contrast                            */
    0xD9, 0xF1,       /* pre-charge                          */
    0xDB, 0x40,       /* VCOMH level                         */
    0xA4,             /* show RAM content                    */
    0xA6,             /* normal (not inverted)               */
    0x2E,             /* no scrolling                        */
    0xAF              /* display on                          */
  };

  oled_addr = 0;
  if (HAL_I2C_IsDeviceReady(&hi2c1, 0x3C << 1, 2, 10) == HAL_OK)
  {
    oled_addr = 0x3C;
  }
  else if (HAL_I2C_IsDeviceReady(&hi2c1, 0x3D << 1, 2, 10) == HAL_OK)
  {
    oled_addr = 0x3D;
  }
  else
  {
    printf("OLED not found (0x3C/0x3D) - continuing without display.\r\n");
    return;
  }

  for (size_t i = 0; i < sizeof(init_seq); i++)
  {
    if (oled_cmd(init_seq[i]) != HAL_OK)
    {
      printf("OLED init failed - continuing without display.\r\n");
      oled_addr = 0;
      return;
    }
  }
  printf("OLED ready at 0x%02X\r\n", oled_addr);
}

/* Simple screen with a title, a big message and up to two small lines */
static void oled_screen(const char *big, const char *line1, const char *line2)
{
  oled_clear();
  oled_text_center(0, "POSTURE & FALL", 1);
  for (int x = 0; x < (int)OLED_WIDTH; x++)
  {
    oled_pixel(x, 10);                      /* separator line */
  }
  oled_text_center(18, big, 2);
  if (line1 != NULL)
  {
    oled_text_center(42, line1, 1);
  }
  if (line2 != NULL)
  {
    oled_text_center(54, line2, 1);
  }
  oled_flush();
}

/* Show the current state of the device */
static void oled_update(float tilt_deg)
{
  char l1[24], l2[24], b1[16];

  if (oled_addr == 0U)
  {
    return;
  }

  if (fall_state == FALL_EMERGENCY)
  {
    oled_screen("HELP!", "EMERGENCY", "Calling for help");
  }
  else if (fall_state == FALL_ALARM)
  {
    uint32_t elapsed = HAL_GetTick() - fall_phase_ms;
    uint32_t left = (elapsed < FALL_CANCEL_MS)
                  ? (FALL_CANCEL_MS - elapsed + 999U) / 1000U : 0U;
    snprintf(l2, sizeof(l2), "Cancel in %lu s", (unsigned long)left);
    oled_screen("FALL!", "Press button if OK", l2);
  }
  else if (posture_state == POSTURE_UNCALIBRATED)
  {
    oled_screen("READY", "Sit upright and", "press blue button");
  }
  else
  {
    const char *big = "GOOD";
    if (posture_state == POSTURE_SLOUCHING)
    {
      big = "SLOUCH";
    }
    else if (posture_state == POSTURE_WARNING)
    {
      big = "SIT UP!";
    }
    snprintf(l1, sizeof(l1), "Tilt: %s deg", fmt_float(tilt_deg, 1, b1, sizeof(b1)));
    snprintf(l2, sizeof(l2), "Upright: %lu%%", (unsigned long)upright_percent());
    oled_screen(big, l1, l2);
  }
}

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

  /* Wiring check: read SCL (PB8 / D15) and SDA (PB9 / D14) with a weak internal
     pull-down. The modules have strong pull-ups, so a connected line reads 1. */
  {
    GPIO_InitTypeDef diag = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    diag.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    diag.Mode = GPIO_MODE_INPUT;
    diag.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOB, &diag);
    HAL_Delay(10);
    scl_idle = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8);
    sda_idle = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9);
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_8 | GPIO_PIN_9);
  }

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */

  printf("\r\n=== Posture & Fall Detector: Step 7 - LEDs + OLED + button + buzzer ===\r\n");

  leds_init();
  buzzer_init();
  buzzer_tone(TONE_BEEP_HZ);       /* start-up beep together with the LED test */
  leds_self_test();
  buzzer_tone(0);
  printf("Wiring check: SCL(D15)=%d  SDA(D14)=%d  (both must be 1)\r\n",
         (int)scl_idle, (int)sda_idle);

  /* List every device on the bus: expected 0x68 (MPU6050), later 0x3C (OLED) */
  for (uint8_t addr = 1; addr < 128; addr++)
  {
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr << 1), 2, 10) == HAL_OK)
    {
      printf("Found I2C device at 0x%02X\r\n", addr);
    }
  }

  /* Keep trying until the sensor answers (e.g. a loose wire is fixed) */
  while (mpu_init() != HAL_OK)
  {
    printf("MPU6050 not responding - check wiring. Retrying in 1 s...\r\n");
    HAL_Delay(1000);
  }
  printf("MPU6050 ready.\r\n");

  oled_init();
  oled_screen("WAIT", "Calibrating...", "Keep still");

  mpu_calibrate();

  /* Start the gravity estimate from the accelerometer */
  {
    ImuSample s0;
    if (mpu_read_sample(&s0) == HAL_OK)
    {
      Vec3 a0 = {s0.ax, s0.ay, s0.az};
      g_est = vec_normalize(a0);
      g_stable = g_est;
    }
  }

  printf("Sit upright and press the blue USER button to calibrate the posture.\r\n");
  printf("Fall detection is always active.\r\n");

  uint32_t last_sample_ms = HAL_GetTick();
  uint32_t last_print_ms  = HAL_GetTick();
  uint32_t last_blink_ms  = HAL_GetTick();
  uint32_t last_check_ms  = HAL_GetTick();
  uint32_t last_oled_ms   = 0;
  uint32_t read_errors    = 0;
  float    last_tilt_deg  = 0.0f;
  float    last_a_mag     = 1.0f;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    uint32_t now = HAL_GetTick();

    /* ---- Button: cancel an alarm, otherwise save upright posture ---- */
    if (button_pressed_event(now))
    {
      if ((fall_state == FALL_ALARM) || (fall_state == FALL_EMERGENCY))
      {
        fall_cancel();
      }
      else
      {
        posture_calibrate();
      }
      buzzer_beep(80);
    }

    /* ---- 100 Hz sensor loop ---- */
    if ((now - last_sample_ms) >= SAMPLE_PERIOD_MS)
    {
      uint32_t dt_ms = now - last_sample_ms;
      last_sample_ms = now;

      ImuSample s;
      if (mpu_read_sample(&s) == HAL_OK)
      {
        read_errors = 0;
        gravity_update(&s, (float)dt_ms / 1000.0f);

        last_a_mag = sqrtf(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
        last_tilt_deg = vec_angle_deg(g_est, g_ref);

        fall_update(&s, last_a_mag, now);

        /* posture is only tracked during normal activity */
        if (fall_state == FALL_IDLE)
        {
          posture_update(last_tilt_deg, now, dt_ms);
        }
      }
      else
      {
        read_errors++;
        if (read_errors == 1U)
        {
          printf("MPU6050 read error\r\n");
        }
        if (read_errors >= MPU_MAX_READ_ERRORS)
        {
          mpu_recover();
          read_errors = 0;
          last_sample_ms = HAL_GetTick();
        }
      }
    }

    /* ---- Once per second: make sure the sensor kept its settings ---- */
    if ((now - last_check_ms) >= MPU_CHECK_PERIOD_MS)
    {
      last_check_ms = now;
      mpu_check_config();
    }

    /* ---- Status line (not during an alarm, the alarm prints its own) ---- */
    if (((now - last_print_ms) >= STATUS_PRINT_MS) &&
        (fall_state != FALL_ALARM) && (fall_state != FALL_EMERGENCY))
    {
      char b1[16], b2[16];
      last_print_ms = now;

      if (posture_state == POSTURE_UNCALIBRATED)
      {
        printf("|a|=%s g   posture=%s (press blue button)   fall=%s\r\n",
               fmt_float(last_a_mag, 2, b2, sizeof(b2)),
               posture_name(posture_state),
               fall_name(fall_state));
      }
      else
      {
        printf("tilt=%s deg   |a|=%s g   posture=%s   upright=%lu%%   fall=%s\r\n",
               fmt_float(last_tilt_deg, 1, b1, sizeof(b1)),
               fmt_float(last_a_mag, 2, b2, sizeof(b2)),
               posture_name(posture_state),
               (unsigned long)upright_percent(),
               fall_name(fall_state));
      }
    }

    /* ---- External status LEDs + buzzer ---- */
    leds_update(now);
    buzzer_update(now);

    /* ---- OLED: refresh twice per second ---- */
    if ((now - last_oled_ms) >= OLED_UPDATE_MS)
    {
      last_oled_ms = now;
      oled_update(last_tilt_deg);
    }

    /* ---- LED: solid during emergency, very fast during fall alarm,
            fast during posture warning, slow heartbeat otherwise ---- */
    if (fall_state == FALL_EMERGENCY)
    {
      HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
    }
    else
    {
      uint32_t blink_period = LED_BLINK_MS;
      if (fall_state == FALL_ALARM)
      {
        blink_period = LED_ALARM_BLINK_MS;
      }
      else if (posture_state == POSTURE_WARNING)
      {
        blink_period = LED_WARNING_BLINK_MS;
      }
      if ((now - last_blink_ms) >= blink_period)
      {
        last_blink_ms = now;
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
      }
    }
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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
