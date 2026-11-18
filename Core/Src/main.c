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
#include "adc.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "usbd_cdc_if.h"
#include "imu.h"
#include "crsf.h"
#include "arming.h"
#include "iwdg.h"
#include "motors.h"
#include "usb_tx.h"
#include "blackbox.h"
#include "attitude.h"
#include "pid.h"
#include "mixer.h"
#include "angle.h"
#include "clamp.h"
#include "battery.h"
#include "sdlog.h"
#include "usb_device.h"
#include "usb_mode.h"
#include "sdcard.h"
#include "notch.h"
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    int16_t x, y, z;    // gyro
    int16_t ax, ay, az; // accel
    uint32_t tick;      // `ticks` when it was read, so the loop can tell a missed sample
} imu_sample_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static const float GYRO_LPF_ALPHA = 0.24f; // ~100 Hz cutoff at 2 kHz; placeholder, tune in Stage 5
// Motor noise notch, ahead of the low-pass. The noise follows motor speed, ~sqrt(throttle):
// 390 Hz at the 0.36 hover in LOG0009, 300 Hz at 0.23. ArduPilot ran the same on this
// aircraft (INS_HNTCH, throttle-based); without it roll D carried the noise into the motors.
static const float NOTCH_HOVER_HZ = 390.0f;
static const float NOTCH_HOVER_THR = 0.36f;
static const float NOTCH_MIN_THR = 0.18f;   // floor, ~275 Hz: below it the noise is negligible
static const float NOTCH_WIDTH = 0.25f;     // of the centre: covers the motors' spread, 2 deg of lag at 50 Hz

// Sensor LSB to SI units for the attitude filter: 16.4 LSB per deg/s (DS-000347 Table 1),
// 2048 LSB per g at +-16 g (as Betaflight's icm426xx driver has it)
static const float GYRO_RAD_PER_LSB = (1.0f / 16.4f) * (3.14159265f / 180.0f);
static const float ACCEL_MS2_PER_LSB = 9.80665f / 2048.0f;
static const float LOOP_DT = 0.0005f; // TIM6 period, s
static const float RAD_TO_DEG = 57.29578f;

static struct attitude att; // written and read by the loop only
static uint32_t att_tick;   // tick of the last sample the filter got

// Gyro bias: the average of the first samples after boot, taken while the board stands still
static const uint32_t GYRO_CAL_SAMPLES = 1000; // 0.5 s at 2 kHz
static int32_t gyro_cal_sum[3];                // 1000 int16_t values overflow an int16_t
static int64_t gyro_cal_sq[3];                 // sum of squares, for the spread
static uint32_t gyro_cal_count;
// Moved during the calibration, the bias takes the motion in: 4 deg/s of it read as 38 deg of roll
// on the ground in LOG0012, and angle mode flipped it on take-off. At rest the spread is under
// 0.9 deg/s per 0.5 s even with motors idling (LOG0010-12); a hand moves far more.
static const float GYRO_CAL_MAX_SD = 2.0f * 16.4f; // LSB
// Betaflight's small_angle: the estimate must be near level to arm, whatever made it wrong
static const float ARM_MAX_TILT = 25.0f;           // deg
static float gyro_bias[3];                     // sensor LSB

// Rate loop. Starting gains are ArduPilot's for this aircraft (backup/params), moved
// to our units: ArduPilot works in rad/s and its mixer scales each axis to +-0.5,
// ours to +-1, so kp, ki, kd = ATC_RAT_xxx * (pi/180) * 0.5. Approximate - ArduPilot
// also linearises thrust (MOT_THST_EXPO) - so a start for the rig, not a tune.
static const float RATE_RP_MAX = 360.0f;    // deg/s at full stick, ACRO_RP_RATE
static const float RATE_Y_MAX = 166.5f;     // deg/s at full stick, ACRO_Y_RATE
static const float AP_TO_OURS = (3.14159265f / 180.0f) * 0.5f;
static const float D_ALPHA_30HZ = 0.086f;   // ATC_RAT_RLL/PIT_FLTD = 30 Hz at 2 kHz
static const float I_LIMIT = 0.25f;         // ATC_RAT_xxx_IMAX 0.5, on our scale
// Angle mode, on the 2-position switch on channel 8: down acro, up angle. Yaw stays a rate.
static const uint8_t MODE_CH = 7;
static const float ANGLE_MAX = 30.0f;       // deg at full stick, ATC_ANGLE_MAX
static const float ANGLE_P = 4.5f;          // deg/s per deg of error, ATC_ANG_RLL/PIT_P
static const float HEADING_P = 5.5f;        // deg/s per deg of heading error, ATC_ANG_YAW_P
static const float HEADING_ERR_MAX = 30.0f; // deg: a nose knocked further round is not pulled all the way back
// Armed motors never drop below this: a stopped motor restarts late and may desync.
// Between ArduPilot's MOT_SPIN_ARM 0.05 (ground) and MOT_SPIN_MIN 0.1 (flight): one value
// for both until they are split. 0.05 felt weak on the bench.
static const float MOTOR_IDLE = 0.07f;
// Rig mode, kept for the first free hovers: capped power. Hover was 0.32 in ArduPilot's logs
// (RCOU, log_9/10/12) and 0.32-0.37 in our first flight, where a 0.40 cap left no room to climb.
#define RIG_MODE 1
static const float THROTTLE_MAX = RIG_MODE ? 0.50f : 1.0f; // full stick, room to climb
// Per motor, after the mixer: capping throttle alone is not enough, I can add 0.25 an axis.
// 0.15 over THROTTLE_MAX for corrections; 0.65 is 1675 us.
static const float MOTOR_MAX = RIG_MODE ? 0.65f : 1.0f;

static struct pid pid_roll, pid_pitch, pid_yaw; // written and read by the loop only

// Filled by the rate loop each cycle, printed by the telemetry line: roll, pitch, yaw
static float setpoint[3]; // deg/s, from the sticks (step 2)
static float throttle;    // 0..1, from the throttle stick (step 2)
static float correction[3]; // from the PIDs (step 3), 0 on the ground (step 4)
static uint8_t angle_mode;  // from the mode switch, 0 without a link

static char text[320];
static volatile uint32_t ticks = 0;

static float gx_f = 0, gy_f = 0, gz_f = 0; // filter state: written and read by the loop only
static float heading_err; // deg the nose has turned away from where the yaw stick led it
static struct notch_coef gyro_notch;
static struct notch_state notch_x, notch_y, notch_z;

static volatile imu_sample_t imu_raw; // written by the TIM6 ISR, read by the loop
static volatile uint8_t gyro_ready; // ISR raises it, the loop clears it under a critical section
static volatile uint32_t gyro_overrun; // the loop missed a sample: the ISR overwrote an unread one
static volatile uint32_t gyro_err; // SPI read failed: bus or sensor, not loop timing

static volatile uint32_t last_cyc = 0; // CYCCNT at the previous interrupt
static volatile uint32_t min_cyc = 0xFFFFFFFF; // start huge so the first interval replaces it
static volatile uint32_t max_cyc = 0;

static uint8_t crsf_byte; // HAL puts each received byte here
static volatile uint32_t crsf_count = 0; // bytes received so far
static volatile uint32_t crsf_errors = 0;
static volatile uint32_t crsf_last_err = 0; // HAL clears ErrorCode on restart, so keep a copy

static uint32_t link_lost; // times the link dropped since boot
static volatile uint8_t link_ok; // set by the 2 kHz loop, not the UART: a dead link stops the UART callbacks

static uint8_t reset_by_watchdog;

// The LEDs are lit by a low pin: blue shone with the pin held low and no battery
#define LED_ON  GPIO_PIN_RESET
#define LED_OFF GPIO_PIN_SET
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// A stick as -1..+1, centre 0. Float before the subtraction: in integers, half a stick
// (1750 us) would divide down to 0. Clamped: the radio sends 989..2011 us, a 2 % overshoot
// that would carry past every limit scaled from the stick.
static float stick(uint8_t ch) {
    return clampf(((float) crsf_to_us(crsf_channel(ch)) - 1500.0f) / 500.0f, -1.0f, 1.0f);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance != TIM6) {
        return;
    }

    const uint32_t now = DWT->CYCCNT;
    const uint32_t interval = now - last_cyc;
    last_cyc = now;
    if (interval < min_cyc) {
        min_cyc = interval;
    }
    if (interval > max_cyc) {
        max_cyc = interval;
    }

    ticks++;

    int16_t g[3], a[3];
    HAL_StatusTypeDef status = imu_read_sample(g, a);
    if (status != HAL_OK) {
        gyro_err++;
        return;
    }
    imu_raw.x = g[0];
    imu_raw.y = g[1];
    imu_raw.z = g[2];
    imu_raw.ax = a[0];
    imu_raw.ay = a[1];
    imu_raw.az = a[2];
    imu_raw.tick = ticks;

    // The control loop runs in thread mode, as it does in Betaflight, ArduPilot and PX4:
    // nothing blocking belongs in a handler that cannot be pre-empted.
    if (gyro_ready) {
        gyro_overrun++; // the loop has not consumed the previous sample yet
    }
    gyro_ready = 1;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART2) {
        if (huart->ErrorCode != HAL_UART_ERROR_NONE) {
            crsf_last_err = huart->ErrorCode; // read before Receive_IT clears it
        }

        crsf_count++;

        crsf_process_byte(crsf_byte, HAL_GetTick());

        HAL_UART_Receive_IT(&huart2, &crsf_byte, 1); // re-arm for the next byte
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART2) {
        crsf_errors++;
        HAL_UART_Receive_IT(&huart2, &crsf_byte, 1); // an error stops reception; start it again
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

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_SPI1_Init();
  MX_TIM6_Init();
  MX_USART2_UART_Init();
  MX_TIM5_Init();
  MX_TIM8_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  // USB comes up here, not in the generated list: a start asked for by `make sd` brings it
  // up as a drive and never reaches the loop, the motors or the watchdog
  if (usb_mode_take_storage_flag()) {
    usb_mode_run_storage();
  }
  MX_USB_DEVICE_Init();
  battery_init();
  HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_3);

    reset_by_watchdog = __HAL_RCC_GET_FLAG(RCC_FLAG_IWDG1RST) != 0;
    __HAL_RCC_CLEAR_RESET_FLAGS();

  // Before the loop and the watchdog start: it blocks, and no card is not an error
  sdlog_init();
  imu_init();
  attitude_init(&att);
  //                     kp                   ki                   kd                    d filter      I limit
  // Roll P and D under ArduPilot's: roll sat at its stability edge at ~50 Hz, P and D in equal
  // parts (LOG0008 60 deg/s; D halved, LOG0009 9; LOG0010 43). 0.7 was quiet (LOG0011, 13); now 0.8
  pid_init(&pid_roll,  0.072f * AP_TO_OURS, 0.09f  * AP_TO_OURS, 0.0004f * AP_TO_OURS, D_ALPHA_30HZ, I_LIMIT);
  pid_init(&pid_pitch, 0.135f * AP_TO_OURS, 0.135f * AP_TO_OURS, 0.002f * AP_TO_OURS, D_ALPHA_30HZ, I_LIMIT);
  pid_init(&pid_yaw,   0.18f  * AP_TO_OURS, 0.018f * AP_TO_OURS, 0.0f,                1.0f,         I_LIMIT);
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; // enable the trace block that contains DWT
  DWT->CYCCNT = 0; // start counting from zero
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk; // start the cycle counter
    HAL_TIM_Base_Start_IT(&htim6);
    HAL_UART_Receive_IT(&huart2, &crsf_byte, 1);

    __HAL_DBGMCU_FREEZE_IWDG1();  // a breakpoint must not trip the dog
    MX_IWDG1_Init();              // starts it: 50 ms, and it cannot be stopped again
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
        const uint32_t now_ms = HAL_GetTick();
        imu_sample_t s = {0};
        uint8_t have = 0;

        // Copy and clear together, or a sample is either lost or consumed twice
        __disable_irq();
        if (gyro_ready) {
            s = imu_raw;
            gyro_ready = 0;
            have = 1;
        }
        __enable_irq();

        if (have) {
            // Last cycle's throttle: this cycle's is read from the sticks further down
            const float notch_hz = NOTCH_HOVER_HZ * sqrtf(fmaxf(throttle, NOTCH_MIN_THR) / NOTCH_HOVER_THR);
            notch_set(&gyro_notch, notch_hz, NOTCH_WIDTH * notch_hz, 1.0f / LOOP_DT);
            gx_f = gx_f + GYRO_LPF_ALPHA * (notch_apply(&gyro_notch, &notch_x, (float) s.x) - gx_f);
            gy_f = gy_f + GYRO_LPF_ALPHA * (notch_apply(&gyro_notch, &notch_y, (float) s.y) - gy_f);
            gz_f = gz_f + GYRO_LPF_ALPHA * (notch_apply(&gyro_notch, &notch_z, (float) s.z) - gz_f);

            // dt from the ticks, not a constant: a sample the loop missed makes this step 1 ms
            const float dt = (float) (s.tick - att_tick) * LOOP_DT;
            att_tick = s.tick;

            // Gyro calibration starts here: the first GYRO_CAL_SAMPLES samples after boot only
            // build the bias. Only the filter waits for it: arming, motors and the watchdog
            // below run every cycle, or the 50 ms watchdog bites during the 0.5 s.
            if (gyro_cal_count < GYRO_CAL_SAMPLES) {
                const int16_t v[3] = {s.x, s.y, s.z};
                for (int i = 0; i < 3; i++) {
                    gyro_cal_sum[i] += v[i];
                    gyro_cal_sq[i] += (int32_t) v[i] * v[i];
                }
                gyro_cal_count++;
                if (gyro_cal_count == GYRO_CAL_SAMPLES) {
                    uint8_t still = 1;
                    for (int i = 0; i < 3; i++) {
                        const float mean = (float) gyro_cal_sum[i] / (float) GYRO_CAL_SAMPLES;
                        const float var = (float) gyro_cal_sq[i] / (float) GYRO_CAL_SAMPLES - mean * mean;
                        still = still && var < GYRO_CAL_MAX_SD * GYRO_CAL_MAX_SD;
                        gyro_bias[i] = mean;
                    }
                    if (!still) { // start over until it lies still
                        gyro_cal_count = 0;
                        for (int i = 0; i < 3; i++) {
                            gyro_cal_sum[i] = 0;
                            gyro_cal_sq[i] = 0;
                        }
                    }
                }
            } else {
                const float gyro_si[3] = {((float) s.x - gyro_bias[0]) * GYRO_RAD_PER_LSB,
                                          ((float) s.y - gyro_bias[1]) * GYRO_RAD_PER_LSB,
                                          ((float) s.z - gyro_bias[2]) * GYRO_RAD_PER_LSB};
                const float accel_si[3] = {(float) s.ax * ACCEL_MS2_PER_LSB, (float) s.ay * ACCEL_MS2_PER_LSB,
                                           (float) s.az * ACCEL_MS2_PER_LSB};
                attitude_update(&att, gyro_si, accel_si, dt);
            }

            const uint8_t had_link = link_ok;
            link_ok = crsf_link_ok(now_ms);
            if (had_link && !link_ok) {
                link_lost++; // each one disarms; at 1 Hz a short gap is otherwise invisible
            }
            // No arming before the gyro bias is known: `armed` stays 0 until then
            if (gyro_cal_count >= GYRO_CAL_SAMPLES) {
                const uint8_t level = fabsf(att.roll * RAD_TO_DEG) < ARM_MAX_TILT &&
                                      fabsf(att.pitch * RAD_TO_DEG) < ARM_MAX_TILT;
                arming_update(now_ms, level);
            }

            // Sticks to setpoints. Stick forward reads high but nose down is - pitch, hence
            // the minus (ArduPilot had RC2_REVERSED = 1 for the same reason).
            // No link reads 880 us on every channel, so it falls to acro - where the
            // setpoints are zeroed below anyway.
            // In angle mode the error is in Euler angles and the setpoint a body rate: the
            // same thing near level, and within 30 deg close enough for one P term.
            angle_mode = crsf_to_us(crsf_channel(MODE_CH)) > 1500;
            const float rp_stick[2] = {stick(0), -stick(1)};
            const float rp_angle[2] = {att.roll * RAD_TO_DEG, att.pitch * RAD_TO_DEG};
            for (int i = 0; i < 2; i++) {
                setpoint[i] = angle_mode
                    ? angle_to_rate(rp_stick[i] * ANGLE_MAX, rp_angle[i], ANGLE_P, RATE_RP_MAX)
                    : rp_stick[i] * RATE_RP_MAX;
            }
            setpoint[2] = stick(3) * RATE_Y_MAX;
            // Heading hold in angle mode, as ArduPilot's STABILIZE. A rate loop alone let a
            // steady prop-torque imbalance turn the nose ~1.7 deg/s (LOG0013-0015).
            const float yaw_rate = (gz_f - gyro_bias[2]) / 16.4f;
            if (angle_mode) {
                heading_err = clampf(heading_err + (setpoint[2] - yaw_rate) * dt, -HEADING_ERR_MAX, HEADING_ERR_MAX);
                setpoint[2] = clampf(setpoint[2] + HEADING_P * heading_err, -RATE_Y_MAX, RATE_Y_MAX);
            } else {
                heading_err = 0.0f;
            }
            // Scaled, not clipped, so the whole stick travel stays useful on the rig. Clamped
            // before the scaling: after it, 0..1 would let 1.011 x 0.40 = 0.404 through.
            const float thr_stick = ((float) crsf_to_us(crsf_channel(2)) - 1000.0f) / 1000.0f;
            throttle = clampf(thr_stick, 0.0f, 1.0f) * THROTTLE_MAX;

            // No link: the channels read 0, which would be -1.24 of a stick. No command is 0.
            if (!link_ok) {
                for (int i = 0; i < 3; i++) {
                    setpoint[i] = 0.0f;
                }
                throttle = 0.0f;
            }

            // Rate PIDs on the low-passed gyro, bias removed, in deg/s. They run every cycle
            // so prev_measurement stays current and D sees no jump at arming.
            correction[0] = pid_update(&pid_roll, setpoint[0], (gx_f - gyro_bias[0]) / 16.4f, dt);
            correction[1] = pid_update(&pid_pitch, setpoint[1], (gy_f - gyro_bias[1]) / 16.4f, dt);
            correction[2] = pid_update(&pid_yaw, setpoint[2], yaw_rate, dt);

            // On the ground nothing accumulates and the motors do not answer the gyro:
            // otherwise I winds up while the aircraft is handled and jolts at take-off.
            if (!arming_is_armed() || throttle < 0.05f) {
                pid_reset(&pid_roll);
                pid_reset(&pid_pitch);
                pid_reset(&pid_yaw);
                heading_err = 0.0f;
                for (int i = 0; i < 3; i++) {
                    correction[i] = 0.0f;
                }
            }

            // Throttle and corrections through the mixer, 0..1 per motor, onto idle..full
            if (arming_is_armed()) {
                float out[4];
                mixer_mix(throttle, correction[0], correction[1], correction[2], MOTOR_MAX, out);
                uint16_t us[4];
                for (int i = 0; i < 4; i++) {
                    us[i] = (uint16_t) (1000.0f + (MOTOR_IDLE + out[i] * (1.0f - MOTOR_IDLE)) * 1000.0f);
                }
                motors_set(us[0], us[1], us[2], us[3]);
            } else {
                motors_stop();
            }

            // Logged after the motors are written: this is the outcome of the
            // cycle, not a halfway state the aircraft never actually had.
            // Armed only, as Betaflight does: ungated, the ring fills 0.13 s after
            // boot and everything is discarded until a reader shows up.
            if (arming_is_armed()) {
                const struct pid *const pids[3] = {&pid_roll, &pid_pitch, &pid_yaw};
                struct blackbox_frame f = {
                    .ticks = ticks,
                    .flags = BLACKBOX_FLAG_ARMED
                             | (link_ok ? BLACKBOX_FLAG_LINK : 0u)
                             | (angle_mode ? BLACKBOX_FLAG_ANGLE : 0u),
                    .raw = {s.x, s.y, s.z},
                    .filt = {gx_f, gy_f, gz_f},
                    .throttle = throttle,
                    .roll = rp_angle[0],
                    .pitch = rp_angle[1],
                    .vbat = battery_volts_raw(), // unfiltered: the log should show the sag
                };
                motors_get(f.motors); // what the timers got, clamping included
                for (int i = 0; i < 3; i++) {
                    f.setpoint[i] = setpoint[i];
                    f.p[i] = pids[i]->p_term;
                    f.i[i] = pids[i]->integral;
                    f.d[i] = pids[i]->d_term;
                }
                blackbox_log(&f);
            }
            // After the cycle's work, so its few us of card polling never delay a motor update
            sdlog_poll(arming_is_armed());
            battery_update();

            // Battery to the radio at 10 Hz, as Betaflight; the receiver passes it on in its
            // telemetry slots. Never waits: the UART interrupt feeds the bytes out.
            static uint32_t crsf_tlm_ms = 0;
            static uint8_t crsf_tlm[CRSF_BATTERY_FRAME_LEN]; // read by the interrupt until sent
            if (now_ms - crsf_tlm_ms >= 100 && huart2.gState == HAL_UART_STATE_READY) {
                crsf_tlm_ms = now_ms;
                crsf_battery_frame(crsf_tlm, battery_volts());
                HAL_UART_Transmit_IT(&huart2, crsf_tlm, CRSF_BATTERY_FRAME_LEN);
            }

            HAL_IWDG_Refresh(&hiwdg1);

            static uint32_t led_ms = 0;
            if (now_ms - led_ms >= 250) {
                led_ms = now_ms;
                HAL_GPIO_TogglePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin);
                // Blue (marked ACT): blinks on a low battery, stays lit on a critical one
                const enum battery_level bl = battery_level();
                if (bl == BATTERY_LOW) {
                    HAL_GPIO_TogglePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin);
                } else {
                    HAL_GPIO_WritePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin,
                                      bl == BATTERY_CRITICAL ? LED_ON : LED_OFF);
                }
            }
        }

        static uint32_t last_ms = 0;
        if (now_ms - last_ms >= 1000) {
            last_ms += 1000;
            uint16_t mot_now[4];
            motors_get(mot_now);
            static uint32_t frames_before;
            const uint32_t frames = crsf_rc_frame_count();
            const uint32_t fps = frames - frames_before; // the line is printed once a second
            frames_before = frames;
            // One line, short enough for a terminal: state, attitude, rate loop, motors, health.
            // jit is the spread of the TIM6 period in us (cycles at 240 MHz).
            static const char *const SDLOG_STATE_NAMES[] = {
                [SDLOG_OFF] = "off", [SDLOG_RECORDING] = "rec", [SDLOG_FULL] = "full", [SDLOG_FAILED] = "fail",
            };
            const struct sdlog_status *const sd = sdlog_status();
            static const char *const BATTERY_LEVEL_NAMES[] = {
                [BATTERY_NONE] = "none", [BATTERY_OK] = "ok", [BATTERY_LOW] = "low", [BATTERY_CRITICAL] = "crit",
            };
            int len = snprintf(text, sizeof text,
                                     "arm=%u ang=%u sw=%4u lnk=%u lost=%lu fps=%3lu gap=%3lu thr=%.2f att=%+5.1f %+5.1f sp=%+4.0f %+4.0f %+4.0f "
                                     "cor=%+.3f %+.3f %+.3f mot=%4u %4u %4u %4u "
                                     "ovr=%lu err=%lu drp=%lu jit=%.1f wdg=%u "
                                     "sd=%s log=%u fr=%u setup=%lu kb=%lu sdd=%lu irq=%lu vbat=%.2f batt=%s\r\n",
                                     arming_is_armed(), angle_mode, crsf_channel(4), link_ok, link_lost, fps, crsf_take_max_gap(), throttle,
                                     att.roll * RAD_TO_DEG, att.pitch * RAD_TO_DEG,
                                     setpoint[0], setpoint[1], setpoint[2],
                                     correction[0], correction[1], correction[2],
                                     mot_now[0], mot_now[1], mot_now[2], mot_now[3],
                                     gyro_overrun, gyro_err, usb_tx_dropped(),
                                     (float) (max_cyc - min_cyc) / 240.0f, reset_by_watchdog,
                                     SDLOG_STATE_NAMES[sd->state], sd->file, sd->fresult, sd->setup_ms,
                                     sd->written / 1024u, sd->dropped, sdcard_irq_max_us(), battery_volts(),
                                     BATTERY_LEVEL_NAMES[battery_level()]);
            // snprintf returns the length it wanted, not what fits: a cut line must not
            // send the bytes past the end of text.
            if (len < 0) {
                len = 0;
            } else if (len >= (int) sizeof text) {
                len = (int) sizeof text - 1;
            }
            usb_tx_write((const uint8_t *) text, (uint16_t) len);
        }

        // `make sd`: on the ground only, and once the log is whole on the card
        if (usb_mode_storage_requested()) {
            if (arming_is_armed()) {
                usb_mode_cancel_request();
            } else if (sdlog_idle()) {
                usb_mode_reboot_into_storage();
            }
        }

        usb_tx_flush();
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
  RCC_CRSInitTypeDef RCC_CRSInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSI
                              |RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 480;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 12;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_1;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable the SYSCFG APB clock
  */
  __HAL_RCC_CRS_CLK_ENABLE();

  /** Configures CRS
  */
  RCC_CRSInitStruct.Prescaler = RCC_CRS_SYNC_DIV1;
  RCC_CRSInitStruct.Source = RCC_CRS_SYNC_SOURCE_USB2;
  RCC_CRSInitStruct.Polarity = RCC_CRS_SYNC_POLARITY_RISING;
  RCC_CRSInitStruct.ReloadValue = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000,1000);
  RCC_CRSInitStruct.ErrorLimitValue = 34;
  RCC_CRSInitStruct.HSI48CalibrationValue = 32;

  HAL_RCCEx_CRSConfig(&RCC_CRSInitStruct);
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_CKPER;
  PeriphClkInitStruct.CkperClockSelection = RCC_CLKPSOURCE_HSI;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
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
    while (1) {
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
