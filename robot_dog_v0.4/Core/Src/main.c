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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "MPU6050.h"
#include "PCA9685.h"
//#include "UART.h"
#include <math.h>

//#define M_PI 3.14159265358979323846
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
I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim1;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
HAL_StatusTypeDef status;

MPU6050_raw_data mpu_raw;
MPU6050_angle_data mpu_angle;
MPU6050_calibration mpu_cal;


//extern uint8_t rx_data;
//extern char rx_buffer[64];
//extern uint8_t rx_index;
//extern volatile uint8_t rx_complete;
//extern volatile uint8_t result;


#define L1 8.0f
#define L2 6.0f
#define PI 3.14159265358979323846f
#define RAD_TO_DEG 57.2957795f

float x = 0.0f;
float y = 16.0f;

float knee_angle;
float hip_angle;

float cos_knee;
float temp_angle;


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C2_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#define UART_RX_BUFFER_SIZE 2
uint8_t rx_data;
char rx_buffer[UART_RX_BUFFER_SIZE];
uint8_t rx_index = 0;
volatile uint8_t uart_command = 0;
volatile uint8_t new_command = 0;

volatile uint8_t result = 0;

void UART_StartReceive_IT(UART_HandleTypeDef *huart)
{
    HAL_UART_Receive_IT(huart, &rx_data, 1);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        uint8_t cmd = rx_data;
        if (cmd >= '1' && cmd <= '9') cmd -= '0';   // ASCII -> number

        if (cmd >= 1 && cmd <= 9)
        {
            result = cmd;
            new_command = 1;
        }
        HAL_UART_Receive_IT(huart, &rx_data, 1);
    }
}





#define L1 8.0f
#define L2 6.0f
#define RAD_TO_DEG 57.2957795f




#define SERVO_MIN_ANGLE   0.0f
#define SERVO_MAX_ANGLE 150.0f

// 0 deg on both servos = leg fully stretched = y of 14 (L1 + L2)
#define Y_STRETCH 14.0f    // top (leg fully stretched)    14.0
#define Y_FOLD     4.5f    // bottom (knee about 148 deg, near the fold limit)  4.5
#define Y_STEPS   40       // number of steps from top to bottom
#define STEP_DELAY_MS 30

#define REST_Y 5.0f

typedef struct {
    uint8_t hip_ch;
    uint8_t knee_ch;
    uint8_t hip_invert;
    uint8_t knee_invert;
    float   hip_offset;    // small trim in degrees, if the horn is a few degrees off
    float   knee_offset;
} Leg_t;

// All servos mounted at 0 deg with the leg stretched, so no invert and no offset
Leg_t legs[4] = {
    // hip knee hipInv kneeInv hipOff kneeOff
    { 14, 15,   0,      0,     0.0f,   0.0f },  // FL
    { 12, 13,   1,      0,     20.0f,   0.0f },  // RR
    { 10, 11,   1,      5,     40.0f,   0.0f },  // FR
    {  8,  9,   0,      0,     2.0f,   0.0f },  // RL
};

static float clamp_angle(float a)
{
    if (a < SERVO_MIN_ANGLE) return SERVO_MIN_ANGLE;
    if (a > SERVO_MAX_ANGLE) return SERVO_MAX_ANGLE;
    return a;
}


static void Leg_Inverse_Kinematics(float x, float y, float *hip, float *knee)
{
    float r2 = x * x + y * y;
    float c  = (r2 - L1 * L1 - L2 * L2) / (2.0f * L1 * L2);

    if (c >  1.0f) c =  1.0f;
    if (c < -1.0f) c = -1.0f;

    float k = acosf(c);                                   // 0 at full stretch
    float t = atan2f(L2 * sinf(k), L1 + L2 * cosf(k));

    *knee = k * RAD_TO_DEG;
    *hip  = -(atan2f(x, y) - t) * RAD_TO_DEG;             // 0 at full stretch
}

static void Leg_Set(const Leg_t *leg, float x, float y)
{
    float hip, knee;
    Leg_Inverse_Kinematics(x, y, &hip, &knee);

    // Work in "leg angle" first: 0 = stretched, larger = folded
    hip  = clamp_angle(hip  + leg->hip_offset);
    knee = clamp_angle(knee + leg->knee_offset);

    // Mirrored servo: stretched position is 180 deg, folding goes toward 0
    if (leg->hip_invert)  hip  = 180.0f - hip;
    if (leg->knee_invert) knee = 180.0f - knee;

    PCA9685_set_servo(&hi2c2, leg->hip_ch,  hip);
    PCA9685_set_servo(&hi2c2, leg->knee_ch, knee);
}

static void Move_All_Legs(float x, float y)
{
    if (y > Y_STRETCH) y = Y_STRETCH;
    if (y < Y_FOLD)    y = Y_FOLD;

    for (int i = 0; i < 4; i++)
        Leg_Set(&legs[i], x, y);
}



// ---------------- UP / DOWN (smooth) ----------------
#define UD_Y_HIGH      13.0f   // top of the motion (max is Y_STRETCH = 14)
#define UD_Y_LOW        6.0f   // bottom of the motion (min is Y_FOLD = 4.5)
#define UD_STEPS       60      // steps per up-down cycle (more = smoother and slower)
#define UD_DELAY_MS    20



// ---------------- WALKING / POSES ----------------
#define STAND_Y        11.0f
#define STAND1_Y        14.0f
#define STEP_RADIUS     2.0f
#define LIFT_SCALE      0.6f
#define SWING_FRAC      0.45f
#define CYCLE_STEPS    40
#define CYCLE_DELAY_MS 15

// Sit: rear legs fold down, front legs stay up
#define SIT_Y_FRONT    11.0f
#define SIT_Y_REAR      6.0f

// Shake hand: leg index in legs[] (0 = FL), waves in x while lifted
//#define HAND_LEG        0
//#define HAND_Y          7.0f
//#define HAND_X_MID      3.0f
//#define HAND_X_AMP      2.0f
//#define HAND_WAVES      4
//#define HAND_STEPS     20
//#define HAND_DELAY_MS  25

// Shake hand
#define HAND_LEG        0       // 0=FL (use 2=FR if it tips toward the left)
#define SHAKE_Y_FRONT  12.0f    // front legs high  (tilt: front up)
#define SHAKE_Y_REAR    5.5f    // rear legs low    (tilt: rear down, weight moves back)
#define SHAKE_REAR_X    0.0f    // rear feet x shift, try +1.0 or -1.0 to move the weight sideways/back
#define HAND_Y          9.0f    // hand height (was 7, smaller = higher, so this lifts less)
#define HAND_X_MID      2.5f
#define HAND_X_AMP      1.5f    // smaller wave, less weight shift
#define HAND_WAVES      4
#define HAND_STEPS     24
#define HAND_DELAY_MS  30

// Order in legs[]:            FL    RR    FR    RL
static const float phase_offset[4] = { 0.0f, 0.0f, 0.5f, 0.5f };   // trot
static const float leg_dir[4]      = { 1.0f, 1.0f, 1.0f, 1.0f };   // -1.0f for a mirrored leg

static float gait_dir[4] = { 1.0f, 1.0f, 1.0f, 1.0f };             // set per command

typedef enum { MODE_IDLE, MODE_WALK } Mode_t;
static Mode_t mode = MODE_IDLE;

// Current foot position of each leg (needed for smooth moves)
static float cur_x[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
static float cur_y[4] = { REST_Y,REST_Y, REST_Y, REST_Y };

static void Send(const char *s)
{
    HAL_UART_Transmit(&huart1, (uint8_t*)s, strlen(s), 100);
}

static void Foot_Set(int i, float x, float y)
{
    cur_x[i] = x;
    cur_y[i] = y;
    Leg_Set(&legs[i], x, y);
}

// Smoothly move all feet from where they are now to the target positions
static void Pose_Move(const float tx[4], const float ty[4], int steps, int delay_ms)
{
    float sx[4], sy[4];
    for (int i = 0; i < 4; i++) { sx[i] = cur_x[i]; sy[i] = cur_y[i]; }

    for (int k = 1; k <= steps; k++)
    {
        float s = (1.0f - cosf(PI * k / steps)) / 2.0f;     // ease in/out
        for (int i = 0; i < 4; i++)
            Foot_Set(i, sx[i] + (tx[i] - sx[i]) * s,
                        sy[i] + (ty[i] - sy[i]) * s);
        HAL_Delay(delay_ms);
    }
}

static void Pose_Stand(void)
{
    const float tx[4] = { 0, 0, 0, 0 };
    const float ty[4] = { STAND1_Y, STAND1_Y, STAND1_Y, STAND1_Y };
    Pose_Move(tx, ty, 30, 20);
}

static void Pose_Stretch(void)
{
    const float tx[4] = { 0, 0, 0, 0 };
    const float ty[4] = { Y_STRETCH, Y_STRETCH, Y_STRETCH, Y_STRETCH };
    Pose_Move(tx, ty, 30, 20);
}

// legs[] order: FL, RR, FR, RL  -> front = 0, 2   rear = 1, 3
static void Pose_Sit(void)
{
    const float tx[4] = { 0, 0, 0, 0 };
    const float ty[4] = { SIT_Y_FRONT, SIT_Y_REAR, SIT_Y_FRONT, SIT_Y_REAR };
    Pose_Move(tx, ty, 40, 20);
}



static void Shake_Hand(void)
{
    float tx[4], ty[4];

    // 1) tilt into the shake pose, all four feet down
    for (int i = 0; i < 4; i++) { tx[i] = 0.0f; }
    ty[0] = SHAKE_Y_FRONT;  ty[2] = SHAKE_Y_FRONT;   // front legs (FL, FR)
    ty[1] = SHAKE_Y_REAR;   ty[3] = SHAKE_Y_REAR;    // rear legs (RR, RL)
    tx[1] = SHAKE_REAR_X;   tx[3] = SHAKE_REAR_X;
    Pose_Move(tx, ty, 50, 20);
    HAL_Delay(500);                               // let the body settle

    // 2) lift the hand slowly (weight shifts gradually)
    for (int i = 0; i < 4; i++) { tx[i] = cur_x[i]; ty[i] = cur_y[i]; }
    tx[HAND_LEG] = HAND_X_MID;
    ty[HAND_LEG] = HAND_Y;
    Pose_Move(tx, ty, 50, 25);

    // 3) wave
    for (int k = 0; k < HAND_WAVES * HAND_STEPS; k++)
    {
        if (new_command) break;
        float x = HAND_X_MID + HAND_X_AMP * sinf(2.0f * PI * k / HAND_STEPS);
        Foot_Set(HAND_LEG, x, HAND_Y);
        HAL_Delay(HAND_DELAY_MS);
    }

    // 4) lower the hand slowly, then return to the sit pose
    for (int i = 0; i < 4; i++) { tx[i] = cur_x[i]; ty[i] = cur_y[i]; }
    tx[HAND_LEG] = 0.0f;
    ty[HAND_LEG] = SHAKE_Y_FRONT;
    Pose_Move(tx, ty, 50, 25);

    Pose_Sit();
}

// Foot position for one leg. ph = 0..1 inside that leg's own cycle.
static void Foot_Path(float ph, float *x, float *y)
{
    if (ph < SWING_FRAC)
    {
        float theta = (ph / SWING_FRAC) * PI;                    // 0 -> 180 deg
        *x = -STEP_RADIUS * cosf(theta);
        *y = STAND_Y - STEP_RADIUS * LIFT_SCALE * sinf(theta);   // smaller y = foot lifted
    }
    else
    {
        float s = (ph - SWING_FRAC) / (1.0f - SWING_FRAC);
        *x = STEP_RADIUS - 2.0f * STEP_RADIUS * s;
        *y = STAND_Y;
    }
}

static void Gait_Update(float phase)
{
    for (int i = 0; i < 4; i++)
    {
        float ph = phase + phase_offset[i];
        if (ph >= 1.0f) ph -= 1.0f;

        float x, y;
        Foot_Path(ph, &x, &y);
        Foot_Set(i, x * gait_dir[i] * leg_dir[i], y);
    }
}

// Move smoothly from the current pose to the start of the gait (phase 0),
// so the legs do not jump when walking starts or the direction changes.
static void Gait_Prepare(void)
{
    float tx[4], ty[4];
    for (int i = 0; i < 4; i++)
    {
        float ph = phase_offset[i];
        if (ph >= 1.0f) ph -= 1.0f;
        float x, y;
        Foot_Path(ph, &x, &y);
        tx[i] = x * gait_dir[i] * leg_dir[i];
        ty[i] = y;
    }
    Pose_Move(tx, ty, 12, 15);
}

// Runs one gait cycle. Returns early if a new command arrives.
void Robot_Walk(int cycles)
{
    for (int c = 0; c < cycles; c++)
    {
        for (int k = 0; k < CYCLE_STEPS; k++)
        {
            if (new_command) return;
            Gait_Update((float)k / CYCLE_STEPS);
            HAL_Delay(CYCLE_DELAY_MS);
        }
    }
}

static void Start_Walk(float d0, float d1, float d2, float d3, const char *msg)
{
    gait_dir[0] = d0; gait_dir[1] = d1; gait_dir[2] = d2; gait_dir[3] = d3;
    Send(msg);
    Gait_Prepare();
    mode = MODE_WALK;
}


#define KICK_LEG        2        // index in legs[]: 0=FL 1=RR 2=FR 3=RL
#define KICK_Y_UP       8.0f     // foot height while kicking (smaller = higher)
#define KICK_X_BACK    -2.0f
#define KICK_X_FWD      3.5f
#define KICK_COUNT      2

#define PCA_ADDR       (0x40 << 1)   // default PCA9685 address (change if you set A0..A5)
#define PCA_ALL_OFF_H  0xFD

static uint8_t servos_off = 0;

// Release = stop all PWM output, servos go limp. Enable = PWM output back on.
static void Servos_Release(void)
{
    uint8_t v = 0x10;                                  // FULL OFF bit
    HAL_I2C_Mem_Write(&hi2c2, PCA_ADDR, PCA_ALL_OFF_H, 1, &v, 1, 100);
    servos_off = 1;
}

static void Servos_Enable(void)
{
    if (!servos_off) return;
    uint8_t v = 0x00;
    HAL_I2C_Mem_Write(&hi2c2, PCA_ADDR, PCA_ALL_OFF_H, 1, &v, 1, 100);
    servos_off = 0;
    // re-send the last pose so the legs hold position immediately
    for (int i = 0; i < 4; i++) Leg_Set(&legs[i], cur_x[i], cur_y[i]);
    HAL_Delay(200);
}

static void Pose_Fold(void)
{
    const float tx[4] = { 0, 0, 0, 0 };
    const float ty[4] = { Y_FOLD, Y_FOLD, Y_FOLD, Y_FOLD };
    Pose_Move(tx, ty, 60, 30);                         // slow, so the body lowers gently
}

static void Robot_Rest(void)
{
    mode = MODE_IDLE;
    Pose_Sit();                                        // go through sit so the body lowers in two stages
    Pose_Fold();
    HAL_Delay(500);
    Servos_Release();                                  // safe to handle and pack now
}

static void Robot_Kick(void)
{
    float tx[4], ty[4];

    Pose_Stand();

    for (int n = 0; n < KICK_COUNT; n++)
    {
        // 1) lift the kicking leg and pull it back
        for (int i = 0; i < 4; i++) { tx[i] = cur_x[i]; ty[i] = cur_y[i]; }
        tx[KICK_LEG] = KICK_X_BACK;
        ty[KICK_LEG] = KICK_Y_UP;
        Pose_Move(tx, ty, 15, 15);

        // 2) fast kick forward
        tx[KICK_LEG] = KICK_X_FWD;
        Pose_Move(tx, ty, 6, 8);

        // 3) back to the standing pose
        Pose_Stand();
    }
}

void Robot_Up_Down(int cycles)
{
    const float mid = (UD_Y_HIGH + UD_Y_LOW) / 2.0f;
    const float amp = (UD_Y_HIGH - UD_Y_LOW) / 2.0f;

    // 1) ease from the current pose to the top of the motion
    const float tx[4] = { 0, 0, 0, 0 };
    const float ty[4] = { UD_Y_HIGH, UD_Y_HIGH, UD_Y_HIGH, UD_Y_HIGH };
    Pose_Move(tx, ty, 30, 20);

    // 2) cosine motion: starts at the top, goes down, comes back up, no jerks
    for (int c = 0; c < cycles; c++)
    {
        for (int k = 0; k < UD_STEPS; k++)
        {
            if (new_command) goto done;              // a new command ends the motion
            float y = mid + amp * cosf(2.0f * PI * k / UD_STEPS);
            for (int i = 0; i < 4; i++)
                Foot_Set(i, 0.0f, y);
            HAL_Delay(UD_DELAY_MS);
        }
    }

done:
    // 3) ease back to the standing pose, so the next mode starts from a known position
    Pose_Stand();
}



// ---------------- TILT FRONT / BACK ----------------
#define TILT_BASE_Y    9.0f    // body height while tilting (level)
#define TILT_AMOUNT    3.0f    // how far front/rear move from level (front = base+T, rear = base-T)
#define TILT_STEPS    50
#define TILT_DELAY_MS 20

// tilt > 0 : front up, rear down (nose up)
// tilt < 0 : front down, rear up (nose down)
// tilt = 0 : level
static void Pose_Tilt(float tilt, int steps, int delay_ms)
{
    float yf = TILT_BASE_Y + tilt;     // front legs: FL(0), FR(2)
    float yr = TILT_BASE_Y - tilt;     // rear legs:  RR(1), RL(3)

    // keep both inside the safe reach of the leg
    const float y_max = Y_STRETCH - 0.5f;
    if (yf > y_max) yf = y_max;
    if (yr > y_max) yr = y_max;
    if (yf < Y_FOLD) yf = Y_FOLD;
    if (yr < Y_FOLD) yr = Y_FOLD;

    const float tx[4] = { 0, 0, 0, 0 };
    const float ty[4] = { yf, yr, yf, yr };      // order: FL, RR, FR, RL
    Pose_Move(tx, ty, steps, delay_ms);
}

// Tilts nose up, then nose down, then back to level. Repeats 'cycles' times.
void Robot_Tilt_FrontBack(int cycles)
{
    Pose_Tilt(0.0f, 40, 20);                     // go to level first

    for (int c = 0; c < cycles; c++)
    {
        if (new_command) break;
        Pose_Tilt( TILT_AMOUNT, TILT_STEPS, TILT_DELAY_MS);   // front up
        if (new_command) break;
        Pose_Tilt(-TILT_AMOUNT, TILT_STEPS, TILT_DELAY_MS);   // front down
    }

    Pose_Tilt(0.0f, 40, 20);                     // level again
    Pose_Stand();                                // end on a known pose
}



// Order: FL, RR, FR, RL.  Left legs = FL, RL.  Right legs = RR, FR.
static void Handle_Command(uint8_t cmd)
{
    switch (cmd)
    {
        case 1: Start_Walk( 1,  1,  1,  1, "Forward\n");   break;
        case 7: Start_Walk(-1, -1, -1, -1, "Backward\n");  break;
        case 3: Start_Walk(-1,  1,  1, -1, "Left\n");      break;
        case 4: Start_Walk( 1, -1, -1,  1, "Right\n");     break;
        case 5: mode = MODE_IDLE; Send("tilt\n");    Robot_Tilt_FrontBack(2); break;   // replace with a different wave if you like
        case 6: mode = MODE_IDLE; Send("up_down\n"); Robot_Up_Down(3); break;
        case 2: mode = MODE_IDLE; Send("Sit\n");   Pose_Sit();   break;
        case 8: mode = MODE_IDLE; Send("Stand\n"); Pose_Stand(); break;
        case 9: mode = MODE_IDLE; Send("Stop\n");  Robot_Rest(); break;
        default: break;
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

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_I2C2_Init();
  MX_USART1_UART_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
	HAL_Delay(5000);
	UART_StartReceive_IT(&huart1);
//	Servo_Attach_Pose();       // all servos go to 90° and hold
//	while(1){
//	status = MPU6050_Init(&hi2c1);
//		if(status== HAL_OK){
//			HAL_UART_Transmit(&huart1,(uint8_t*)"MPU6050 initialization sucess\n",strlen("MPU6050 initialization sucess\n"),HAL_MAX_DELAY);
//			break;
//		}else{
//			HAL_UART_Transmit(&huart1,(uint8_t*)"MPU6050 initialization Failed\n",strlen("MPU6050 initialization Failed\n"),HAL_MAX_DELAY);
//			HAL_Delay(2000);
//		}
//	}
	while(1){
	status = PCA9685_init(&hi2c2);
		if(status== HAL_OK){
			HAL_UART_Transmit(&huart1,(uint8_t*)"PCA9685 initialization sucess\n",strlen("PCA9685 initialization sucess\n"),HAL_MAX_DELAY);
//			PCA9685_set_servo(&hi2c2,14,0);
//			HAL_Delay(1000);
//			PCA9685_set_servo(&hi2c2,14,90);
//			HAL_Delay(1000);
//			PCA9685_set_servo(&hi2c2,14,180);
//			HAL_Delay(1000);
//			PCA9685_set_servo(&hi2c2,8,50);//hip
//			PCA9685_set_servo(&hi2c2,9,90);
			
			break;
		}else{
			HAL_UART_Transmit(&huart1,(uint8_t*)"PCA9685 initialization Failed\n",strlen("PCA9685 initialization Failed\n"),HAL_MAX_DELAY);
			HAL_Delay(2000);
		}
	}
	
	// Calibration: put all servos at their reference angle
//for (int ch = 8; ch <= 15; ch++) {
//    PCA9685_set_servo(&hi2c2, ch, 90.0f);   // mid position
//    HAL_Delay(50);
//}
// then stop here, leave powered
	
	
	char uart_buffer[150];
	static uint8_t previous_command = 0;
	
//	Move_All_Legs(0.0f, Y_STRETCH);   // all servos at 0 deg, legs stretched
	HAL_Delay(1000);
  /* USER CODE END 2 */
char uart_buff[80];
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
//	
//		PCA9685_set_servo(&hi2c2,8,0);
//		PCA9685_set_servo(&hi2c2,9,0);
		
		//Walk_One_Cycle(); 
			
		 if (new_command)
    {
        uint8_t cmd = result;
        new_command = 0;
        Handle_Command(cmd);
    }
		

    if (mode == MODE_WALK)
        Robot_Walk(1);  
	//	Robot_Up_Down();
		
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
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
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 400000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 7;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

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
