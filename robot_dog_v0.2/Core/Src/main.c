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
			if (rx_data >= 1 && rx_data <= 9)
        {
            result = rx_data;
            new_command = 1;
        }

        HAL_UART_Receive_IT(huart, &rx_data, 1);				
		}
		HAL_UART_Receive_IT(huart, &rx_data, 1);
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

void Robot_Up_Down(void)
{
    const float step = (Y_STRETCH - Y_FOLD) / Y_STEPS;

    // go down (fold the legs)
    for (int i = 0; i <= Y_STEPS; i++)
    {
        Move_All_Legs(0.0f, Y_STRETCH - i * step);
        HAL_Delay(STEP_DELAY_MS);
    }
    // go up (stretch the legs)
    for (int i = 0; i <= Y_STEPS; i++)
    {
        Move_All_Legs(0.0f, Y_FOLD + i * step);
        HAL_Delay(STEP_DELAY_MS);
    }
}

// ---------------- WALKING (half-circle foot path, creep gait) ----------------
#define STAND_Y        11.0f   // standing foot height
#define STEP_RADIUS     2.0f   // half-circle radius: step length = 2*R, max lift = R*LIFT_SCALE
#define LIFT_SCALE      0.6f   // 1.0 = true half circle, <1.0 = flatter half ellipse (lower lift)
#define SWING_FRAC      0.45f  // fraction of the cycle a leg is in the air (0.25 = 3 legs always down)
#define CYCLE_STEPS    40      // steps per full gait cycle
#define CYCLE_DELAY_MS 15
#define WALK_DIR        1.0f   // set to -1.0f if the robot walks backward

// Order in legs[]:        FL    RR    FR    RL
static const float phase_offset[4] = { 0.0f, 0.0f, 0.5f, 0.5f };  // lift order FL -> FR -> RR -> RL
static const float leg_dir[4]      = { 1.0f, 1.0f, 1.0f,  1.0f };   // set -1.0f for a leg that pushes backward

static void Stand(void)
{
    for (int i = 0; i < 4; i++)
        Leg_Set(&legs[i], 0.0f, STAND_Y);
}

// Foot position for one leg. ph = 0..1 inside that leg's own cycle.
static void Foot_Path(float ph, float *x, float *y)
{
    if (ph < SWING_FRAC)
    {
        // SWING: half circle, foot goes from the back (-R) over the top to the front (+R)
        float theta = (ph / SWING_FRAC) * PI;          // 0 -> 180 deg
        *x = -STEP_RADIUS * cosf(theta);
        *y = STAND_Y - STEP_RADIUS * LIFT_SCALE * sinf(theta);   // smaller y = foot lifted
    }
    else
    {
        // STANCE: foot on the ground, straight line from front (+R) to back (-R)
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
        Leg_Set(&legs[i], x * WALK_DIR * leg_dir[i], y);
    }
}

void Robot_Walk(int cycles)
{
    for (int c = 0; c < cycles; c++)
    {
        for (int k = 0; k < CYCLE_STEPS; k++)
        {
            Gait_Update((float)k / CYCLE_STEPS);
            HAL_Delay(CYCLE_DELAY_MS);
        }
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
	
	Move_All_Legs(0.0f, Y_STRETCH);   // all servos at 0 deg, legs stretched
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
