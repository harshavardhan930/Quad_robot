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
#define L2 8.0f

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
          //  new_command = 1;
        }

        HAL_UART_Receive_IT(huart, &rx_data, 1);				
		}
		HAL_UART_Receive_IT(huart, &rx_data, 1);
}





void Leg_Inverse_Kinematics(float x, float y,
                            float *hip, float *knee)
{
    float r2 = x*x + y*y;

    cos_knee = (r2 - L1*L1 - L2*L2) /
               (2.0f * L1 * L2);

    if (cos_knee > 1.0f) cos_knee = 1.0f;
    if (cos_knee < -1.0f) cos_knee = -1.0f;

    // Knee angle
    *knee = acosf(cos_knee) * RAD_TO_DEG;

    // Hip angle
    temp_angle = atan2f(
        L2 * sinf(*knee / RAD_TO_DEG),
        L1 + L2 * cosf(*knee / RAD_TO_DEG)
    );

    *hip = -(atan2f(x, y) - temp_angle) * RAD_TO_DEG;
}


#define PI 3.14159265f

void Generate_SemiCircle(float theta_deg,
                         float radius,
                         float center_x,
                         float center_y,
                         float *x,
                         float *y)
{
    float theta = theta_deg * PI / 180.0f;

    *x = center_x + radius * cosf(theta);

    *y = center_y + radius * sinf(theta);
}


typedef struct {
    uint8_t hip_ch;
    uint8_t knee_ch;
    uint8_t hip_invert;    // 1 = flip hip direction
    uint8_t knee_invert;   // 1 = flip knee direction
    float   hip_offset;    // trim in degrees
    float   knee_offset;   // trim in degrees
} Leg_t;

// FL, RR, FR, RL  (set invert flags so ALL legs move the same way)
Leg_t legs[4] = {
    // hip knee hipInv kneeInv hipOff kneeOff
    { 14, 15,   0,      0,     0.0f,  0.0f },  // FL (working reference)
    { 12, 13,   1,      0,     0.0f,  0.0f },  // RR
    { 10, 11,   1,      1,     0.0f,  0.0f },  // FR
    {  8,  9,   0,      0,     0.0f,  0.0f },  // RL
};

#define SERVO_MIN_ANGLE  20.0f
#define SERVO_MAX_ANGLE 160.0f

// Foot height range (same units as your IK). Adjust to your leg's reach.
#define Y_LOW    5.0f    // body lowest
#define Y_HIGH  10.0f    // body highest
#define Y_STEP   0.5f

static float clamp_angle(float a)
{
    if (a < SERVO_MIN_ANGLE) return SERVO_MIN_ANGLE;
    if (a > SERVO_MAX_ANGLE) return SERVO_MAX_ANGLE;
    return a;
}

static void Leg_Set_Height(const Leg_t *leg, float x, float y,
                           float *hip_out, float *knee_out)
{
    float hip, knee;
    Leg_Inverse_Kinematics(x, y, &hip, &knee);

    if (leg->hip_invert)  hip  = 180.0f - hip;
    if (leg->knee_invert) knee = 180.0f - knee;

    hip  = clamp_angle(hip  + leg->hip_offset);
    knee = clamp_angle(knee + leg->knee_offset);

    PCA9685_set_servo(&hi2c2, leg->hip_ch,  hip);
    PCA9685_set_servo(&hi2c2, leg->knee_ch, knee);

    *hip_out = hip;
    *knee_out = knee;
}

static void Move_All_Legs(float x, float y)
{
    char  uart_buff[100];
    float hip, knee;

    for (int i = 0; i < 4; i++)
        Leg_Set_Height(&legs[i], x, y, &hip, &knee);

 // log leg 0 only (printing 4 legs slows the motion)
    Leg_Set_Height(&legs[0], x, y, &hip, &knee);
    sprintf(uart_buff, "x=%.2f | y=%.2f | hip=%.2f | knee=%.2f\n", x, y, hip, knee);
    HAL_UART_Transmit(&huart1, (uint8_t*)uart_buff, strlen(uart_buff), 100);
}

void Robot_Up_Down(void)
{
    float x = 0.0f;

    // go up
    for (float y = Y_LOW; y <= Y_HIGH; y += Y_STEP)
    {
        Move_All_Legs(x, y);
        HAL_Delay(100);
    }
    // go down
    for (float y = Y_HIGH; y >= Y_LOW; y -= Y_STEP)
    {
        Move_All_Legs(x, y);
        HAL_Delay(100);
    }
}







//-----------++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++*********************************

// Channel map (match your wiring)
#define FL_HIP   14
#define FL_KNEE  15
#define RR_HIP   12
#define RR_KNEE  13
#define FR_HIP   10
#define FR_KNEE  11
#define RL_HIP    8
#define RL_KNEE   9

// Reference angles for the attach pose
#define HIP_ATTACH_ANGLE   90.0f
#define KNEE_ATTACH_ANGLE  90.0f

// Move slowly so servos don't jump (and don't draw a current spike)
static void Servo_Move_Smooth(uint8_t ch, float from, float to)
{
    float step = (to > from) ? 1.0f : -1.0f;
    for (float a = from; fabsf(a - to) > 0.5f; a += step)
    {
        PCA9685_set_servo(&hi2c2, ch, a);
        HAL_Delay(10);
    }
    PCA9685_set_servo(&hi2c2, ch, to);
}

// Put ALL servos at the attach pose and hold
void Servo_Attach_Pose(void)
{
    const uint8_t hip_ch[4]  = { FL_HIP,  RR_HIP,  FR_HIP,  RL_HIP  };
    const uint8_t knee_ch[4] = { FL_KNEE, RR_KNEE, FR_KNEE, RL_KNEE };

    for (int i = 0; i < 4; i++)
    {
        Servo_Move_Smooth(hip_ch[i],  90.0f, HIP_ATTACH_ANGLE);
        Servo_Move_Smooth(knee_ch[i], 90.0f, KNEE_ATTACH_ANGLE);
        HAL_Delay(100);   // stagger so all 8 don't start at once
    }
}

// Optional: set ONE servo at a time (useful when attaching a single horn)
void Servo_Attach_Single(uint8_t ch, float angle)
{
    PCA9685_set_servo(&hi2c2, ch, angle);
}
//-----------++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++*********************************

// main loop:
// while (1) { Walk_One_Cycle(); }

// In main loop:
// while (1) { Walk_One_Cycle(); }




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
	while(1){
	status = MPU6050_Init(&hi2c1);
		if(status== HAL_OK){
			HAL_UART_Transmit(&huart1,(uint8_t*)"MPU6050 initialization sucess\n",strlen("MPU6050 initialization sucess\n"),HAL_MAX_DELAY);
			break;
		}else{
			HAL_UART_Transmit(&huart1,(uint8_t*)"MPU6050 initialization Failed\n",strlen("MPU6050 initialization Failed\n"),HAL_MAX_DELAY);
			HAL_Delay(2000);
		}
	}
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
//			PCA9685_set_servo(&hi2c2,14,0);
//			PCA9685_set_servo(&hi2c2,15,0);
			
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
	
  /* USER CODE END 2 */
char uart_buff[80];
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
// if (MPU6050_Read(&hi2c1, &mpu_raw) == HAL_OK)
//    {
//        MPU6050_Read_Angle(&mpu_raw,&mpu_cal,&mpu_angle,0.01f);
//        sprintf(uart_buffer,"Roll: %.2f Pitch: %.2f Yaw: %.2f\r\n",mpu_angle.roll,mpu_angle.pitch,mpu_angle.yaw);
//        HAL_UART_Transmit(&huart1,(uint8_t *)uart_buffer,strlen(uart_buffer),100);
//    }
	
	//	PCA9685_set_servo(&hi2c2,14,result);
		
	//	Walk_One_Cycle(); 
		 Robot_Up_Down(); 
		
		
		
//while (1)
//{
//    for (float theta = 0; theta <= 5; theta+=0.5)
//    {
//        //Generate_SemiCircle(theta, 5.0f, 0.0f, 10.0f, &x, &y);

//        Leg_Inverse_Kinematics(0, theta, &hip_angle, &knee_angle);

//        PCA9685_set_servo(&hi2c2, 14, hip_angle);
//        PCA9685_set_servo(&hi2c2, 15, knee_angle);
//				
//				sprintf(uart_buff,"f=%f | x=%f | y=%f  | hip=%f | knee=%f\n",theta,x,y,hip_angle,knee_angle);
//				HAL_UART_Transmit(&huart1,(uint8_t*)uart_buff,strlen(uart_buff),HAL_MAX_DELAY);
//				HAL_Delay(100);
//    }
//		    for (float theta = 5; theta >= 0; theta-=0.5)
//    {
//        //Generate_SemiCircle(theta, 5.0f, 0.0f, 10.0f, &x, &y);

//        Leg_Inverse_Kinematics(0, theta, &hip_angle, &knee_angle);

//        PCA9685_set_servo(&hi2c2, 14, hip_angle);
//        PCA9685_set_servo(&hi2c2, 15, knee_angle);
//				
//				sprintf(uart_buff,"f=%f | x=%f | y=%f  | hip=%f | knee=%f\n",theta,x,y,hip_angle,knee_angle);
//				HAL_UART_Transmit(&huart1,(uint8_t*)uart_buff,strlen(uart_buff),HAL_MAX_DELAY);
//				HAL_Delay(100);
		//    }
/*					float height = 10.0f * sinf(mpu_angle.pitch * PI / 180.0f);

					// Convert -5 to +5 into 0 to 10
				//	float ik_height = height + 5.0f;    // + for right legs 
					float ik_height =  5.0f - height;			 //  - for left leg

					// Limit the range
					if (ik_height < 0.0f) ik_height = 0.0f;
					if (ik_height > 10.0f) ik_height = 10.0f;

					sprintf(uart_buffer,
									"Roll: %.2f Pitch: %.2f Yaw: %.2f Height: %.2f IK Height: %.2f\n",
									mpu_angle.roll,
									mpu_angle.pitch,
									mpu_angle.yaw,
									height,
									ik_height);

					HAL_UART_Transmit(&huart1, (uint8_t *)uart_buffer, strlen(uart_buffer), 100);

					Leg_Inverse_Kinematics(0, ik_height, &hip_angle, &knee_angle);

					PCA9685_set_servo(&hi2c2, 14, hip_angle);
					PCA9685_set_servo(&hi2c2, 15, knee_angle);*/
		
//}


//					for (float theta = 359; theta >= 0; theta -= 2)
//					{
//						
//							Generate_SemiCircle(theta, 2.0f, 0.0f, 10.0f, &x, &y);
//							Leg_Inverse_Kinematics(x, y, &hip_angle, &knee_angle);

//							PCA9685_set_servo(&hi2c2, 14, hip_angle);
//							PCA9685_set_servo(&hi2c2, 15, knee_angle);
//						

//							sprintf(uart_buff,"f=%f | x=%f | y=%f  | hip=%f | knee=%f\n",theta,x,y,hip_angle,knee_angle);
//							HAL_UART_Transmit(&huart1,(uint8_t*)uart_buff,strlen(uart_buff),HAL_MAX_DELAY);
//							HAL_Delay(5);
//					}

// if (result == 1)
//    {
//        while (result == 1)
//        {
//					for (float theta = 0; theta <= 359; theta += 2)
//					{
//						
//							Generate_SemiCircle(theta, 2.0f, 0.0f, 10.0f, &x, &y);
//							Leg_Inverse_Kinematics(x, y, &hip_angle, &knee_angle);

//							PCA9685_set_servo(&hi2c2, 14, hip_angle);
//							PCA9685_set_servo(&hi2c2, 15, knee_angle);
//							PCA9685_set_servo(&hi2c2, 8, hip_angle);
//							PCA9685_set_servo(&hi2c2, 9, knee_angle);
//						

//							
//							sprintf(uart_buff,"f=%f | x=%f | y=%f  | hip=%f | knee=%f\n",theta,x,y,hip_angle,knee_angle);
//							HAL_UART_Transmit(&huart1,(uint8_t*)uart_buff,strlen(uart_buff),HAL_MAX_DELAY);
//							HAL_Delay(5);
//							if (result != 1)
//							break;
//					}
//        }
//    }

//    else if (result == 2)
//    {
//        while (result == 2)
//        {
//					for (float theta = 0; theta <= 359; theta += 2)
//					{
//							Generate_SemiCircle(theta, 5.0f, 0.0f, 10.0f, &x, &y);

//							Leg_Inverse_Kinematics(x, y, &hip_angle, &knee_angle);

//							PCA9685_set_servo(&hi2c2, 10, hip_angle);
//							PCA9685_set_servo(&hi2c2, 11, knee_angle);
//							
//							sprintf(uart_buff,"f=%f | x=%f | y=%f  | hip=%f | knee=%f\n",theta,x,y,hip_angle,knee_angle);
//							HAL_UART_Transmit(&huart1,(uint8_t*)uart_buff,strlen(uart_buff),HAL_MAX_DELAY);
//							HAL_Delay(20);
//							if (result != 2)
//							break;
//					}
//        }
//    }
//    

//    else if (result == 3)
//    {
//        while (result == 3)
//        {
//					for (float theta = 0; theta <= 359; theta += 2)
//					{
//							Generate_SemiCircle(theta, 5.0f, 0.0f, 10.0f, &x, &y);

//							Leg_Inverse_Kinematics(x, y, &hip_angle, &knee_angle);

//							PCA9685_set_servo(&hi2c2, 12, hip_angle);
//							PCA9685_set_servo(&hi2c2, 13, knee_angle);
//							
//							sprintf(uart_buff,"f=%f | x=%f | y=%f  | hip=%f | knee=%f\n",theta,x,y,hip_angle,knee_angle);
//							HAL_UART_Transmit(&huart1,(uint8_t*)uart_buff,strlen(uart_buff),HAL_MAX_DELAY);
//							HAL_Delay(20);
//							if (result != 3)
//							break;
//					}
//        }
//    }
//		else if (result == 4)
//    {
//        while (result == 4)
//        {
//					for(int i=0;i<180;i++){
//					PCA9685_set_servo(&hi2c2,11,i);
//						HAL_Delay(10);
//						if (result != 4)
//							break;
//					}
//        }
//    }
//		else if (result == 5)
//    {
//        while (result == 5)
//        {
//					for(int i=0;i<180;i++){
//					PCA9685_set_servo(&hi2c2,12,i);
//						HAL_Delay(10);
//						if (result != 5)
//							break;
//					}
//        }
//    }
//		else if (result == 6)
//    {
//        while (result == 6)
//        {
//					for(int i=0;i<180;i++){
//					PCA9685_set_servo(&hi2c2,13,i);
//						HAL_Delay(10);
//						if (result != 6)
//							break;
//					}
//        }
//    }
//		else if (result == 7)
//    {
//        while (result == 7)
//        {
//					for(int i=0;i<180;i++){
//					PCA9685_set_servo(&hi2c2,14,i);
//						HAL_Delay(10);
//						if (result != 7)
//							break;
//					}
//        }
//    }
//    else if (result == 8)
//    {
//        while (result == 8)
//        {
//					for(int i=0;i<180;i++){
//					PCA9685_set_servo(&hi2c2,15,i);
//						HAL_Delay(10);
//						if (result != 8)
//							break;
//					}
//        }
//    }
//    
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
