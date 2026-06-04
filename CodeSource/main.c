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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <stdint.h>
#include <stdarg.h>

//#include "usb_hid.h"
#include "usbd_hid.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef struct {
	uint16_t xPos;
	uint16_t yPos;
} Point;

typedef struct {
	uint8_t HostPca;
	uint8_t PcaPort;

	//Physical Position On The Board in mm from the reference
	//the chip at 0,0 is the reference
	Point Position;

	uint8_t MagData[6];

	uint16_t xData;
	uint16_t yData;
	uint16_t zData;

	uint16_t Dist;

	uint8_t OverFlow;

	/*
	 Crossed is relative to the sensor. in its upright position the white Pin1 Indicator
	 dot is at the top left of the chip
	 */
	int8_t xCrossed; //-1 LEFT
	int8_t yCrossed; //Crossed for y means the magnet is to the sensors Bottom

//if the magnet poles are reversed then Crossed will be reversed as well

} MLX90392;

/*typedef struct __attribute((packed)){
	uint8_t ReportID;
	uint8_t Contact;

	uint16_t X_Coords;

	//uint8_t X_Coords_MSB;
	//uint8_t X_Coords_LSB;

	uint16_t Y_Coords;

	//uint8_t Y_Coords_MSB;
	//uint8_t Y_Coords_LSB;


	uint8_t Details; // 0b 00000 (5 zeros) - Bit for Pen In range - Bit for side button - Bit for touching the tablet

}DigitReport1;*/

typedef struct __attribute((packed)){
	uint8_t ReportID;

	uint8_t Details; // 0b 00000 (5 zeros) - Bit for Pen In range - Bit for side button - Bit for touching the tablet

	uint16_t X_Coords;

	//uint8_t X_Coords_MSB;
	//uint8_t X_Coords_LSB;

	uint16_t Y_Coords;

	//uint8_t Y_Coords_MSB;
	//uint8_t Y_Coords_LSB;

}DigitReport1;

typedef struct {
	uint8_t ReportID;

} DigitReport2;

typedef struct {
	uint8_t ReportID;
} DigitReport3;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define USB_BUFLEN 128
#define SENSOR_COUNT 20
#define SENSORS_CONSIDERED 4
#define SENSITIVITY 1.5f
#define MAX_SENSOR_POSITION 32767

#define PASSED 1 //Above or Right
#define BEHIND -1 //Below or Left
#define TESTING 13


//Kalman Filter Params
#define R 75	 // Higher = Slower and Smoother
#define H 1
#define Q 1 // Higher = Faster and Noisier

//Root Params
#define VAL_EXP 0.5f



#define REPORTID_1 0x01
#define REPORTID_2 0x02
#define REPORTID_3 0x03

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define SQUARE(x) ((x) * (x))
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

/* USER CODE BEGIN PV */
extern USBD_HandleTypeDef hUsbDeviceFS;

//Kalman Filter X
float Kx = 0;
float xEstimate = 0;
float Px = 1.0f;

//Kalman Filter X
float Ky = 0;
float yEstimate = 0;
float Py = 1.0f;

DigitReport1 FirstTabletReport = {

.ReportID = REPORTID_1,

.Details = 0b0000000, // 0b 00000 (5 zeros) - Bit for Pen In range - Bit for side button - Bit for touching the tablet

.X_Coords = 0x0000,
.Y_Coords = 0x0000

//.Y_Coords_MSB = 0x00, .Y_Coords_LSB = 0x00,

		};

MLX90392 Tablet[SENSOR_COUNT];
uint16_t MagStr[SENSOR_COUNT];

uint16_t consX[SENSORS_CONSIDERED];
uint16_t consY[SENSORS_CONSIDERED];
uint16_t consMes[SENSORS_CONSIDERED];

uint16_t indices[SENSOR_COUNT];
uint16_t *arr;

Point Final_Coords;

uint8_t usbTxBuf[USB_BUFLEN];
uint8_t usbTxBufLen;

uint8_t Data[2] = { 0x10, 0x01 };
uint8_t modereg = 0x00;
uint8_t magdatareg = 0x00;
uint8_t MLXStatus[1] = { 0x00 };
uint8_t MagData0[6] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };


//exponential moving average filter vars // lowpass
float alpha = 0.2f;
uint16_t xfiltered = 0;
uint16_t yfiltered = 0;

//Bilerp Variables
/*float U = 0.0f;
float V = 0.0f;
float Coe = 0.5f;
uint16_t A, B, C, D;*/
//uint16_t A = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */

uint16_t xLowPass(uint16_t Val){
	xfiltered = (uint16_t) (alpha * (float) Val + (1.0f - alpha) * (float) xfiltered);
	return xfiltered;
};

uint16_t yLowPass(uint16_t Val){
	yfiltered = (uint16_t) (alpha * (float) Val + (1.0f - alpha) * (float) yfiltered);
	return yfiltered;
};

uint64_t sum(uint64_t ArrayToSum[SENSORS_CONSIDERED]) {
	uint64_t sum = 0;
	for (uint8_t i = 0; i < SENSORS_CONSIDERED; i++) {
		sum = sum + ArrayToSum[i];
	};

	return sum;
}
;

Point GetVal(uint16_t XValues[SENSORS_CONSIDERED],uint16_t YValues[SENSORS_CONSIDERED],uint16_t Scores[SENSORS_CONSIDERED]) {
	uint64_t Weightedx[SENSORS_CONSIDERED];
	uint64_t Weightedy[SENSORS_CONSIDERED];
	uint64_t Weights[SENSORS_CONSIDERED];


    for (uint8_t i = 0; i < SENSORS_CONSIDERED; i++) {
		//Weights[i] = SQUARE((uint64_t)Scores[i]);
		Weights[i] = powf((uint64_t)Scores[i], SENSITIVITY);
		Weightedx[i] = (uint64_t)XValues[i] * Weights[i];
		Weightedy[i] = (uint64_t)YValues[i] * Weights[i];
	}

    Point position;
    position.xPos = (uint16_t)(sum(Weightedx)/sum(Weights));
    position.yPos = (uint16_t)(sum(Weightedy)/sum(Weights));
    return position;
}
;


uint16_t rev_comp(const void *p1, const void *p2) {
	uint16_t *a = (uint16_t*) p1;
	uint16_t *b = (uint16_t*) p2;

	return (*a < *b) - (*b < *a);
}

int otherev_comp(const void *p1, const void *p2) {
	uint16_t *a = (uint16_t*) p1;
	uint16_t *b = (uint16_t*) p2;

	return (arr[*a] < arr[*b]) - (arr[*b] < arr[*a]);
}

void PCA_Select_Channel(uint8_t PCA_Address, uint8_t Channel) {
	HAL_I2C_Master_Transmit(&hi2c1, PCA_Address << 1, &Channel, 1, 10);
}
;

void PCA_Reset(uint8_t PCA_Address) {
	uint8_t RVal = 0x00;
	HAL_I2C_Master_Transmit(&hi2c1, PCA_Address << 1, &RVal, 1, 10);

}
;

int8_t DetermineCross(uint16_t Data) {

	int16_t sData = (int16_t) Data;
	if (sData < 0) {
		return BEHIND;
	} else if (sData > 0) {
		return PASSED;
	} else {
		return 0;
	}
}
;

MLX90392 MeasureSensor(MLX90392 MLX_Sensor) {

	PCA_Reset(0x70);
	PCA_Reset(0x71);
	PCA_Reset(0x72);
	//HAL_Delay(10);

	PCA_Select_Channel(MLX_Sensor.HostPca, 1 << MLX_Sensor.PcaPort);
	//HAL_Delay(5);

	HAL_I2C_Master_Transmit(&hi2c1, 0x0C << 1, (uint8_t*) Data, sizeof(Data),
			10); //Set Mode

	HAL_I2C_Mem_Read(&hi2c1, 0x0C << 1, 0x01, I2C_MEMADD_SIZE_8BIT,
			&MLX_Sensor.MagData, sizeof(MLX_Sensor.MagData), 1000);

	//Overflow Measuring -- Unneeded so far
	//HAL_I2C_Mem_Read(&hi2c1, 0x0C << 1, 0x01, I2C_MEMADD_SIZE_8BIT, &MLX_Sensor.OverFlow, 1, 10);

	MLX_Sensor.xData = (uint16_t) ((MLX_Sensor.MagData[1] << 8)
			| MLX_Sensor.MagData[0]);

	MLX_Sensor.yData = (uint16_t) ((MLX_Sensor.MagData[3] << 8)
			| MLX_Sensor.MagData[2]);

	MLX_Sensor.xCrossed = DetermineCross(MLX_Sensor.xData);
	MLX_Sensor.yCrossed = DetermineCross(MLX_Sensor.yData);

	return MLX_Sensor;
}
;

uint16_t GetDist(MLX90392 MLX_Sensor) {
	uint16_t Dist =
			sqrt(
					SQUARE(
							(int16_t )MLX_Sensor.xData) + SQUARE((int16_t)MLX_Sensor.yData));
	MLX_Sensor.Dist = Dist;
	return Dist;
}
;

uint16_t xPositionFilter(uint16_t CalculatedPos){

	Kx = (Px*H)/(H*Px*H+R);
	xEstimate = xEstimate + Kx * (CalculatedPos - (H*xEstimate));
	Px = (1-Kx*H)*Px+Q;

	return (uint16_t)xEstimate;
};

uint16_t yPositionFilter(uint16_t CalculatedPos){

	Ky = (Py*H)/(H*Py*H+R);
	yEstimate = yEstimate + Ky * (CalculatedPos - (H*yEstimate));
	Py = (1-Ky*H)*Py+Q;

	return (uint16_t)yEstimate;
};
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
  MX_USB_DEVICE_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
	//HAL_Delay(1000);
	//MLX90392 Sensor1 = { 0x70, 0x01, { 0, 0 } };
	//MLX90392 Sensor2 = { 0x70, 0x02, {45, 0}};

	//Create all sensor vars
	for (int i = 0; i < SENSOR_COUNT; i++) {

		uint8_t port = (i % 8);
		uint8_t pca = 0x70 + (uint8_t) (i / 8);

		//uint16_t x = (450 * (i % 5)) + 225;
		//uint16_t y = (450 * ((uint8_t) (i / 5)))+225;


		uint16_t x = ((MAX_SENSOR_POSITION >> 2) * (i % 5));
		uint16_t y = ((uint16_t)(MAX_SENSOR_POSITION/3) * ((uint16_t) (i / 5)));

		Point pos = { x, y };

		Tablet[i].PcaPort = port;
		Tablet[i].HostPca = pca;
		Tablet[i].Position = pos;
	}

	for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
		indices[i] = i;
	}

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
		 Tablet[i] = MeasureSensor(Tablet[i]);
		 MagStr[i] = GetDist(Tablet[i]);
		 }

		 arr = MagStr;
		 qsort(indices, SENSOR_COUNT, sizeof(uint16_t), otherev_comp);

		 for (uint16_t i = 0; i < SENSORS_CONSIDERED; i++) {
		 consX[i] = Tablet[indices[i]].Position.xPos;
		 consY[i] = Tablet[indices[i]].Position.yPos;
		 consMes[i] = MagStr[indices[i]];

		 }


		 Point DeterminedPos = GetVal(consX, consY, consMes);//function with x and y combined scores/measures

		 //Point DeterminedPos = BilerpPos(indices, MagStr, Tablet);
		 //usbTxBufLen = snprintf((char*) usbTxBuf, USB_BUFLEN, "%4d,%4d\r\n",DeterminedPos.xPos, DeterminedPos.yPos);
		 //HAL_Delay(1);

		 uint8_t inrange = (MagStr[indices[0]] > 300) ? 1 : 0;
		 uint8_t contact = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8);
		 FirstTabletReport.Details = 0;
		 //FirstTabletReport.Details |= (1 << 0);//contact/tip switch
		 //FirstTabletReport.Details |= (1 << 1);//always in range

		 HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, contact);
		 FirstTabletReport.Details |= (contact << 0);//contact/tip switch
		 FirstTabletReport.Details |= (inrange << 1);//determined in range
		 /*FirstTabletReport.X_Coords = DeterminedPos.xPos;
		 FirstTabletReport.Y_Coords = DeterminedPos.yPos;*/

		 /*if (inrange > 0){
			 if((Tablet[4].xCrossed == 1) | (Tablet[9].xCrossed == 1) | (Tablet[14].xCrossed == 1) | (Tablet[19].xCrossed == 1) ){
				 FirstTabletReport.X_Coords = MAX_SENSOR_POSITION;
			 } else if((Tablet[0].xCrossed == -1) | (Tablet[5].xCrossed == -1) | (Tablet[10].xCrossed == -1) | (Tablet[15].xCrossed == -1) ){
				 FirstTabletReport.X_Coords = 0;
			 }else{
				 FirstTabletReport.X_Coords = xPositionFilter(DeterminedPos.xPos);
			 }

			 if((Tablet[0].yCrossed == 1) | (Tablet[1].yCrossed == 1) | (Tablet[2].yCrossed == 1) | (Tablet[3].yCrossed == 1) | (Tablet[4].yCrossed == 1) ){
				 FirstTabletReport.Y_Coords = 0;

			 }else if((Tablet[15].yCrossed == -1) | (Tablet[16].yCrossed == -1) | (Tablet[17].yCrossed == -1) | (Tablet[18].yCrossed == -1) | (Tablet[19].yCrossed == -1) ){

				 FirstTabletReport.Y_Coords = MAX_SENSOR_POSITION;
			 }else{
				 FirstTabletReport.Y_Coords = yPositionFilter(DeterminedPos.yPos);
			 }
		 }*/

		 if (inrange > 0){
			 uint16_t xVal = xPositionFilter(DeterminedPos.xPos);
		 	 uint16_t yVal = yPositionFilter(DeterminedPos.yPos);


			 //uint16_t xVal = DeterminedPos.xPos;
		 	 //uint16_t yVal = DeterminedPos.yPos;


		 	FirstTabletReport.X_Coords = xLowPass(xVal);
		 	FirstTabletReport.Y_Coords = yLowPass(yVal);


		 	//FirstTabletReport.X_Coords = xVal;
		 	//FirstTabletReport.Y_Coords = yVal;
		 }
		 if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED){
			 USBD_HID_SendReport(&hUsbDeviceFS, (uint8_t*) &FirstTabletReport, 6);
		 }

		 //HAL_Delay(10);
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
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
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
  hi2c1.Init.Timing = 0x00B10E4F;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }

  /** I2C Fast mode Plus enable
  */
  HAL_I2CEx_EnableFastModePlus(I2C_FASTMODEPLUS_I2C1);
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);

  /*Configure GPIO pin : PA8 */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB3 */
  GPIO_InitStruct.Pin = GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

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
