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
#include "heartbeat.h"
#include "PTTCalc.h"
#include "BPEstimation.h"
#include "SignalQuality.h"
#include "ili9341.h"
#include "ui.h"
#include "DeviceState.h"



/* USER CODE END Includes */



/* Private typedef -----------------------------------------------------------*/

/* USER CODE BEGIN PTD */



typedef enum {

	MAX30102_OK = 0,

	MAX30102_ERROR_I2C,

	MAX30102_ERROR_NOT_FOUND,

	MAX30102_ERROR_BAD_ID,

	MAX30102_ERROR_CONFIG,

	MAX30102_ERROR_FIFO

} MAX30102_Status;



typedef struct {

	uint32_t timestamp_ir_ms;

	uint32_t timestamp_gr_ms;

	uint32_t red1;

	uint32_t ir1;

	uint32_t green2;

} PPG_DataPoint;



/* USER CODE END PTD */



/* Private define ------------------------------------------------------------*/

/* USER CODE BEGIN PD */



/* BELOW: REGISTER MAP FOR MAX30102 */



#define MAX30102_ADDR (0x57 << 1) // 7-bit I2C address, with required left shift



/* Status */

#define MAX30102_REG_INT_STATUS1 0x00

#define MAX30102_REG_INT_STATUS2 0x01

#define MAX30102_REG_INT_ENABLE1 0x02

#define MAX30102_REG_INT_ENABLE2 0x03



/* FIFO */

#define MAX30102_REG_FIFO_WR_PTR 0x04

#define MAX30102_REG_OVF_COUNTER 0x05

#define MAX30102_REG_FIFO_RD_PTR 0x06

#define MAX30102_REG_FIFO_DATA 0x07

#define MAX30102_REG_FIFO_CONFIG 0x08



/* Configuration */

#define MAX30102_REG_MODE_CONFIG 0x09

#define MAX30102_REG_SPO2_CONFIG 0x0A

#define MAX30102_REG_LED1_PA 0x0C

#define MAX30102_REG_LED2_PA 0x0D



/* Identification */

#define MAX30102_REG_REV_ID 0xFE

#define MAX30102_REG_PART_ID 0xFF

#define MAX30102_EXPECTED_ID 0x15



/* MAX30101 additional registers */

#define MAX30101_REG_LED3_PA          0x0E

#define MAX30101_REG_LED4_PA          0x0F

#define MAX30101_REG_MULTI_LED_CTRL1  0x11

#define MAX30101_REG_MULTI_LED_CTRL2  0x12



/* MAX30101 Green LED Sensor configuration */

#define SENSOR2_GREEN_CURRENT    0x1F

/* Temporary threshold for initial green testing */

#define SENSOR2_GREEN_THRESHOLD  0



#define PPG_BUFFER_SIZE 100



#define EVENT_THRESHOLD 0 // arbitrary



// VARYING CURRENT FOR MAX30102 Sensors

/* Sensor 1: Finger */

#define SENSOR1_RED_CURRENT  0x1F

#define SENSOR1_IR_CURRENT   0x1F



/* Forced Counter Delay */

#define WARMUP_SAMPLES 20

#define MAX_PPG_SAMPLES 700
#define PPG_SAMPLE_RATE_HZ 100.0
#define ACQUISITION_TIMEOUT_MS 15000U
#define HEARTBEAT_MAX_BEATS 32
/* Debug-only matching window: wrist pulse is expected before finger pulse. */
#define PEAK_MATCH_MAX_LAG_MS 300U



/* USER CODE END PD */



/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */



/* USER CODE END PM */



/* Private variables ---------------------------------------------------------*/

I2C_HandleTypeDef hi2c1;

I2C_HandleTypeDef hi2c2;



SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi2;
DMA_HandleTypeDef hdma_spi2_tx;



PCD_HandleTypeDef hpcd_USB_FS;



/* USER CODE BEGIN PV */



/* Global Sample Variables for Debug View */

uint32_t ppg_red1 = 0;

uint32_t ppg_ir1 = 0;

uint32_t ppg_green2 = 0;



/* Error Case Store */

MAX30102_Status sensor_status1 = MAX30102_OK;

MAX30102_Status sensor_status2 = MAX30102_OK;

volatile uint32_t i2c_error_count1 = 0;

volatile uint32_t i2c_last_error1 = 0;

volatile uint32_t i2c_error_count2 = 0;

volatile uint32_t i2c_last_error2 = 0;



/* Debug Variable for MAX30102 Connection */

HAL_StatusTypeDef max30102_status1;

HAL_StatusTypeDef max30102_status2;



/* Total samples collected from both sensors */

uint32_t ppg_sample_count = 0;

uint32_t ppg_last_sample_time = 0;



uint32_t ppg_fifo_error_count1 = 0;

uint32_t ppg_fifo_error_count2 = 0;



/* Storing PPG data */

PPG_DataPoint ppg_buffer[PPG_BUFFER_SIZE];

uint16_t ppg_write_index = 0;



/* Event Flag */

volatile uint8_t max30102_data_ready1 = 0;

volatile uint8_t max30102_data_ready2 = 0;

volatile uint32_t interrupt_count1 = 0;

volatile uint32_t interrupt_count2 = 0;



uint8_t pulse1_present = 0;

uint8_t pulse2_present = 0;



/* Forced Delay */

uint8_t sensor1_warmup_count = 0;

uint8_t sensor2_warmup_count = 0;



uint32_t acquisition_start_ms = 0;



/* Indicates each sensor has a new accepted sample */

uint8_t sensor1_new_sample = 0;

uint8_t sensor2_new_sample = 0;



/* Individual timestamps for latest accepted samples */

uint32_t ppg_ir_timestamp_ms = 0;

uint32_t ppg_green_timestamp_ms = 0;



/* Count accepted samples overwritten before CSV pairing */

uint32_t ir_overwrite_count = 0;

uint32_t green_overwrite_count = 0;



/* Independent samples for heartbeat testing (no cross-sensor pairing). */
static double finger_ir_samples[MAX_PPG_SAMPLES];
static double wrist_green_samples[MAX_PPG_SAMPLES];
/* HAL_GetTick() times captured when FIFO samples are read (approximate). */
static uint32_t finger_sample_time_ms[MAX_PPG_SAMPLES];
static uint32_t wrist_sample_time_ms[MAX_PPG_SAMPLES];
static uint16_t finger_ir_count = 0;
static uint16_t wrist_green_count = 0;
static int finger_beat_indices[HEARTBEAT_MAX_BEATS];
static int wrist_beat_indices[HEARTBEAT_MAX_BEATS];
volatile int finger_beat_count = 0;
volatile int wrist_beat_count = 0;
volatile float finger_bpm = 0.0f;
volatile float wrist_bpm = 0.0f;
volatile uint8_t heartbeat_test_done = 0;
volatile uint8_t heartbeat_test_timeout = 0;
/* Post-acquisition signal quality diagnostic results (debugger inspectable). */
static SignalQualityResult finger_quality_result;
static SignalQualityResult wrist_quality_result;
volatile SignalQualityStatus finger_quality_status = SIGNAL_QUALITY_INVALID_INPUT;
volatile SignalQualityStatus wrist_quality_status = SIGNAL_QUALITY_INVALID_INPUT;
volatile uint8_t signal_quality_test_done = 0;
volatile uint8_t signal_quality_both_good = 0;
/* Values available in debugger for the current batch. */
volatile DeviceState device_state = IDLE;
volatile uint32_t button_single_count, button_double_count, button_long_count;
volatile uint32_t heartbeat_run_count, quality_run_count, ptt_run_count;
volatile uint32_t measurement_cycle = 0;
volatile uint8_t bp_result_valid = 0;
volatile double bp_average_ptt_ms = -1.0;
volatile double bp_estimated_sbp_mmhg = 0.0;
volatile double bp_estimated_dbp_mmhg = 0.0;
volatile int bp_ptt_pair_count = 0;
volatile uint32_t pcb_red_raw = 0;
volatile uint32_t pcb_ir_raw = 0;
volatile uint32_t pcb_finger_samples = 0;
volatile uint32_t pcb_i2c_error = 0;

/* USER CODE END PV */



/* Private function prototypes -----------------------------------------------*/

void SystemClock_Config(void);

static void MX_GPIO_Init(void);

static void MX_I2C1_Init(void);

static void MX_SPI1_Init(void);
static void MX_SPI2_Init(void);
static void MX_DMA_Init(void);

static void MX_USB_PCD_Init(void);

static void MX_I2C2_Init(void);



/* USER CODE BEGIN PFP */



HAL_StatusTypeDef MAX30102_WriteReg(I2C_HandleTypeDef *hi2c, uint8_t reg,

		uint8_t value);

HAL_StatusTypeDef MAX30102_ReadReg(I2C_HandleTypeDef *hi2c, uint8_t reg,

		uint8_t *value);



HAL_StatusTypeDef MAX30102_Reset(I2C_HandleTypeDef *hi2c);

HAL_StatusTypeDef MAX30102_Init(I2C_HandleTypeDef *hi2c);



uint8_t MAX30102_SamplesAvailable(I2C_HandleTypeDef *hi2c);

HAL_StatusTypeDef MAX30102_ReadSample(I2C_HandleTypeDef *hi2c, uint32_t *red,

		uint32_t *ir);



void PPG_HandleSample(uint8_t sensor_number, uint32_t red, uint32_t ir,

		uint32_t green);



void PPG_StoreSample(uint32_t timestamp_ir_ms, uint32_t timestamp_gr_ms,

		uint32_t red1, uint32_t ir1, uint32_t green2);



/* Interrupt */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin); // Interrupt Callback

void PPG_HandleInterrupt(I2C_HandleTypeDef *hi2c, uint8_t sensor_number);



/* Varing Current */

HAL_StatusTypeDef MAX30102_SetLEDCurrent(I2C_HandleTypeDef *hi2c,

		uint8_t red_current, uint8_t ir_current);



/* Initialization for MAX30101 */

HAL_StatusTypeDef MAX30101_InitGreen(I2C_HandleTypeDef *hi2c);



/* Read Green Light Sensor Data */

HAL_StatusTypeDef MAX30101_ReadGreen(I2C_HandleTypeDef *hi2c, uint32_t *green);



/* Stop/Shut-Down Fx */

HAL_StatusTypeDef MAX3010x_Shutdown(I2C_HandleTypeDef *hi2c);



static float Heartbeat_ComputeBPM(const int *beats, int count);
static void Heartbeat_RunTest(void);
static void SignalQuality_RunTest(void);
static const char *BP_RunEndToEndTest(void);
static const char *QualityReason(SignalQualityStatus status);
static const char *ContactReason(int contact);
static void Measurement_ResetBatch(void);

/* Empirical contact thresholds for the current LED currents and hardware. */
#define FINGER_CONTACT_MIN 10000.0
#define WRIST_CONTACT_MIN 5000.0
#define FINGER_RANGE_MIN 250.0
#define WRIST_RANGE_MIN 100.0
#define CONTACT_COVERAGE_PERCENT 95U

/* Evaluate stored samples, not just the most recent reading or a single spike. */
static int Contact_Check(const double *samples, unsigned count,
                         double level, double min_range, unsigned *above) {
    *above = 0;
    if (count == 0) return 0;
    double lo = samples[0], hi = samples[0];
    for (unsigned i = 0; i < count; ++i) {
        double v = samples[i];
        if (v >= level) ++*above;
        if (v < lo) lo = v;
        if (v > hi) hi = v;
    }
    if (*above * 100U < count * CONTACT_COVERAGE_PERCENT) return 0;
    return hi - lo >= min_range ? 2 : 1;
}

static HAL_StatusTypeDef Measurement_PrepareSensor(I2C_HandleTypeDef *hi2c);
static void Measurement_Start(void);
static void Measurement_Stop(void);
static uint8_t State_Poll(void);
static void State_Enter(DeviceState next);
/* USER CODE END PFP */



/* Private user code ---------------------------------------------------------*/

/* USER CODE BEGIN 0 */
/* R4: schematic net names are reversed at U4 pads 2/3. */
#define PCB_SENSOR_TEST 0
#define PCB_WRIST_SOFT_I2C 0
#define WRIST_SCL GPIO_PIN_7
#define WRIST_SDA GPIO_PIN_6
static volatile uint8_t pcb_test_stage, pcb_part_id;
static volatile uint32_t pcb_green_raw, pcb_green_samples;
static void SoftDelay(void) {
    /* DWT cycle delay, 5 us at either HSI or PLL clock. */
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = SystemCoreClock / 200000U;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles) {}
}
static void SoftInit(void) {
    __HAL_RCC_GPIOB_CLK_ENABLE();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    GPIO_InitTypeDef g = {0};
    HAL_GPIO_WritePin(GPIOB, WRIST_SCL | WRIST_SDA, GPIO_PIN_SET);
    g.Pin = WRIST_SCL | WRIST_SDA; g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &g);
}
static void SoftSDA(int high) {
    HAL_GPIO_WritePin(GPIOB, WRIST_SDA, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
    SoftDelay();
}
static int SoftSCL(int high) {
    HAL_GPIO_WritePin(GPIOB, WRIST_SCL, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
    if (high) {
        uint32_t t = HAL_GetTick();
        while (HAL_GPIO_ReadPin(GPIOB, WRIST_SCL) == GPIO_PIN_RESET)
            if (HAL_GetTick() - t >= 2U) return 0;
    }
    SoftDelay(); return 1;
}
static int SoftStart(void) {
    SoftSDA(1); if (!SoftSCL(1)) return 0;
    if (HAL_GPIO_ReadPin(GPIOB, WRIST_SDA) == GPIO_PIN_RESET) return 0;
    SoftSDA(0); SoftSCL(0); return 1;
}
static void SoftStop(void) { SoftSCL(0); SoftSDA(0); SoftSCL(1); SoftSDA(1); }
static int SoftWrite(uint8_t v) {
    for (int i=0;i<8;i++) {
        SoftSDA(v & 0x80); if (!SoftSCL(1)) return 0;
        SoftSCL(0); v <<= 1;
    }
    SoftSDA(1); if (!SoftSCL(1)) return 0;
    int ack = HAL_GPIO_ReadPin(GPIOB, WRIST_SDA) == GPIO_PIN_RESET;
    SoftSCL(0); return ack;
}
static int SoftRead(uint8_t *v, int ack) {
    *v=0; SoftSDA(1);
    for (int i=0;i<8;i++) {
        if (!SoftSCL(1)) return 0;
        *v = (*v << 1) | (HAL_GPIO_ReadPin(GPIOB, WRIST_SDA) == GPIO_PIN_SET);
        SoftSCL(0);
    }
    SoftSDA(!ack); if (!SoftSCL(1)) return 0;
    SoftSCL(0); SoftSDA(1); return 1;
}
static HAL_StatusTypeDef SensorReady(I2C_HandleTypeDef *bus, uint16_t addr, uint32_t trials, uint32_t timeout) {
    if (!PCB_WRIST_SOFT_I2C || bus != &hi2c1) return HAL_I2C_IsDeviceReady(bus,addr,trials,timeout);
    while (trials--) { int ok=SoftStart() && SoftWrite((uint8_t)addr); SoftStop(); if(ok) return HAL_OK; }
    bus->ErrorCode=HAL_I2C_ERROR_AF; return HAL_ERROR;
}
static HAL_StatusTypeDef SensorRead(I2C_HandleTypeDef *bus, uint16_t addr, uint16_t reg, uint16_t asize, uint8_t *data, uint16_t size, uint32_t timeout) {
    if (!PCB_WRIST_SOFT_I2C || bus != &hi2c1) return HAL_I2C_Mem_Read(bus,addr,reg,asize,data,size,timeout);
    int ok=SoftStart() && SoftWrite((uint8_t)addr) && SoftWrite((uint8_t)reg) && SoftStart() && SoftWrite((uint8_t)(addr|1U));
    for (uint16_t i=0;ok && i<size;i++) ok=SoftRead(&data[i],i+1U<size);
    SoftStop(); bus->ErrorCode=ok?HAL_I2C_ERROR_NONE:HAL_I2C_ERROR_AF; return ok?HAL_OK:HAL_ERROR;
}
static HAL_StatusTypeDef SensorWrite(I2C_HandleTypeDef *bus, uint16_t addr, uint16_t reg, uint16_t asize, uint8_t *data, uint16_t size, uint32_t timeout) {
    if (!PCB_WRIST_SOFT_I2C || bus != &hi2c1) return HAL_I2C_Mem_Write(bus,addr,reg,asize,data,size,timeout);
    int ok=SoftStart() && SoftWrite((uint8_t)addr) && SoftWrite((uint8_t)reg);
    for (uint16_t i=0;ok && i<size;i++) ok=SoftWrite(data[i]);
    SoftStop(); bus->ErrorCode=ok?HAL_I2C_ERROR_NONE:HAL_I2C_ERROR_AF; return ok?HAL_OK:HAL_ERROR;
}
static void PCBFail(uint8_t stage, uint16_t pin) {
    pcb_test_stage=stage;
    while(1) { HAL_GPIO_TogglePin(GPIOA,pin); HAL_Delay(200); }
}

static void PCBTest(void)
{
    uint8_t id = 0;
    uint32_t red = 0;
    uint32_t ir = 0;

    /* Initialize diagnostic LEDs */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};

    g.Pin = GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOA, &g);
    HAL_GPIO_WritePin(GPIOA, g.Pin, GPIO_PIN_RESET);

    /* Finger sensor interrupt pin - polling only */
    g.Pin = DRDY_2_Pin;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;

    HAL_GPIO_Init(DRDY_2_GPIO_Port, &g);

    /* Initialize finger sensor bus */
    MX_I2C2_Init();

    HAL_Delay(200);

    /* Stage 1: Check I2C communication */
    if (MAX30102_ReadReg(&hi2c2, 0xFF, &id) != HAL_OK)
    {
        pcb_i2c_error = HAL_I2C_GetError(&hi2c2);
        PCBFail(1, GPIO_PIN_1);
    }

    pcb_part_id = id;

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);

    /* Stage 2: Verify PART_ID */
    if (id != 0x15)
    {
        PCBFail(2, GPIO_PIN_2);
    }

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET);

    /* Stage 3: Initialize MAX30102 Red + IR */
    if (MAX30102_Init(&hi2c2) != HAL_OK)
    {
        pcb_i2c_error = HAL_I2C_GetError(&hi2c2);
        PCBFail(3, GPIO_PIN_3);
    }

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_SET);

    pcb_test_stage = 4;

    /* Stage 4: Continuously acquire PPG samples */
    while (1)
    {
        uint8_t status;
        uint8_t wr;
        uint8_t rd;

        if (MAX30102_ReadReg(&hi2c2, 0x00, &status) != HAL_OK ||
            MAX30102_ReadReg(&hi2c2, 0x04, &wr) != HAL_OK ||
            MAX30102_ReadReg(&hi2c2, 0x06, &rd) != HAL_OK)
        {
            pcb_i2c_error = HAL_I2C_GetError(&hi2c2);
            PCBFail(5, GPIO_PIN_3);
        }

        if ((wr - rd) & 0x1F)
        {
            if (MAX30102_ReadSample(&hi2c2, &red, &ir) != HAL_OK)
            {
                pcb_i2c_error = HAL_I2C_GetError(&hi2c2);
                PCBFail(5, GPIO_PIN_3);
            }

            pcb_red_raw = red;
            pcb_ir_raw = ir;
            pcb_finger_samples++;
        }

        HAL_Delay(2);
    }
}


/*

 * SWV ITM Data Console

 *

 * For CSV Exporting

 *

 */

int __io_putchar(int ch) {

	ITM_SendChar(ch);

	return ch;

}



/* USER CODE END 0 */



/**

 * @brief  The application entry point.

 * @retval int

 */

int main(void) {



	/* USER CODE BEGIN 1 */



	/* USER CODE END 1 */



	/* MCU Configuration--------------------------------------------------------*/



	/* Reset of all peripherals, Initializes the Flash interface and the Systick. */

	HAL_Init();



/* USER CODE BEGIN Init */
    if (PCB_SENSOR_TEST) PCBTest();
    /* USER CODE END Init */

    /* Configure the system clock */

	SystemClock_Config();



	/* USER CODE BEGIN SysInit */



	/* USER CODE END SysInit */



	/* Initialize all configured peripherals */

	MX_GPIO_Init();
	/* SPI1 LCD uses blocking transfers; legacy SPI2 DMA not initialized. */

	if (PCB_WRIST_SOFT_I2C) SoftInit(); else MX_I2C1_Init();

	MX_SPI1_Init();

	MX_USB_PCD_Init();

	MX_I2C2_Init();
	/* SPI2 is not wired to the R4 LCD. */

	/* USER CODE BEGIN 2 */



	ILI9341_Unselect();
	ILI9341_Init();
	UI_Init();
//	UI_SetHR(75);
//	UI_SetPTT(120);
//	UI_SetBP(120, 80);
//	UI_SetStatus("LCD TEST");

//	while (1)
//	{
//	    HAL_Delay(1000);
//	}

	/* REAL Communication with MAX30102 */



	// Register Checks

	uint8_t id1;

	uint8_t id2;



	/* Sensor 1 */



	max30102_status1 = SensorReady(&hi2c2,

	MAX30102_ADDR, 3, 100);



	if (max30102_status1 != HAL_OK) {

		sensor_status1 = MAX30102_ERROR_NOT_FOUND;

		Error_Handler();

	}



	if (MAX30102_ReadReg(&hi2c2, MAX30102_REG_PART_ID, &id1) != HAL_OK) {

		sensor_status1 = MAX30102_ERROR_I2C;

		Error_Handler();

	}



	if (id1 != MAX30102_EXPECTED_ID) {

		sensor_status1 = MAX30102_ERROR_BAD_ID;

		Error_Handler();

	}



	if (MAX30102_Init(&hi2c2) != HAL_OK) {

		sensor_status1 = MAX30102_ERROR_CONFIG;

		Error_Handler();

	}



	/* Sensor 2 */



	max30102_status2 = SensorReady(&hi2c1,

	MAX30102_ADDR, 3, 100);



	if (max30102_status2 != HAL_OK) {

		sensor_status2 = MAX30102_ERROR_NOT_FOUND;

		Error_Handler();

	}



	if (MAX30102_ReadReg(&hi2c1, MAX30102_REG_PART_ID, &id2) != HAL_OK) {

		sensor_status2 = MAX30102_ERROR_I2C;

		Error_Handler();

	}



	if (id2 != MAX30102_EXPECTED_ID) { // SAME ID FOR MAX30101, 0x15

		sensor_status2 = MAX30102_ERROR_BAD_ID;

		Error_Handler();

	}



	if (MAX30101_InitGreen(&hi2c1) != HAL_OK) {

		sensor_status2 = MAX30102_ERROR_CONFIG;

		Error_Handler();

	}



	/* Clear any existing interrupt */

	uint8_t dummy_status;



	/* Clear Sensor 1 */

	MAX30102_ReadReg(&hi2c2, MAX30102_REG_INT_STATUS1, &dummy_status);



	MAX30102_ReadReg(&hi2c2, MAX30102_REG_INT_STATUS2, &dummy_status);



	/* Clear Sensor 2 */

	MAX30102_ReadReg(&hi2c1, MAX30102_REG_INT_STATUS1, &dummy_status);



	MAX30102_ReadReg(&hi2c1, MAX30102_REG_INT_STATUS2, &dummy_status);



	// Clear Interrupt Pins

	__HAL_GPIO_EXTI_CLEAR_IT(DRDY_1_Pin);

	__HAL_GPIO_EXTI_CLEAR_IT(DRDY_2_Pin);



	/*

	 *

	 * SUCCESSFUL INITIALIZATION OF MAX30102

	 *

	 * Clock now synchronized with SWV ITM Data Console

	 */



	// Header Line for CSV

	//printf("Timestamp_ms,Sensor,RED-1_PPG,IR-1_PPG,GREEN-2_PPG\r\n");

	printf("HB_TEST,begin\r\n");



	/* USER CODE END 2 */



	/* Infinite loop */

	/* USER CODE BEGIN WHILE */



    /* Start every batch from a stopped, empty sensor FIFO. */
    Measurement_Stop();
    State_Enter(IDLE);
    while (1) {
        if (State_Poll()) State_Enter(device_state);
        if (device_state == IDLE) { HAL_Delay(1); continue; }
        uint8_t cancelled = 0;
        Measurement_ResetBatch();
        printf("BATCH,begin,%lu\r\n", (unsigned long)measurement_cycle);
        Measurement_Start();

        /* No SWV printing during acquisition. Active-low DRDY polling
         * also handles a pending edge lost during flag clearing. */
        while ((finger_ir_count < MAX_PPG_SAMPLES ||
                wrist_green_count < MAX_PPG_SAMPLES) &&
               (HAL_GetTick() - acquisition_start_ms < ACQUISITION_TIMEOUT_MS)) {
            if (State_Poll()) { cancelled = 1; break; }
            if (finger_ir_count < MAX_PPG_SAMPLES &&
                (max30102_data_ready1 || HAL_GPIO_ReadPin(DRDY_2_GPIO_Port, DRDY_2_Pin) == GPIO_PIN_RESET)) {
                max30102_data_ready1 = 0;
                PPG_HandleInterrupt(&hi2c2, 1);
            }
            if (wrist_green_count < MAX_PPG_SAMPLES &&
                (max30102_data_ready2 || HAL_GPIO_ReadPin(DRDY_1_GPIO_Port, DRDY_1_Pin) == GPIO_PIN_RESET)) {
                max30102_data_ready2 = 0;
                PPG_HandleInterrupt(&hi2c1, 2);
            }
        }
        uint32_t acquisition_elapsed_ms = HAL_GetTick() - acquisition_start_ms;
        heartbeat_test_timeout = (finger_ir_count < MAX_PPG_SAMPLES ||
                                  wrist_green_count < MAX_PPG_SAMPLES);
        Measurement_Stop();
        if (cancelled || State_Poll()) {
            printf("BATCH,cancelled,%lu\r\n", (unsigned long)measurement_cycle);
            State_Enter(device_state);
            continue;
        }
        /* Reject uncovered sensors before any heartbeat or calibration work. */
        if (!heartbeat_test_timeout) {
            unsigned finger_above, wrist_above;
            int finger_contact = Contact_Check(finger_ir_samples, finger_ir_count,
                FINGER_CONTACT_MIN, FINGER_RANGE_MIN, &finger_above);
            int wrist_contact = Contact_Check(wrist_green_samples, wrist_green_count,
                WRIST_CONTACT_MIN, WRIST_RANGE_MIN, &wrist_above);
            printf("CONTACT,finger,%u,%u,%d,wrist,%u,%u,%d\r\n",
                finger_above, (unsigned)finger_ir_count, finger_contact,
                wrist_above, (unsigned)wrist_green_count, wrist_contact);
            if (State_Poll()) { State_Enter(device_state); continue; }
            if (finger_contact != 2 || wrist_contact != 2) {
                const int no_contact = finger_contact == 0 || wrist_contact == 0;
                bp_result_valid = 0;
                signal_quality_both_good = 0;
                UI_SetAcquisition(finger_ir_count, wrist_green_count, MAX_PPG_SAMPLES, acquisition_elapsed_ms);
                UI_SetLastPeak(0, -1, -1, 0, 0);
                UI_SetLastPeak(1, -1, -1, 0, 0);
                UI_SetHR(0); UI_SetPTT(0); UI_SetBP(0, 0);
                UI_SetStatus(no_contact ? "NO CONTACT" : "POOR SIGNAL");
                UI_SetRejectReason(ContactReason(finger_contact), ContactReason(wrist_contact));
                printf("SQ_RESULT,both_good,0\r\n");
                printf("BP_TEST,skipped,%s\r\n",
                    no_contact ? "no_contact" : "insufficient_signal_amplitude");
                heartbeat_test_done = 1;
                printf("BATCH,end,%lu,valid,0\r\n", (unsigned long)measurement_cycle);
                continue;
            }
        }
        Heartbeat_RunTest();
        if (State_Poll()) { State_Enter(device_state); continue; }
        SignalQuality_RunTest();
        if (State_Poll()) { State_Enter(device_state); continue; }
        const char *bp_reason = NULL;
        if (heartbeat_test_timeout) {
            printf("BP_TEST,skipped,acquisition_timeout\r\n");
        } else if (signal_quality_both_good) {
            bp_reason = BP_RunEndToEndTest();
        } else {
            printf("BP_TEST,skipped,signal_quality_failed\r\n");
        }
        if (State_Poll()) { State_Enter(device_state); continue; }
        /* Display only after sensor acquisition and processing have finished. */
        UI_SetAcquisition(finger_ir_count, wrist_green_count, MAX_PPG_SAMPLES,
                          acquisition_elapsed_ms);
        int fi = (finger_beat_count > 0 && finger_beat_count <= HEARTBEAT_MAX_BEATS)
                 ? finger_beat_indices[finger_beat_count - 1] : -1;
        int wi = (wrist_beat_count > 0 && wrist_beat_count <= HEARTBEAT_MAX_BEATS)
                 ? wrist_beat_indices[wrist_beat_count - 1] : -1;
        if (fi >= 0 && fi < finger_ir_count)
            UI_SetLastPeak(0, finger_beat_count - 1, fi,
                           finger_sample_time_ms[fi], (uint32_t)finger_ir_samples[fi]);
        else UI_SetLastPeak(0, -1, -1, 0, 0);
        if (wi >= 0 && wi < wrist_green_count)
            UI_SetLastPeak(1, wrist_beat_count - 1, wi,
                           wrist_sample_time_ms[wi], (uint32_t)wrist_green_samples[wi]);
        else UI_SetLastPeak(1, -1, -1, 0, 0);
        UI_SetHR(!heartbeat_test_timeout && finger_quality_status == SIGNAL_QUALITY_GOOD
                 ? (int)(finger_bpm + 0.5f) : 0);
        UI_SetPTT(bp_average_ptt_ms > 0.0 ? (int)(bp_average_ptt_ms + 0.5) : 0);
        UI_SetBP(bp_result_valid ? (int)(bp_estimated_sbp_mmhg + 0.5) : 0,
                 bp_result_valid ? (int)(bp_estimated_dbp_mmhg + 0.5) : 0);
        char cal_status[13];
        snprintf(cal_status, sizeof(cal_status), "CAL %d/%d", BP_CalibrationCount(), BP_CALIBRATION_BATCHES);
        UI_SetStatus(device_state == CALIBRATION ? cal_status :
                     bp_result_valid ? "PROCESSING" : heartbeat_test_timeout ? "TIMEOUT" :
                     !signal_quality_both_good ? "POOR SIGNAL" :
                     BP_CalibrationCount() < BP_CALIBRATION_BATCHES ? "NEED CAL" : "REJECTED");
        if (heartbeat_test_timeout) {
            UI_SetRejectReason(finger_ir_count < MAX_PPG_SAMPLES ? "Timeout" : NULL,
                               wrist_green_count < MAX_PPG_SAMPLES ? "Timeout" : NULL);
        } else if (!signal_quality_both_good) {
            UI_SetRejectReason(QualityReason(finger_quality_status),
                               QualityReason(wrist_quality_status));
        } else {
            UI_SetBPReason(bp_reason);
        }
        heartbeat_test_done = 1;
        printf("BATCH,end,%lu,valid,%u\r\n", (unsigned long)measurement_cycle,
               (unsigned)bp_result_valid);
        if (device_state == CALIBRATION && BP_CalibrationCount() == BP_CALIBRATION_BATCHES) {
            device_state = PROCESSING;
            State_Enter(PROCESSING);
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

void SystemClock_Config(void) {

	RCC_OscInitTypeDef RCC_OscInitStruct = { 0 };

	RCC_ClkInitTypeDef RCC_ClkInitStruct = { 0 };

	RCC_PeriphCLKInitTypeDef PeriphClkInit = { 0 };



	/** Initializes the RCC Oscillators according to the specified parameters

	 * in the RCC_OscInitTypeDef structure.

	 */

	RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI

			| RCC_OSCILLATORTYPE_HSE;

	RCC_OscInitStruct.HSEState = RCC_HSE_ON;

	RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;

	RCC_OscInitStruct.HSIState = RCC_HSI_ON;

	RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;

	RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;

	RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;

	RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL6;

	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {

		Error_Handler();

	}



	/** Initializes the CPU, AHB and APB buses clocks

	 */

	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK

			| RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;

	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;

	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;

	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;

	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;



	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK) {

		Error_Handler();

	}

	PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB | RCC_PERIPHCLK_I2C1

			| RCC_PERIPHCLK_I2C2;

	PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;

	PeriphClkInit.I2c2ClockSelection = RCC_I2C2CLKSOURCE_HSI;

	PeriphClkInit.USBClockSelection = RCC_USBCLKSOURCE_PLL;

	if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) {

		Error_Handler();

	}

}



/**

 * @brief I2C1 Initialization Function

 * @param None

 * @retval None

 */

static void MX_I2C1_Init(void) {



	/* USER CODE BEGIN I2C1_Init 0 */



	/* USER CODE END I2C1_Init 0 */



	/* USER CODE BEGIN I2C1_Init 1 */



	/* USER CODE END I2C1_Init 1 */

	hi2c1.Instance = I2C1;

	hi2c1.Init.Timing = 0x00201D2B;

	hi2c1.Init.OwnAddress1 = 0;

	hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;

	hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;

	hi2c1.Init.OwnAddress2 = 0;

	hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;

	hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;

	hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

	if (HAL_I2C_Init(&hi2c1) != HAL_OK) {

		Error_Handler();

	}



	/** Configure Analogue filter

	 */

	if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE)

			!= HAL_OK) {

		Error_Handler();

	}



	/** Configure Digital filter

	 */

	if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK) {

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

static void MX_I2C2_Init(void) {



	/* USER CODE BEGIN I2C2_Init 0 */



	/* USER CODE END I2C2_Init 0 */



	/* USER CODE BEGIN I2C2_Init 1 */



	/* USER CODE END I2C2_Init 1 */

	hi2c2.Instance = I2C2;

	hi2c2.Init.Timing = 0x00201D2B;

	hi2c2.Init.OwnAddress1 = 0;

	hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;

	hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;

	hi2c2.Init.OwnAddress2 = 0;

	hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;

	hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;

	hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

	if (HAL_I2C_Init(&hi2c2) != HAL_OK) {

		Error_Handler();

	}



	/** Configure Analogue filter

	 */

	if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE)

			!= HAL_OK) {

		Error_Handler();

	}



	/** Configure Digital filter

	 */

	if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK) {

		Error_Handler();

	}

	/* USER CODE BEGIN I2C2_Init 2 */



	/* USER CODE END I2C2_Init 2 */



}



/**

 * @brief SPI1 Initialization Function

 * @param None

 * @retval None

 */

static void MX_SPI1_Init(void) {



	/* USER CODE BEGIN SPI1_Init 0 */



	/* USER CODE END SPI1_Init 0 */



	/* USER CODE BEGIN SPI1_Init 1 */



	/* USER CODE END SPI1_Init 1 */

	/* SPI1 parameter configuration*/

	hspi1.Instance = SPI1;

	hspi1.Init.Mode = SPI_MODE_MASTER;

	hspi1.Init.Direction = SPI_DIRECTION_2LINES;

	hspi1.Init.DataSize = SPI_DATASIZE_8BIT;

	hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;

	hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;

	hspi1.Init.NSS = SPI_NSS_SOFT;

	hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;

	hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;

	hspi1.Init.TIMode = SPI_TIMODE_DISABLE;

	hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;

	hspi1.Init.CRCPolynomial = 7;

	hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;

	hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;

	if (HAL_SPI_Init(&hspi1) != HAL_OK) {

		Error_Handler();

	}

	/* USER CODE BEGIN SPI1_Init 2 */



	/* USER CODE END SPI1_Init 2 */



}



/**

 * @brief USB Initialization Function

 * @param None

 * @retval None

 */

static void MX_USB_PCD_Init(void) {



	/* USER CODE BEGIN USB_Init 0 */



	/* USER CODE END USB_Init 0 */



	/* USER CODE BEGIN USB_Init 1 */



	/* USER CODE END USB_Init 1 */

	hpcd_USB_FS.Instance = USB;

	hpcd_USB_FS.Init.dev_endpoints = 8;

	hpcd_USB_FS.Init.speed = PCD_SPEED_FULL;

	hpcd_USB_FS.Init.phy_itface = PCD_PHY_EMBEDDED;

	hpcd_USB_FS.Init.low_power_enable = DISABLE;

	hpcd_USB_FS.Init.battery_charging_enable = DISABLE;

	if (HAL_PCD_Init(&hpcd_USB_FS) != HAL_OK) {

		Error_Handler();

	}

	/* USER CODE BEGIN USB_Init 2 */



	/* USER CODE END USB_Init 2 */



}



/**

 * @brief GPIO Initialization Function

 * @param None

 * @retval None

 */

static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 7;
  hspi2.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi2.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel5_IRQn);

}

static void MX_GPIO_Init(void) {

	GPIO_InitTypeDef GPIO_InitStruct = { 0 };

	/* USER CODE BEGIN MX_GPIO_Init_1 */



	/* USER CODE END MX_GPIO_Init_1 */



	/* GPIO Ports Clock Enable */

	__HAL_RCC_GPIOE_CLK_ENABLE();

	__HAL_RCC_GPIOC_CLK_ENABLE();

	__HAL_RCC_GPIOF_CLK_ENABLE();

	__HAL_RCC_GPIOA_CLK_ENABLE();

	__HAL_RCC_GPIOB_CLK_ENABLE();
	__HAL_RCC_GPIOD_CLK_ENABLE();



	/* PCB LEDs: LD4 PF4, LD5 PA3, LD6 PA2, LD7 PA1. */
    GPIO_InitStruct.Mode=GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull=GPIO_NOPULL;
    GPIO_InitStruct.Speed=GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Pin=LD5_Pin|LD6_Pin|LD7_Pin;
    HAL_GPIO_WritePin(GPIOA,GPIO_InitStruct.Pin,GPIO_PIN_RESET);
    HAL_GPIO_Init(GPIOA,&GPIO_InitStruct);
    GPIO_InitStruct.Pin=LD4_Pin;
    HAL_GPIO_WritePin(GPIOF,LD4_Pin,GPIO_PIN_RESET);
    HAL_GPIO_Init(GPIOF,&GPIO_InitStruct);
    GPIO_InitStruct.Pin=B1_Pin;
    GPIO_InitStruct.Mode=GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull=GPIO_PULLUP; /* R4 active-low button */
    HAL_GPIO_Init(B1_GPIO_Port,&GPIO_InitStruct);
    GPIO_InitStruct.Mode=GPIO_MODE_IT_FALLING;
    GPIO_InitStruct.Pull=GPIO_PULLUP;
    GPIO_InitStruct.Pin=DRDY_1_Pin;
    HAL_GPIO_Init(DRDY_1_GPIO_Port,&GPIO_InitStruct);
    GPIO_InitStruct.Pin=DRDY_2_Pin;
    HAL_GPIO_Init(DRDY_2_GPIO_Port,&GPIO_InitStruct);
    HAL_GPIO_WritePin(LCD_RST_GPIO_Port, LCD_RST_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin, GPIO_PIN_RESET);
    GPIO_InitStruct.Pin = LCD_RST_Pin | LCD_DC_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* EXTI interrupt init*/

	HAL_NVIC_SetPriority(EXTI1_IRQn, 0, 0);

	HAL_NVIC_EnableIRQ(EXTI1_IRQn);



	HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);

	HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);



	/* USER CODE BEGIN MX_GPIO_Init_2 */



	/* USER CODE END MX_GPIO_Init_2 */

}



/* USER CODE BEGIN 4 */



////

////

////

////

/* Write & Read Functions */

HAL_StatusTypeDef MAX30102_WriteReg(I2C_HandleTypeDef *hi2c, uint8_t reg,

		uint8_t value) {

	return SensorWrite(hi2c,

	MAX30102_ADDR, reg,

	I2C_MEMADD_SIZE_8BIT, &value, 1, 100);

}



HAL_StatusTypeDef MAX30102_ReadReg(I2C_HandleTypeDef *hi2c, uint8_t reg,

		uint8_t *value) {

	return SensorRead(hi2c,

	MAX30102_ADDR, reg,

	I2C_MEMADD_SIZE_8BIT, value, 1, 100);

}



/* Reset Function */

HAL_StatusTypeDef MAX30102_Reset(I2C_HandleTypeDef *hi2c) {

	HAL_StatusTypeDef status;

	uint8_t mode;

	uint32_t timeout;



	/* Reset Bit */

	status = MAX30102_WriteReg(hi2c, MAX30102_REG_MODE_CONFIG, 0x40);



	if (status != HAL_OK)

		return status;



	timeout = HAL_GetTick();



	do {

		status = MAX30102_ReadReg(hi2c, MAX30102_REG_MODE_CONFIG, &mode);



		if (status != HAL_OK)

			return status;



		if ((mode & 0x40) == 0)

			return HAL_OK;



	} while ((HAL_GetTick() - timeout) < 100);



	return HAL_TIMEOUT;

}



/* MAX30102 Initialization */

HAL_StatusTypeDef MAX30102_Init(I2C_HandleTypeDef *hi2c) {

	HAL_StatusTypeDef status;



	status = MAX30102_Reset(hi2c);



	if (status != HAL_OK) {

		return status;

	}



	/* Clear FIFO write pointer */

	status = MAX30102_WriteReg(hi2c, MAX30102_REG_FIFO_WR_PTR, 0x00);



	if (status != HAL_OK) {

		return status;

	}



	/* Clear FIFO overflow counter */

	status = MAX30102_WriteReg(hi2c, MAX30102_REG_OVF_COUNTER, 0x00);



	if (status != HAL_OK) {

		return status;

	}



	/* Clear FIFO read pointer */

	status = MAX30102_WriteReg(hi2c, MAX30102_REG_FIFO_RD_PTR, 0x00);



	if (status != HAL_OK) {

		return status;

	}



	/* Configure FIFO */

	status = MAX30102_WriteReg(hi2c, MAX30102_REG_FIFO_CONFIG, 0x10);



	if (status != HAL_OK) {

		return status;

	}



	/* Sp02 Configuration

	 *

	 * Originally 0x27

	 *

	 */

	status = MAX30102_WriteReg(hi2c, MAX30102_REG_SPO2_CONFIG, 0x27);



	if (status != HAL_OK) {

		return status;

	}



	/* Set Red LED current */

	status = MAX30102_WriteReg(hi2c, MAX30102_REG_LED1_PA, SENSOR1_RED_CURRENT);



	if (status != HAL_OK) {

		return status;

	}



	/* Set IR LED current */

	status = MAX30102_WriteReg(hi2c, MAX30102_REG_LED2_PA, SENSOR1_IR_CURRENT);



	if (status != HAL_OK) {

		return status;

	}



	/* Enable PPG Ready interrupt */

	status = MAX30102_WriteReg(hi2c, MAX30102_REG_INT_ENABLE1, 0x40);



	if (status != HAL_OK) {

		return status;

	}



	/* Start SpO2 mode: Red + IR */

	status = MAX30102_WriteReg(hi2c, MAX30102_REG_MODE_CONFIG, 0x03);



	return status;



}



/* MAX30101 (GREEN) Initialization */



HAL_StatusTypeDef MAX30101_InitGreen(I2C_HandleTypeDef *hi2c) {

	HAL_StatusTypeDef status;



	/* Reset Sensor 2 */

	status = MAX30102_Reset(hi2c);

	if (status != HAL_OK)

		return status;



	/* Configure FIFO */

	status = MAX30102_WriteReg(hi2c,

	MAX30102_REG_FIFO_CONFIG, 0x10);

	if (status != HAL_OK)

		return status;



	/* 100 SPS, 18-bit ADC, 411 us pulse width */

	status = MAX30102_WriteReg(hi2c,

	MAX30102_REG_SPO2_CONFIG, 0x27);

	if (status != HAL_OK)

		return status;



	/* Disable Red LED current */

	status = MAX30102_WriteReg(hi2c,

	MAX30102_REG_LED1_PA, 0x00);

	if (status != HAL_OK)

		return status;



	/* Disable IR LED current */

	status = MAX30102_WriteReg(hi2c,

	MAX30102_REG_LED2_PA, 0x00);

	if (status != HAL_OK)

		return status;



	/* Configure both Green LED current drivers */

	status = MAX30102_WriteReg(hi2c,

	MAX30101_REG_LED3_PA, SENSOR2_GREEN_CURRENT);

	if (status != HAL_OK)

		return status;



	status = MAX30102_WriteReg(hi2c,

	MAX30101_REG_LED4_PA, SENSOR2_GREEN_CURRENT);

	if (status != HAL_OK)

		return status;



	/* Enable Green in SLOT1; disable SLOT2 */

	status = MAX30102_WriteReg(hi2c,

	MAX30101_REG_MULTI_LED_CTRL1, 0x03);

	if (status != HAL_OK)

		return status;



	/* Disable SLOT3 and SLOT4 */

	status = MAX30102_WriteReg(hi2c,

	MAX30101_REG_MULTI_LED_CTRL2, 0x00);

	if (status != HAL_OK)

		return status;



	/* Reset FIFO pointers */

	status = MAX30102_WriteReg(hi2c,

	MAX30102_REG_FIFO_WR_PTR, 0x00);

	if (status != HAL_OK)

		return status;



	status = MAX30102_WriteReg(hi2c,

	MAX30102_REG_OVF_COUNTER, 0x00);

	if (status != HAL_OK)

		return status;



	status = MAX30102_WriteReg(hi2c,

	MAX30102_REG_FIFO_RD_PTR, 0x00);

	if (status != HAL_OK)

		return status;



	/* Enable PPG Ready interrupt */

	status = MAX30102_WriteReg(hi2c,

	MAX30102_REG_INT_ENABLE1, 0x40);

	if (status != HAL_OK)

		return status;



	/* Start Multi-LED Mode */

	status = MAX30102_WriteReg(hi2c,

	MAX30102_REG_MODE_CONFIG, 0x07);



	return status;

}



/* Green Light Data Reading */

HAL_StatusTypeDef MAX30101_ReadGreen(I2C_HandleTypeDef *hi2c, uint32_t *green) {

	uint8_t data[3];

	HAL_StatusTypeDef status;



	/* Read one Green FIFO sample */

	status = SensorRead(hi2c,

	MAX30102_ADDR,

	MAX30102_REG_FIFO_DATA,

	I2C_MEMADD_SIZE_8BIT, data, 3, 100);



	if (status != HAL_OK)

		return status;



	/* Convert 3 bytes into 18-bit ADC measurement */

	*green = ((uint32_t) data[0] << 16) | ((uint32_t) data[1] << 8)

			| (uint32_t) data[2];



	*green &= 0x3FFFF;



	return HAL_OK;

}



/* Samples Available Function */

uint8_t MAX30102_SamplesAvailable(I2C_HandleTypeDef *hi2c) {



	uint8_t write_ptr;

	uint8_t read_ptr;



	if (MAX30102_ReadReg(hi2c, MAX30102_REG_FIFO_WR_PTR, &write_ptr) != HAL_OK)

		return 0;



	if (MAX30102_ReadReg(hi2c, MAX30102_REG_FIFO_RD_PTR, &read_ptr) != HAL_OK)

		return 0;



	return (write_ptr - read_ptr) & 0x1F;

}



/* Read Sample Function */

HAL_StatusTypeDef MAX30102_ReadSample(I2C_HandleTypeDef *hi2c, uint32_t *red,

		uint32_t *ir) {



	uint8_t data[6];

	HAL_StatusTypeDef status;



	status = SensorRead(hi2c,

	MAX30102_ADDR,

	MAX30102_REG_FIFO_DATA,

	I2C_MEMADD_SIZE_8BIT, data, 6, 100);



	if (status != HAL_OK)

		return status;



	*red = ((uint32_t) data[0] << 16) | ((uint32_t) data[1] << 8) | data[2];



	*ir = ((uint32_t) data[3] << 16) | ((uint32_t) data[4] << 8) | data[5];



	/* MAX30102 ADC data is 18 bits */

	*red &= 0x3FFFF;

	*ir &= 0x3FFFF;



	return HAL_OK;

}



void PPG_StoreSample(uint32_t timestamp_ir_ms, uint32_t timestamp_gr_ms,

		uint32_t red1, uint32_t ir1, uint32_t green2) {

	ppg_buffer[ppg_write_index].timestamp_ir_ms = timestamp_ir_ms;



	ppg_buffer[ppg_write_index].timestamp_gr_ms = timestamp_gr_ms;



	ppg_buffer[ppg_write_index].red1 = red1;

	ppg_buffer[ppg_write_index].ir1 = ir1;

	ppg_buffer[ppg_write_index].green2 = green2;



	ppg_write_index++;



	if (ppg_write_index >= PPG_BUFFER_SIZE) {

		ppg_write_index = 0;



		HAL_GPIO_TogglePin(LD4_GPIO_Port, LD4_Pin);

	}

}



void PPG_HandleSample(uint8_t sensor_number, uint32_t red, uint32_t ir,
                      uint32_t green) {
    if (sensor_number == 1) {
        if (red == 0 || ir == 0) { pulse1_present = 0; return; }
        pulse1_present = 1;
        if (sensor1_warmup_count < WARMUP_SAMPLES) {
            sensor1_warmup_count++;
            return;
        }
        ppg_red1 = red;
        ppg_ir1 = ir;
        ppg_ir_timestamp_ms = HAL_GetTick() - acquisition_start_ms;
        if (finger_ir_count < MAX_PPG_SAMPLES) {
            finger_sample_time_ms[finger_ir_count] = ppg_ir_timestamp_ms;
            finger_ir_samples[finger_ir_count++] = (double)ir;
        }
    } else if (sensor_number == 2) {
        if (green == 0) { pulse2_present = 0; return; }
        pulse2_present = 1;
        if (sensor2_warmup_count < WARMUP_SAMPLES) {
            sensor2_warmup_count++;
            return;
        }
        ppg_green2 = green;
        ppg_green_timestamp_ms = HAL_GetTick() - acquisition_start_ms;
        if (wrist_green_count < MAX_PPG_SAMPLES) {
            wrist_sample_time_ms[wrist_green_count] = ppg_green_timestamp_ms;
            wrist_green_samples[wrist_green_count++] = (double)green;
        }
    }
    /* No paired record: independent signal arrays preserve every sample. */
}

/* Reset only batch-local state; retain lifetime interrupt/error counters. */
/* State changes are requested by polling; LCD updates occur only with sensors stopped. */
static uint8_t State_Poll(void) {
    ButtonEvent event = Button_Poll(HAL_GetTick(),
        HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == (BUTTON_ACTIVE_LEVEL ? GPIO_PIN_SET : GPIO_PIN_RESET));
    if (event == PRESS_NONE) return 0;
    DeviceState previous = device_state;
    if (event == PRESS_SINGLE) ++button_single_count;
    if (event == PRESS_DOUBLE) ++button_double_count;
    if (event == PRESS_LONG) { ++button_long_count; BP_ResetCalibration(); }
    device_state = State_Next(previous, event);
    /* An idle double press is also logged, without starting a batch. */
    return device_state != previous || event == PRESS_LONG || event == PRESS_DOUBLE;
}
static void State_Enter(DeviceState next) {
    bp_result_valid = 0;
    bp_average_ptt_ms = -1.0;
    bp_estimated_sbp_mmhg = bp_estimated_dbp_mmhg = 0.0;
    bp_ptt_pair_count = 0;
    heartbeat_test_done = signal_quality_test_done = signal_quality_both_good = 0;
    finger_quality_status = wrist_quality_status = SIGNAL_QUALITY_INVALID_INPUT;
    finger_beat_count = wrist_beat_count = 0;
    finger_bpm = wrist_bpm = 0.0f;
    UI_SetBP(0, 0); UI_SetHR(0); UI_SetPTT(0);
    UI_ClearDiagnostics();
    UI_SetStatus(next == IDLE ? "IDLE" : next == CALIBRATION ? "CALIBRATION" :
                 BP_CalibrationCount() < BP_CALIBRATION_BATCHES ? "NEED CAL" : "PROCESSING");
    printf("STATE,%s,calibration,%d\r\n", next == IDLE ? "IDLE" :
           next == CALIBRATION ? "CALIBRATION" : "PROCESSING", BP_CalibrationCount());
}

static void Measurement_ResetBatch(void) {
    ++measurement_cycle;
    finger_ir_count = wrist_green_count = 0;
    sensor1_warmup_count = sensor2_warmup_count = 0;
    pulse1_present = pulse2_present = 0;
    finger_beat_count = wrist_beat_count = 0;
    finger_bpm = wrist_bpm = 0.0f;
    heartbeat_test_done = heartbeat_test_timeout = 0;
    signal_quality_test_done = signal_quality_both_good = 0;
    finger_quality_status = wrist_quality_status = SIGNAL_QUALITY_INVALID_INPUT;
    finger_quality_result = (SignalQualityResult){0};
    wrist_quality_result = (SignalQualityResult){0};
    finger_quality_result.status = wrist_quality_result.status = SIGNAL_QUALITY_INVALID_INPUT;
    bp_result_valid = 0;
    bp_ptt_pair_count = 0;
    bp_average_ptt_ms = -1.0;
    bp_estimated_sbp_mmhg = bp_estimated_dbp_mmhg = 0.0;
    /* Array contents need not be cleared: counts delimit valid samples. */
}

/* Called while sensor is in shutdown. Flush old samples and latched status. */
static HAL_StatusTypeDef Measurement_PrepareSensor(I2C_HandleTypeDef *hi2c) {
    uint8_t dummy;
    if (MAX30102_WriteReg(hi2c, MAX30102_REG_FIFO_WR_PTR, 0) != HAL_OK ||
        MAX30102_WriteReg(hi2c, MAX30102_REG_OVF_COUNTER, 0) != HAL_OK ||
        MAX30102_WriteReg(hi2c, MAX30102_REG_FIFO_RD_PTR, 0) != HAL_OK ||
        MAX30102_ReadReg(hi2c, MAX30102_REG_INT_STATUS1, &dummy) != HAL_OK ||
        MAX30102_ReadReg(hi2c, MAX30102_REG_INT_STATUS2, &dummy) != HAL_OK ||
        MAX30102_WriteReg(hi2c, MAX30102_REG_INT_ENABLE1, 0x40) != HAL_OK)
        return HAL_ERROR;
    return HAL_OK;
}

static void Measurement_Start(void) {
    if (Measurement_PrepareSensor(&hi2c2) != HAL_OK ||
        Measurement_PrepareSensor(&hi2c1) != HAL_OK)
        Error_Handler();

    max30102_data_ready1 = max30102_data_ready2 = 0;
    __HAL_GPIO_EXTI_CLEAR_IT(DRDY_1_Pin);
    __HAL_GPIO_EXTI_CLEAR_IT(DRDY_2_Pin);
    HAL_NVIC_ClearPendingIRQ(EXTI1_IRQn);
    HAL_NVIC_ClearPendingIRQ(EXTI9_5_IRQn);
    HAL_NVIC_EnableIRQ(EXTI1_IRQn);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

    acquisition_start_ms = HAL_GetTick();
    /* Restore configured operating modes; clears shutdown bit (bit 7). */
    if (MAX30102_WriteReg(&hi2c2, MAX30102_REG_MODE_CONFIG, 0x03) != HAL_OK ||
        MAX30102_WriteReg(&hi2c1, MAX30102_REG_MODE_CONFIG, 0x07) != HAL_OK)
        Error_Handler();
}

static void Measurement_Stop(void) {
    HAL_NVIC_DisableIRQ(EXTI1_IRQn);
    HAL_NVIC_DisableIRQ(EXTI9_5_IRQn);
    HAL_StatusTypeDef stop1 = MAX3010x_Shutdown(&hi2c2);
    HAL_StatusTypeDef stop2 = MAX3010x_Shutdown(&hi2c1);
    if (stop1 != HAL_OK || stop2 != HAL_OK)
        Error_Handler();
}

static float Heartbeat_ComputeBPM(const int *beats, int count) {
    if (count < 2) return 0.0f;
    int interval_samples = beats[count - 1] - beats[0];
    if (interval_samples <= 0) return 0.0f;
    return (float)(60.0 * PPG_SAMPLE_RATE_HZ * (count - 1) /
                   interval_samples);
}

static void Heartbeat_RunTest(void) {
    ++heartbeat_run_count;
    finger_beat_count = FindHeartbeats(finger_ir_samples, finger_ir_count,
                                      PPG_SAMPLE_RATE_HZ, finger_beat_indices,
                                      HEARTBEAT_MAX_BEATS);
    wrist_beat_count = FindHeartbeats(wrist_green_samples, wrist_green_count,
                                     PPG_SAMPLE_RATE_HZ, wrist_beat_indices,
                                     HEARTBEAT_MAX_BEATS);
    finger_bpm = Heartbeat_ComputeBPM(finger_beat_indices, finger_beat_count);
    wrist_bpm = Heartbeat_ComputeBPM(wrist_beat_indices, wrist_beat_count);

    printf("HB_TEST,signal,samples,beats,bpm_x10\r\n");
    printf("HB_TEST,finger_ir,%u,%d,%lu\r\n",
           (unsigned)finger_ir_count, finger_beat_count,
           (unsigned long)(finger_bpm * 10.0f));
    printf("HB_TEST,wrist_green,%u,%d,%lu\r\n",
           (unsigned)wrist_green_count, wrist_beat_count,
           (unsigned long)(wrist_bpm * 10.0f));
    /* Individual detected peaks, with independently acquired sample times.
       Peak indices alone cannot align two independently captured sensors. */
    printf("HB_PEAK,signal,beat,index,time_ms\r\n");
    for (int i = 0; i < finger_beat_count; ++i) {
        int idx = finger_beat_indices[i];
        printf("HB_PEAK,finger_ir,%d,%d,%lu\r\n", i, idx,
               (unsigned long)finger_sample_time_ms[idx]);
    }
    for (int i = 0; i < wrist_beat_count; ++i) {
        int idx = wrist_beat_indices[i];
        printf("HB_PEAK,wrist_green,%d,%d,%lu\r\n", i, idx,
               (unsigned long)wrist_sample_time_ms[idx]);
    }

    /* Debug matching: for each finger peak, pick one not-yet-matched wrist
       peak occurring 0..300 ms earlier. Prefer the smallest positive lag.
       This is NOT a validated PTT calculation or proof of a true beat. */
    uint8_t wrist_used[HEARTBEAT_MAX_BEATS] = {0};
    int matched_count = 0;
    int missed_finger = 0;
//    printf("HB_MATCH,finger_beat,finger_idx,finger_ms,wrist_beat,wrist_idx,wrist_ms,lag_ms\r\n");
    for (int i = 0; i < finger_beat_count; ++i) {
        int fi = finger_beat_indices[i];
        uint32_t ft = finger_sample_time_ms[fi];
        int best = -1;
        uint32_t best_lag = PEAK_MATCH_MAX_LAG_MS + 1U;
        for (int j = 0; j < wrist_beat_count; ++j) {
            if (wrist_used[j]) continue;
            int wi = wrist_beat_indices[j];
            uint32_t wt = wrist_sample_time_ms[wi];
            if (ft < wt) continue;
            uint32_t lag = ft - wt;
            if (lag <= PEAK_MATCH_MAX_LAG_MS && lag < best_lag) {
                best = j;
                best_lag = lag;
            }
        }
        if (best >= 0) {
            int wi = wrist_beat_indices[best];
            wrist_used[best] = 1;
            matched_count++;
//            printf("HB_MATCH,%d,%d,%lu,%d,%d,%lu,%lu\r\n",
//                   i, fi, (unsigned long)ft, best, wi,
//                   (unsigned long)wrist_sample_time_ms[wi],
//                   (unsigned long)best_lag);
        } else {
            missed_finger++;
//            printf("HB_UNMATCHED_FINGER,%d,%d,%lu\r\n", i, fi,
//                   (unsigned long)ft);
        }
    }
    int extra_wrist = 0;
    for (int j = 0; j < wrist_beat_count; ++j) {
        if (!wrist_used[j]) {
            int wi = wrist_beat_indices[j];
            extra_wrist++;
//            printf("HB_EXTRA_WRIST,%d,%d,%lu\r\n", j, wi,
//                   (unsigned long)wrist_sample_time_ms[wi]);
        }
    }
//    printf("HB_SUMMARY,matched,%d,unmatched_finger,%d,extra_wrist,%d\r\n",
//           matched_count, missed_finger, extra_wrist);
    /* NOTE: This is diagnostic matching, not an accuracy measurement. */

    /* bpm in SWV lines is x10 to avoid embedded float printf config. */
//    printf("HB_TEST,timeout,%u,ir_i2c_errors,%lu,green_i2c_errors,%lu\r\n",
//           (unsigned)heartbeat_test_timeout,
//           (unsigned long)i2c_error_count1,
//           (unsigned long)i2c_error_count2);
}



/* Run only after acquisition is stopped and FindHeartbeats has completed.
 * Quality status 0 means GOOD; other enum values identify rejection causes.
 * No floating-point printf support required for SWV telemetry.
 */
static void SignalQuality_RunTest(void) {
    ++quality_run_count;
    finger_quality_result = CheckSignalQuality(
        finger_ir_samples, (int)finger_ir_count, PPG_SAMPLE_RATE_HZ,
        finger_beat_indices, finger_beat_count);
    wrist_quality_result = CheckSignalQuality(
        wrist_green_samples, (int)wrist_green_count, PPG_SAMPLE_RATE_HZ,
        wrist_beat_indices, wrist_beat_count);

    finger_quality_status = finger_quality_result.status;
    wrist_quality_status = wrist_quality_result.status;
    signal_quality_both_good =
        (finger_quality_status == SIGNAL_QUALITY_GOOD &&
         wrist_quality_status == SIGNAL_QUALITY_GOOD) ? 1U : 0U;

    printf("SQ_TEST,signal,status,samples,beats,min,max,range,valid_intervals,invalid_intervals\r\n");
    printf("SQ_TEST,finger_ir,%d,%u,%d,%lu,%lu,%lu,%d,%d\r\n",
           (int)finger_quality_status, (unsigned)finger_ir_count,
           finger_beat_count,
           (unsigned long)(finger_quality_result.signal_min),
           (unsigned long)(finger_quality_result.signal_max),
           (unsigned long)(finger_quality_result.signal_range),
           finger_quality_result.valid_intervals,
           finger_quality_result.invalid_intervals);
    printf("SQ_TEST,wrist_green,%d,%u,%d,%lu,%lu,%lu,%d,%d\r\n",
           (int)wrist_quality_status, (unsigned)wrist_green_count,
           wrist_beat_count,
           (unsigned long)(wrist_quality_result.signal_min),
           (unsigned long)(wrist_quality_result.signal_max),
           (unsigned long)(wrist_quality_result.signal_range),
           wrist_quality_result.valid_intervals,
           wrist_quality_result.invalid_intervals);
    printf("SQ_RESULT,both_good,%u\r\n",
           (unsigned)signal_quality_both_good);
    signal_quality_test_done = 1U;
}

/* Experimental HR-dominant hybrid model. Calibration persists across batches. */
static const char *ContactReason(int contact) {
    return contact == 0 ? "No contact" : contact == 1 ? "Low amplitude" : NULL;
}

static const char *QualityReason(SignalQualityStatus status) {
    switch (status) {
    case SIGNAL_QUALITY_GOOD: return NULL;
    case SIGNAL_QUALITY_INVALID_INPUT: return "Invalid input";
    case SIGNAL_QUALITY_TOO_FEW_SAMPLES: return "Too few samples";
    case SIGNAL_QUALITY_NONFINITE_DATA: return "Nonfinite data";
    case SIGNAL_QUALITY_FLAT_SIGNAL: return "Flat signal";
    case SIGNAL_QUALITY_SATURATED: return "Saturated";
    case SIGNAL_QUALITY_TOO_FEW_BEATS: return "Too few beats";
    case SIGNAL_QUALITY_INVALID_BEAT_TIMING: return "Invalid beat timing";
    default: return "Unknown quality error";
    }
}

static const char *BP_RunEndToEndTest(void) {
    double ptt_values_ms[HEARTBEAT_MAX_BEATS];
    double average_ptt_ms = -1.0;
    double sbp, dbp;
    double hr_diff = (double)finger_bpm - (double)wrist_bpm;
    if (hr_diff < 0.0) hr_diff = -hr_diff;
    printf("BP_TEST,begin,experimental_hr_dominant\r\n");
    if (hr_diff > 15.0) {
        printf("BP_TEST,skipped,hr_disagreement\r\n");
        return "HR disagreement (>15 bpm)";
    }
    ++ptt_run_count;
    int pairs = CalculatePTTFromBeats(wrist_beat_indices, wrist_beat_count,
                                     finger_beat_indices, finger_beat_count,
                                     PPG_SAMPLE_RATE_HZ, ptt_values_ms,
                                     HEARTBEAT_MAX_BEATS, &average_ptt_ms);
    bp_ptt_pair_count = pairs;
    if (pairs < 5) {
        printf("BP_TEST,skipped,insufficient_ptt_pairs,%d\r\n", pairs);
        return "Too few PTT pairs (<5)";
    }
    bp_average_ptt_ms = average_ptt_ms;
    printf("BP_RESULT,pairs,%d\r\n", pairs);
    printf("BP_RESULT,finger_hr_x10,%ld\r\n", (long)(finger_bpm * 10.0 + 0.5));
    printf("BP_RESULT,average_ptt_ms_x10,%ld\r\n", (long)(average_ptt_ms * 10.0 + 0.5));
    if (device_state == PROCESSING && BP_CalibrationCount() < BP_CALIBRATION_BATCHES) {
        printf("BP_TEST,skipped,calibration_required\r\n");
        return "Calibration required";
    }
    int result = BP_Update(finger_bpm, average_ptt_ms, &sbp, &dbp);
    if (result < 0) {
        printf("BP_TEST,skipped,invalid_model_input\r\n");
        return "Invalid BP model input";
    }
    if (result == 0) {
        printf("BP_CAL,accepted,%d,%d,assumed_120_80\r\n", BP_CalibrationCount(), BP_CALIBRATION_BATCHES);
        if (BP_CalibrationCount() == BP_CALIBRATION_BATCHES) {
            printf("BP_CAL,ready,reference_hr_x10,%ld,reference_ptt_ms_x10,%ld\r\n",
                   (long)(BP_ReferenceHR() * 10.0 + 0.5),
                   (long)(BP_ReferencePTT() * 10.0 + 0.5));
        }
        return "Calibration sample accepted";
    }
    bp_estimated_sbp_mmhg = sbp;
    bp_estimated_dbp_mmhg = dbp;
    printf("BP_RESULT,estimated_sbp_mmhg_x10,%ld\r\n", (long)(sbp * 10.0 + 0.5));
    printf("BP_RESULT,estimated_dbp_mmhg_x10,%ld\r\n", (long)(dbp * 10.0 + 0.5));
    bp_result_valid = 1; /* Model computed, not clinical validity. */
    printf("BP_TEST,end,assumed_calibration_not_medically_validated\r\n");
    return NULL;
}

/* Interrupt Function */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {

	// Sensor 1

	if (GPIO_Pin == DRDY_2_Pin) {

		interrupt_count1++;

		max30102_data_ready1 = 1;



		/* Toggle LED every 50 interrupts */

		if ((interrupt_count1 % 50) == 0) {

			HAL_GPIO_TogglePin(LD5_GPIO_Port, LD5_Pin);

		}



	} else if (GPIO_Pin == DRDY_1_Pin) {

		interrupt_count2++;

		max30102_data_ready2 = 1;

		if ((interrupt_count2 % 50) == 0) {

			HAL_GPIO_TogglePin(LD6_GPIO_Port, LD6_Pin);

		}

	}

}



void PPG_HandleInterrupt(I2C_HandleTypeDef *hi2c, uint8_t sensor_number) {

	uint8_t interrupt_status;

	uint8_t samples;



	/* Read and clear interrupt status */

	if (MAX30102_ReadReg(hi2c,

	MAX30102_REG_INT_STATUS1, &interrupt_status) != HAL_OK) {



		if (sensor_number == 1) {

			i2c_error_count1++;

			i2c_last_error1 = HAL_I2C_GetError(hi2c);

			sensor_status1 = MAX30102_ERROR_I2C;

		} else if (sensor_number == 2) {

			i2c_error_count2++;

			i2c_last_error2 = HAL_I2C_GetError(hi2c);

			sensor_status2 = MAX30102_ERROR_I2C;

		}



		return;

	}



	/* Successful interrupt-status read */

	if (sensor_number == 1)

		sensor_status1 = MAX30102_OK;

	else if (sensor_number == 2)

		sensor_status2 = MAX30102_OK;



	/* Check PPG Ready interrupt */

	if (interrupt_status & 0x40) {



		samples = MAX30102_SamplesAvailable(hi2c);



		while (samples > 0) {



			/* Stop when combined sample limit is reached */

			if ((sensor_number == 1 && finger_ir_count >= MAX_PPG_SAMPLES) ||
                (sensor_number == 2 && wrist_green_count >= MAX_PPG_SAMPLES)) {
                break;
            }



			uint32_t ppg_red = 0;

			uint32_t ppg_ir = 0;

			uint32_t ppg_green = 0;



			HAL_StatusTypeDef read_status;



			/* Sensor 1: Red + IR */

			if (sensor_number == 1) {



				read_status = MAX30102_ReadSample(hi2c, &ppg_red, &ppg_ir);

			}



			/* Sensor 2: Green */

			else if (sensor_number == 2) {



				read_status = MAX30101_ReadGreen(hi2c, &ppg_green);

			} else {

				return;

			}



			if (read_status == HAL_OK) {



				PPG_HandleSample(sensor_number, ppg_red, ppg_ir, ppg_green);



			} else {



				if (sensor_number == 1) {

					ppg_fifo_error_count1++;

					i2c_error_count1++;

					i2c_last_error1 = HAL_I2C_GetError(hi2c);

					sensor_status1 = MAX30102_ERROR_FIFO;

				} else if (sensor_number == 2) {

					ppg_fifo_error_count2++;

					i2c_error_count2++;

					i2c_last_error2 = HAL_I2C_GetError(hi2c);

					sensor_status2 = MAX30102_ERROR_FIFO;

				}



				break;

			}



			samples--;

		}

	}

}



/* Configure MAX30102 LED Drive Current */

HAL_StatusTypeDef MAX30102_SetLEDCurrent(I2C_HandleTypeDef *hi2c,

		uint8_t red_current, uint8_t ir_current) {

	HAL_StatusTypeDef status;



	/* Configure RED LED current */

	status = MAX30102_WriteReg(hi2c, MAX30102_REG_LED1_PA, red_current);



	if (status != HAL_OK) {

		return status;

	}



	/* Configure IR LED current */

	status = MAX30102_WriteReg(hi2c, MAX30102_REG_LED2_PA, ir_current);



	if (status != HAL_OK) {

		return status;

	}



	return HAL_OK;

}



/* Shutdown MAX30101 or MAX30102 */

HAL_StatusTypeDef MAX3010x_Shutdown(I2C_HandleTypeDef *hi2c) {

	HAL_StatusTypeDef status;

	uint8_t mode;



	/* Disable sensor interrupts */

	status = MAX30102_WriteReg(hi2c,

	MAX30102_REG_INT_ENABLE1, 0x00);



	if (status != HAL_OK)

		return status;



	status = MAX30102_WriteReg(hi2c,

	MAX30102_REG_INT_ENABLE2, 0x00);



	if (status != HAL_OK)

		return status;



	/* Read existing sensor mode */

	status = MAX30102_ReadReg(hi2c,

	MAX30102_REG_MODE_CONFIG, &mode);



	if (status != HAL_OK)

		return status;



	/* Set shutdown bit while preserving mode */

	mode |= 0x80;



	status = MAX30102_WriteReg(hi2c,

	MAX30102_REG_MODE_CONFIG, mode);



	return status;

}



////

////

////

////



/* USER CODE END 4 */



/**

 * @brief  This function is executed in case of error occurrence.

 * @retval None

 */

void Error_Handler(void) {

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
