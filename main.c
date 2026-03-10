 /******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  * (c) CG2028 Teaching Team
  ******************************************************************************/


/*--------------------------- Includes ---------------------------------------*/
#include "main.h"
#include "../../Drivers/BSP/B-L4S5I-IOT01/stm32l4s5i_iot01_accelero.h"
#include "../../Drivers/BSP/B-L4S5I-IOT01/stm32l4s5i_iot01_tsensor.h"
#include "../../Drivers/BSP/B-L4S5I-IOT01/stm32l4s5i_iot01_gyro.h"
#include "../../Drivers/BSP/B-L4S5I-IOT01/stm32l4s5i_iot01_psensor.h"
#include <math.h>   // for fabsf

#include "stdlib.h"
#include "stdio.h"
#include "string.h"
#include <sys/stat.h>
#include <stdbool.h>

static void UART1_Init(void);

extern void initialise_monitor_handles(void);	// for semi-hosting support (printf). Will not be required if transmitting via UART

extern int mov_avg(int N, int* accel_buff); // asm implementation

int mov_avg_C(int N, int* accel_buff); // Reference C implementation

UART_HandleTypeDef huart1;


int main(void)
{
	const int N=4;

	/* Reset of all peripherals, Initializes the Flash interface and the Systick. */
	HAL_Init();

	/* UART initialization  */
	UART1_Init();

	/* Peripheral initializations using BSP functions */
	BSP_LED_Init(LED2);
	BSP_ACCELERO_Init();
	BSP_GYRO_Init();
	BSP_PSENSOR_Init();

	/*Set the initial LED state to off*/
	BSP_LED_Off(LED2);

	int accel_buff_x[4]={0};
	int accel_buff_y[4]={0};
	int accel_buff_z[4]={0};
	int i=0;
	/*Sampling every 0.2 seconds*/
	int delay_ms=200;

	int led_counter = 0; // to decouple LED blinking rate from sampling rate
	int led_blink_delay = 5; // blinks every 5 samples, 200ms * 5 = every 1 second

	float initial_pressure = 0; // stores initial average pressure reading
	int pressure_read_count = 0; // number of times barometer is read

    bool accel_gyro_triggered = false; // True when the acceleration and rotation exceeds thresholds
    int time_elapsed = 0; // Number of samples elapsed after accel_gyro_triggered = true
	bool true_fall_detected = false;
	float accel_at_fall = 0.0;
	float gyro_at_fall = 0.0;
	float pressure_change_at_fall = 0.0;

	while (1)
	{
		/*Decouple LED to blink every 1 second*/
		if (led_counter >= led_blink_delay) {
			BSP_LED_Toggle(LED2);		// This function helps to toggle the current LED state
			led_counter = 0;
		}

		if (true_fall_detected) {
			HAL_Delay(delay_ms);
			i++;
			led_counter++;
			continue;
		}

		float baro_data = 0; // stores barometer data
		/********Function call to read barometer values*********/
		baro_data=BSP_PSENSOR_ReadPressure();


		int16_t accel_data_i16[3] = { 0 }; // array to store the x, y and z readings of accelerometer
		/********Function call to read accelerometer values*********/
		BSP_ACCELERO_AccGetXYZ(accel_data_i16);

		//Copy the values over to a circular style buffer
		accel_buff_x[i%4]=accel_data_i16[0]; //acceleration along X-Axis
		accel_buff_y[i%4]=accel_data_i16[1]; //acceleration along Y-Axis
		accel_buff_z[i%4]=accel_data_i16[2]; //acceleration along Z-Axis


		// ********* Read gyroscope values *********/
		float gyro_data[3]={0.0};
		float* ptr_gyro=gyro_data;
		BSP_GYRO_GetXYZ(ptr_gyro);

		//The output of gyro has been made to display in dps(degree per second)
		float gyro_velocity[3]={0.0};
		gyro_velocity[0]=(gyro_data[0]*9.8/(1000));
		gyro_velocity[1]=(gyro_data[1]*9.8/(1000));
		gyro_velocity[2]=(gyro_data[2]*9.8/(1000));


		//Preprocessing the filtered outputs  The same needs to be done for the output from the C program as well
		float accel_filt_asm[3]={0}; // final value of filtered acceleration values

		accel_filt_asm[0]= (float)mov_avg(N,accel_buff_x) * (9.8/1000.0f);
		accel_filt_asm[1]= (float)mov_avg(N,accel_buff_y) * (9.8/1000.0f);
		accel_filt_asm[2]= (float)mov_avg(N,accel_buff_z) * (9.8/1000.0f);


		//Preprocessing the filtered outputs  The same needs to be done for the output from the assembly program as well
		float accel_filt_c[3]={0};

		accel_filt_c[0]=(float)mov_avg_C(N,accel_buff_x) * (9.8/1000.0f);
		accel_filt_c[1]=(float)mov_avg_C(N,accel_buff_y) * (9.8/1000.0f);
		accel_filt_c[2]=(float)mov_avg_C(N,accel_buff_z) * (9.8/1000.0f);

		/***************************UART transmission*******************************************/
		char buffer[150]; // Create a buffer large enough to hold the text

		/******Transmitting results of C execution over UART*********/
		if(i % 5 == 0) // Starts printing after every 1 second
		{
			// 1. First printf() Equivalent
			sprintf(buffer, "Results of C execution for filtered accelerometer readings:\r\n");
			HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);

			// 2. Second printf() (with Floats) Equivalent
			// Note: Requires -u _printf_float to be enabled in Linker settings
			sprintf(buffer, "Averaged X : %f; Averaged Y : %f; Averaged Z : %f;\r\n",
					accel_filt_c[0], accel_filt_c[1], accel_filt_c[2]);
			HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);

			/******Transmitting results of asm execution over UART*********/

			// 1. First printf() Equivalent
			sprintf(buffer, "Results of assembly execution for filtered accelerometer readings:\r\n");
			HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);

			// 2. Second printf() (with Floats) Equivalent
			// Note: Requires -u _printf_float to be enabled in Linker settings
			sprintf(buffer, "Averaged X : %f; Averaged Y : %f; Averaged Z : %f;\r\n",
					accel_filt_asm[0], accel_filt_asm[1], accel_filt_asm[2]);
			HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);

			/******Transmitting Gyroscope readings over UART*********/

			// 1. First printf() Equivalent
			sprintf(buffer, "Gyroscope sensor readings:\r\n");
			HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);

			// 2. Second printf() (with Floats) Equivalent
			// Note: Requires -u _printf_float to be enabled in Linker settings
			sprintf(buffer, "Averaged X : %f; Averaged Y : %f; Averaged Z : %f;\r\n\n",
					gyro_velocity[0], gyro_velocity[1], gyro_velocity[2]);
			HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);

			/******Transmitting Barometer readings over UART*********/

			// 1. First printf() Equivalent
			sprintf(buffer, "Barometer sensor readings:\r\n");
			HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);

			// 2. Second printf() (with Floats) Equivalent
			// Note: Requires -u _printf_float to be enabled in Linker settings
			sprintf(buffer, "Pressure reading : %f;\r\n\n",
					baro_data);
			HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
		}

		HAL_Delay(delay_ms);	// 0.2 second delay

		// ********* Fall detection *********/
		// write your program from here:

		// ********* Accelerometer *********/
        // Calculate magnitude of acceleration with sqrt(x*x + y*y + z*z)
        float accel_magnitude = sqrtf(accel_filt_asm[0]*accel_filt_asm[0]
									  + accel_filt_asm[1]*accel_filt_asm[1]
									  + accel_filt_asm[2]*accel_filt_asm[2]);
		float accel_threshold = 12.0; // Threshold for acceleration
		if (i % 5 == 0)
		{
			sprintf(buffer, "Current acceleration magnitude: %f;\r\n\n",
					accel_magnitude);
			HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
		}

		// ********* Gyroscope *********/
		// Rapid orientation change based on RAW GYRO magnitude
		static uint8_t  gyro_calibrated = 0;
		static uint16_t gyro_cal_count = 0;
		static float    bx = 0, by = 0, bz = 0;

		static uint8_t  hit_count = 0;

		// Read raw gyro
		float gx = gyro_data[0];
		float gy = gyro_data[1];
		float gz = gyro_data[2];
		bool is_gyro = false;

		// Bias calibrate first 50 samples
		float w = 0.0; // angular velocity
		if (!gyro_calibrated) {
			bx += gx; by += gy; bz += gz;
			gyro_cal_count++;

			if (gyro_cal_count >= 50) {
				bx /= gyro_cal_count;
				by /= gyro_cal_count;
				bz /= gyro_cal_count;
				gyro_calibrated = 1;
			}

		} else {
			// Bias-correct
			gx -= bx; gy -= by; gz -= bz;

			// Magnitude of angular-rate vector
			w = sqrtf(gx*gx + gy*gy + gz*gz);
			if (i % 5 == 0) {
				sprintf(buffer, "Gyroscope: %f;\r\n\n",
						w);
				HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
			}
			// still ~1300, moving ~44000 -> choose threshold ~8000-12000
			const float THRESH_W = 10000.0f;

			int rapid = (w > THRESH_W);

			// Debounce: require 2 consecutive hits
			if (rapid) {
				if (hit_count < 2) hit_count++;
			} else {
				if (hit_count > 0) hit_count--;
			}

			if (hit_count >= 2) {
				is_gyro = true;
				hit_count = 0;
			}
		}
		if (i == 50) {
			sprintf(buffer, "Calibration is done.\r\n\n");
			HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
		}
		// ********* Barometer *********/
		// Store first 20 pressure readings and find average, takes 4 seconds
		if (pressure_read_count < 20) {
			initial_pressure += baro_data;
			pressure_read_count++;
		}
		if (pressure_read_count == 20) {
			initial_pressure /= 20.0f;
			pressure_read_count = 100;
		}

		// Store changes to barometer data
		float pressure_change = fabsf(baro_data - initial_pressure);

		if (i % 5 == 0)
		{
			sprintf(buffer, "Current change in pressure: %f;\r\n\n",
					pressure_change);
			HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
		}

		/*If abnormal acceleration and rotations detected, indicate by setting accel_gyro_triggered flag to true*/
		if (accel_magnitude > accel_threshold && is_gyro)
		{
            accel_gyro_triggered = true;
			accel_at_fall = accel_magnitude;
			gyro_at_fall = w;
            sprintf(buffer, "Possible fall detected, waiting 10 seconds before checking air pressure...\r\n\n");
			HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
		}

        // If accel_gyro_triggered, start counting time_elapsed
		float pressure_threshold = 0.18;
        if (accel_gyro_triggered) {
			time_elapsed += 1;
        }

        /*If it has been 10 seconds since abnormal acceleration and rotation was detected, check air pressure again for next 3 seconds*/
        if (time_elapsed > 50 && time_elapsed < 65 && pressure_change > pressure_threshold) {
			true_fall_detected = true;
			led_blink_delay = 1; // Blinks every 0.2s
			pressure_change_at_fall = pressure_change;
			sprintf(buffer, "FALL DETECTED!!!\r\n\n");
			HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
			sprintf(buffer, "[Readings at time of fall]:\r\n\n");
			HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
			sprintf(buffer, "Accelerometer: %f;\r\n\n",
					accel_at_fall);
			HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
			sprintf(buffer, "Gyroscope: %f;\r\n\n",
					gyro_at_fall);
			HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
			sprintf(buffer, "Change in pressure: %f;\r\n\n",
					pressure_change_at_fall);
			HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
		} else if (time_elapsed >= 65) { // else if the no abnormal pressure readings after 12 seconds, no fall detected.
			sprintf(buffer, "No true fall was detected after abnormal acceleration and rotation readings.\r\n\n");
			HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
			accel_gyro_triggered = false;
			time_elapsed = 0;
		}

		i++;
		led_counter++;
	}


}


int mov_avg_C(int N, int* accel_buff)
{ 	// The implementation below is inefficient and meant only for verifying your results.
	int result=0;
	for(int i=0; i<N;i++)
	{
		result+=accel_buff[i];
	}

	result=result/4;

	return result;
}

static void UART1_Init(void)
{
        /* Pin configuration for UART. BSP_COM_Init() can do this automatically */
        __HAL_RCC_GPIOB_CLK_ENABLE();
         __HAL_RCC_USART1_CLK_ENABLE();

        GPIO_InitTypeDef GPIO_InitStruct = {0};
        GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
        GPIO_InitStruct.Pin = GPIO_PIN_7|GPIO_PIN_6;
        GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

        /* Configuring UART1 */
        huart1.Instance = USART1;
        huart1.Init.BaudRate = 115200;
        huart1.Init.WordLength = UART_WORDLENGTH_8B;
        huart1.Init.StopBits = UART_STOPBITS_1;
        huart1.Init.Parity = UART_PARITY_NONE;
        huart1.Init.Mode = UART_MODE_TX_RX;
        huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
        huart1.Init.OverSampling = UART_OVERSAMPLING_16;
        huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
        huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
        if (HAL_UART_Init(&huart1) != HAL_OK)
        {
          while(1);
        }

}


// Do not modify these lines of code. They are written to supress UART related warnings
int _read(int file, char *ptr, int len) { return 0; }
int _fstat(int file, struct stat *st) { return 0; }
int _lseek(int file, int ptr, int dir) { return 0; }
int _isatty(int file) { return 1; }
int _close(int file) { return -1; }
int _getpid(void) { return 1; }
int _kill(int pid, int sig) { return -1; }
