/*
 * Copyright (c) 2025 Orazio Franco <robora2025@gmail.com>
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */
#ifndef ROBORA_42670_H
#define ROBORA_42670_H

// #define ROBORA_DEBUG_IMU /*Enable debug over serial*/

/* Includes ------------------------------------------------------------------*/
#include "Wire.h"

/* Exported types ------------------------------------------------------------*/

/*3Axis structure*/
typedef struct _sAxis
{
	int16_t Raw[3];	  /*Raw data*/
	int16_t Last[3];  /*Raw data-1*/
	int32_t Error[3]; /*Error by calibration*/
	double Norm[3];	  /*Normalized data*/
	float Scale;	  /*Scale for Normalize*/
} sAxis;

/* Kalman filter structure*/
typedef struct _sKalman
{
	double Qangle;	 /*Process noise variance for the accelerometer*/
	double Qbias;	 /* Process noise variance for the gyro bias*/
	double Rmeasure; /*Measurement noise variance - this is actually the variance of the measurement noise*/
	double angle;	 /* The angle calculated by the Kalman filter - part of the 2x1 state vector*/
	double bias;	 /* The gyro bias calculated by the Kalman filter - part of the 2x1 state vector*/
	double rate;	 /* Unbiased rate calculated from the rate and the calculated bias - you have to call getAngle to update the rate*/
	double P[2][2];	 /* Error covariance matrix - This is a 2x2 matrix*/
	double K[2];	 /*Kalman gain - This is a 2x1 vector*/
	double S;		 /*Estimate error*/
	double y;		 /*Angle difference*/
} sKalman;

/*RobOra_42670_IMU structure*/
typedef struct sRobOra_42670_IMU
{
	sAxis A;				   /*Accelerometer*/
	sAxis G;				   /*Gyroscope*/
	float Temperature;		   /*Temperature*/
	double Gyr[3];			   /* Angle calculate using the gyro only*/
	double Cmp[3];			   /* Angle calculated using a complementary filter*/
	double Kal[3];			   /* Angle Calculated using a Kalman filter*/
	double Rad[3];			   /*Angle in rad*/
	sKalman Kalman[2];		   /*Kalman Filter array*/
	double Pitch;			   /*Pitch*/
	double Roll;			   /*Roll*/
	uint8_t Force_Calibration; /*Force calibration*/
	bool EN_ACC;			   /*Accelerometer calibration enable*/
	bool EN_GYR;			   /*Gyroscope calibration enable*/
	bool Pitch_limit;		   /*Enable/Disable pitch 180°*/
	bool Apply_Gyr_Filter;	   /*Enable/disable filter*/
	uint8_t FilterToRad;	   /*Which filter to rad*/
	uint16_t MaxSample;		   /*Numebr of sample*/
	double dt;				   /*Delta T*/
	double lt;				   /*Last T*/
} _sRobOra_42670_IMU;		   /*Struct Management single motor*/

/* Exported constants --------------------------------------------------------*/

/* Exported macro ------------------------------------------------------------*/

/* Exported functions prototypes ---------------------------------------------*/

/* Private defines -----------------------------------------------------------*/

/*ICM42670*/
#define ROBORA_IMU_ACCEL_2G 2	/**/
#define ROBORA_IMU_ACCEL_4G 4	/**/
#define ROBORA_IMU_ACCEL_8G 8	/**/
#define ROBORA_IMU_ACCEL_16G 16 /**/

#define ROBORA_IMU_ACCEL_F_12_5_HZ 12 /**/
#define ROBORA_IMU_ACCEL_F_25_HZ 25	  /**/
#define ROBORA_IMU_ACCEL_F_50_HZ 50	  /**/
#define ROBORA_IMU_ACCEL_F_100_HZ 100 /**/
#define ROBORA_IMU_ACCEL_F_200_HZ 200 /**/
#define ROBORA_IMU_ACCEL_F_400_HZ 400 /**/
#define ROBORA_IMU_ACCEL_F_800_HZ 800 /**/
#define ROBORA_IMU_ACCEL_F_1600_HZ 16 /**/

#define ROBORA_IMU_GYRO_F_12_5_HZ 12   /**/
#define ROBORA_IMU_GYRO_F_25_HZ 25	   /**/
#define ROBORA_IMU_GYRO_F_50_HZ 50	   /**/
#define ROBORA_IMU_GYRO_F_100_HZ 100   /**/
#define ROBORA_IMU_GYRO_F_200_HZ 200   /**/
#define ROBORA_IMU_GYRO_F_400_HZ 400   /**/
#define ROBORA_IMU_GYRO_F_800_HZ 800   /**/
#define ROBORA_IMU_GYRO_F_1600_HZ 1600 /**/

#define ROBORA_IMU_GYRO_250DPS 250	 /**/
#define ROBORA_IMU_GYRO_500DPS 500	 /**/
#define ROBORA_IMU_GYRO_1000DPS 1000 /**/
#define ROBORA_IMU_GYRO_2000DPS 2000 /**/

#define ROBORA_IMU_ACCEL_DEFUALT_G ROBORA_IMU_ACCEL_2G		 /**/
#define ROBORA_IMU_ACCEL_DEFAULT_F ROBORA_IMU_ACCEL_F_100_HZ /**/
#define ROBORA_IMU_GYRO_DEFAULT_F ROBORA_IMU_GYRO_F_100_HZ	 /**/
#define ROBORA_IMU__GYRO_DEFAULT_DPS ROBORA_IMU_GYRO_2000DPS /**/

/*General*/
#define Axis_x 0 /*Select axis x*/
#define Axis_y 1 /*Select axis y*/
#define Axis_z 2 /*Select axis z*/

/*Filter*/

/*Calibration*/
#define Calib_Sample 128	 /*number sample*/
#define Calib_delay_samle 20 /*ms*/

/*Accelerometer*/
#define Acc_Bias 50
#define Gravity 9.80665

/*Gyroscope*/
#define Gyr_Bias 25

/*RAD*/
#define SENSORS_DPS_TO_RADS (0.017453292519943295) /**< Degrees/s to rad/s multiplier */
#define FilterToRad_Non 0						   /*Select nothing*/
#define FilterToRad_Gyr 1						   /*Select Gyro*/
#define FilterToRad_Cmp 2						   /*Select complementary*/
#define FilterToRad_Kal 3						   /*Select Kalman*/

class ROBORA_42670
{
public:
	ROBORA_42670();																   /*Defualt constructor*/
	~ROBORA_42670();															   /*Defualt de-constructor*/
	int Init(TwoWire &i2c, bool En_calibration);								   /*Set up and get started*/
	void Loop(void);															   /*loop infinite*/
	void Calibrate(bool EXE_ACC, bool EXE_GYR, uint16_t MaxSample = Calib_Sample); /*Calibrate */
	void Force_Calibration(void);												   /*Force calibratione*/

	void Set_Pitch_limit(bool en);			/*Set_Pitch_limit*/
	void Set_En_Gyr_Filter(bool en);		/*Set_En_Gyr_Filter*/
	void Set_FilterToRad(uint8_t newvalue); /*Set_FilterToRad*/

	void Clear_Accelerometer(void);		/*Clear struct Accelerometer*/
	void Get_Acc_Scale(uint16_t scale); /*Get k by scale Accelerometer*/
	void Normalize_Acc(void);			/*Normalize value raw of Accelerometer*/
	int16_t Get_Acc_RAW(uint8_t axis);	/*Get raw data of accelerometer*/
	double Get_Acc_Norm(uint8_t axis);	/*Get normalized data of accelerometer*/

	void Clear_Gyroscope(void);			/*Clear struct Gyroscope*/
	void Get_Gyr_Scale(uint16_t scale); /*Get k by scale Gyroscope*/
	void Normalize_Gyr(void);			/*Normalize value raw of Gyroscope*/
	int16_t Get_Gyr_RAW(uint8_t axis);	/*Get raw data of Gyroscope*/
	double Get_Gyr_Norm(uint8_t axis);	/*Get normalized data of Gyroscope*/

	void Clear_Temperature(void); /*Clear struct Temperature*/
	float Get_Temperature(void);  /*Get normalized data of Temperature °C*/

	_sRobOra_42670_IMU Get_ALL(void);	/*Get all struct of IMU*/
	double Get_Angle_Gyr(uint8_t axis); /*Get normalized data of Angle calculate using the gyro only*/
	double Get_Angle_Cmp(uint8_t axis); /*Get normalized data of Angle calculated using a complementary filter*/
	double Get_Angle_Kal(uint8_t axis); /*Get normalized data of Angle Calculated using a Kalman filter*/
	double Get_Angle_Rad(uint8_t axis); /*Get normalized data of Angle Calculated in RAD*/

private:
	_sRobOra_42670_IMU IMU;
	void UpdateSensor(void);								  /*Update by filter*/
	void ReadSensor(bool FirstTime = false);				  /*Read value from sensor*/
	double Calculated_ROLL(double AX, double AY, double AZ);  /*Calculate ROLL by accelerometer*/
	double Calculated_PITCH(double AX, double AY, double AZ); /*Calculate PITCH by accelerometer*/
	void Filter_Get_RAD(uint8_t SelectFilter);				  /*Select witch calculation move to rad*/

	/* Kalman filter*/
private:
	void Kalman_Filter_Init(uint8_t Axis, double angle = 0.001, double bias = 0.005, double measure = 0.05); /*Inizialize Kalman filter*/
	double Kalman_Filter_Exec(uint8_t Axis, double newValue, double newRate, double dt);					 /*Update Kalman filter*/
public:
	double Kalman_Filter_Get_Rate(uint8_t Axis);				   /*Get rate*/
	void Kalman_Filter_Set_Angle(uint8_t Axis, double newValue);   /*Set angle*/
	double Kalman_Filter_Set_Angle(uint8_t Axis);				   /*Get angle*/
	void Kalman_Filter_Set_QAngle(uint8_t Axis, double newValue);  /*Set Qangle*/
	double Kalman_Filter_Get_QAngle(uint8_t Axis);				   /*Get Qangle*/
	void Kalman_Filter_Set_Bias(uint8_t Axis, double newValue);	   /*Set Bias*/
	double Kalman_Filter_Get_Bias(uint8_t Axis);				   /*Get Bias*/
	void Kalman_Filter_Set_Measure(uint8_t Axis, double newValue); /*Set Measure*/
	double Kalman_Filter_Get_Measure(uint8_t Axis);				   /*Get Measure*/
};
#endif /*ROBORA_42670_H*/
