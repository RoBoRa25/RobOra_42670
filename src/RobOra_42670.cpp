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

#include "RobOra_42670.h"
/*IMU HW ----------------------------------*/
#include "ICM42670P.h"
ICM42670 IMU_EXT(Wire, 0);
inv_imu_sensor_event_t imu_event;
/*-----------------------------------------*/

/*Defualt constructor*/
ROBORA_42670::ROBORA_42670()
{
    /*Accelerometer*/
    Clear_Accelerometer();
    /*Gyroscope*/
    Clear_Gyroscope();
    /*Temperature*/
    Clear_Temperature();
    IMU.Force_Calibration = false;
    IMU.Pitch_limit = true;
    IMU.Apply_Gyr_Filter = false;
    IMU.FilterToRad = FilterToRad_Kal;
}

/*Defualt de-constructor*/
ROBORA_42670::~ROBORA_42670()
{
}

/*Set up and get started*/
int ROBORA_42670::Init(TwoWire &i2c, bool En_calibration)
{
    i2c.beginTransmission(0x68);
    byte error = Wire.endTransmission();
    if(error!=0) return -1;

    int ret = 0;
    if (IMU_EXT.begin() != 0)
        return -1;
    ret |= IMU_EXT.startAccel(ROBORA_IMU_ACCEL_DEFAULT_F, ROBORA_IMU_ACCEL_DEFUALT_G); /*Accel ODR = 100 Hz and Full Scale Range = 2G//16G*/
    ret |= IMU_EXT.startGyro(ROBORA_IMU_GYRO_DEFAULT_F, ROBORA_IMU__GYRO_DEFAULT_DPS); /*Gyro ODR = 100 Hz and Full Scale Range = /500/2000 dps*/
    delay(100);                                                                        /*Wait IMU to start*/
    Get_Acc_Scale(ROBORA_IMU_ACCEL_DEFUALT_G);
    Get_Gyr_Scale(ROBORA_IMU__GYRO_DEFAULT_DPS);
#ifdef ROBORA_DEBUG_IMU
    Serial.printf("Scale Accelerometer: %f, Scale Gyroscope: %f, \n", IMU.A.Scale, IMU.G.Scale);
#endif

    if (En_calibration)
    {
        Calibrate(true, true, Calib_Sample);
    }

    Kalman_Filter_Init(Axis_x);
    Kalman_Filter_Init(Axis_y);
    ReadSensor(true);

#ifdef ROBORA_DEBUG_IMU
    Serial.printf("Accelerometer: RawX %d, RawY %d, RawZ %d, \n", IMU.A.Raw[Axis_x], IMU.A.Raw[Axis_y], IMU.A.Raw[Axis_z]);
    Serial.printf("Accelerometer: NormX %f, NormY %f, Normz %f  \n", IMU.A.Norm[Axis_x], IMU.A.Norm[Axis_y], IMU.A.Norm[Axis_z]);
    Serial.printf("Gyroscope: RawX %d, RawY %d, RawZ %d, \n", IMU.G.Raw[Axis_x], IMU.G.Raw[Axis_y], IMU.G.Raw[Axis_z]);
    Serial.printf("Gyroscope: NormX %f, NormY %f, Normz %f  \n", IMU.G.Norm[Axis_x], IMU.G.Norm[Axis_y], IMU.G.Norm[Axis_z]);
    Serial.printf("Roll: %f Pitch: %f \n", IMU.Roll, IMU.Pitch);
#endif
    return ret;
}
/*loop infinite*/
void ROBORA_42670::Loop(void)
{
    if (IMU.Force_Calibration)
    {
        Calibrate(true, true);
    }
    UpdateSensor();
}

/*Force calibratione*/
void ROBORA_42670::Force_Calibration(void) { IMU.Force_Calibration = true; }
/*Calibrate Accelerometer and Gyroscope*/
void ROBORA_42670::Calibrate(bool EN_ACC, bool EN_GYR, uint16_t MaxSample)
{
    IMU.Force_Calibration = false; /*Reset flag force calibration*/
    IMU.EN_ACC = EN_ACC;           /*Save last parameter*/
    IMU.EN_GYR = EN_GYR;           /*Save last parameter*/
    IMU.MaxSample = MaxSample;     /*Save last parameter*/
    if (IMU.MaxSample == 0)
        return; /*Cannot divide by zero*/
    if (EN_ACC)
        Clear_Accelerometer(); /*clear Accelerometer*/
    if (EN_GYR)
        Clear_Gyroscope(); /*Clear Gyroscope*/

    int32_t TmpError[3];
    int32_t Tmp_acc[3];
    for (uint16_t x = 0; x < MaxSample; x++)
    {
        IMU_EXT.getDataFromRegisters(imu_event);
        if (EN_ACC)
        {
            Tmp_acc[Axis_x] += (float)imu_event.accel[Axis_x];
            Tmp_acc[Axis_y] += (float)imu_event.accel[Axis_y];
            Tmp_acc[Axis_z] += (float)imu_event.accel[Axis_z];
        }
        if (EN_GYR)
        {
            IMU.G.Error[Axis_x] += imu_event.gyro[Axis_x]; /*GyrX average*/
            IMU.G.Error[Axis_y] += imu_event.gyro[Axis_y]; /*GyrY average*/
            IMU.G.Error[Axis_z] += imu_event.gyro[Axis_z]; /*GyrZ average*/
        }
        delay(Calib_delay_samle);
    }

    if (EN_ACC)
    {
        Tmp_acc[Axis_x] = Tmp_acc[Axis_x] / MaxSample; /*AccX average*/
        Tmp_acc[Axis_y] = Tmp_acc[Axis_y] / MaxSample; /*AccY average*/
        Tmp_acc[Axis_z] = Tmp_acc[Axis_z] / MaxSample; /*AccZ average*/
        for (uint16_t x = 0; x < MaxSample; x++)
        {
            IMU_EXT.getDataFromRegisters(imu_event);
            IMU.A.Error[Axis_x] += (Tmp_acc[Axis_x] - imu_event.accel[Axis_x]); /*AccX average - AccX current = err*/
            IMU.A.Error[Axis_y] += (Tmp_acc[Axis_y] - imu_event.accel[Axis_y]); /*AccY average - AccY current = err*/
            IMU.A.Error[Axis_z] += (Tmp_acc[Axis_z] - imu_event.accel[Axis_z]); /*AccZ average - AccY current = err*/
            delay(Calib_delay_samle);
        }
        IMU.A.Error[Axis_x] = IMU.A.Error[Axis_x] / MaxSample;
        IMU.A.Error[Axis_y] = IMU.A.Error[Axis_y] / MaxSample;
        IMU.A.Error[Axis_z] = IMU.A.Error[Axis_z] / MaxSample;
    }

    if (EN_GYR)
    {
        IMU.G.Error[Axis_x] = IMU.G.Error[Axis_x] / MaxSample;
        IMU.G.Error[Axis_y] = IMU.G.Error[Axis_y] / MaxSample;
        IMU.G.Error[Axis_z] = IMU.G.Error[Axis_z] / MaxSample;
    }
    IMU.Temperature = ((((float)imu_event.temperature) / 128) + 25); /*read temperature :) */
#ifdef ROBORA_DEBUG_IMU
    Serial.printf("Calibration Accelerometer: Xerr %d, Yerr %d, Zerr %d \n", IMU.A.Error[Axis_x], IMU.A.Error[Axis_y], IMU.A.Error[Axis_z]);
    Serial.printf("Calibration Gyroscope:     Xerr %d, Yerr %d, Zerr %d \n", IMU.G.Error[Axis_x], IMU.G.Error[Axis_y], IMU.G.Error[Axis_z]);
#endif
}

/*Set_Pitch_limit*/
void ROBORA_42670::Set_Pitch_limit(bool en) { IMU.Pitch_limit = en; }
/*Set_En_Gyr_Filter*/
void ROBORA_42670::Set_En_Gyr_Filter(bool en) { IMU.Apply_Gyr_Filter = en; }
/*Set_FilterToRad*/
void ROBORA_42670::Set_FilterToRad(uint8_t newvalue) { IMU.FilterToRad = newvalue; }

/*Clear struct Accelerometer*/
void ROBORA_42670::Clear_Accelerometer(void)
{
    for (uint8_t x = 0; x < 3; x++)
    {
        IMU.A.Raw[x] = 0;
        IMU.A.Last[x] = 0;
        IMU.A.Error[x] = 0;
        IMU.A.Norm[x] = 0.0;
    }
}
/*Get k by scale Accelerometer*/
void ROBORA_42670::Get_Acc_Scale(uint16_t scale)
{
    switch (scale)
    {
    case ROBORA_IMU_ACCEL_2G:
        IMU.A.Scale = .000061f;
        break;
    case ROBORA_IMU_ACCEL_4G:
        IMU.A.Scale = .000122f;
        break;
    case ROBORA_IMU_ACCEL_8G:
        IMU.A.Scale = .000244f;
        break;
    case ROBORA_IMU_ACCEL_16G:
        IMU.A.Scale = .0004882f;
        break;
    default:
        IMU.A.Scale = .000061f;
        break;
    }
}
/*Normalize value raw of Accelerometer*/
void ROBORA_42670::Normalize_Acc(void)
{
    for (uint8_t axis = 0; axis < 3; axis++)
    {
        IMU.A.Norm[axis] = (double)IMU.A.Raw[axis] * IMU.A.Scale * Gravity;
    }
}
/*Get raw data of accelerometer*/
int16_t ROBORA_42670::Get_Acc_RAW(uint8_t axis) { return IMU.A.Raw[axis]; }
/*Get normalized data of accelerometer*/
double ROBORA_42670::Get_Acc_Norm(uint8_t axis) { return IMU.A.Norm[axis]; }

/*Get k by scale Gyroscope*/
void ROBORA_42670::Get_Gyr_Scale(uint16_t scale)
{
    switch (scale)
    {
    case ROBORA_IMU_GYRO_250DPS:
        IMU.G.Scale = .007633f;
        break;
    case ROBORA_IMU_GYRO_500DPS:
        IMU.G.Scale = .015267f;
        break;
    case ROBORA_IMU_GYRO_1000DPS:
        IMU.G.Scale = .030487f;
        break;
    case ROBORA_IMU_GYRO_2000DPS:
        IMU.G.Scale = .060975f;
        break;
    default:
        IMU.G.Scale = .060975f;
        break;
    }
}
/*Normalize value raw of Gyroscope*/
void ROBORA_42670::Normalize_Gyr(void)
{
    for (uint8_t axis = 0; axis < 3; axis++)
    {
        IMU.G.Norm[axis] = (double)IMU.G.Raw[axis] * IMU.G.Scale;
    }
}
/*Get raw data of Gyroscope*/
int16_t ROBORA_42670::Get_Gyr_RAW(uint8_t axis) { return IMU.G.Raw[axis]; }
/*Get normalized data of Gyroscope*/
double ROBORA_42670::Get_Gyr_Norm(uint8_t axis) { return IMU.G.Norm[axis]; }
/*Clear struct Gyroscope*/
void ROBORA_42670::Clear_Gyroscope(void)
{
    for (uint8_t x = 0; x < 3; x++)
    {
        IMU.G.Raw[x] = 0;
        IMU.G.Last[x] = 0;
        IMU.G.Error[x] = 0;
        IMU.G.Norm[x] = 0.0;
    }
}

/*Clear struct Temperature*/
void ROBORA_42670::Clear_Temperature(void)
{
    IMU.Temperature = 0.0;
}
/*Get normalized data of Temperature °C*/
float ROBORA_42670::Get_Temperature(void) { return IMU.Temperature; }

/*Get all struct of IMU*/
_sRobOra_42670_IMU ROBORA_42670::Get_ALL(void) { return IMU; }
/*Get normalized data of Angle calculate using the gyro only*/
double ROBORA_42670::Get_Angle_Gyr(uint8_t axis) { return IMU.Gyr[axis]; }
/*Get normalized data of Angle calculated using a complementary filter*/
double ROBORA_42670::Get_Angle_Cmp(uint8_t axis) { return IMU.Cmp[axis]; }
/*Get normalized data of Angle Calculated using a Kalman filter*/
double ROBORA_42670::Get_Angle_Kal(uint8_t axis) { return IMU.Kal[axis]; }
/*Get normalized data of Angle Calculated in RAD*/
double ROBORA_42670::Get_Angle_Rad(uint8_t axis) { return IMU.Rad[axis]; }

// void ROBORA_42670::AdjustGyroByAccel(uint8_t SelectAxis)
//{
//     float AbsAxisSelect;
//     float AbsAxis2;
//     float AbsAxis3;
//     uint8_t Select1 = 0;
//     uint8_t Select2 = 0;
//
//     if (SelectAxis == AccelX)
//     {
//         AbsAxisSelect = abs(RobOra_42670_IMU.Accelerometer.ValueMs[AccelX]);
//         AbsAxis2 = abs(RobOra_42670_IMU.Accelerometer.ValueMs[AccelY]);
//         AbsAxis3 = abs(RobOra_42670_IMU.Accelerometer.ValueMs[AccelZ]);
//         Select1 = AccelY;
//         Select2 = AccelZ;
//     }
//     else if (SelectAxis == AccelY)
//     {
//         AbsAxisSelect = abs(RobOra_42670_IMU.Accelerometer.ValueMs[AccelY]);
//         AbsAxis2 = abs(RobOra_42670_IMU.Accelerometer.ValueMs[AccelX]);
//         AbsAxis3 = abs(RobOra_42670_IMU.Accelerometer.ValueMs[AccelZ]);
//         Select1 = AccelX;
//         Select2 = AccelZ;
//     }
//     else if (SelectAxis == AccelZ)
//     {
//         AbsAxisSelect = abs(RobOra_42670_IMU.Accelerometer.ValueMs[AccelZ]);
//         AbsAxis2 = abs(RobOra_42670_IMU.Accelerometer.ValueMs[AccelY]);
//         AbsAxis3 = abs(RobOra_42670_IMU.Accelerometer.ValueMs[AccelX]);
//         Select1 = AccelY;
//         Select2 = AccelX;
//     }
//     else
//     {
//         return;
//     }
//
//     if (((AbsAxisSelect > 0.95) && (AbsAxisSelect < 1.05)) && ((AbsAxis2 > 0.0) && (AbsAxis2 < 0.05)) && ((AbsAxis3 > 0.0) && (AbsAxis3 < 0.05)))
//     {
//         RobOra_42670_IMU.Gyroscope.ValueRad[Select1] = 0;
//         RobOra_42670_IMU.Gyroscope.ValueRad[Select2] = 0;
//     }
// }

/*Read value from sensor*/
void ROBORA_42670::ReadSensor(bool FirstTime)
{
    uint8_t SelectAxis = 0;
    IMU_EXT.getDataFromRegisters(imu_event); /*Get Value from IMU*/
    /*ACCELEROMETER*/
    int16_t acc_temp;
    for (SelectAxis = 0; SelectAxis < 3; SelectAxis++)
    {
        acc_temp = imu_event.accel[SelectAxis];
        if (abs(IMU.A.Last[SelectAxis] - acc_temp) > Acc_Bias) /*check bias*/
        {
            IMU.A.Raw[SelectAxis] = acc_temp - IMU.A.Error[SelectAxis];
            IMU.A.Last[SelectAxis] = IMU.A.Raw[SelectAxis];
        }
    }
    Normalize_Acc();

#ifdef ROBORA_DEBUG_IMU
    Serial.printf("Accelerometer: RawX %d, RawY %d, RawZ %d, \n", IMU.A.Raw[Axis_x], IMU.A.Raw[Axis_y], IMU.A.Raw[Axis_z]);
    Serial.printf("Accelerometer: NormX %f, NormY %f, Normz %f  \n", IMU.A.Norm[Axis_x], IMU.A.Norm[Axis_y], IMU.A.Norm[Axis_z]);
#endif

    /*GYROSCOPE*/
    int16_t gyro_temp;
    for (SelectAxis = 0; SelectAxis < 3; SelectAxis++)
    {
        gyro_temp = imu_event.gyro[SelectAxis];
        if (abs(IMU.G.Last[SelectAxis] - gyro_temp) > Gyr_Bias) /*check bias*/
        {
            IMU.G.Raw[SelectAxis] = gyro_temp - IMU.G.Error[SelectAxis];
            IMU.G.Last[SelectAxis] = IMU.G.Raw[SelectAxis];
        }
        else
        {
            IMU.G.Raw[SelectAxis] = 0;
            IMU.G.Last[SelectAxis] = gyro_temp - IMU.G.Error[SelectAxis];
        }
    }
    Normalize_Gyr();
#ifdef ROBORA_DEBUG_IMU
    Serial.printf("Gyroscope: RawX %d, RawY %d, RawZ %d, \n", IMU.G.Raw[Axis_x], IMU.G.Raw[Axis_y], IMU.G.Raw[Axis_z]);
    Serial.printf("Gyroscope: NormX %f, NormY %f, Normz %f  \n", IMU.G.Norm[Axis_x], IMU.G.Norm[Axis_y], IMU.G.Norm[Axis_z]);
#endif
    /*Calculate PITCH and ROLL*/
    IMU.Roll = Calculated_ROLL(IMU.A.Raw[Axis_x], IMU.A.Raw[Axis_y], IMU.A.Raw[Axis_z]);
    IMU.Pitch = Calculated_PITCH(IMU.A.Raw[Axis_x], IMU.A.Raw[Axis_y], IMU.A.Raw[Axis_z]);
#ifdef ROBORA_DEBUG_IMU
    Serial.printf("Roll: %f Pitch: %f \n", IMU.Roll, IMU.Pitch);
#endif

    if (FirstTime)
    {
        Kalman_Filter_Set_Angle(Axis_x, IMU.Roll);
        IMU.Cmp[Axis_x] = IMU.Roll;
        IMU.Gyr[Axis_x] = IMU.Roll;
        Kalman_Filter_Set_Angle(Axis_y, IMU.Pitch);
        IMU.Cmp[Axis_y] = IMU.Pitch;
        IMU.Gyr[Axis_y] = IMU.Pitch;
        IMU.lt = micros(); /*Update last timer*/
    }
}
/*Update by filter*/
void ROBORA_42670::UpdateSensor()
{
    uint8_t SelectAxis = 0;
    IMU.dt = (double)(micros() - IMU.lt) / 1000000; // Calculate delta time
    IMU.lt = micros();                              /*Update last timer*/

    ReadSensor();
    if (IMU.Pitch_limit)
    {
        // This fixes the transition problem when the accelerometer angle jumps between -180 and 180 degrees
        if ((IMU.Roll < -90 && IMU.Kal[Axis_x] > 90) || (IMU.Roll > 90 && IMU.Kal[Axis_x] < -90))
        {
            Kalman_Filter_Set_Angle(Axis_x, IMU.Roll);
            IMU.Cmp[Axis_x] = IMU.Roll;
            IMU.Kal[Axis_x] = IMU.Roll;
            IMU.Gyr[Axis_x] = IMU.Roll;
        }
        else
        {
            IMU.Kal[Axis_x] = Kalman_Filter_Exec(Axis_x, IMU.Roll, IMU.G.Norm[Axis_x], IMU.dt); /*Calculate the angle using a Kalman filter*/
        }

        if (abs(IMU.Kal[Axis_x]) > 90)
        {
            IMU.G.Norm[Axis_y] = -IMU.G.Norm[Axis_y]; /*Invert rate, so it fits the restriced accelerometer reading*/
        }
        IMU.Kal[Axis_y] = Kalman_Filter_Exec(Axis_y, IMU.Pitch, IMU.G.Norm[Axis_y], IMU.dt); /*Calculate the angle using a Kalman filter*/
                                                                                             // kalAngleY = kalmanY.getAngle(pitch, gyroYrate, dt);
    }
    else
    {
        // This fixes the transition problem when the accelerometer angle jumps between -180 and 180 degrees
        if ((IMU.Pitch < -90 && IMU.Kal[Axis_y] > 90) || (IMU.Pitch > 90 && IMU.Kal[Axis_y] < -90))
        {
            Kalman_Filter_Set_Angle(Axis_y, IMU.Pitch);
            IMU.Cmp[Axis_y] = IMU.Pitch;
            IMU.Kal[Axis_y] = IMU.Pitch;
            IMU.Gyr[Axis_y] = IMU.Pitch;
        }
        else
        {
            IMU.Kal[Axis_y] = Kalman_Filter_Exec(Axis_y, IMU.Pitch, IMU.G.Norm[Axis_y], IMU.dt); // Calculate the angle using a Kalman filter
        }

        if (abs(IMU.Kal[Axis_y]) > 90)
        {
            IMU.G.Norm[Axis_x] = -IMU.G.Norm[Axis_x]; /*Invert rate, so it fits the restriced accelerometer reading*/
        }

        IMU.Kal[Axis_x] = Kalman_Filter_Exec(Axis_x, IMU.Roll, IMU.G.Norm[Axis_x], IMU.dt); /*Calculate the angle using a Kalman filter*/
    }

    if (IMU.Apply_Gyr_Filter)
    {
        IMU.Gyr[Axis_x] += Kalman_Filter_Get_Rate(Axis_x) * IMU.dt; /*Using the unbiased rate*/
        IMU.Gyr[Axis_y] += Kalman_Filter_Get_Rate(Axis_y) * IMU.dt; /*Using the unbiased rate*/
        IMU.Gyr[Axis_z] += IMU.G.Norm[Axis_z] * IMU.dt;             /*Without any filter*/
    }
    else
    {
        for (SelectAxis = 0; SelectAxis < 3; SelectAxis++)
        {
            IMU.Gyr[SelectAxis] += IMU.G.Norm[SelectAxis] * IMU.dt; /*Without any filter*/
        }
    }

    IMU.Cmp[Axis_x] = 0.93 * (IMU.Cmp[Axis_x] + IMU.G.Norm[Axis_x] * IMU.dt) + 0.07 * IMU.Roll; // Calculate the angle using a Complimentary filter
    IMU.Cmp[Axis_y] = 0.93 * (IMU.Cmp[Axis_y] + IMU.G.Norm[Axis_y] * IMU.dt) + 0.07 * IMU.Pitch;

    /*Rad*/
    Filter_Get_RAD(IMU.FilterToRad);

    // Reset the gyro angle when it has drifted too much
    if (IMU.Gyr[Axis_x] < -180 || IMU.Gyr[Axis_x] > 180)
        IMU.Gyr[Axis_x] = IMU.Kal[Axis_x];
    if (IMU.Gyr[Axis_y] < -180 || IMU.Gyr[Axis_y] > 180)
        IMU.Gyr[Axis_y] = IMU.Kal[Axis_y];

    /*TERMOMETER*/
    IMU.Temperature = (((float)imu_event.temperature / 128) + 25);

#ifdef ROBORA_DEBUG_IMU
    Serial.printf("Roll : %f, Gyr: %f, Cmp: %f, Kal: %f\n", IMU.Roll, IMU.Gyr[Axis_x], IMU.Cmp[Axis_x], IMU.Kal[Axis_x]);
    Serial.printf("Pitch: %f, Gyr: %f, Cmp: %f, Kal: %f\n", IMU.Pitch, IMU.Gyr[Axis_y], IMU.Cmp[Axis_y], IMU.Kal[Axis_y]);
    Serial.printf("Yaw  : %f\n", IMU.Gyr[Axis_z]);
#endif
}
/*Calculate ROLL by accelerometer*/
double ROBORA_42670::Calculated_ROLL(double AX, double AY, double AZ)
{
    if (IMU.Pitch_limit)
    {
        return atan2(AY, AZ) * RAD_TO_DEG;
    }
    else
    {
        return atan(AY / sqrt(AX * AX + AZ * AZ)) * RAD_TO_DEG;
    }
    //     double yaw = atan((position[x] - position[z])/(position[y]));
}
/*Calculate PITCH by accelerometer*/
double ROBORA_42670::Calculated_PITCH(double AX, double AY, double AZ)
{
    if (IMU.Pitch_limit)
    {
        return atan(-AX / sqrt(AY * AY + AZ * AZ)) * RAD_TO_DEG;
    }
    else
    {
        return atan2(-AX, AZ) * RAD_TO_DEG;
    }
}
/*Select witch calculation move to rad*/
void ROBORA_42670::Filter_Get_RAD(uint8_t SelectFilter)
{
    uint8_t SelectAxis;
    switch (SelectFilter)
    {
    case FilterToRad_Gyr: /*Select Gyro*/
        for (SelectAxis = 0; SelectAxis < 2; SelectAxis++)
            IMU.Rad[SelectAxis] = IMU.Gyr[SelectAxis] * SENSORS_DPS_TO_RADS;
        break;
    case FilterToRad_Cmp: /*Select complementary*/
        for (SelectAxis = 0; SelectAxis < 2; SelectAxis++)
            IMU.Rad[SelectAxis] = IMU.Cmp[SelectAxis] * SENSORS_DPS_TO_RADS;
        break;
    case FilterToRad_Kal: /*Select Kalman*/
        for (SelectAxis = 0; SelectAxis < 2; SelectAxis++)
            IMU.Rad[SelectAxis] = IMU.Kal[SelectAxis] * SENSORS_DPS_TO_RADS;
        break;
    case FilterToRad_Non: /*Select nothing*/
    default:
        for (SelectAxis = 0; SelectAxis < 3; SelectAxis++)
            IMU.Rad[SelectAxis] = 0;
        break;
    }
    IMU.Rad[Axis_z] = IMU.Gyr[Axis_z] * SENSORS_DPS_TO_RADS; /*Always use filter*/
}

/*Inizialize Kalman filter*/
void ROBORA_42670::Kalman_Filter_Init(uint8_t Axis, double angle, double bias, double measure)
{
    IMU.Kalman[Axis].Qangle = angle;
    IMU.Kalman[Axis].Qbias = bias;
    IMU.Kalman[Axis].Rmeasure = measure;

    IMU.Kalman[Axis].angle = 0.0; /*Reset the angle*/
    IMU.Kalman[Axis].bias = 0.0;  /*Reset bias*/

    IMU.Kalman[Axis].P[0][0] = 0.0;
    IMU.Kalman[Axis].P[0][1] = 0.0;
    IMU.Kalman[Axis].P[1][0] = 0.0;
    IMU.Kalman[Axis].P[1][1] = 0.0;
}
/*Update Kalman filter*/
double ROBORA_42670::Kalman_Filter_Exec(uint8_t Axis, double newValue, double newRate, double dt)
{

    /* Step 1 */
    IMU.Kalman[Axis].rate = newRate - IMU.Kalman[Axis].bias;
    IMU.Kalman[Axis].angle += dt * IMU.Kalman[Axis].rate;

    /* Step 2 */
    IMU.Kalman[Axis].P[0][0] += dt * (dt * IMU.Kalman[Axis].P[1][1] - IMU.Kalman[Axis].P[0][1] - IMU.Kalman[Axis].P[1][0] + IMU.Kalman[Axis].Qangle);
    // IMU.Kalman[Axis].P[0][0] += IMU.Kalman[Axis].dt * (IMU.Kalman[Axis].P[1][1] + IMU.Kalman[Axis].P[0][1]) + IMU.Kalman[Axis].Q_angle * IMU.Kalman[Axis].dt;
    IMU.Kalman[Axis].P[0][1] -= dt * IMU.Kalman[Axis].P[1][1];
    IMU.Kalman[Axis].P[1][0] -= dt * IMU.Kalman[Axis].P[1][1];
    IMU.Kalman[Axis].P[1][1] += IMU.Kalman[Axis].Qbias * dt;

    /* Step 3 */
    IMU.Kalman[Axis].S = IMU.Kalman[Axis].P[0][0] + IMU.Kalman[Axis].Rmeasure; /*Estimate error*/

    /* Step 4 */
    IMU.Kalman[Axis].K[0] = IMU.Kalman[Axis].P[0][0] / IMU.Kalman[Axis].S;
    IMU.Kalman[Axis].K[1] = IMU.Kalman[Axis].P[1][0] / IMU.Kalman[Axis].S;

    /* Step 5 */
    IMU.Kalman[Axis].y = newValue - IMU.Kalman[Axis].angle; /*Angle difference*/

    /* Step 6 */
    IMU.Kalman[Axis].angle += IMU.Kalman[Axis].K[0] * IMU.Kalman[Axis].y;
    IMU.Kalman[Axis].bias += IMU.Kalman[Axis].K[1] * IMU.Kalman[Axis].y;

    /* Step 7 */
    double P00 = IMU.Kalman[Axis].P[0][0];
    double P01 = IMU.Kalman[Axis].P[0][1];
    IMU.Kalman[Axis].P[0][0] -= IMU.Kalman[Axis].K[0] * P00;
    IMU.Kalman[Axis].P[0][1] -= IMU.Kalman[Axis].K[0] * P01;
    IMU.Kalman[Axis].P[1][0] -= IMU.Kalman[Axis].K[1] * P00;
    IMU.Kalman[Axis].P[1][1] -= IMU.Kalman[Axis].K[1] * P01;
    // IMU.Kalman[Axis].P[0][0] -= IMU.Kalman[Axis].K[0] * IMU.Kalman[Axis].P[0][0];
    // IMU.Kalman[Axis].P[0][1] -= IMU.Kalman[Axis].K[0] * IMU.Kalman[Axis].P[0][1];
    // IMU.Kalman[Axis].P[1][0] -= IMU.Kalman[Axis].K[1] * IMU.Kalman[Axis].P[0][0];
    // IMU.Kalman[Axis].P[1][1] -= IMU.Kalman[Axis].K[1] * IMU.Kalman[Axis].P[0][1];

    return IMU.Kalman[Axis].angle;
}
/*Get rate*/
double ROBORA_42670::Kalman_Filter_Get_Rate(uint8_t Axis) { return IMU.Kalman[Axis].rate; }
/*Set angle*/
void ROBORA_42670::Kalman_Filter_Set_Angle(uint8_t Axis, double newValue) { IMU.Kalman[Axis].angle = newValue; }
/*Get angle*/
double ROBORA_42670::Kalman_Filter_Set_Angle(uint8_t Axis) { return IMU.Kalman[Axis].angle; }
/*Set Qangle*/
void ROBORA_42670::Kalman_Filter_Set_QAngle(uint8_t Axis, double newValue) { IMU.Kalman[Axis].Qangle = newValue; }
/*Get Qangle*/
double ROBORA_42670::Kalman_Filter_Get_QAngle(uint8_t Axis) { return IMU.Kalman[Axis].Qangle; }
/*Set Bias*/
void ROBORA_42670::Kalman_Filter_Set_Bias(uint8_t Axis, double newValue) { IMU.Kalman[Axis].Qbias = newValue; }
/*Get Bias*/
double ROBORA_42670::Kalman_Filter_Get_Bias(uint8_t Axis) { return IMU.Kalman[Axis].Qbias; }
/*Set Measure*/
void ROBORA_42670::Kalman_Filter_Set_Measure(uint8_t Axis, double newValue) { IMU.Kalman[Axis].Rmeasure = newValue; }
/*Get Measure*/
double ROBORA_42670::Kalman_Filter_Get_Measure(uint8_t Axis) { return IMU.Kalman[Axis].Rmeasure; }
