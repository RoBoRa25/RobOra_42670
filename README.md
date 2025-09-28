# RobOra_42670

Arduino library for the **ICM-42670P** IMU. It initializes the sensor,
reads accelerometer and gyroscope data, and exposes roll/pitch estimates
via complementary and Kalman filters. It also provides calibration helpers,
temperature reading, and rad/s conversions.

> **Dependencies**: An ICM-42670P driver (e.g. `ICM42670P.h`) and `Wire`/I2C must be available in your environment.

## Installation
1. Download the library ZIP.
2. Arduino IDE → **Sketch > Include Library > Add .ZIP Library** and select the ZIP.
3. Open the example: **File > Examples > RobOra_42670 > BasicUsage**.

## Quick example
```cpp
#include <Wire.h>
#include <RobOra_42670.h>

ROBORA_42670 imu;

void setup() {
  Serial.begin(115200);
  while (!Serial) {}

  // Initialize I2C
  Wire.begin();

  // Init sensor (auto calibration enabled)
  if (imu.Init(Wire, true) < 0) {
    Serial.println("IMU init failed!");
    while (1) delay(1000);
  }
  Serial.println("IMU ready");
}

void loop() {
  // Library's Loop() updates filters and temperature
  imu.Loop();

  // Read angles (degrees) and temperature
  double roll_kal  = imu.Get_Angle_Kal(Axis_x);
  double pitch_kal = imu.Get_Angle_Kal(Axis_y);
  float temp_c     = imu.Get_Temperature();

  Serial.print("Roll(Kal): ");  Serial.print(roll_kal, 2);
  Serial.print("  Pitch(Kal): "); Serial.print(pitch_kal, 2);
  Serial.print("  Temp[C]: "); Serial.println(temp_c, 2);

  delay(50);
}
```

## Layout
```
RobOra_42670/
├─ examples/
│  └─ BasicUsage/BasicUsage.ino
├─ src/
│  ├─ RobOra_42670.h
│  └─ RobOra_42670.cpp
└─ library.properties
```
