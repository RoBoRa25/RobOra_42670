#include <Wire.h>
#include <RobOra_42670.h>

ROBORA_42670 imu;

void setup() {
  Serial.begin(115200);
  while (!Serial) {}

  Wire.begin();

  if (imu.Init(Wire, true) < 0) {
    Serial.println("IMU init failed!");
    while (1) delay(1000);
  }
  Serial.println("IMU ready");
}

void loop() {
  imu.Loop();

  double roll_kal  = imu.Get_Angle_Kal(Axis_x);
  double pitch_kal = imu.Get_Angle_Kal(Axis_y);
  double roll_cmp  = imu.Get_Angle_Cmp(Axis_x);
  double pitch_cmp = imu.Get_Angle_Cmp(Axis_y);
  float temp_c     = imu.Get_Temperature();

  Serial.print("Kal [R,P]: "); Serial.print(roll_kal, 2); Serial.print(", "); Serial.print(pitch_kal, 2);
  Serial.print(" | Cmp [R,P]: "); Serial.print(roll_cmp, 2); Serial.print(", "); Serial.print(pitch_cmp, 2);
  Serial.print(" | T[C]: "); Serial.println(temp_c, 2);

  delay(50);
}
