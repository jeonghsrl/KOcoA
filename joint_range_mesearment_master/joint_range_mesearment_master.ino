#include <Arduino.h>

// MasterDualArm用ファームウェアと同じDynamixel設定を使用する。
// 実装ファイルはこのスケッチフォルダ内に配置し、Arduino IDEに自動コンパイルさせる。
#include "dynamixelSdkHsrlLib_v0_3_0.h"
#include "dxlrobot_v0_3_0.h"

namespace {

constexpr uint32_t SERIAL_BAUD_RATE = 115200;
constexpr uint32_t SAMPLE_INTERVAL_MS = 20;
constexpr uint32_t DISPLAY_INTERVAL_MS = 500;
const uint8_t measurementIds[Jnum] = {
    J1_id, J2_id, J3_id, J4_id, J5_id, J6_id,
    J7_id, J8_id, J9_id, J10_id, J11_id, J12_id};

float minimumAngle[Jnum];
float maximumAngle[Jnum];
float currentAngle[Jnum];
bool hasMeasurement[Jnum];
uint32_t lastSampleTime = 0;
uint32_t lastDisplayTime = 0;

void resetMeasurements() {
  for (uint8_t i = 0; i < Jnum; ++i) {
    minimumAngle[i] = 0.0f;
    maximumAngle[i] = 0.0f;
    currentAngle[i] = 0.0f;
    hasMeasurement[i] = false;
  }
  Serial.println("Measurement values reset.");
}

bool disableAllTorque() {
  bool success = true;

  for (uint8_t i = 0; i < Jnum; ++i) {
    if (!torqueOFF(measurementIds[i])) {
      Serial.print("ERROR: Torque OFF failed for ID ");
      Serial.println(measurementIds[i]);
      success = false;
    }
  }

  return success;
}

void sampleAllJoints() {
  // ID順に個別に読む。1軸の通信失敗で他軸の計測を止めない。
  for (uint8_t i = 0; i < Jnum; ++i) {
    int32_t rawPosition = 0;
    if (!readRawPosition(measurementIds[i], &rawPosition)) {
      Serial.print("WARN: Position read failed for ID ");
      Serial.println(measurementIds[i]);
      continue;
    }

    const float angle = rawToDegree(rawPosition);
    currentAngle[i] = angle;

    if (!hasMeasurement[i]) {
      minimumAngle[i] = angle;
      maximumAngle[i] = angle;
      hasMeasurement[i] = true;
    } else {
      if (angle < minimumAngle[i]) minimumAngle[i] = angle;
      if (angle > maximumAngle[i]) maximumAngle[i] = angle;
    }
  }
}

void printMeasurements() {
  Serial.println("ID\tCurrent[deg]\tMin[deg]\tMax[deg]");
  for (uint8_t i = 0; i < Jnum; ++i) {
    Serial.print(measurementIds[i]);
    Serial.print('\t');
    if (hasMeasurement[i]) {
      Serial.print(currentAngle[i], 2);
      Serial.print("\t\t");
      Serial.print(minimumAngle[i], 2);
      Serial.print('\t');
      Serial.println(maximumAngle[i], 2);
    } else {
      Serial.println("--\t\t--\t\t--");
    }
  }
  Serial.println();
}

void handleSerialCommand() {
  while (Serial.available() > 0) {
    const char command = Serial.read();
    if (command == 'r' || command == 'R') resetMeasurements();
    if (command == 'p' || command == 'P') printMeasurements();
  }
}

}  // namespace

void setup() {
  Serial.begin(SERIAL_BAUD_RATE);
  delay(1000);

  Serial.println("MasterDualArm joint range measurement: initialization started.");

  // MasterDualArm版の初期化機能を使い、初期化後もTorque OFFを維持する。
  rb_setupDynamixelArm(false);

  if (!disableAllTorque()) {
    Serial.println("ERROR: Not all joints are torque-free. Check the errors above.");
    while (true) delay(1000);
  }

  resetMeasurements();
  sampleAllJoints();
  Serial.println("All 12 joints: torque OFF.");
  Serial.println("Move each joint by hand. R: reset, P: print now.");
  printMeasurements();
}

void loop() {
  const uint32_t now = millis();
  handleSerialCommand();

  if (now - lastSampleTime >= SAMPLE_INTERVAL_MS) {
    lastSampleTime = now;
    sampleAllJoints();
  }

  if (now - lastDisplayTime >= DISPLAY_INTERVAL_MS) {
    lastDisplayTime = now;
    printMeasurements();
  }
}
