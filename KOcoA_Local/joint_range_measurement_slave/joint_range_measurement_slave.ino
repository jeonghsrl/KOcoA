#include <Arduino.h>

// KOcoA Slave（progMrosKocoaSlave）と同じ Dynamixel 設定を使用する。
// dxlrobot_v1_0_5 / dynamixelSdkHsrlLib_v0_3_1 は progMrosKocoaSlave と同一ファイルをこのフォルダに配置している。
// 関節構成は specKocoaSlave.md を参照（J1～J16:位置制御関節、J17～J18:車輪）。
//
// 計測方法：J1 から J16 まで1関節ずつ順に計測する（車輪 J17, J18 は連続回転のため対象外）。
//   - 計測中の関節だけ最小値・最大値を更新する。
//   - シリアルモニタで Enter（空行を送信）を押すと、その関節の計測値を確定し、次の関節へ進む。
//   - 確定した関節の最小値・最大値は、そのまま保持される。
//   ※シリアルモニタの改行設定は「改行のみ」または「CRおよびLF」にすること（「改行なし」では Enter が届かない）。
//
// 接続されている関節だけで計測できる：
//   rb_setupDynamixelArm() が応答した関節だけを初期化する（J[].connected）。
//   未接続・初期化失敗の関節は「N/C」として計測順から飛ばす。

#include "dynamixelSdkHsrlLib_v0_3_1.h"
#include "dxlrobot_v1_0_5.h"

extern DYNAMIXEL_JOINT J[Jnum + 1];

namespace {

constexpr uint32_t SERIAL_BAUD_RATE = 115200;
constexpr uint32_t SAMPLE_INTERVAL_MS = 20;
constexpr uint32_t DISPLAY_INTERVAL_MS = 500;
constexpr uint8_t  LINE_BUFFER_SIZE = 16;

// 計測対象は位置制御関節（J1～J16）。車輪（J17～J18）は連続回転のため対象外。
constexpr uint8_t MEAS_S = Jnum_Pos_S;
constexpr uint8_t MEAS_F = Jnum_Pos_F;

// 配列は J番号で添字する（[0] は未使用）
float minimumAngle[Jnum + 1];
float maximumAngle[Jnum + 1];
float currentAngle[Jnum + 1];
bool hasMeasurement[Jnum + 1];   // 計測値が1回以上取れたか
bool confirmed[Jnum + 1];        // Enter で確定済みか
bool available[Jnum + 1];        // 接続され、初期化に成功した関節か（false の関節は計測しない）

uint8_t activeJoint = MEAS_S;    // 計測中の関節（全関節確定後は MEAS_F + 1）
uint32_t lastSampleTime = 0;
uint32_t lastDisplayTime = 0;

char lineBuffer[LINE_BUFFER_SIZE];
uint8_t lineLength = 0;
bool lastWasCR = false;

bool allConfirmed() { return activeJoint > MEAS_F; }

// from 以降で最初の計測可能な関節（なければ MEAS_F + 1）
uint8_t nextAvailable(uint8_t from) {
  uint8_t jn = from;
  while (jn <= MEAS_F && !available[jn]) jn++;
  return jn;
}

// from より前で最も近い計測可能な関節（なければ 0）
uint8_t prevAvailable(uint8_t from) {
  for (int jn = (int)from - 1; jn >= MEAS_S; --jn) {
    if (available[jn]) return (uint8_t)jn;
  }
  return 0;
}

// 停止時の警告音：200 Hz を3回（rb_setupDynamixelArm と同じ）
void beepError() {
  for (uint8_t i = 0; i < 3; i++) {
    tone(BDPIN_BUZZER, 200, 400);
    delay(600);
  }
}

const char* moduleName(uint8_t jn) {
  if (jn <= J6)  return "L-Arm";
  if (jn == J7)  return "L-Grip";
  if (jn <= J13) return "R-Arm";
  if (jn == J14) return "R-Grip";
  if (jn <= J16) return "Head";
  return "Wheel";
}

void clearJoint(uint8_t jn) {
  minimumAngle[jn] = 0.0f;
  maximumAngle[jn] = 0.0f;
  currentAngle[jn] = 0.0f;
  hasMeasurement[jn] = false;
  confirmed[jn] = false;
}

// 接続されている全関節（車輪を含む）のトルクをOFFにする。
bool disableAllTorque() {
  bool success = true;

  for (uint8_t jn = Jnum_S; jn <= Jnum_F; ++jn) {
    if (!J[jn].connected) continue;   // 未接続の関節は対象外
    if (!torqueOFF(J[jn].id)) {
      Serial.print("ERROR: Torque OFF failed for J");
      Serial.print(jn);
      Serial.print(" (ID ");
      Serial.print(J[jn].id);
      Serial.println(")");
      success = false;
    }
  }

  return success;
}

// 計測中の関節だけを読み、最小値・最大値を更新する。
void sampleActiveJoint() {
  if (allConfirmed()) return;
  const uint8_t jn = activeJoint;

  int32_t rawPosition = 0;
  if (!readRawPosition(J[jn].id, &rawPosition)) {
    static uint32_t lastWarnMs = 0;
    if (millis() - lastWarnMs >= 1000) {
      lastWarnMs = millis();
      Serial.print("WARN: Position read failed for J");
      Serial.print(jn);
      Serial.print(" (ID ");
      Serial.print(J[jn].id);
      Serial.println(")");
    }
    return;
  }

  const float angle = rawToDegree(rawPosition);
  currentAngle[jn] = angle;

  if (!hasMeasurement[jn]) {
    minimumAngle[jn] = angle;
    maximumAngle[jn] = angle;
    hasMeasurement[jn] = true;
  } else {
    if (angle < minimumAngle[jn]) minimumAngle[jn] = angle;
    if (angle > maximumAngle[jn]) maximumAngle[jn] = angle;
  }
}

void printJointLabel(uint8_t jn) {
  Serial.print("J");
  Serial.print(jn);
  Serial.print(" (ID ");
  Serial.print(J[jn].id);
  Serial.print(", ");
  Serial.print(moduleName(jn));
  Serial.print(")");
}

// 計測中の関節の状態を1行で表示する。
void printActiveJoint() {
  if (allConfirmed()) return;
  const uint8_t jn = activeJoint;

  Serial.print("[Measuring ");
  printJointLabel(jn);
  Serial.print("]  Current: ");
  if (hasMeasurement[jn]) {
    Serial.print(currentAngle[jn], 2);
    Serial.print("  Min: ");
    Serial.print(minimumAngle[jn], 2);
    Serial.print("  Max: ");
    Serial.print(maximumAngle[jn], 2);
  } else {
    Serial.print("--");
  }
  Serial.println("   (Enter: confirm)");
}

// 全関節の計測結果を表形式で表示する。
void printMeasurements() {
  Serial.println();
  Serial.println("J\tID\tModule\tStatus\t\tMin[deg]\tMax[deg]");
  for (uint8_t jn = MEAS_S; jn <= MEAS_F; ++jn) {
    Serial.print(jn);
    Serial.print('\t');
    Serial.print(J[jn].id);
    Serial.print('\t');
    Serial.print(moduleName(jn));
    Serial.print('\t');
    if (!available[jn]) {
      Serial.print("N/C\t\t");
    } else if (confirmed[jn]) {
      Serial.print("CONFIRMED\t");
    } else if (jn == activeJoint) {
      Serial.print("MEASURING\t");
    } else {
      Serial.print("--\t\t");
    }
    if (hasMeasurement[jn]) {
      Serial.print(minimumAngle[jn], 2);
      Serial.print("\t\t");
      Serial.println(maximumAngle[jn], 2);
    } else {
      Serial.println("--\t\t--");
    }
  }
  Serial.println();
}

// 確定済みの計測結果を dxlrobot_v1_0_5.h の MinAng_Jn / MaxAng_Jn 形式で出力する。
void printAsHeaderDefines() {
  Serial.println();
  Serial.println("// ---- Measured joint range (paste into progMrosKocoaSlave/dxlrobot_v1_0_5.h) ----");
  for (uint8_t jn = MEAS_S; jn <= MEAS_F; ++jn) {
    if (!available[jn] || !confirmed[jn]) {
      Serial.print("// J");
      Serial.print(jn);
      Serial.println(available[jn] ? ": not confirmed" : (rb_jointInstalled(jn) ? ": not connected" : ": not installed"));
      continue;
    }
    Serial.print("#define MinAng_J");
    Serial.print(jn);
    Serial.print("  ");
    Serial.println(minimumAngle[jn], 1);
    Serial.print("#define MaxAng_J");
    Serial.print(jn);
    Serial.print("  ");
    Serial.println(maximumAngle[jn], 1);
  }
  Serial.println();
}

void announceActiveJoint() {
  if (allConfirmed()) return;
  Serial.println();
  Serial.print(">>> Now measuring ");
  printJointLabel(activeJoint);
  Serial.println(". Move it to both ends, then press Enter.");
}

// Enter：計測中の関節を確定し、次の関節へ進む。
void confirmActiveJoint() {
  if (allConfirmed()) {
    Serial.println("All joints are already confirmed. (b: redo last joint, h: print #define)");
    return;
  }
  const uint8_t jn = activeJoint;
  if (!hasMeasurement[jn]) {
    Serial.print("Cannot confirm ");
    printJointLabel(jn);
    Serial.println(": no measurement yet.");
    return;
  }

  confirmed[jn] = true;
  Serial.print("CONFIRMED ");
  printJointLabel(jn);
  Serial.print("  Min: ");
  Serial.print(minimumAngle[jn], 2);
  Serial.print("  Max: ");
  Serial.println(maximumAngle[jn], 2);

  activeJoint = nextAvailable(activeJoint + 1);   // 接続されていない関節は飛ばす
  if (allConfirmed()) {
    Serial.println();
    Serial.println("=== All connected joints confirmed. ===");
    printMeasurements();
    printAsHeaderDefines();
  } else {
    announceActiveJoint();
  }
}

// r：計測中の関節の値を消して測り直す。
void redoActiveJoint() {
  if (allConfirmed()) {
    Serial.println("All joints are confirmed. Use b to redo the last joint.");
    return;
  }
  clearJoint(activeJoint);
  Serial.print("Reset ");
  printJointLabel(activeJoint);
  Serial.println(". Measure again.");
}

// b：1つ前の関節に戻り、確定を取り消して測り直す。
void backToPreviousJoint() {
  const uint8_t prev = prevAvailable(activeJoint);
  if (prev == 0) {
    Serial.println("Already at the first connected joint.");
    return;
  }
  if (!allConfirmed()) clearJoint(activeJoint);   // 計測中だった関節は未計測に戻す
  activeJoint = prev;
  clearJoint(activeJoint);
  Serial.print("Back to ");
  printJointLabel(activeJoint);
  Serial.println(". Previous value discarded.");
  announceActiveJoint();
}

void handleLine(const char* line) {
  if (line[0] == '\0') {            // Enter のみ
    confirmActiveJoint();
    return;
  }
  switch (line[0]) {
    case 'r': case 'R': redoActiveJoint();      break;
    case 'b': case 'B': backToPreviousJoint();  break;
    case 'p': case 'P': printMeasurements();    break;
    case 'h': case 'H': printAsHeaderDefines(); break;
    default:
      Serial.println("Commands: Enter=confirm, r=redo current, b=back, p=print all, h=print #define");
      break;
  }
}

// シリアル入力を1行ずつ処理する（CR, LF, CRLF のいずれにも対応）。
void handleSerialInput() {
  while (Serial.available() > 0) {
    const char c = Serial.read();
    if (c == '\r' || c == '\n') {
      if (c == '\n' && lastWasCR) {   // CRLF の LF は無視
        lastWasCR = false;
        continue;
      }
      lastWasCR = (c == '\r');
      lineBuffer[lineLength] = '\0';
      handleLine(lineBuffer);
      lineLength = 0;
      continue;
    }
    lastWasCR = false;
    if (c == ' ' || c == '\t') continue;
    if (lineLength < LINE_BUFFER_SIZE - 1) lineBuffer[lineLength++] = c;
  }
}

}  // namespace

void setup() {
  Serial.begin(SERIAL_BAUD_RATE);
  delay(1000);

  Serial.println("KOcoA Slave joint range measurement: initialization started.");
  // progMrosKocoaSlave と同じ初期化（Homing Offset設定を含む）。接続されている関節だけを初期化する。
  // 1軸も接続されていない場合は、rb_setupDynamixelArm() の中で警告音を鳴らして停止する。
  rb_setupDynamixelArm();

  if (!disableAllTorque()) {
    Serial.println("ERROR: Not all connected joints are torque-free. Check the errors above.");
    beepError();
    while (true) delay(1000);
  }

  uint8_t measurable = 0;
  for (uint8_t jn = MEAS_S; jn <= MEAS_F; ++jn) {
    clearJoint(jn);
    available[jn] = J[jn].connected;
    if (available[jn]) measurable++;
  }
  if (measurable == 0) {
    Serial.println("ERROR: No joint to measure is connected (J1-J16). Check power, wiring and IDs.");
    beepError();
    while (true) delay(1000);
  }
  activeJoint = nextAvailable(MEAS_S);

  Serial.println();
  Serial.print("Connected joints: ");
  Serial.print(rb_connectedCount());
  Serial.print(" / ");
  uint8_t installed = 0;   //搭載設定（USE_xxx）で有効な関節数
  for (uint8_t jn = Jnum_S; jn <= Jnum_F; jn++) if (rb_jointInstalled(jn)) installed++;
  Serial.print(installed);
  Serial.println(" (torque OFF). Not connected / not installed joints (N/C) are skipped.");
  Serial.println("Measure connected joints one by one from J1 to J16 (wheels excluded).");
  Serial.println("Commands: Enter=confirm, r=redo current, b=back, p=print all, h=print #define");
  Serial.println("Set the Serial Monitor line ending to 'Newline' or 'Both NL & CR'.");
  announceActiveJoint();
}

void loop() {
  const uint32_t now = millis();
  handleSerialInput();

  if (now - lastSampleTime >= SAMPLE_INTERVAL_MS) {
    lastSampleTime = now;
    sampleActiveJoint();
  }

  if (now - lastDisplayTime >= DISPLAY_INTERVAL_MS) {
    lastDisplayTime = now;
    printActiveJoint();
  }
}
