#include <Arduino.h>

// KOcoA Master（progMrosKocoaMaster）と同じ Dynamixel 設定を使用する。
// dxlrobot_v1_0_5 / dynamixelSdkHsrlLib_v0_3_1 は progMrosKocoaMaster と同一ファイルをこのフォルダに配置している。
// 関節構成は specKocoaMaster.md を参照（J1～J16:アーム・グリッパー・首、J17～J18:ジョイスティック）。
//
// 計測方法：J1 から J18 まで1関節ずつ順に計測する。
//   - 計測中の関節だけ最小値・最大値を更新する。
//   - シリアルモニタで Enter（空行を送信）を押すと、その関節の計測値を確定し、次の関節へ進む。
//   - 確定した関節の最小値・最大値は、そのまま保持される。
//   ※シリアルモニタの改行設定は「改行のみ」または「CRおよびLF」にすること（「改行なし」では Enter が届かない）。
//
// 接続されている関節だけで計測できる：
//   起動時に関節ごとに応答を確認し、応答した関節だけを初期化（Homing Offset設定）して計測する。
//   応答しない関節・初期化に失敗した関節は「N/C」として計測順から飛ばす。
//   ※progMrosKocoaMaster 本体も、接続されている関節だけで動作する（未接続の関節を含むモジュールの指令は送らない）。

#include "dynamixelSdkHsrlLib_v0_3_1.h"
#include "dxlrobot_v1_0_5.h"

extern DYNAMIXEL_JOINT J[Jnum + 1];
extern uint32_t profileVel;   // dxlrobot_v1_0_5.cpp
extern uint32_t profileAcc;

namespace {

constexpr uint32_t SERIAL_BAUD_RATE = 115200;
constexpr uint32_t SAMPLE_INTERVAL_MS = 20;
constexpr uint32_t DISPLAY_INTERVAL_MS = 500;
constexpr uint8_t  LINE_BUFFER_SIZE = 16;
constexpr uint8_t  DETECT_RETRY = 10;       // 接続確認の試行回数（一時的な通信エラーで未接続扱いにしないため）
constexpr uint16_t DETECT_RETRY_DELAY_MS = 30;  // 接続確認の再試行間隔
constexpr uint8_t  INIT_RETRY = 3;          // 初期化の試行回数

// 計測対象は全関節（J1～J18）。J17:直進ジョイスティック、J18:旋回ジョイスティック。
constexpr uint8_t MEAS_S = Jnum_S;
constexpr uint8_t MEAS_F = Jnum_F;

// 配列は J番号で添字する（[0] は未使用）
float minimumAngle[Jnum + 1];
float maximumAngle[Jnum + 1];
float currentAngle[Jnum + 1];
bool hasMeasurement[Jnum + 1];   // 計測値が1回以上取れたか
bool confirmed[Jnum + 1];        // Enter で確定済みか
bool available[Jnum + 1];        // 接続され、初期化に成功した関節か（false の関節は計測しない）

// 関節ごとの Homing Offset 設定値（dxlrobot_v1_0_5.h の値、[0] は未使用）
const float kOffsetDxlAng[Jnum + 1] = {0,
  OffsetDxlAng_J1,  OffsetDxlAng_J2,  OffsetDxlAng_J3,  OffsetDxlAng_J4,  OffsetDxlAng_J5,  OffsetDxlAng_J6,
  OffsetDxlAng_J7,  OffsetDxlAng_J8,  OffsetDxlAng_J9,  OffsetDxlAng_J10, OffsetDxlAng_J11, OffsetDxlAng_J12,
  OffsetDxlAng_J13, OffsetDxlAng_J14, OffsetDxlAng_J15, OffsetDxlAng_J16, OffsetDxlAng_J17, OffsetDxlAng_J18};
const float kInitAng[Jnum + 1] = {0,
  InitAng_J1,  InitAng_J2,  InitAng_J3,  InitAng_J4,  InitAng_J5,  InitAng_J6,
  InitAng_J7,  InitAng_J8,  InitAng_J9,  InitAng_J10, InitAng_J11, InitAng_J12,
  InitAng_J13, InitAng_J14, InitAng_J15, InitAng_J16, InitAng_J17, InitAng_J18};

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

const char* moduleName(uint8_t jn) {
  if (jn <= J6)  return "L-Arm";
  if (jn == J7)  return "L-Grip";
  if (jn <= J13) return "R-Arm";
  if (jn == J14) return "R-Grip";
  if (jn <= J16) return "Head";
  if (jn == J17) return "Joy-Lin";   //直進（linear.x）
  return "Joy-Ang";                  //旋回（angular.z）
}

void clearJoint(uint8_t jn) {
  minimumAngle[jn] = 0.0f;
  maximumAngle[jn] = 0.0f;
  currentAngle[jn] = 0.0f;
  hasMeasurement[jn] = false;
  confirmed[jn] = false;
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

// ---- ビープ音（progMrosKocoaMaster の初期化と同じ音） ----
// 応答あり：700 Hz 短音（recognitionDynamixel と同じ）
void beepFound()    { tone(BDPIN_BUZZER, 700, 150); delay(200); }
// 応答なし：100 Hz 長音（recognitionDynamixel と同じ）
void beepNotFound() { tone(BDPIN_BUZZER, 100, 500); delay(600); }
// 初期化失敗などで停止：200 Hz を3回（rb_setupDynamixelArm と同じ）
void beepError() {
  for (uint8_t i = 0; i < 3; i++) {
    tone(BDPIN_BUZZER, 200, 400);
    delay(600);
  }
}

// 関節が接続されているか（現在位置が読めるか）を確認する。
bool detectJoint(uint8_t jn) {
  for (uint8_t i = 0; i < DETECT_RETRY; ++i) {
    int32_t raw = 0;
    if (readRawPosition(J[jn].id, &raw)) return true;
    delay(DETECT_RETRY_DELAY_MS);
  }
  return false;
}

// 接続されている関節だけを、progMrosKocoaMaster と同じ手順
// （Extended Position Mode + Homing Offset、Torque OFFのまま）で初期化する。
// 戻り値は計測可能な関節の数。トルクOFFに失敗した関節があれば false を ok_out に返す。
uint8_t setupConnectedJoints(bool* ok_out) {
  bool torque_ok = true;
  uint8_t count = 0;

  rb_setupParameter();
  dynamixelInitialize();

  Serial.println();
  Serial.println("Checking joints...");
  for (uint8_t jn = MEAS_S; jn <= MEAS_F; ++jn) {
    available[jn] = false;

    // 搭載しないモジュール（dxlrobot_v1_0_5.h の USE_xxx = 0）は応答確認もしない（警告音なし）
    if (!rb_jointInstalled(jn)) {
      printJointLabel(jn);
      Serial.println(": not installed (USE_xxx = 0) -> skipped");
      continue;
    }

    if (!detectJoint(jn)) {
      printJointLabel(jn);
      Serial.println(": not connected -> skipped");
      beepNotFound();
      continue;
    }
    beepFound();

    bool init_ok = false;
    for (uint8_t t = 0; t < INIT_RETRY && !init_ok; t++) {
      if (t > 0) delay(DETECT_RETRY_DELAY_MS);
      init_ok = rb_setExtendedPositonModeWithHomingOffset(jn, profileAcc, profileVel,
                                                          kOffsetDxlAng[jn], kInitAng[jn], false);
    }
    if (!init_ok) {
      torqueOFF(J[jn].id);
      printJointLabel(jn);
      Serial.println(": initialization failed -> skipped");
      beepNotFound();
      continue;
    }

    // 初期化後もOFFのはずだが、念のため明示的にTorque OFFを確認する。
    if (!torqueOFF(J[jn].id)) {
      printJointLabel(jn);
      Serial.println(": ERROR torque OFF failed");
      torque_ok = false;
      continue;
    }

    available[jn] = true;
    count++;
    printJointLabel(jn);
    Serial.println(": OK (torque OFF)");
  }

  *ok_out = torque_ok;
  return count;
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
  Serial.println("// ---- Measured joint range (paste into progMrosKocoaMaster/dxlrobot_v1_0_5.h) ----");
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

  Serial.println("KOcoA Master joint range measurement: initialization started.");
  delay(3000);   // シリアルモニタを開くまでの待ち時間
  // 接続されている関節だけを progMrosKocoaMaster と同じ手順で初期化する（Torque OFFのまま）。
  bool torque_ok = true;
  const uint8_t connected = setupConnectedJoints(&torque_ok);

  if (!torque_ok) {
    Serial.println("ERROR: Not all connected joints are torque-free. Check the errors above.");
    beepError();
    while (true) delay(1000);
  }
  if (connected == 0) {
    Serial.println("ERROR: No joint is connected. Check power, wiring and IDs.");
    beepError();
    while (true) delay(1000);
  }

  for (uint8_t jn = MEAS_S; jn <= MEAS_F; ++jn) clearJoint(jn);
  activeJoint = nextAvailable(MEAS_S);

  Serial.println();
  Serial.print("Connected joints: ");
  Serial.print(connected);
  Serial.print(" / ");
  uint8_t installed = 0;   //搭載設定（USE_xxx）で有効な関節数
  for (uint8_t jn = Jnum_S; jn <= Jnum_F; jn++) if (rb_jointInstalled(jn)) installed++;
  Serial.print(installed);
  Serial.println(" (torque OFF). Not connected / not installed joints (N/C) are skipped.");
  Serial.println("Measure connected joints one by one from J1 to J18 (J17: linear joystick, J18: angular joystick).");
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
