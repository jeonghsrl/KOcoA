#include <Arduino.h>

// KOcoA Slave 可動範囲・Offset 計測（Webブラウザ版 v2）

//   joint_range_web_app/joint_range_web_v2.html（Chrome / Edge）と組み合わせて使う。
//
// 初期化・角度計算は本体（progMrosKocoaSlave）の関数をそのまま使う：
//   rb_setupDynamixelArm()       … ヘッダの OffsetDxlAng / InitAng / ReverseMode で Homing Offset を設定

//                                   （本体と同じく一度 Torque ON になるため、直後に全関節を Torque OFF にする）
//   rb_updateAllJointPositions() … Sync Read で J[jn].posraw.n（Present Position）と J[jn].ang.n（関節角度）を更新
// ブラウザには次の2つを送る：
//   - Homing Offset = 0 のときの DXL 角度（raw = Present Position − J[jn].dxlHomingoffset）
//       → ブラウザで OffsetDxlAng / InitAng を変えたときの補正後の関節角度の計算に使う
//   - 本体が計算した関節角度 J[jn].ang.n（ヘッダの現在値で計算した値）
// 計測対象は位置制御関節 J1～J16。車輪（J17, J18）は連続回転のため対象外。
// 搭載設定（USE_xxx = 0）のモジュールは応答確認もしない。
//
// ---- 通信プロトコル v2（1行1メッセージ、115200 bps）----
// OpenCR → PC
//   @HELLO,<board>,2                       board = SLAVE
//   @JOINT,<jn>,<id>,<module>,<status>,<revMotor>,<revHeader>,<offset>,<init>,<min>,<max>,<homingRaw>,<preHomingDeg>
//        status    = OK（計測可）/ NC（未接続）/ NI（未搭載）/ EX（計測対象外。車輪は接続済みで速度のみ @VEL で送る）
//        revMotor  = モーターの Drive Mode bit0（1:Normal, -1:Reverse, 0:読み取れない・未接続）
//        revHeader = dxlrobot_v1_0_5.h の ReverseMode_Jn
//        offset, init, min, max = dxlrobot_v1_0_5.h の OffsetDxlAng_Jn, InitAng_Jn, MinAng_Jn, MaxAng_Jn [deg]
//   @READY                                 関節一覧の終わり
//   @POS,<ms>,<jn>,<raw>,<jn>,<raw>,...    計測可の関節の Homing Offset = 0 のときの位置（4096/rev）。読み取り失敗は x
//   @ANG,<ms>,<jn>,<deg>,<jn>,<deg>,...    本体が計算した関節角度 J[jn].ang.n [deg]。読み取り失敗は x
//   @DXL,<ms>,<jn>,<deg>,<jn>,<deg>,...    書き込んだ Homing Offset で読み込んだモーターの角度 [deg]（補正後の関節角度）。読み取り失敗は x
//   @VEL,<ms>,<jn>,<deg/s>,<jn>,<deg/s>,...  接続している車輪（J17, J18）の速度 [deg/s]（本体の速度指令と同じ向き）。読み取り失敗は x
//   @HOMING,<jn>,<offset>,<homingRaw>,<OK|NG>  h コマンドの結果
//   @ で始まらない行はログ
// PC → OpenCR
//   i                     関節一覧（@HELLO～@READY）を再送する
//   h,<jn>,<OffsetDxlAng>,<InitAng>  その関節の Homing Offset（OffsetDxlAng + InitAng）をモーターに書き込む
// ※Arduino IDE のシリアルモニタと同時には使えない（ポートを開けるのは1つのアプリだけ）。

#include <DynamixelSDK.h>
#include "dynamixelSdkHsrlLib_v0_3_1.h"
#include "dxlrobot_v1_0_5.h"

extern DYNAMIXEL_JOINT J[Jnum + 1];
extern dynamixel::PortHandler   *portHandler;     // dynamixelSdkHsrlLib_v0_3_1.cpp
extern dynamixel::PacketHandler *packetHandler;

namespace {

constexpr uint32_t SERIAL_BAUD_RATE   = 115200;
constexpr uint32_t STREAM_INTERVAL_MS = 50;     // 角度の送信周期
const char* const  BOARD_NAME = "SLAVE";

// 計測対象は位置制御関節（J1～J16）。
constexpr uint8_t MEAS_S = Jnum_Pos_S;
constexpr uint8_t MEAS_F = Jnum_Pos_F;

// dxlrobot_v1_0_5.h の現在値（[0] は未使用）。車輪（J17, J18）は該当する定義がないため 0。
const float kOffset[Jnum + 1] = {0,
  OffsetDxlAng_J1,  OffsetDxlAng_J2,  OffsetDxlAng_J3,  OffsetDxlAng_J4,  OffsetDxlAng_J5,  OffsetDxlAng_J6,
  OffsetDxlAng_J7,  OffsetDxlAng_J8,  OffsetDxlAng_J9,  OffsetDxlAng_J10, OffsetDxlAng_J11, OffsetDxlAng_J12,
  OffsetDxlAng_J13, OffsetDxlAng_J14, OffsetDxlAng_J15, OffsetDxlAng_J16, 0, 0};
const float kInit[Jnum + 1] = {0,
  InitAng_J1,  InitAng_J2,  InitAng_J3,  InitAng_J4,  InitAng_J5,  InitAng_J6,
  InitAng_J7,  InitAng_J8,  InitAng_J9,  InitAng_J10, InitAng_J11, InitAng_J12,
  InitAng_J13, InitAng_J14, InitAng_J15, InitAng_J16, 0, 0};
const float kMin[Jnum + 1] = {0,
  MinAng_J1,  MinAng_J2,  MinAng_J3,  MinAng_J4,  MinAng_J5,  MinAng_J6,
  MinAng_J7,  MinAng_J8,  MinAng_J9,  MinAng_J10, MinAng_J11, MinAng_J12,
  MinAng_J13, MinAng_J14, MinAng_J15, MinAng_J16, 0, 0};
const float kMax[Jnum + 1] = {0,
  MaxAng_J1,  MaxAng_J2,  MaxAng_J3,  MaxAng_J4,  MaxAng_J5,  MaxAng_J6,
  MaxAng_J7,  MaxAng_J8,  MaxAng_J9,  MaxAng_J10, MaxAng_J11, MaxAng_J12,
  MaxAng_J13, MaxAng_J14, MaxAng_J15, MaxAng_J16, 0, 0};

bool    available[Jnum + 1];    // 計測対象で、接続・初期化に成功した関節
int8_t  revMotor[Jnum + 1];     // モーターの Reverse 設定（1 / -1、0:不明）

constexpr uint8_t LINE_BUFFER_SIZE = 32;
char lineBuffer[LINE_BUFFER_SIZE];
uint8_t lineLength = 0;
uint32_t lastStreamTime = 0;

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

// Drive Mode bit0（Reverse）を読む。1:Normal, -1:Reverse, 0:読み取れない
int8_t readReverse(uint8_t id) {
  uint8_t mode = 0, err = 0;
  if (packetHandler->read1ByteTxRx(portHandler, id, ADDR_DRIVE_MODE, &mode, &err) != COMM_SUCCESS || err != 0) return 0;
  return (mode & 0x01) ? -1 : 1;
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

// 起動時に、Homing Offset を適用する前の DXL 角度を実測する（本体の初期化より前に行う）。
//   Torque OFF → Homing Offset = 0 → Present Position を読む。結果は @JOINT の最後の項目で送る。
float preHomingDeg[Jnum + 1];   // Homing Offset = 0 で読んだ DXL 角度 [deg]
bool  preHomingOk[Jnum + 1];    // 読めたか
void measurePreHoming() {
  rb_setupParameter();
  dynamixelInitialize();
  for (uint8_t jn = Jnum_S; jn <= Jnum_F; ++jn) {
    preHomingOk[jn] = false;
    if (!rb_jointInstalled(jn) || jn < MEAS_S || jn > MEAS_F) continue;
    int32_t raw = 0;
    bool found = false;
    for (uint8_t i = 0; i < 5 && !found; ++i) { found = readRawPosition(J[jn].id, &raw); if (!found) delay(20); }
    if (!found) continue;
    uint8_t err = 0;
    if (packetHandler->write1ByteTxRx(portHandler, J[jn].id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE, &err) != COMM_SUCCESS || err != 0) continue;
    err = 0;
    if (packetHandler->write4ByteTxRx(portHandler, J[jn].id, ADDR_HOMING_OFFSET, 0, &err) != COMM_SUCCESS || err != 0) continue;
    if (!readRawPosition(J[jn].id, &raw)) continue;
    preHomingDeg[jn] = rawToDegree(raw);
    preHomingOk[jn] = true;
    Serial.print("J"); Serial.print(jn); Serial.print(" (ID "); Serial.print(J[jn].id);
    Serial.print("): DXL angle before homing = "); Serial.println(preHomingDeg[jn], 2);
  }
}

void setupJoints() {
  measurePreHoming();   // 本体の初期化（Homing Offset の書き込み）より前に、Homing 前の角度を実測する
  // 本体（progMrosKocoaSlave）と同じ初期化（Homing Offset設定を含む）。接続されている関節だけを初期化する。
  // 1軸も接続されていない場合は、rb_setupDynamixelArm() の中で警告音を鳴らして停止する。
  rb_setupDynamixelArm();

  // 手で動かして計測するため、全関節のトルクをOFFにする。失敗したら停止する。
  if (!disableAllTorque()) {
    Serial.println("ERROR: Not all connected joints are torque-free. Check the errors above.");
    beepError();
    while (true) delay(1000);
  }

  for (uint8_t jn = Jnum_S; jn <= Jnum_F; ++jn) {
    available[jn] = J[jn].connected && jn >= MEAS_S && jn <= MEAS_F;
    // 計測中はヘッダの MinAng / MaxAng がまだ正しくないため、本体の1回転ずれ補正（rb_unwrapJointTurns）を無効にする。
    // （DXL 角度・J[jn].ang.n はモーターから読んだ値そのものになる）
    J[jn].turnRaw = 0;
    revMotor[jn] = J[jn].connected ? readReverse(J[jn].id) : 0;
  }
}

const char* jointStatus(uint8_t jn) {
  if (!rb_jointInstalled(jn))       return "NI";
  if (jn < MEAS_S || jn > MEAS_F)   return J[jn].connected ? "EX" : "NC";   // 車輪：接続していれば速度だけ表示（@VEL）
  if (!available[jn])               return "NC";
  return "OK";
}

void sendJointInfo() {
  Serial.print("@HELLO,"); Serial.print(BOARD_NAME); Serial.println(",2");
  for (uint8_t jn = Jnum_S; jn <= Jnum_F; ++jn) {
    Serial.print("@JOINT,");
    Serial.print(jn);                Serial.print(',');
    Serial.print(J[jn].id);          Serial.print(',');
    Serial.print(moduleName(jn));    Serial.print(',');
    Serial.print(jointStatus(jn));   Serial.print(',');
    Serial.print((int)revMotor[jn]); Serial.print(',');
    Serial.print((int)J[jn].dir);    Serial.print(',');
    Serial.print(kOffset[jn], 2);    Serial.print(',');
    Serial.print(kInit[jn], 2);      Serial.print(',');
    Serial.print(kMin[jn], 2);       Serial.print(',');
    Serial.print(kMax[jn], 2);       Serial.print(',');
    Serial.print(J[jn].dxlHomingoffset);  Serial.print(',');   // 書き込んだ Homing Offset [raw]
    if (preHomingOk[jn]) Serial.println(preHomingDeg[jn], 2);   // 起動時に実測した Homing 前の DXL 角度 [deg]
    else Serial.println('x');
  }
  Serial.println("@READY");
}

// 本体と同じ Sync Read で位置を更新し、Homing Offset = 0 のときの位置（@POS）と本体の関節角度（@ANG）を送る
// Sync Read は1台でも応答しないと全関節が読めなくなる（OpenCR の GroupSyncRead::txRxPacket の仕様）。
// そのため、読めなかった関節だけを1台ずつ個別に読み直す。個別でも読めない関節は x になる。
uint32_t lastFailMask = 0;   // Sync Read で読めなかった関節（bit jn）。ログは変わったときだけ出す
void updatePositions() {
  const bool syncOk = rb_updateAllJointPositions();   // 通信線（TTL / RS-485）ごとに分けて Sync Read する
  // Sync Read で読めなかった接続済みの関節（車輪を含む）を記録する
  uint32_t failMask = 0;
  for (uint8_t jn = Jnum_S; jn <= Jnum_F; ++jn) {
    if (J[jn].connected && !J[jn].posValid) failMask |= (1UL << jn);
  }
  if (failMask != lastFailMask) {
    lastFailMask = failMask;
    if (failMask == 0) {
      Serial.println("Sync Read OK (all connected joints).");
    } else {
      Serial.print("Sync Read failed for:");
      for (uint8_t jn = Jnum_S; jn <= Jnum_F; ++jn) {
        if (failMask & (1UL << jn)) { Serial.print(" J"); Serial.print(jn); Serial.print("(ID "); Serial.print(J[jn].id); Serial.print(")"); }
      }
      Serial.println(" -> reading measured joints one by one.");
    }
  }
  if (syncOk) return;
  for (uint8_t jn = MEAS_S; jn <= MEAS_F; ++jn) {
    if (!available[jn] || J[jn].posValid) continue;
    J[jn].posValid = rb_calOneJointAngle(jn);
  }
}

void streamPositions() {
  updatePositions();
  const uint32_t ms = millis();

  Serial.print("@POS,");
  Serial.print(ms);
  for (uint8_t jn = MEAS_S; jn <= MEAS_F; ++jn) {
    if (!available[jn]) continue;
    Serial.print(','); Serial.print(jn); Serial.print(',');
    if (J[jn].posValid) Serial.print((int32_t)J[jn].posraw.n - J[jn].dxlHomingoffset);  // Present = 位置 + Homing Offset
    else Serial.print('x');
  }
  Serial.println();

  Serial.print("@ANG,");
  Serial.print(ms);
  for (uint8_t jn = MEAS_S; jn <= MEAS_F; ++jn) {
    if (!available[jn]) continue;
    Serial.print(','); Serial.print(jn); Serial.print(',');
    if (J[jn].posValid) Serial.print(J[jn].ang.n, 2);
    else Serial.print('x');
  }
  Serial.println();

  // 書き込んだ Homing Offset で読み込んだモーターの角度（Present Position そのもの）[deg]
  Serial.print("@DXL,");
  Serial.print(ms);
  for (uint8_t jn = MEAS_S; jn <= MEAS_F; ++jn) {
    if (!available[jn]) continue;
    Serial.print(','); Serial.print(jn); Serial.print(',');
    if (J[jn].posValid) Serial.print(rawToDegree((int32_t)J[jn].posraw.n - J[jn].turnRaw), 2);
    else Serial.print('x');
  }
  Serial.println();

  // 車輪の速度（計測対象外だが、状態確認のため表示する）。接続している車輪がなければ送らない。
  //   向きは本体の速度指令と同じ（Goal Velocity = dir × 速度 のため、Present Velocity に dir を掛ける）。
  bool anyWheel = false;
  for (uint8_t jn = Jnum_Wheel_S; jn <= Jnum_Wheel_F; ++jn) anyWheel = anyWheel || J[jn].connected;
  if (anyWheel) {
    Serial.print("@VEL,");
    Serial.print(ms);
    for (uint8_t jn = Jnum_Wheel_S; jn <= Jnum_Wheel_F; ++jn) {
      if (!J[jn].connected) continue;
      Serial.print(','); Serial.print(jn); Serial.print(',');
      uint32_t v = 0; uint8_t err = 0;
      if (packetHandler->read4ByteTxRx(portHandler, J[jn].id, ADDR_PRESENT_VELOCITY, &v, &err) == COMM_SUCCESS && err == 0) {
        Serial.print(J[jn].dir * rawToVelocityDegPerSec((int32_t)v), 2);
      } else {
        Serial.print('x');
      }
    }
    Serial.println();
  }
}

// h,<jn>,<OffsetDxlAng[deg]>,<InitAng[deg]>：その関節の Homing Offset を書き込む（本体と同じ式：OffsetDxlAng + InitAng）。
//   Torque OFF のまま Homing Offset だけを書き換え、J[jn].dxlHomingoffset を更新する。
//   以後の @DXL は、書き込んだ Homing Offset で読み込んだモーターの角度になる。
//   結果は @HOMING,<jn>,<offset>,<homingRaw>,<OK|NG> で返す。
void writeHoming(uint8_t jn, float offsetDeg, float initDeg) {
  bool ok = false;
  int32_t homing = 0;
  if (jn >= MEAS_S && jn <= MEAS_F && available[jn]) {
    homing = degreeToRaw(offsetDeg) + degreeToRaw(initDeg);   // 本体（dxlrobot_v1_0_5）と同じ：HomingOffset = OffsetDxlAng + InitAng
    uint8_t err = 0;
    ok = packetHandler->write1ByteTxRx(portHandler, J[jn].id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE, &err) == COMM_SUCCESS && err == 0;
    if (ok) {
      err = 0;
      ok = packetHandler->write4ByteTxRx(portHandler, J[jn].id, ADDR_HOMING_OFFSET, (uint32_t)homing, &err) == COMM_SUCCESS && err == 0;
    }
    if (ok) J[jn].dxlHomingoffset = homing;
  }
  Serial.print("@HOMING,"); Serial.print(jn); Serial.print(',');
  Serial.print(offsetDeg, 2); Serial.print(','); Serial.print(J[jn].dxlHomingoffset); Serial.print(',');
  Serial.println(ok ? "OK" : "NG");
}

void handleLine(char* line) {
  if (line[0] == 'i' || line[0] == 'I') { sendJointInfo(); return; }
  if (line[0] == 'h' && line[1] == ',') {          // h,<jn>,<offset>,<init>
    char* p = line + 2;
    const long jn = strtol(p, &p, 10);
    if (*p != ',') return;
    char* q = nullptr;
    const float off = (float)strtod(p + 1, &q);
    const float init = (q && *q == ',') ? (float)strtod(q + 1, nullptr) : 0.0f;
    if (jn >= 1 && jn <= Jnum) writeHoming((uint8_t)jn, off, init);
  }
}

void handleSerialInput() {
  while (Serial.available() > 0) {
    const char c = Serial.read();
    if (c == '\r' || c == '\n') {
      if (lineLength > 0) {
        lineBuffer[lineLength] = '\0';
        handleLine(lineBuffer);
        lineLength = 0;
      }
      continue;
    }
    if (lineLength < LINE_BUFFER_SIZE - 1) lineBuffer[lineLength++] = c;
  }
}

}  // namespace

void setup() {
  Serial.begin(SERIAL_BAUD_RATE);
  delay(1000);
  Serial.println("KOcoA Slave joint range measurement (web v2): initialization started.");
  setupJoints();
  sendJointInfo();
}

void loop() {
  handleSerialInput();
  const uint32_t now = millis();
  if (now - lastStreamTime >= STREAM_INTERVAL_MS) {
    lastStreamTime = now;
    streamPositions();
  }
}
