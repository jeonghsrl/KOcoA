//-- dxlrobot_v1_0_5.cpp  (KOcoA Slave)
// ---- 変更履歴 ----
// v1_0_5 追記（2026-11-16）: Sync Read を通信線（TTL / RS-485、ヘッダの Jn_bus）ごとに分けて行うように変更。
//          TTL と RS-485 のモーターを1回の Sync Read に混ぜると、互いの返信が聞こえずに返信が重なり、
//          読み取りが不安定になるため（例：J16(ID22, TTL) の直後に車輪(ID31, RS-485) が並ぶと J16 が不安定）。
//          車輪は RS-485 だが、腕と同じ Sync Read では読めなかったため、別の通信線（BUS_RS485_WHEEL）として分ける。
//          XL330（J12, J13）と XL430（首）も同じ Sync Read では読めなかったため、別の通信線（BUS_TTL_XL330）として分ける。
// v1_0_5 :HomingOffset = OffsetDxlAng + InitAng に変更（InitAng も Homing Offset に含める）。
//          関節角度 = Homing Offset 適用後の DXL 角度（ソフトウェアで InitAng を足さない）。Slave の Goal Position = 関節角度指令。
//          v1_0_4 までのヘッダ値は、OffsetDxlAng の符号を反転すると同じ動作になる。
// v1_0_4 : OffsetDxlAng を「初期姿勢で読める DXL の角度そのもの」に変更し、HomingOffset = -OffsetDxlAng とする
//          （ReverseMode は掛けない。回転方向は v1_0_3 と同じく、ヘッダの ReverseMode_Jn をモーターの Drive Mode に書き込んで決める）。
//          v1_0_3 までのヘッダ値は、ReverseMode = -1 の関節で OffsetDxlAng の符号を反転すると同じ動作になる。
// v1_0_3 : 起動時に、ヘッダの ReverseMode_Jn をモーターの Drive Mode（Reverse ビット）に書き込むように変更
//          （値が違うときだけ。位置制御関節のみ）。これにより、関節の回転方向をヘッダで決められる。
// v1_0_2 : Homing Offset を「初期姿勢で DXL の角度が 0 になる値」に変更（InitAng は含めない）。
//            HomingOffset = -ReverseMode(モーターの Drive Mode bit0) × OffsetDxlAng
//            関節角度     = DXL角度（Homing Offset 適用後） + InitAng
//            Goal Position = 関節角度指令 − InitAng（rb_jointDegToMotorRaw）
//          ReverseMode はヘッダの ReverseMode_Jn ではなく、モーターから読み取った値を使う（読めない場合はヘッダの値）。
//          初期化直後に DXL 角度が1回転ずれていた場合は、ソフトウェアで補正する（J[jn].turnRaw）。
//          v1_0_1 の「マイナスの Homing Offset をプラスに直す」処理は廃止。車輪（J17, J18）は従来どおり。
// v1_0_1 : Homing Offset がマイナスになる場合、4096（360°）の倍数を足してプラスにしてから書き込むように変更
//          （マイナスのままだと初期化直後の関節角度が1回転ずれることがあるため）。
// v1_0_0 : 初版
#include <DynamixelSDK.h>
#include "dynamixelSdkHsrlLib_v0_3_1.h"
#include "dxlrobot_v1_0_5.h"

extern dynamixel::PortHandler   *portHandler;     // dynamixelSdkHsrlLib_v0_3_1.cpp
extern dynamixel::PacketHandler *packetHandler;

DYNAMIXEL_JOINT J[Jnum+1];

static void rb_unwrapJointTurns();

// 使用するDynamixel ID（J番号順。dxlIds[i] は J[i+1] に対応する）
const uint8_t dxlIds[] = {
  J1_id,  J2_id,  J3_id,  J4_id,  J5_id,  J6_id,  J7_id,    //左アーム + 左グリッパー
  J8_id,  J9_id,  J10_id, J11_id, J12_id, J13_id, J14_id,   //右アーム + 右グリッパー
  J15_id, J16_id,                                           //首
  J17_id, J18_id                                            //車輪
};
const uint8_t dxlCnt = sizeof(dxlIds) / sizeof(dxlIds[0]);
static_assert(sizeof(dxlIds) / sizeof(dxlIds[0]) == Jnum, "dxlIds[] must list all joints J1..Jnum in order");
static_assert(JnumPos + JnumWheel == Jnum, "position + wheel joints must equal Jnum");

// 関節指令（J番号順）。J1～J16は位置[raw]、J17～J18は degreeToRaw(速度[deg/s]) を格納する。
int32_t allDegGoals[dxlCnt] = {0};
int32_t positions_out[dxlCnt]= {0};

uint32_t profileVel = 300;       //位置制御関節のProfile Velocity
uint32_t profileAcc = 50;        //位置制御関節のProfile Acceleration
uint32_t profileAccWheel = 20;   //車輪のProfile Acceleration（仮値：要実機確認）

// 関節ごとの Homing Offset 設定値（位置制御関節 J1～J16 のみ使用、[0] は未使用）
static const float kOffsetDxlAng[Jnum_Pos_F + 1] = {0,
  OffsetDxlAng_J1,  OffsetDxlAng_J2,  OffsetDxlAng_J3,  OffsetDxlAng_J4,  OffsetDxlAng_J5,  OffsetDxlAng_J6,
  OffsetDxlAng_J7,  OffsetDxlAng_J8,  OffsetDxlAng_J9,  OffsetDxlAng_J10, OffsetDxlAng_J11, OffsetDxlAng_J12,
  OffsetDxlAng_J13, OffsetDxlAng_J14, OffsetDxlAng_J15, OffsetDxlAng_J16};
static const float kInitAng[Jnum_Pos_F + 1] = {0,
  InitAng_J1,  InitAng_J2,  InitAng_J3,  InitAng_J4,  InitAng_J5,  InitAng_J6,
  InitAng_J7,  InitAng_J8,  InitAng_J9,  InitAng_J10, InitAng_J11, InitAng_J12,
  InitAng_J13, InitAng_J14, InitAng_J15, InitAng_J16};

// 関節ごとの通信線（ヘッダの Jn_bus、[0] は未使用）
static const uint8_t kBus[Jnum + 1] = {0,
  J1_bus,  J2_bus,  J3_bus,  J4_bus,  J5_bus,  J6_bus,  J7_bus,  J8_bus,  J9_bus,
  J10_bus, J11_bus, J12_bus, J13_bus, J14_bus, J15_bus, J16_bus, J17_bus, J18_bus};

// 接続されている関節のリスト（未接続のIDを含めると Sync Read が失敗するため、接続済みだけを読み書きする）
// 読み取り用のIDは通信線（ヘッダの Jn_bus）ごとに分ける（別の系統を1回の Sync Read に混ぜると失敗するため）。
static uint8_t connBusIds[BUS_COUNT][Jnum];   // 通信線ごとの接続関節のID
static uint8_t connBusCnt[BUS_COUNT] = {0};
static uint8_t connCnt = 0;                   // 全接続関節数
static uint8_t connPosJn[JnumPos];       // 接続済みの位置制御関節（J番号）
static uint8_t connPosCnt = 0;
static uint8_t connWheelJn[JnumWheel];   // 接続済みの車輪（J番号）
static uint8_t connWheelCnt = 0;

static void rb_setJoint(uint8_t jn, uint8_t id, int8_t dir, uint8_t opMode){
  J[jn].jn     = jn;
  J[jn].id     = id;
  J[jn].dir    = dir;
  J[jn].opMode = opMode;
  J[jn].revMotor = dir;        // 位置制御関節は初期化時にモーターの Drive Mode から読み直す
  J[jn].turnRaw  = 0;
  J[jn].ang.init = 0;          // 車輪は 0 のまま
  J[jn].connected = false;
  J[jn].posValid  = false;
}

// モーターの Present Position [raw] → 関節角度 [deg]（1回転ずれの補正のみ。InitAng は Homing Offset に含まれる）。車輪は rawToDegree と同じ。
static double rb_motorRawToJointDeg(uint8_t jn, int32_t raw) {
  return rawToDegree(raw + J[jn].turnRaw);
}

// 関節角度 [deg] → モーターの Goal Position [raw]（rb_motorRawToJointDeg の逆変換）
int32_t rb_jointDegToMotorRaw(uint8_t jn, float deg) {
  return degreeToRaw(deg) - J[jn].turnRaw;
}

// モーターの Drive Mode bit0（Reverse）を rev（1:Normal, -1:Reverse）にする。
// Drive Mode は EEPROM のため、Torque OFF にしてから、値が違うときだけ書き込む。成功したら true。
static bool rb_writeMotorReverse(uint8_t jn, int8_t rev) {
  const uint8_t id = J[jn].id;
  uint8_t mode = 0, err = 0;
  if (packetHandler->write1ByteTxRx(portHandler, id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE, &err) != COMM_SUCCESS || err != 0) return false;
  if (packetHandler->read1ByteTxRx(portHandler, id, ADDR_DRIVE_MODE, &mode, &err) != COMM_SUCCESS || err != 0) return false;
  const uint8_t newMode = (rev == -1) ? (uint8_t)(mode | 0x01) : (uint8_t)(mode & ~0x01);
  if (newMode == mode) return true;
  if (packetHandler->write1ByteTxRx(portHandler, id, ADDR_DRIVE_MODE, newMode, &err) != COMM_SUCCESS || err != 0) return false;
  Serial.print("J"); Serial.print(jn); Serial.print(" (ID "); Serial.print(id);
  Serial.print("): Drive Mode reverse -> "); Serial.println(rev == -1 ? "Reverse" : "Normal");
  return true;
}

// モーターの Drive Mode bit0（Reverse）を読む。1:Normal, -1:Reverse, 0:読み取れない
static int8_t rb_readMotorReverse(uint8_t id) {
  uint8_t mode = 0, err = 0;
  if (packetHandler->read1ByteTxRx(portHandler, id, ADDR_DRIVE_MODE, &mode, &err) != COMM_SUCCESS || err != 0) return 0;
  return (mode & 0x01) ? -1 : 1;
}

void rb_setupParameter(){
  //左アーム
  rb_setJoint(J1,  J1_id,  ReverseMode_J1,  OPMODE_EXT_POSITION);
  rb_setJoint(J2,  J2_id,  ReverseMode_J2,  OPMODE_EXT_POSITION);
  rb_setJoint(J3,  J3_id,  ReverseMode_J3,  OPMODE_EXT_POSITION);
  rb_setJoint(J4,  J4_id,  ReverseMode_J4,  OPMODE_EXT_POSITION);
  rb_setJoint(J5,  J5_id,  ReverseMode_J5,  OPMODE_EXT_POSITION);
  rb_setJoint(J6,  J6_id,  ReverseMode_J6,  OPMODE_EXT_POSITION);
  //左グリッパー
  rb_setJoint(J7,  J7_id,  ReverseMode_J7,  OPMODE_EXT_POSITION);
  //右アーム
  rb_setJoint(J8,  J8_id,  ReverseMode_J8,  OPMODE_EXT_POSITION);
  rb_setJoint(J9,  J9_id,  ReverseMode_J9,  OPMODE_EXT_POSITION);
  rb_setJoint(J10, J10_id, ReverseMode_J10, OPMODE_EXT_POSITION);
  rb_setJoint(J11, J11_id, ReverseMode_J11, OPMODE_EXT_POSITION);
  rb_setJoint(J12, J12_id, ReverseMode_J12, OPMODE_EXT_POSITION);
  rb_setJoint(J13, J13_id, ReverseMode_J13, OPMODE_EXT_POSITION);
  //右グリッパー
  rb_setJoint(J14, J14_id, ReverseMode_J14, OPMODE_EXT_POSITION);
  //首
  rb_setJoint(J15, J15_id, ReverseMode_J15, OPMODE_EXT_POSITION);
  rb_setJoint(J16, J16_id, ReverseMode_J16, OPMODE_EXT_POSITION);
  //車輪
  rb_setJoint(J17, J17_id, ReverseMode_J17, OPMODE_VELOCITY);
  rb_setJoint(J18, J18_id, ReverseMode_J18, OPMODE_VELOCITY);
}


// その関節のモジュールが搭載設定（dxlrobot_v1_0_5.h の USE_xxx）で有効か
bool rb_jointInstalled(uint8_t jn) {
  if (jn >= J1  && jn <= J6)  return USE_LEFT_ARM;
  if (jn == J7  || jn == J14) return USE_GRIPPER;
  if (jn >= J8  && jn <= J13) return USE_RIGHT_ARM;
  if (jn >= J15 && jn <= J16) return USE_HEAD;
  if (jn >= J17 && jn <= J18) return USE_MOBILE_BASE;
  return false;
}

// 起動時の応答確認・初期化の再試行（一時的な通信エラーで「未接続」扱いにしないため）
static const uint8_t  DETECT_RETRY          = 10;   // 応答確認の試行回数
static const uint16_t DETECT_RETRY_DELAY_MS = 30;   // 応答確認の再試行間隔
static const uint8_t  INIT_RETRY            = 3;    // 初期化の試行回数

// 関節が接続されているか（現在位置が読めるか）を確認する。
// 応答あり：700 Hz 短音、応答なし：100 Hz 長音（recognitionDynamixel と同じ音）
static bool rb_detectJoint(uint8_t jn) {
  for (uint8_t i = 0; i < DETECT_RETRY; i++) {
    int32_t raw = 0;
    if (readRawPosition(J[jn].id, &raw)) {
      Serial.print("ID "); Serial.print(J[jn].id); Serial.println(" found.");
      tone(BDPIN_BUZZER, 700, 150); delay(200);
      return true;
    }
    delay(DETECT_RETRY_DELAY_MS);
  }
  Serial.print("ID "); Serial.print(J[jn].id); Serial.println(" not found.");
  tone(BDPIN_BUZZER, 100, 500); delay(600);
  return false;
}

uint8_t rb_setupDynamixelArm(){

  //ジョイントセットアップ
  rb_setupParameter();

  //※dynamixel必ず初期化
  dynamixelInitialize();

  //--- 接続されている関節だけを初期化する。未接続・初期化失敗の関節は読み書きしない。
  //    J1～J16：Extended Position Control (Mode 4) + Homing Offset
  //    J17～J18（車輪）：Velocity Control (Mode 1)
  connCnt = connPosCnt = connWheelCnt = 0;
  for (uint8_t b = 0; b < BUS_COUNT; b++) connBusCnt[b] = 0;
  for (uint8_t jn = Jnum_S; jn <= Jnum_F; jn++) {
    J[jn].connected = false;
    J[jn].posValid  = false;

    if (!rb_jointInstalled(jn)) continue;   //搭載しないモジュールは応答確認もしない（警告音なし）
    if (!rb_detectJoint(jn)) continue;

    bool ok = false;
    for (uint8_t t = 0; t < INIT_RETRY && !ok; t++) {
      if (t > 0) delay(DETECT_RETRY_DELAY_MS);
      if (J[jn].opMode == OPMODE_VELOCITY) {
        ok = rb_setVelocityMode(jn, profileAccWheel);
      } else {
        ok = rb_setExtendedPositonModeWithHomingOffset(jn, profileAcc, profileVel, kOffsetDxlAng[jn], kInitAng[jn]);
      }
    }
    delay(10);

    if (!ok) {
      torqueOFF(J[jn].id);
      Serial.print("J"); Serial.print(jn); Serial.print(" (ID "); Serial.print(J[jn].id);
      Serial.println(") initialization failed -> not used (torque OFF)");
      tone(BDPIN_BUZZER, 100, 500); delay(600);
      continue;
    }

    J[jn].connected = true;
    connCnt++;
    const uint8_t bus = (kBus[jn] < BUS_COUNT) ? kBus[jn] : BUS_RS485;
    connBusIds[bus][connBusCnt[bus]++] = J[jn].id;
    if (J[jn].opMode == OPMODE_VELOCITY) connWheelJn[connWheelCnt++] = jn;
    else                                 connPosJn[connPosCnt++] = jn;
  }

  if (connCnt == 0) {
    Serial.println("Dynamixel initialization failed: no joint is connected.");

    // 初期化失敗警告：通常の通知音と区別できる低音を3回鳴らす。
    for (uint8_t i = 0; i < 3; i++) {
      tone(BDPIN_BUZZER, 200, 400);
      delay(600);
    }

    while (1) delay(1000);
  }

  // 安全のため、接続されている車輪は速度0で停止させておく。
  if (connWheelCnt > 0) {
    uint8_t ids[JnumWheel];
    int32_t wheelStop[JnumWheel] = {0};
    for (uint8_t i = 0; i < connWheelCnt; i++) ids[i] = J[connWheelJn[i]].id;
    if (!writeSyncGoalVelocityCount(ids, connWheelCnt, wheelStop)) {
      Serial.println("Failed to stop wheels");
    }
  }

  // Homing Offsetによる初期関節角度の設定後に、関節座標系の可動範囲を設定する。
  rb_setJointAngleLimit(J1,  MinAng_J1,  MaxAng_J1);
  rb_setJointAngleLimit(J2,  MinAng_J2,  MaxAng_J2);
  rb_setJointAngleLimit(J3,  MinAng_J3,  MaxAng_J3);
  rb_setJointAngleLimit(J4,  MinAng_J4,  MaxAng_J4);
  rb_setJointAngleLimit(J5,  MinAng_J5,  MaxAng_J5);
  rb_setJointAngleLimit(J6,  MinAng_J6,  MaxAng_J6);
  rb_setJointAngleLimit(J7,  MinAng_J7,  MaxAng_J7);
  rb_setJointAngleLimit(J8,  MinAng_J8,  MaxAng_J8);
  rb_setJointAngleLimit(J9,  MinAng_J9,  MaxAng_J9);
  rb_setJointAngleLimit(J10, MinAng_J10, MaxAng_J10);
  rb_setJointAngleLimit(J11, MinAng_J11, MaxAng_J11);
  rb_setJointAngleLimit(J12, MinAng_J12, MaxAng_J12);
  rb_setJointAngleLimit(J13, MinAng_J13, MaxAng_J13);
  rb_setJointAngleLimit(J14, MinAng_J14, MaxAng_J14);
  rb_setJointAngleLimit(J15, MinAng_J15, MaxAng_J15);
  rb_setJointAngleLimit(J16, MinAng_J16, MaxAng_J16);

  // 初期化直後の DXL 角度が1回転ずれていないか確認し、ずれていればソフトウェアで補正する。
  rb_unwrapJointTurns();

  // 車輪の速度指令範囲を設定する。
  rb_setJointVelocityLimit(J17, MinVel_J17, MaxVel_J17);
  rb_setJointVelocityLimit(J18, MinVel_J18, MaxVel_J18);

  Serial.println("Initilizing Finish");

  if (!rb_updateAllJointPositions()) {
    Serial.println("Initial joint position read failed");
  }

  for(uint8_t i=Jnum_S;i<(Jnum_F+1);i++){
    if (J[i].connected) setTimeBasedProfile(J[i].id , 0 );
  }

  for(uint8_t i=Jnum_S;i<(Jnum_F+1);i++){
   Serial.print("J"); Serial.print(i);
   Serial.print("(ID "); Serial.print(J[i].id); Serial.print(") ");
   if (!rb_jointInstalled(i)) { Serial.println("not installed (USE_xxx = 0)"); continue; }
   if (!J[i].connected) { Serial.println("not connected"); continue; }
   Serial.print("posraw.n: "); Serial.print(J[i].posraw.n);
   Serial.print(" ang.n: ");Serial.print(J[i].ang.n);
   Serial.print(" th.n: ");Serial.println(J[i].th.n);
   }

  // 接続数 / 搭載設定で有効な関節数
  uint8_t instCnt = 0;
  for (uint8_t jn = Jnum_S; jn <= Jnum_F; jn++) if (rb_jointInstalled(jn)) instCnt++;
  Serial.print("Connected joints: "); Serial.print(connCnt);
  Serial.print(" / "); Serial.println(instCnt);

  return connCnt;
}

////////////////////
// allDegGoals[] の指令を送信する。
//   J1～J16 : 位置指令 [raw]。関節角度範囲に制限してSync Write(Goal Position)。
//   J17～J18: degreeToRaw(速度[deg/s]) として受け取り、速度範囲に制限してSync Write(Goal Velocity)。
void rb_allDriveGoalAngle(){
    // 接続されている位置制御関節だけに、送信直前に関節角度範囲へ制限して送る。
    if (connPosCnt > 0) {
      uint8_t ids[JnumPos];
      int32_t goals[JnumPos];
      for (uint8_t i = 0; i < connPosCnt; i++) {
        const uint8_t jn = connPosJn[i];
        float target_angle = rb_limitJointAngle(jn, rawToDegree(allDegGoals[jn - 1]));   // 関節角度 [deg]
        allDegGoals[jn - 1] = degreeToRaw(target_angle);
        ids[i]   = J[jn].id;
        goals[i] = rb_jointDegToMotorRaw(jn, target_angle);   // モーターの Goal Position（1回転補正を反映）
      }
      if (!writeSyncGoalPositionsCount(ids, connPosCnt, goals)) {
       Serial.println("Failed to write goal positions");
      }
    }

    // 接続されている車輪だけに、速度指令 [deg/s] を速度範囲へ制限して送る。
    if (connWheelCnt > 0) {
      uint8_t ids[JnumWheel];
      int32_t wheelVelGoals[JnumWheel];
      for (uint8_t i = 0; i < connWheelCnt; i++) {
        const uint8_t jn = connWheelJn[i];
        float target_vel = rb_limitJointVelocity(jn, rawToDegree(allDegGoals[jn - 1]));
        J[jn].dang.g = target_vel;
        ids[i] = J[jn].id;
        wheelVelGoals[i] = J[jn].dir * velocityDegPerSecToRaw(target_vel);
      }
      if (!writeSyncGoalVelocityCount(ids, connWheelCnt, wheelVelGoals)) {
       Serial.println("Failed to write wheel goal velocities");
      }
    }
}

//---   Homing Offset設定込みのExtendedPositionMode設定
//   回転方向：ヘッダの ReverseMode_Jn をモーターの Drive Mode に書き込んでから設定する（v1_0_3）。
//   HomingOffset = OffsetDxlAng + InitAng（v1_0_5）。初期姿勢で読める DXL 角度（Homing Offset = 0）を P0 とすると、
//   Homing Offset 適用後、初期姿勢で DXL の角度が 0 になるように設定する：
//     OffsetDxlAng = -P0 にすると、初期姿勢で関節角度（= Homing 後の DXL 角度）が InitAng になる。
//   関節角度は Homing Offset 適用後の DXL 角度（rb_motorRawToJointDeg、1回転ずれの補正のみ）。
//   ※初期化の最後に Goal Position = Present Position で Torque ON するため、その場で姿勢を保持する。
bool rb_setExtendedPositonModeWithHomingOffset(uint8_t jn, uint32_t accProfile, uint32_t velProfile, float OffsetDxlAng, float InitAng){
    // ヘッダの ReverseMode_Jn をモーターの Drive Mode に書き込む（違うときだけ）。失敗したら初期化失敗として扱う。
    if (!rb_writeMotorReverse(jn, J[jn].dir)) return false;
    const int8_t rev = rb_readMotorReverse(J[jn].id);
    J[jn].revMotor = (rev != 0) ? rev : J[jn].dir;
    J[jn].ang.init = InitAng;
    J[jn].turnRaw  = 0;
    J[jn].dxlHomingoffset = degreeToRaw(OffsetDxlAng) + degreeToRaw(InitAng);   // HomingOffset = OffsetDxlAng + InitAng

    return configureExtendedPositionModeWithHomingOffsetSafe(
        J[jn].id, accProfile, velProfile, J[jn].dxlHomingoffset);
}

// 初期化直後の DXL 角度が1回転（4096）ずれている場合に、ソフトウェアで補正する（J[jn].turnRaw）。
//   関節角度が可動範囲の中心（MinAng と MaxAng の中央。未設定なら InitAng）から ±180° に入るように、
//   4096 の倍数を選ぶ。電源投入時に関節が可動範囲内にあることが前提（可動範囲は 360° 未満）。車輪は対象外。
static void rb_unwrapJointTurns() {
  for (uint8_t jn = Jnum_Pos_S; jn <= Jnum_Pos_F; jn++) {
    if (!J[jn].connected) continue;
    int32_t raw = 0;
    if (!readRawPosition(J[jn].id, &raw)) continue;
    const double center = (J[jn].ang.lim_max > J[jn].ang.lim_min)
                            ? (J[jn].ang.lim_min + J[jn].ang.lim_max) / 2.0 : J[jn].ang.init;
    const int32_t centerRaw = degreeToRaw(center);   // 中心に相当する DXL 角度 [raw]（= 関節角度）
    const int32_t k = (int32_t)lround((double)(centerRaw - raw) / 4096.0);
    J[jn].turnRaw = k * 4096;
    if (k != 0) {
      Serial.print("J"); Serial.print(jn); Serial.print(" (ID "); Serial.print(J[jn].id);
      Serial.print("): DXL angle "); Serial.print(rawToDegree(raw));
      Serial.print(" deg -> corrected by "); Serial.print(k * 360); Serial.println(" deg");
    }
  }
}

//---   VelocityMode設定（車輪用）
bool rb_setVelocityMode(uint8_t jn, uint32_t accProfile){
    return configureVelocityMode(J[jn].id, accProfile);
}

bool rb_setJointAngleLimit(uint8_t jn, float min_angle, float max_angle) {
  if (jn < 1 || jn > Jnum || min_angle > max_angle) {
    Serial.print("Invalid joint angle limit: J");
    Serial.println(jn);
    return false;
  }

  J[jn].ang.lim_min = min_angle;
  J[jn].ang.lim_max = max_angle;
  return true;
}

float rb_limitJointAngle(uint8_t jn, float target_angle) {
  if (jn < 1 || jn > Jnum) return target_angle;
  if (target_angle < J[jn].ang.lim_min) return J[jn].ang.lim_min;
  if (target_angle > J[jn].ang.lim_max) return J[jn].ang.lim_max;
  return target_angle;
}

bool rb_setJointVelocityLimit(uint8_t jn, float min_vel, float max_vel) {
  if (jn < 1 || jn > Jnum || min_vel > max_vel) {
    Serial.print("Invalid joint velocity limit: J");
    Serial.println(jn);
    return false;
  }

  J[jn].dang.lim_min = min_vel;
  J[jn].dang.lim_max = max_vel;
  return true;
}

float rb_limitJointVelocity(uint8_t jn, float target_vel) {
  if (jn < 1 || jn > Jnum) return 0.0;   //範囲外の関節には速度指令を出さない
  if (target_vel < J[jn].dang.lim_min) return J[jn].dang.lim_min;
  if (target_vel > J[jn].dang.lim_max) return J[jn].dang.lim_max;
  return target_vel;
}

//------------- Interface
// ids[] の各IDに対応する関節（J[].id が一致する関節）を更新する。
// 読めた軸だけ更新し（失敗軸は直前値を保持）、各軸の posValid を設定する。
bool rb_calSyncPositions(const uint8_t* ids, uint8_t id_count){
  if (id_count == 0) return false;

  int32_t positions[id_count];
  bool available[id_count];

  bool all_available = readSyncPositionsPartial(ids, id_count, positions, available);

  for (uint8_t i = 0; i < id_count; i++){
   for (uint8_t jn = Jnum_S; jn <= Jnum_F; jn++) {
    if (J[jn].id != ids[i]) continue;
    J[jn].posValid = available[i];
    if (available[i]) {
     J[jn].posraw.n = positions[i] + J[jn].turnRaw;   // 1回転ずれを補正した DXL 角度 [raw]（車輪は補正なし）
     J[jn].ang.n = rb_motorRawToJointDeg(jn, positions[i]);
     J[jn].th.n = J[jn].ang.n*Deg2Rad;
    }
    break;
   }
  }
  return all_available;
}

// 接続されている関節だけを読む（未接続のIDを含めると Sync Read 全体が失敗するため）。
// Sync Read は通信線（ヘッダの Jn_bus：腕 RS-485 / TTL / 車輪 RS-485）ごとに分けて行う。すべて読めたら true。
bool rb_updateAllJointPositions() {
  if (connCnt == 0) return false;
  bool ok = true;
  for (uint8_t b = 0; b < BUS_COUNT; b++) {
    if (connBusCnt[b] > 0) ok = rb_calSyncPositions(connBusIds[b], connBusCnt[b]) && ok;
  }
  return ok;
}

bool rb_modulePositionsValid(uint8_t jn_s, uint8_t jn_f) {
  for (uint8_t jn = jn_s; jn <= jn_f; jn++) {
    if (!J[jn].posValid) return false;
  }
  return true;
}

bool rb_moduleConnected(uint8_t jn_s, uint8_t jn_f) {
  for (uint8_t jn = jn_s; jn <= jn_f; jn++) {
    if (!J[jn].connected) return false;
  }
  return true;
}

uint8_t rb_connectedCount() {
  return connCnt;
}


// ids[] は J1 から連番で並んでいること（ids[i] → J[i+1]）
void rb_calBulkPosVelCur(const uint8_t* ids, uint8_t id_count){

  int32_t positions[id_count],velocities[id_count];
  int16_t currents[id_count];

  readBulkPosVelCur(ids, id_count, positions, velocities, currents);

  for (uint8_t i = 0; i < id_count; i++){
   J[i+1].posraw.n = positions[i] + J[i+1].turnRaw;
   J[i+1].ang.n = rb_motorRawToJointDeg(i + 1, positions[i]);
   J[i+1].th.n = J[i+1].ang.n*Deg2Rad;
   J[i+1].velraw.n = velocities[i];
   J[i+1].dang.n = rawToVelocityDegPerSec(velocities[i]);
   J[i+1].dth.n = J[i+1].dang.n*Deg2Rad;
   J[i+1].curraw.n = currents[i];
   J[i+1].curmA.n = rawToCurrentMilliAmp(currents[i]);
  }
}


// 引数 jn は関節番号。通信には J[jn].id を使う。
void rb_moveToGoalJointAngleWithPause(uint8_t jn, float degree, float ang_thres ){

  J[jn].ang.g = rb_limitJointAngle(jn, degree);

  moveRawPosition(J[jn].id, rb_jointDegToMotorRaw(jn, J[jn].ang.g));

  while(fabs(J[jn].ang.g-J[jn].ang.n) > ang_thres){
      rb_calOneJointAngle(jn);    //DXLパルスから現在角度取得
    }
    #ifdef __TONE_ON
    tone(BDPIN_BUZZER, 700, 150);
   #endif

}

void rb_moveToGoalJointAngle(uint8_t jn, float degree){

  J[jn].ang.g = rb_limitJointAngle(jn, degree);

  moveRawPosition(J[jn].id, rb_jointDegToMotorRaw(jn, J[jn].ang.g));

    #ifdef __TONE_ON
    tone(BDPIN_BUZZER, 700, 150);
   #endif

}


void rb_moveGoalJointAngVel(uint8_t jn, float angVel){

  // 速度範囲は車輪（Velocity Mode）にのみ設定しているため、車輪のみ制限する。
  J[jn].dang.g = (J[jn].opMode == OPMODE_VELOCITY) ? rb_limitJointVelocity(jn, angVel) : angVel;

  moveRawAngVel(J[jn].id, J[jn].dir * velocityDegPerSecToRaw(J[jn].dang.g));

    #ifdef __TONE_ON
    tone(BDPIN_BUZZER, 700, 150);
   #endif

}

void rb_moveGoalCurrent_mA(uint8_t jn, float current_mA){

  J[jn].curmA.g = current_mA;

  moveRawCurrent(J[jn].id, currentMilliAmpToRaw(J[jn].curmA.g));

    #ifdef __TONE_ON
    tone(BDPIN_BUZZER, 700, 150);
   #endif

}


bool rb_calOneJointAngle(uint8_t jn) {
  int32_t value = 0;

  if (!readRawPosition(J[jn].id, &value)) return false;

  J[jn].posraw.n = value + J[jn].turnRaw;
  J[jn].ang.n = rb_motorRawToJointDeg(jn, value);
  J[jn].th.n = J[jn].ang.n*Deg2Rad;
 // Serial.print(J[jn].ang.n);   Serial.print("ang.g"); Serial.println(J[jn].ang.g);
  return true;
}
