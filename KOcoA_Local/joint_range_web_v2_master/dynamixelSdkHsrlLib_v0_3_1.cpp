/*
 * dynamixelSdkHsrlLib  Dynamixel SDK ラッパー
 *
 * ---- 変更履歴 ----
 * v0_3_1 (2026-11-05)
 *   - writeSyncGoalCurrentCount(): 配列範囲外書き込みを修正。
 *       Goal Current は2バイト（LEN_CURRENT=2）だが、param[LEN_CURRENT] に4バイト
 *       （param[0]～param[3]）を書き込んでおりスタックを破壊していた。
 *       下位2バイト（param[0], param[1]）のみ書き込むよう変更。
 *       ※本関数は現在どこからも呼ばれておらず、ヘッダにも宣言がないため、既存動作への影響はない。
 *   - ファイル名を v0_3_0 → v0_3_1 に変更。
 *   - Master版 v0_3_0 の機能を統合し、Master / Slave / 計測プログラムで同一ファイルを使えるようにした。
 *       - configureExtendedPositionModeWithHomingOffsetSafe(): 引数 enable_torque_after_init を追加
 *         （省略時 true = 従来どおり最後にTorque ON。false ならTorque OFFのまま）。
 *       - readSyncPositionsPartial() を追加（取得できた軸だけ更新し、軸ごとの取得可否を返す）。
 *     ※Slave版の readRawPosition()（通信エラー時に false を返す）を採用。
 * v0_3_0
 *   - 変更前のベースバージョン。
 */
#include <DynamixelSDK.h>
#include "dynamixelSdkHsrlLib_v0_3_1.h"

using namespace dynamixel;        //dynamixel classを利用
// ハンドラ
PortHandler *portHandler;
PacketHandler *packetHandler;

//communication error 処理用
int dxl_comm_result;    
uint8_t dxl_error;
  
void dynamixelInitialize(){

  // ハンドラ初期化
  portHandler = PortHandler::getPortHandler(DEVICENAME);  // "" でOpenCR自動認識
  packetHandler = PacketHandler::getPacketHandler(PROTOCOL_VERSION);

  // 通信初期化
  if (!portHandler->openPort()) {
    Serial.println("Failed to open port");
    while (1);
  }

  if (!portHandler->setBaudRate(BAUDRATE)) {
    Serial.println("Failed to set baudrate");
    while (1);
  }

}

void recognitionDynamixel(uint8_t id){
  
    Serial.println("Starting Ping...");
    uint16_t model_number = 0;

    int dxl_comm_result = packetHandler->ping(portHandler, id, &model_number, &dxl_error);

    if (dxl_comm_result == COMM_SUCCESS) {
      Serial.print("ID "); Serial.print(id); Serial.print(" found. Model Number: "); Serial.println(model_number);
      tone(BDPIN_BUZZER, 700, 150); 
    } else {
      Serial.print("ID "); Serial.print(id); Serial.println(" not found.");  tone(BDPIN_BUZZER, 100, 500);
    }
    delay(500);  
}


//-------------Torque ON/OFF
bool torqueON(uint8_t id){
    // トルクON
   dxl_comm_result = packetHandler->write1ByteTxRx(portHandler, id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE, &dxl_error);
   if (dxl_comm_result != COMM_SUCCESS) return false;
   return dxl_error == 0;
}

bool torqueOFF(uint8_t id){
    //トルクOFF
   dxl_comm_result = packetHandler->write1ByteTxRx(portHandler, id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE, &dxl_error);
   if (dxl_comm_result != COMM_SUCCESS) return false;
   return dxl_error == 0;
}

//------ Mode設定
bool setOperatingModeOnly(uint8_t id, uint8_t  mode) {
  // トルクOFF
  dxl_comm_result = packetHandler->write1ByteTxRx(portHandler, id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE, &dxl_error);
  if (dxl_comm_result != COMM_SUCCESS) return false;

  // モード設定
  dxl_comm_result = packetHandler->write1ByteTxRx(portHandler, id, ADDR_OPERATING_MODE, mode, &dxl_error);
  if (dxl_comm_result != COMM_SUCCESS){Serial.println("Failed to set mode."); return false;}

  Serial.print("Secceed to set mode:"); Serial.println(mode);  tone(BDPIN_BUZZER, 500, 150); 
  delay(500);  
  return true;
}

bool configureCurrentMode(uint8_t id, uint16_t goal_current, uint16_t current_limit) {
  
  if (!setOperatingModeOnly(id, 0)) return false;
  packetHandler->write2ByteTxRx(portHandler, id, ADDR_CURRENT_LIMIT, current_limit, nullptr);
  packetHandler->write2ByteTxRx(portHandler, id, ADDR_GOAL_CURRENT, goal_current, nullptr);
  packetHandler->write1ByteTxRx(portHandler, id, ADDR_TORQUE_ENABLE, 1, nullptr);
  dxl_comm_result = packetHandler->write1ByteTxRx(portHandler, id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE, &dxl_error);
  if (dxl_comm_result != COMM_SUCCESS) return false;
  return true;
}

bool configureVelocityMode(uint8_t id, uint32_t accel) {
  if (!setOperatingModeOnly(id, 1)) return false;
  packetHandler->write4ByteTxRx(portHandler, id, ADDR_PROFILE_ACCELERATION, accel, nullptr);
  packetHandler->write1ByteTxRx(portHandler, id, ADDR_TORQUE_ENABLE, 1, nullptr);
  dxl_comm_result = packetHandler->write1ByteTxRx(portHandler, id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE, &dxl_error);
  if (dxl_comm_result != COMM_SUCCESS) return false;
  return true;
}

bool configurePositionMode(uint8_t id, uint32_t accel, uint32_t velocity) {
  if (!setOperatingModeOnly(id, 3)) return false;
  packetHandler->write4ByteTxRx(portHandler, id, ADDR_PROFILE_ACCELERATION, accel, nullptr);
  packetHandler->write4ByteTxRx(portHandler, id, ADDR_PROFILE_VELOCITY, velocity, nullptr);
  packetHandler->write1ByteTxRx(portHandler, id, ADDR_TORQUE_ENABLE, 1, nullptr);
  dxl_comm_result = packetHandler->write1ByteTxRx(portHandler, id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE, &dxl_error);
  if (dxl_comm_result != COMM_SUCCESS) return false;
  return true;
}

bool configureExtendedPositionMode(uint8_t id, uint32_t accel, uint32_t velocity) {
  if (!setOperatingModeOnly(id, 4)) return false;
  packetHandler->write4ByteTxRx(portHandler, id, ADDR_PROFILE_ACCELERATION, accel, nullptr);
  packetHandler->write4ByteTxRx(portHandler, id, ADDR_PROFILE_VELOCITY, velocity, nullptr);
  packetHandler->write1ByteTxRx(portHandler, id, ADDR_TORQUE_ENABLE, 1, nullptr);
  dxl_comm_result = packetHandler->write1ByteTxRx(portHandler, id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE, &dxl_error);
  if (dxl_comm_result != COMM_SUCCESS) return false;
  return true;
}

// Extended Position ModeとHoming Offsetを安全に初期化する。
// 初期化中はTorque OFFを維持し、現在位置をGoal Positionへ同期してからTorque ONする。
// 途中で失敗した場合はTorque OFFのまま終了する。
bool configureExtendedPositionModeWithHomingOffsetSafe(
    uint8_t id, uint32_t accel, uint32_t velocity, int32_t homing_offset,
    bool enable_torque_after_init) {
  uint8_t local_error = 0;
  uint32_t present_position = 0;
  int result;

  // 1. Torque OFF
  result = packetHandler->write1ByteTxRx(
      portHandler, id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE, &local_error);
  if (result != COMM_SUCCESS || local_error != 0) {
    Serial.print("Torque OFF failed for ID "); Serial.println(id);
    return false;
  }

  // 2. 古いHoming Offsetを解除
  local_error = 0;
  result = packetHandler->write4ByteTxRx(
      portHandler, id, ADDR_HOMING_OFFSET, 0, &local_error);
  if (result != COMM_SUCCESS || local_error != 0) {
    Serial.print("Homing Offset reset failed for ID "); Serial.println(id);
    return false;
  }

  // 3. Torque OFFのままExtended Position Modeへ変更
  local_error = 0;
  result = packetHandler->write1ByteTxRx(
      portHandler, id, ADDR_OPERATING_MODE, 4, &local_error);
  if (result != COMM_SUCCESS || local_error != 0) {
    Serial.print("Operating Mode setting failed for ID "); Serial.println(id);
    return false;
  }

  // 4. Profile設定
  local_error = 0;
  result = packetHandler->write4ByteTxRx(
      portHandler, id, ADDR_PROFILE_ACCELERATION, accel, &local_error);
  if (result != COMM_SUCCESS || local_error != 0) {
    Serial.print("Profile Acceleration setting failed for ID "); Serial.println(id);
    return false;
  }

  local_error = 0;
  result = packetHandler->write4ByteTxRx(
      portHandler, id, ADDR_PROFILE_VELOCITY, velocity, &local_error);
  if (result != COMM_SUCCESS || local_error != 0) {
    Serial.print("Profile Velocity setting failed for ID "); Serial.println(id);
    return false;
  }

  // 5. 新しいHoming Offsetを設定
  local_error = 0;
  result = packetHandler->write4ByteTxRx(
      portHandler, id, ADDR_HOMING_OFFSET, (uint32_t)homing_offset, &local_error);
  if (result != COMM_SUCCESS || local_error != 0) {
    Serial.print("Homing Offset setting failed for ID "); Serial.println(id);
    return false;
  }

  // 6. Offset適用後の現在位置を取得し、Goal Positionへ同期
  local_error = 0;
  result = packetHandler->read4ByteTxRx(
      portHandler, id, ADDR_PRESENT_POSITION, &present_position, &local_error);
  if (result != COMM_SUCCESS || local_error != 0) {
    Serial.print("Present Position read failed for ID "); Serial.println(id);
    return false;
  }

  local_error = 0;
  result = packetHandler->write4ByteTxRx(
      portHandler, id, ADDR_GOAL_POSITION, present_position, &local_error);
  if (result != COMM_SUCCESS || local_error != 0) {
    Serial.print("Goal Position sync failed for ID "); Serial.println(id);
    return false;
  }

  // 7. Actuationが必要な場合だけ、Goal Position同期後に初めてTorque ON
  //    （Masterのように読み取り専用で使う場合は enable_torque_after_init=false でTorque OFFのまま）
  if (enable_torque_after_init) {
    local_error = 0;
    result = packetHandler->write1ByteTxRx(
        portHandler, id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE, &local_error);
    if (result != COMM_SUCCESS || local_error != 0) {
      Serial.print("Torque ON failed for ID "); Serial.println(id);
      return false;
    }
  }

  Serial.print("Safe initialization completed for ID ");
  Serial.print(id);
  Serial.print(", Present/Goal Position: ");
  Serial.println((int32_t)present_position);
  return true;
}

bool configureCurrentBasedPositionMode(uint8_t id, uint32_t accel, uint32_t velocity, uint16_t goal_current, uint16_t current_limit) {
  if (!setOperatingModeOnly(id, 5)) return false;
  packetHandler->write2ByteTxRx(portHandler, id, ADDR_CURRENT_LIMIT, current_limit, nullptr);
  packetHandler->write2ByteTxRx(portHandler, id, ADDR_GOAL_CURRENT, goal_current, nullptr);
  packetHandler->write4ByteTxRx(portHandler, id, ADDR_PROFILE_ACCELERATION, accel, nullptr);
  packetHandler->write4ByteTxRx(portHandler, id, ADDR_PROFILE_VELOCITY, velocity, nullptr);
  packetHandler->write1ByteTxRx(portHandler, id, ADDR_TORQUE_ENABLE, 1, nullptr); 
  dxl_comm_result = packetHandler->write1ByteTxRx(portHandler, id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE, &dxl_error);
  if (dxl_comm_result != COMM_SUCCESS) return false;
  return true;
}

//--set parameter
bool setReverse(uint8_t id, bool enable_reverse) {
  uint8_t dxl_error = 0;
  uint8_t mode;

  // Torque OFF
  packetHandler->write1ByteTxRx(portHandler, id, ADDR_TORQUE_ENABLE, 0, &dxl_error);
  // Drive Mode 読み取り
  packetHandler->read1ByteTxRx(portHandler, id, ADDR_DRIVE_MODE, &mode, &dxl_error);
  // Bit0 を書き換え
  mode = enable_reverse ? (mode | 0x01) : (mode & ~0x01);
  // Drive Mode 書き込み
  packetHandler->write1ByteTxRx(portHandler, id, ADDR_DRIVE_MODE, mode, &dxl_error);
 // Torque ON
  packetHandler->write1ByteTxRx(portHandler, id, ADDR_TORQUE_ENABLE, 1, &dxl_error);
  
  return true; // ※簡略化のため常に true

}

bool setTimeBasedProfile(uint8_t id, bool enable_time_based) {
  uint8_t dxl_error = 0;
  uint8_t mode;

  // Torque OFF
  packetHandler->write1ByteTxRx(portHandler, id, ADDR_TORQUE_ENABLE, 0, &dxl_error);
  // 現在の Drive Mode を読み込み
  packetHandler->read1ByteTxRx(portHandler, id, ADDR_DRIVE_MODE, &mode, &dxl_error);
  // Bit2 を設定：1 = Time-based, 0 = Velocity-based
  mode = enable_time_based ? (mode | 0x04) : (mode & ~0x04);
  // Drive Mode を書き込み
  packetHandler->write1ByteTxRx(portHandler, id, ADDR_DRIVE_MODE, mode, &dxl_error);
   // Torque ON
  packetHandler->write1ByteTxRx(portHandler, id, ADDR_TORQUE_ENABLE, 1, &dxl_error);
  
  return true;  // ※簡略化のため常に true
}

//--------ReadWrite HommingOffset----------------------------
bool readHomingOffset(uint8_t id, int32_t* offset_out) {
  uint8_t dxl_error = 0;
  uint32_t value = 0;
  int result = packetHandler->read4ByteTxRx(portHandler, id, ADDR_HOMING_OFFSET, &value, &dxl_error);

  if (result != COMM_SUCCESS) {
    Serial.print("Comm error (read): ");
    Serial.println(packetHandler->getTxRxResult(result));
    return false;
  }
  if (dxl_error != 0) {
    Serial.print("Dynamixel error (read): ");
    Serial.println(packetHandler->getRxPacketError(dxl_error));
    return false;
  }

  *offset_out = (int32_t)value;
  return true;
}

bool writeHomingOffset(uint8_t id, int32_t offset_value) {
  uint8_t dxl_error = 0;

  torqueOFF(id);
  int result = packetHandler->write4ByteTxRx(portHandler, id, ADDR_HOMING_OFFSET, offset_value, &dxl_error);

  if (result != COMM_SUCCESS) {
    Serial.print("Comm error (write): ");
    Serial.println(packetHandler->getTxRxResult(result));
    return false;
  }
  if (dxl_error != 0) {
    Serial.print("Dynamixel error (write): ");
    Serial.println(packetHandler->getRxPacketError(dxl_error));
    return false;
  }
  torqueON(id);

  return true;
}

bool readHomingOffsets(const uint8_t* ids, uint8_t id_count, int32_t* offsets_out) {
  for (uint8_t i = 0; i < id_count; i++) {
    uint8_t dxl_error = 0;
    uint32_t value = 0;

    int result = packetHandler->read4ByteTxRx(portHandler, ids[i], ADDR_HOMING_OFFSET, &value, &dxl_error);
    if (result != COMM_SUCCESS || dxl_error != 0) {
      Serial.print("Homing Offset read failed for ID "); Serial.println(ids[i]);
      return false;
    }

    offsets_out[i] = (int32_t)value;
  }

  return true;
}

bool writeHomingOffsets(const uint8_t* ids, uint8_t id_count, const int32_t* offsets) {
  for (uint8_t i = 0; i < id_count; i++) {
    uint8_t dxl_error = 0;

    // Torque OFF（必要）
    int result = packetHandler->write1ByteTxRx(portHandler, ids[i], ADDR_TORQUE_ENABLE, 0, &dxl_error);
    if (result != COMM_SUCCESS || dxl_error != 0) {
      Serial.print("Torque OFF failed for ID "); Serial.println(ids[i]);
      return false;
    }

    // Homing Offset 書き込み
    result = packetHandler->write4ByteTxRx(portHandler, ids[i], ADDR_HOMING_OFFSET, offsets[i], &dxl_error);
    if (result != COMM_SUCCESS || dxl_error != 0) {
      Serial.print("Homing Offset write failed for ID "); Serial.println(ids[i]);
      return false;
    }
    
     // Torque ON（必要）
     result = packetHandler->write1ByteTxRx(portHandler, ids[i], ADDR_TORQUE_ENABLE, 1, &dxl_error);
    if (result != COMM_SUCCESS || dxl_error != 0) {
      Serial.print("Torque ON failed for ID "); Serial.println(ids[i]);
      return false;
    }
  }  

  return true;
}


//-----------------------一つのdynamixelを動かす関数
void moveRawPosition(uint8_t id, int32_t rawPos) {    //position mode
  uint8_t dxl_error = 0;

  packetHandler->write4ByteTxRx(portHandler, id, ADDR_GOAL_POSITION, rawPos, &dxl_error);
}

void moveRawAngVel(uint8_t id, int32_t rawAngVel) {  //velocity mode
  uint8_t dxl_error = 0;

  packetHandler->write4ByteTxRx(portHandler, id, ADDR_GOAL_VELOCITY, rawAngVel, &dxl_error);
}


void moveRawCurrent(uint8_t id, int16_t rawCurrent) {  //velocity mode
  uint8_t dxl_error = 0;

  packetHandler->write4ByteTxRx(portHandler, id, ADDR_GOAL_CURRENT, rawCurrent, &dxl_error);
}


bool readRawPosition(uint8_t id, int32_t* rawpos) {
  if (rawpos == nullptr) return false;

  uint8_t dxl_error = 0;
  uint32_t value = 0;
  int result = packetHandler->read4ByteTxRx(portHandler, id, ADDR_PRESENT_POSITION, &value, &dxl_error);

  if (result != COMM_SUCCESS || dxl_error != 0) return false;
  *rawpos = (int32_t)value;
  return true;
}


//---------複数のdynamixelを同時にreadWriteするSync&Buld Read Write--------------------------------------
bool readSyncPositionsCount(const uint8_t* ids, uint8_t id_count, int32_t* positions_out) {

  GroupSyncRead groupSyncRead(portHandler, packetHandler, ADDR_PRESENT_POSITION, LEN_POSITION);

  for (uint8_t i = 0; i < id_count; i++) {
    if (!groupSyncRead.addParam(ids[i])) return false;
  }

  if (groupSyncRead.txRxPacket() != COMM_SUCCESS) return false;

  for (uint8_t i = 0; i < id_count; i++) {
    if (!groupSyncRead.isAvailable(ids[i], ADDR_PRESENT_POSITION, LEN_POSITION)) return false;
    positions_out[i] = groupSyncRead.getData(ids[i], ADDR_PRESENT_POSITION, LEN_POSITION);
  }

  return true;
}

// 取得できた軸だけpositions_outを更新し、各軸の取得可否を available_out に返す。
// 戻り値は全軸取得できた場合にtrue。
bool readSyncPositionsPartial(
    const uint8_t* ids, uint8_t id_count, int32_t* positions_out,
    bool* available_out) {
  GroupSyncRead groupSyncRead(portHandler, packetHandler, ADDR_PRESENT_POSITION, LEN_POSITION);

  for (uint8_t i = 0; i < id_count; i++) available_out[i] = false;

  for (uint8_t i = 0; i < id_count; i++) {
    if (!groupSyncRead.addParam(ids[i])) return false;
  }

  if (groupSyncRead.txRxPacket() != COMM_SUCCESS) return false;

  bool all_available = true;
  for (uint8_t i = 0; i < id_count; i++) {
    if (groupSyncRead.isAvailable(ids[i], ADDR_PRESENT_POSITION, LEN_POSITION)) {
      positions_out[i] = groupSyncRead.getData(ids[i], ADDR_PRESENT_POSITION, LEN_POSITION);
      available_out[i] = true;
    } else {
      all_available = false;
    }
  }

  return all_available;
}

bool writeSyncGoalPositionsCount(const uint8_t* ids, uint8_t id_count, const int32_t* goal_positions) {
  
  GroupSyncWrite groupSyncWrite(portHandler, packetHandler, ADDR_GOAL_POSITION, LEN_POSITION);
  
  uint8_t param[LEN_POSITION];
  
  for (uint8_t i = 0; i < id_count; i++) {
    param[0] = goal_positions[i] & 0xFF;
    param[1] = (goal_positions[i] >> 8) & 0xFF;
    param[2] = (goal_positions[i] >> 16) & 0xFF;
    param[3] = (goal_positions[i] >> 24) & 0xFF;
    if (!groupSyncWrite.addParam(ids[i], param)) return false;
  }
  
  if (groupSyncWrite.txPacket() != COMM_SUCCESS) return false;
  groupSyncWrite.clearParam();

  return true;
}

bool writeSyncGoalVelocityCount(const uint8_t* ids, uint8_t id_count, const int32_t* goal_velocites) {
  
  GroupSyncWrite groupSyncWrite(portHandler, packetHandler, ADDR_GOAL_VELOCITY, LEN_VELOCITY);
  
  uint8_t param[LEN_VELOCITY];
  
  for (uint8_t i = 0; i < id_count; i++) {
    param[0] = goal_velocites[i] & 0xFF;
    param[1] = (goal_velocites[i] >> 8) & 0xFF;
    param[2] = (goal_velocites[i] >> 16) & 0xFF;
    param[3] = (goal_velocites[i] >> 24) & 0xFF;
    if (!groupSyncWrite.addParam(ids[i], param)) return false;
  }
  
  if (groupSyncWrite.txPacket() != COMM_SUCCESS) return false;
  groupSyncWrite.clearParam();

  return true;
}

bool writeSyncGoalCurrentCount(const uint8_t* ids, uint8_t id_count, const int32_t* goal_currents) {
  
  GroupSyncWrite groupSyncWrite(portHandler, packetHandler, ADDR_GOAL_CURRENT, LEN_CURRENT);
  
  uint8_t param[LEN_CURRENT];
  
  for (uint8_t i = 0; i < id_count; i++) {
    // Goal Currentは2バイト（LEN_CURRENT）。下位2バイトのみ送信する。
    param[0] = goal_currents[i] & 0xFF;
    param[1] = (goal_currents[i] >> 8) & 0xFF;
    if (!groupSyncWrite.addParam(ids[i], param)) return false;
  }
  
  if (groupSyncWrite.txPacket() != COMM_SUCCESS) return false;
  groupSyncWrite.clearParam();

  return true;
}

//----
bool readBulkPosVelCur(const uint8_t* ids, uint8_t id_count, int32_t* positions, int32_t* velocities, int16_t* currents) {

  GroupBulkRead groupBulkRead(portHandler, packetHandler);
  
  for (uint8_t i = 0; i < id_count; i++) {
    uint8_t id = ids[i]; 
    // readするパラメータの登録。 groupBulkでは、同じidに対しては複数のaddPramが使えない。
    if (!groupBulkRead.addParam(id, ADDR_PRESENT_CURRENT, 10)) return false;   //現在電流ADDR(2)+速度(4)+位置(4)=10
  }
  
   //登録したパラメータでbulk通信
  if (groupBulkRead.txRxPacket() != COMM_SUCCESS) return false; 

  //アドレスにデータがあれば、状態を取得
  for (uint8_t i = 0; i < id_count; i++) {
    uint8_t id = ids[i];
    if (!groupBulkRead.isAvailable(id, ADDR_PRESENT_CURRENT, 10)) return false;
    currents[i]  = groupBulkRead.getData(id, ADDR_PRESENT_CURRENT, LEN_CURRENT);
    velocities[i]= groupBulkRead.getData(id, ADDR_PRESENT_VELOCITY, LEN_VELOCITY);
    positions[i] = groupBulkRead.getData(id, ADDR_PRESENT_POSITION, LEN_POSITION);
  }

  //bulkread通信終了 ※必ずclearすること
  groupBulkRead.clearParam(); 

  return true;
}


bool readBulkPosVel(const uint8_t* ids, uint8_t id_count, int32_t* positions, int32_t* velocities) {

  GroupBulkRead groupBulkRead(portHandler, packetHandler);
  
  for (uint8_t i = 0; i < id_count; i++) {
    uint8_t id = ids[i]; 
    // readするパラメータの登録。 groupBulkでは、同じidに対しては複数のaddPramが使えない。
    if (!groupBulkRead.addParam(id, ADDR_PRESENT_VELOCITY, 8)) return false;   //現在速度ADDR(4)+位置(4)=8
  }
  
   //登録したパラメータでbulk通信
  if (groupBulkRead.txRxPacket() != COMM_SUCCESS) return false; 

  //アドレスにデータがあれば、状態を取得
  for (uint8_t i = 0; i < id_count; i++) {
    uint8_t id = ids[i];
    if (!groupBulkRead.isAvailable(id, ADDR_PRESENT_VELOCITY, 8)) return false;
    velocities[i]= groupBulkRead.getData(id, ADDR_PRESENT_VELOCITY, LEN_VELOCITY);
    positions[i] = groupBulkRead.getData(id, ADDR_PRESENT_POSITION, LEN_POSITION);
  }

  //bulkread通信終了 ※必ずclearすること
  groupBulkRead.clearParam(); 

  return true;
}





//-------------変換 --------------------------------
float rawToDegree(int32_t pos_raw) { return (pos_raw * 360.0) / 4096.0; }
int32_t degreeToRaw(float degree) { return round(degree * 4096.0 / 360.0);}
float rawToVelocityDegPerSec(int32_t vel_raw) { return vel_raw * 0.229 * 6.0; }// 0.229 RPM → deg/s
int32_t velocityDegPerSecToRaw(float vel_degpersec) { return vel_degpersec/( 0.229 * 6.0);} // deg/s --> 0.229 RPM
float rawToCurrentMilliAmp(int16_t curr_raw) { return curr_raw * 2.69;}
int16_t currentMilliAmpToRaw(float curr_mA) {  return curr_mA/2.69;}    //mA --> count
