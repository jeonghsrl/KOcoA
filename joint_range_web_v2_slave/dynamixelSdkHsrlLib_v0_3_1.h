//-- dynamixelSdkHsrlLib v0_3_1  Dynamixel SDK ラッパー
//   変更履歴は dynamixelSdkHsrlLib_v0_3_1.cpp 冒頭を参照。
//   v0_3_1: writeSyncGoalCurrentCount() の配列範囲外書き込みを修正。
//           Master版の機能（enable_torque_after_init、readSyncPositionsPartial）を統合。
//   Master / Slave / joint_range_measurement_master / joint_range_measurement_slave /
//   joint_range_web_master / joint_range_web_slave / joint_range_web_v2_master / joint_range_web_v2_slave で同一ファイルを使用する。

#define PROTOCOL_VERSION 2.0
#define DEVICENAME      ""      // PCからopencrを使う場合は空欄で大丈夫 
#define BAUDRATE         1000000

//設定関連アドレス
#define ADDR_DRIVE_MODE            10    //reverse mode設定など
#define ADDR_OPERATING_MODE        11    //position, velocidty ...mode設定など
#define ADDR_TORQUE_ENABLE         64
#define ADDR_CURRENT_LIMIT         38
#define ADDR_HOMING_OFFSET         20
#define ADDR_GOAL_CURRENT         102
#define ADDR_GOAL_VELOCITY        104
#define ADDR_PROFILE_ACCELERATION 108
#define ADDR_PROFILE_VELOCITY     112
#define TORQUE_ENABLE               1
#define TORQUE_DISABLE              0
//状態取得、出力関連アドレス
#define ADDR_PRESENT_POSITION     132
#define ADDR_PRESENT_CURRENT      126
#define ADDR_PRESENT_VELOCITY     128
#define ADDR_GOAL_POSITION        116
#define LEN_VELOCITY                4
#define LEN_POSITION                4
#define LEN_CURRENT                 2
#define LEN_HOMING_OFFSET           4

#define Rev_CCW      0
#define Rev_CW       1


void dynamixelInitialize();
void recognitionDynamixel(uint8_t id);
bool torqueON(uint8_t id);
bool torqueOFF(uint8_t id);

//Mode設定
bool setOperatingModeOnly(uint8_t id, uint8_t mode);
bool configureCurrentMode(uint8_t id, uint16_t goal_current, uint16_t current_limit);
bool configureVelocityMode(uint8_t id, uint32_t accel);
bool configurePositionMode(uint8_t id, uint32_t accel, uint32_t velocity);
bool configureExtendedPositionMode(uint8_t id, uint32_t accel, uint32_t velocity);
bool configureExtendedPositionModeWithHomingOffsetSafe(uint8_t id, uint32_t accel, uint32_t velocity, int32_t homing_offset, bool enable_torque_after_init = true);
bool configureCurrentBasedPositionMode(uint8_t id, uint32_t accel, uint32_t velocity, uint16_t goal_current, uint16_t current_limit);

//set parameter
bool setReverse(uint8_t id, bool enable_reverse);             //回転方向変更  CCW: モータを見て反時計方向を＋、CW：モータをみて時計方向を＋
bool setTimeBasedProfile(uint8_t id, bool enable_time_based); // Time Based =1, Velocity Profile:0 

//ReadWrite HomingOffset
bool readHomingOffset(uint8_t id, int32_t* offset_out);    //read HomingOffset
bool writeHomingOffset(uint8_t id, int32_t offset_value);  //write HomingOffset
bool readHomingOffsets(const uint8_t* ids, uint8_t id_count, int32_t* offsets_out); //複数
bool writeHomingOffsets(const uint8_t* ids, uint8_t id_count, const int32_t* offsets); //複数

//状態取得&書き込み
bool readRawPosition(uint8_t id, int32_t* rawpos);
bool readSyncPositionsCount(const uint8_t* ids, uint8_t id_count, int32_t* positions_out);
bool readSyncPositionsPartial(const uint8_t* ids, uint8_t id_count, int32_t* positions_out, bool* available_out);
bool writeSyncGoalPositionsCount(const uint8_t* ids, uint8_t id_count, const int32_t* goal_positions);
bool writeSyncGoalVelocityCount(const uint8_t* ids, uint8_t id_count, const int32_t* goal_velocites);
bool readBulkPosVel(const uint8_t* ids, uint8_t id_count, int32_t* positions, int32_t* velocities); //20250929
bool readBulkPosVelCur(const uint8_t* ids, uint8_t id_count, int32_t* positions, int32_t* velocities, int16_t* currents);

//単位変換
float rawToDegree(int32_t pos_raw);
int32_t degreeToRaw(float degree);
float rawToVelocityDegPerSec(int32_t vel_raw);
int32_t velocityDegPerSecToRaw(float vel_degpersec);
float rawToCurrentMilliAmp(int16_t curr_raw);
int16_t currentMilliAmpToRaw(float curr_mA);


//移動
void moveRawPosition(uint8_t id, int32_t rawPos);  //「度」まで回転
void moveRawAngVel(uint8_t id, int32_t rawAngVel); //
void moveRawCurrent(uint8_t id, int16_t rawCurrent); 
