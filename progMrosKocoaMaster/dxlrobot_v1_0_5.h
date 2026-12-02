//-- dxlrobot_v1_0_4.h  (KOcoA Master)
// 変更履歴は dxlrobot_v1_0_5.cpp 冒頭を参照（v1_0_5：HomingOffset = OffsetDxlAng + InitAng）。
// KOcoA Master 関節構成（specKocoaMaster.md 準拠）
//   J番号・Dynamixel ID は KOcoA Slave（specKocoaSlave.md）と同じ。
//   左アーム J1～J6 (ID 1～6) / 左グリッパー J7 (ID 7)
//   右アーム J8～J13 (ID 11～16) / 右グリッパー J14 (ID 17)
//   首 J15～J16 (ID 21～22)
//   ジョイスティック J17～J18 (ID 31～32)：Slave の /cmd_vel（J17:直進、J18:旋回）を生成する
// Masterは操作者が手で動かす読み取り専用デバイス。全関節を Extended Position Mode + Homing Offset で設定し、
// トルクOFFのまま角度を読み取る。
// J番号をDynamixel IDとして直接使わないこと（通信には必ず J[jn].id を使う）。
#ifndef DXLROBOT_V1_0_4_H
#define DXLROBOT_V1_0_4_H

#define __TONE_ON
#define Deg2Rad      0.0174


#define Jnum 18       //全体ジョイント数
#define Jnum_S  1     //実行したい関節の開始番号
#define Jnum_F  18    //実行したい関節の終了番号

// ジョイスティック関節の範囲
#define Jnum_Joy_S  17
#define Jnum_Joy_F  18

//==================== モジュールの搭載設定 ====================
// 搭載していないモジュールは 0 にする。0 のモジュールは応答確認・初期化・読み取りをせず（警告音も鳴らさない）、
// そのモジュールの指令トピックも作らない（USE_MOBILE_BASE = 0 なら /cmd_vel も送らない）。
// 1 なのに応答しない関節は、従来どおり「未接続」として警告する（故障・配線ミスとして気づける）。
// ※Slave側の dxlrobot_v1_0_4.h と同じ設定にすること。
#define USE_LEFT_ARM      1   //左アーム J1～J6
#define USE_RIGHT_ARM     1   //右アーム J8～J13
#define USE_GRIPPER       0   //左右グリッパー J7, J14（指令が1トピックのため左右まとめて設定）
#define USE_HEAD          0   //首 J15～J16
#define USE_MOBILE_BASE   0   //ジョイスティック J17～J18（Slaveの移動体を操作）

#if !(USE_LEFT_ARM || USE_RIGHT_ARM || USE_GRIPPER || USE_HEAD || USE_MOBILE_BASE)
#error "At least one module must be enabled (USE_xxx = 1)."
#endif


// Joint Number
#define J1    1     //左アーム 関節1
#define J2    2     //左アーム 関節2
#define J3    3     //左アーム 関節3
#define J4    4     //左アーム 関節4
#define J5    5     //左アーム 関節5
#define J6    6     //左アーム 関節6
#define J7    7     //左グリッパー 開閉
#define J8    8     //右アーム 関節1
#define J9    9     //右アーム 関節2
#define J10  10     //右アーム 関節3
#define J11  11     //右アーム 関節4
#define J12  12     //右アーム 関節5
#define J13  13     //右アーム 関節6
#define J14  14     //右グリッパー 開閉
#define J15  15     //首 yaw（左右旋回）
#define J16  16     //首 pitch（上下俯仰）
#define J17  17     //ジョイスティック 直進（linear.x）
#define J18  18     //ジョイスティック 旋回（angular.z）

// Dynamixel Joint ID（Slaveと同じ）
// ※モーター種別は旧Master設定から引き継ぎ。J7, J14～J18 は要実機確認。
#define J1_id      1        //XL330-M288    左アーム 関節1
#define J2_id      2        //XL330-M288 左アーム 関節2
#define J3_id      3        //XL330-M288  左アーム 関節3
#define J4_id      4        //XL330-M288  左アーム 関節4
#define J5_id      5        //XL330-M288  左アーム 関節5
#define J6_id      6        //XL330-M288  左アーム 関節6
#define J7_id      7        //（要確認）     左グリッパー
#define J8_id     11        //XL330-M288  右アーム 関節1
#define J9_id     12        //XL330-M288  右アーム 関節2
#define J10_id    13        //XL330-M288  右アーム 関節3
#define J11_id    14        //XL330-M288  右アーム 関節4
#define J12_id    15        //XL330-M288  右アーム 関節5
#define J13_id    16        //XL330-M288 右アーム 関節6
#define J14_id    17        //（要確認）     右グリッパー
#define J15_id    21        //（要確認）    首 yaw
#define J16_id    22        //（要確認）    首 pitch
#define J17_id    31        //（要確認）    ジョイスティック 直進
#define J18_id    32        //（要確認）    ジョイスティック 旋回

//Reverse mode設定:-1  設定してない：1
// ※位置制御関節は、起動時にこの値をモーターの Drive Mode（Reverse ビット）に書き込む（値が違うときだけ）。関節の回転方向はこの値で決まる。
#define ReverseMode_J1 -1      //左アーム
#define ReverseMode_J2 1
#define ReverseMode_J3 -1
#define ReverseMode_J4 -1
#define ReverseMode_J5 -1
#define ReverseMode_J6 -1
#define ReverseMode_J7 1        //左グリッパー（仮値：要実機確認）

#define ReverseMode_J8  1      //右アーム
#define ReverseMode_J9  -1
#define ReverseMode_J10 1
#define ReverseMode_J11 1
#define ReverseMode_J12 1
#define ReverseMode_J13 1
#define ReverseMode_J14 1       //右グリッパー（仮値：要実機確認）

#define ReverseMode_J15 1       //首 yaw（仮値：要実機確認）
#define ReverseMode_J16 1       //首 pitch（仮値：要実機確認）

#define ReverseMode_J17 1       //ジョイスティック 直進（仮値：要実機確認）
#define ReverseMode_J18 1       //ジョイスティック 旋回（仮値：要実機確認）

/*----Homing Offset で、初期姿勢での DXL の角度を 0 にする----------------*/
// HomingOffset = OffsetDxlAng + InitAng（起動時にモーターへ書き込む）。
//   初期姿勢で読める DXL 角度（Homing Offset = 0）を P0 とすると、OffsetDxlAng = -P0 で初期姿勢の関節角度が InitAng になる。
//   関節角度 = Homing Offset 適用後の DXL 角度（回転方向は下の ReverseMode_Jn。起動時にモーターへ書き込む）
//関節を手動で望ましい姿勢にした状態で、プログラムを実行。その時の角度を記入）
#define OffsetDxlAng_J1 95.2      //左アーム
#define OffsetDxlAng_J2 -91  
#define OffsetDxlAng_J3 172.4
#define OffsetDxlAng_J4 95.1
#define OffsetDxlAng_J5 189.5
#define OffsetDxlAng_J6 184.6
#define OffsetDxlAng_J7 0     //左グリッパー（仮値：要実機確認）

#define OffsetDxlAng_J8 -91.8     //右アーム
#define OffsetDxlAng_J9 91.3
#define OffsetDxlAng_J10 -177.2
#define OffsetDxlAng_J11 -90.4
#define OffsetDxlAng_J12 -178.3
#define OffsetDxlAng_J13 -178.1
#define OffsetDxlAng_J14 0    //右グリッパー（仮値：要実機確認）

#define OffsetDxlAng_J15 0    //首 yaw（仮値：要実機確認）
#define OffsetDxlAng_J16 0    //首 pitch（仮値：要実機確認）

#define OffsetDxlAng_J17 0    //ジョイスティック 直進（仮値：要実機確認）
#define OffsetDxlAng_J18 0    //ジョイスティック 旋回（仮値：要実機確認）

//----初期姿勢角度 (上の姿勢になったときに、関節角度を何度にしたいかを記入)
// ※ジョイスティック（J17,J18）は、速度0（中立）にしたい位置を 0deg にする。
#define InitAng_J1 0        //左アーム
#define InitAng_J2 0
#define InitAng_J3 0
#define InitAng_J4 0
#define InitAng_J5 0
#define InitAng_J6 0
#define InitAng_J7 0        //左グリッパー

#define InitAng_J8  0       //右アーム
#define InitAng_J9  0
#define InitAng_J10 0
#define InitAng_J11 0
#define InitAng_J12 0
#define InitAng_J13 0
#define InitAng_J14 0       //右グリッパー

#define InitAng_J15 0       //首 yaw
#define InitAng_J16 0       //首 pitch

#define InitAng_J17 0       //ジョイスティック 直進（中立）
#define InitAng_J18 0       //ジョイスティック 旋回（中立）

//------------------------------------------------------------------------
// Homing Offset適用後の関節座標系における可動範囲 [deg]
// 送信する指令角度をこの範囲に制限する。実機の機械的可動範囲に合わせて変更すること。
#define MinAng_J1  -40.3   //左アーム
#define MaxAng_J1  175.0
#define MinAng_J2  -6.2
#define MaxAng_J2  129.9
#define MinAng_J3  -68.2
#define MaxAng_J3  97.2
#define MinAng_J4  -8.0 
#define MaxAng_J4  112.5 
#define MinAng_J5  -96.6
#define MaxAng_J5  82.7
#define MinAng_J6  -57.0
#define MaxAng_J6  95.8
#define MinAng_J7  0   //左グリッパー（仮値：要実機確認）
#define MaxAng_J7  0

#define MinAng_J8  -46.2   //右アーム
#define MaxAng_J8  177.1
#define MinAng_J9  -9.1 
#define MaxAng_J9  155.7
#define MinAng_J10 -79.6
#define MaxAng_J10 96.1
#define MinAng_J11 -6.2 
#define MaxAng_J11 113.2 
#define MinAng_J12 -95.5
#define MaxAng_J12 85.9
#define MinAng_J13 -61.0
#define MaxAng_J13 99.9
#define MinAng_J14 0   //右グリッパー（仮値：要実機確認）
#define MaxAng_J14 0

#define MinAng_J15 0   //首 yaw（仮値：要実機確認）
#define MaxAng_J15 0
#define MinAng_J16 0   //首 pitch（仮値：要実機確認）
#define MaxAng_J16 0

// ジョイスティックの操作範囲 [deg]（仮値：要実機確認）
// この範囲の端で最大速度（avatarRos2Lib.h の MAX_LINEAR_MPS / MAX_ANGULAR_RADPS）になる。
#define MinAng_J17 0   //ジョイスティック 直進
#define MaxAng_J17 0
#define MinAng_J18 0   //ジョイスティック 旋回
#define MaxAng_J18 0
//--------------------------------------------------------------------------------
//----------------------------------------------------------------------------

/* state valuable struct */
typedef struct __state{
  double statetime;           //time

  double offset;               //オフセット値
  double lim_max,lim_min;      //limitValue value
  double ori;
  double init;
  double i,i_buf;              //initial value
  double n,n_buf;              //now value
  double d,d_buf;              //desired value

  double s,s_buf;              // start value
  double f,f_buf;              // final value
  double g,g_buf;              // goal value

}STATE;


/* Dynamixel Joint Struct */
typedef struct __dynaJoint_type{

  uint8_t jn;
  uint8_t id;
  int8_t  dir;
  bool    connected;           // 起動時に応答し、初期化に成功したか（false の関節は読み取らない）
  bool    posValid;            // 直近の位置読み取りに成功したか（未接続・未取得・失敗時 false）

  int32_t dxlHomingoffset;     //dynamixel homming offset
  int8_t  revMotor;            // モーターの Drive Mode bit0（1:Normal, -1:Reverse）。読めなければ dir
  int32_t turnRaw;             // 初期化直後の1回転ずれの補正量 [raw]（4096 の倍数）
  STATE posraw,velraw,accRaw;         // dynamixel raw
  STATE dxlAng,dxlVel,dxlAcc;         // dynamixel angle
  STATE curraw;                    // dynamixel current

  double dynPul2Deg, dynDeg2Pul;      // dynamixel pulse angle 変換係数

  STATE curmA;
  STATE th,dth,ddth;                  // system coord. angle [rad]
  STATE ang,dang,ddang;               // system coord. angle [deg]
  STATE x,dx,ddx;                     // system coord. dist  [mm]

  double gearRatio;                  // dxl to system 状態変換係数（ギア比など）
  uint8_t revmode;                   // reverse mode 状態変数

  //pid
  double kp_j, ki_j, kd_j;           /* PID gain for joint control */

}DYNAMIXEL_JOINT;


//----------------------------------------
// ※以下の関数の引数 jn は関節番号(J1～J18)。Dynamixel IDではない。

void rb_setupParameter();
// 接続されている関節だけを初期化する（未接続の関節があっても停止しない）。
// 戻り値は接続されている関節の数。1軸も接続されていない場合は停止する。
uint8_t rb_setupDynamixelArm(bool enable_torque_after_init);   //Masterは通常 false（トルクOFFのまま読み取り）
bool rb_calSyncPositions(const uint8_t* ids, uint8_t id_count); //ids[]は任意の順でよい（IDからJ番号を引いて更新）
bool rb_updateAllJointPositions(); //接続済み関節の位置をSync Readで一括更新（読めた軸だけ更新し posValid を設定）
bool rb_modulePositionsValid(uint8_t jn_s, uint8_t jn_f);   //J番号範囲の全関節が posValid か（未接続を含めば false）
bool rb_moduleConnected(uint8_t jn_s, uint8_t jn_f);        //J番号範囲の全関節が接続されているか
uint8_t rb_connectedCount();                                 //接続されている関節の数
bool rb_jointInstalled(uint8_t jn);                          //その関節のモジュールが搭載設定(USE_xxx)で有効か
bool rb_setExtendedPositonModeWithHomingOffset(uint8_t jn, uint32_t accProfile, uint32_t velProfile, float OffsetDxlAng, float InitAng, bool enable_torque_after_init);
bool rb_setJointAngleLimit(uint8_t jn, float min_angle, float max_angle);
float rb_limitJointAngle(uint8_t jn, float target_angle);
int32_t rb_jointDegToMotorRaw(uint8_t jn, float deg);   //関節角度[deg] → モーターの Goal Position[raw]（1回転補正を反映）

#endif // DXLROBOT_V1_0_4_H

