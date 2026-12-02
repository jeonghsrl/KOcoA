//-- dxlrobot_v1_0_5.h  (KOcoA Slave)
// 変更履歴は dxlrobot_v1_0_5.cpp 冒頭を参照（v1_0_5：HomingOffset = OffsetDxlAng + InitAng）。
// KOcoA Slave 関節構成（specKocoaSlave.md 準拠）
//   左アーム J1～J6 (ID 1～6) / 左グリッパー J7 (ID 7)
//   右アーム J8～J13 (ID 11～16) / 右グリッパー J14 (ID 17)
//   首 J15～J16 (ID 21～22) / 移動体車輪 J17～J18 (ID 31～32)
// 関節番号(J番号)はプログラム上の連番、Dynamixel IDは通信用IDとして別管理する。
// J番号をDynamixel IDとして直接使わないこと（通信には必ず J[jn].id を使う）。
#ifndef DXLROBOT_V1_0_5_H
#define DXLROBOT_V1_0_5_H

#define __TONE_ON
#define Deg2Rad      0.0174


#define Jnum 18       //全体ジョイント数
#define Jnum_S  1     //実行したい関節の開始番号
#define Jnum_F  18    //実行したい関節の終了番号

// 位置制御関節（アーム・グリッパー・首）と速度制御関節（車輪）の範囲
#define Jnum_Pos_S    1    //位置制御関節の開始番号
#define Jnum_Pos_F   16    //位置制御関節の終了番号
#define Jnum_Wheel_S 17    //速度制御関節（車輪）の開始番号
#define Jnum_Wheel_F 18    //速度制御関節（車輪）の終了番号
#define JnumPos   (Jnum_Pos_F - Jnum_Pos_S + 1)        //位置制御関節数 16
#define JnumWheel (Jnum_Wheel_F - Jnum_Wheel_S + 1)    //車輪関節数 2

//==================== モジュールの搭載設定 ====================
// 搭載していないモジュールは 0 にする。0 のモジュールは応答確認・初期化・読み書きをせず（警告音も鳴らさない）、
// そのモジュールのROS 2トピック（指令・状態）も作らない。
// 1 なのに応答しない関節は、従来どおり「未接続」として警告する（故障・配線ミスとして気づける）。
#define USE_LEFT_ARM      1   //左アーム J1～J6
#define USE_RIGHT_ARM     1   //右アーム J8～J13
#define USE_GRIPPER       0   //左右グリッパー J7, J14（指令が1トピックのため左右まとめて設定）
#define USE_HEAD          1   //首 J15～J16
#define USE_MOBILE_BASE   1   //移動体（左右車輪） J17～J18

#if !(USE_LEFT_ARM || USE_RIGHT_ARM || USE_GRIPPER || USE_HEAD || USE_MOBILE_BASE)
#error "At least one module must be enabled (USE_xxx = 1)."
#endif

// Dynamixel Operating Mode
#define OPMODE_VELOCITY       1   //Velocity Control Mode
#define OPMODE_EXT_POSITION   4   //Extended Position Control Mode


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
#define J17  17     //移動体 左車輪
#define J18  18     //移動体 右車輪

// Dynamixel Joint ID
#define J1_id      1        //XH540-W270-R  左アーム 関節1  (Mode 4)
#define J2_id      2        //XH540-W150-R  左アーム 関節2  (Mode 4)
#define J3_id      3        //XH540-W150-R  左アーム 関節3  (Mode 4)
#define J4_id      4        //XH540-W270-R  左アーム 関節4  (Mode 4)
#define J5_id      5        //XH540-W150-R  左アーム 関節5  (Mode 4)
#define J6_id      6        //XH540-W150-R  左アーム 関節6  (Mode 4)
#define J7_id      7        //XL430-W250    左グリッパー    (Mode 4)
#define J8_id     11        //XH540-W270-R  右アーム 関節1  (Mode 4)
#define J9_id     12        //XH540-W150-R  右アーム 関節2  (Mode 4)
#define J10_id    13        //XM430-W150-R  右アーム 関節3  (Mode 4)
#define J11_id    14        //XM430-W270-R  右アーム 関節4  (Mode 4)
#define J12_id    15        //XL330-W150-R  右アーム 関節5  (Mode 4)
#define J13_id    16        //XL330-W150-R  右アーム 関節6  (Mode 4)
#define J14_id    17        //XL430-W250    右グリッパー    (Mode 4)
#define J15_id    21        //XL430-W250    首 yaw          (Mode 4)
#define J16_id    22        //XL430-W250    首 pitch        (Mode 4)
#define J17_id    31        //XH540-W150-R  左車輪          (Mode 1)
#define J18_id    32        //XH540-W150-R  右車輪          (Mode 1)

// Dynamixel の通信線（TTL / RS-485）。型番末尾の -R が RS-485、XL430 / XL330 は TTL。
// Sync Read では各モーターが「リストで1つ前のモーターの返信」を聞いてから返信するが、
// TTL と RS-485 は別の線で互いの返信が聞こえないため、混ぜると返信が重なって読み取りが不安定になる。
// そのため Sync Read は通信線ごとに分けて行う（rb_updateAllJointPositions）。配線を変えたらここも変えること。
// 車輪は RS-485 だが、腕と同じ Sync Read に入れると読み取りに失敗したため、別の通信線として扱う。
// XL330（J12, J13）と XL430（首）も、同じ Sync Read に入れると読み取りに失敗したため、別の通信線として扱う。
#define BUS_RS485        0   //腕（RS-485）
#define BUS_TTL          1   //TTL（XL430：首・グリッパー）
#define BUS_RS485_WHEEL  2   //車輪（RS-485 だが腕とは別の系統。同じ Sync Read に入れると失敗するため分ける）
#define BUS_TTL_XL330    3   //TTL（XL330：右アーム J12, J13）。電源電圧が XL430 と違い別の系統のため分ける
#define BUS_COUNT        4   //通信線の数（Sync Read の回数）
#define J1_bus   BUS_RS485
#define J2_bus   BUS_RS485
#define J3_bus   BUS_RS485
#define J4_bus   BUS_RS485
#define J5_bus   BUS_RS485
#define J6_bus   BUS_RS485
#define J7_bus   BUS_TTL      //XL430
#define J8_bus   BUS_RS485
#define J9_bus   BUS_RS485
#define J10_bus  BUS_RS485
#define J11_bus  BUS_RS485
#define J12_bus  BUS_TTL_XL330  //XL330
#define J13_bus  BUS_TTL_XL330  //XL330
#define J14_bus  BUS_TTL      //XL430
#define J15_bus  BUS_TTL      //XL430
#define J16_bus  BUS_TTL      //XL430
#define J17_bus  BUS_RS485_WHEEL
#define J18_bus  BUS_RS485_WHEEL



/*----Homing Offset で、初期姿勢での DXL の角度を 0 にする----------------*/
// HomingOffset = OffsetDxlAng + InitAng（起動時にモーターへ書き込む）。
//   初期姿勢で読める DXL 角度（Homing Offset = 0）を P0 とすると、OffsetDxlAng = -P0 で初期姿勢の関節角度が InitAng になる。
//   関節角度 = Homing Offset 適用後の DXL 角度（回転方向は下の ReverseMode_Jn。起動時にモーターへ書き込む）
//関節を手動で望ましい姿勢にした状態で、プログラムを実行。その時の角度を記入）
// ※車輪(J17,J18)は速度制御のためHoming Offsetは使用しない。
#define OffsetDxlAng_J1 232.3     //左アーム
#define OffsetDxlAng_J2 -91.3
#define OffsetDxlAng_J3 172.6
#define OffsetDxlAng_J4 89.6
#define OffsetDxlAng_J5 185.5
#define OffsetDxlAng_J6 179.3
#define OffsetDxlAng_J7 0     //左グリッパー（仮値：要実機確認）

#define OffsetDxlAng_J8 -47.2     //右アーム
#define OffsetDxlAng_J9 92.9
#define OffsetDxlAng_J10 -224.1
#define OffsetDxlAng_J11 -92  
#define OffsetDxlAng_J12 -175.8
#define OffsetDxlAng_J13 -176.1
#define OffsetDxlAng_J14 0    //右グリッパー（仮値：要実機確認）

#define OffsetDxlAng_J15 -182    //首 yaw（仮値：要実機確認）
#define OffsetDxlAng_J16 262.3    //首 pitch（仮値：要実機確認）

//----初期姿勢角度 (上の姿勢になったときに、関節角度を何度にしたいかを記入)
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

//Reverse mode設定:-1  設定してない：1
// ※位置制御関節は、起動時にこの値をモーターの Drive Mode（Reverse ビット）に書き込む（値が違うときだけ）。関節の回転方向はこの値で決まる。
// ※車輪(J17,J18)は速度指令にこの値を乗算して回転方向を合わせる。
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
#define ReverseMode_J16 -1       //首 pitch（仮値：要実機確認）

#define ReverseMode_J17 -1       //左車輪（仮値：要実機確認）  (dxl= drivemode 0 )
#define ReverseMode_J18 1       //右車輪（仮値：要実機確認）   (dxl= drivemode 0 )

// Homing Offset適用後の関節座標系における可動範囲 [deg]
// 実機の機械的可動範囲に合わせて変更すること。
#define MinAng_J1  -58.9   //左アーム
#define MaxAng_J1   173.4
#define MinAng_J2   -4.1
#define MaxAng_J2   137.1
#define MinAng_J3  -85.0
#define MaxAng_J3   106.6
#define MinAng_J4   -5.7
#define MaxAng_J4   141.0
#define MinAng_J5  -97.7
#define MaxAng_J5   88.1 
#define MinAng_J6  -102.4
#define MaxAng_J6   82.9
#define MinAng_J7    0.0   //左グリッパー（仮値：要実機確認）
#define MaxAng_J7   60.0

#define MinAng_J8  -50.9   //右アーム
#define MaxAng_J8   179.5
#define MinAng_J9    -6.7
#define MaxAng_J9   164.8
#define MinAng_J10  -89.3
#define MaxAng_J10   73.0
#define MinAng_J11   -4.3
#define MaxAng_J11  138.1
#define MinAng_J12 -74.0
#define MaxAng_J12  94.9 
#define MinAng_J13 -79.4
#define MaxAng_J13  111.8
#define MinAng_J14   0.0   //右グリッパー（仮値：要実機確認）
#define MaxAng_J14  60.0

#define MinAng_J15 -87.6   //首 yaw（仮値：要実機確認）
#define MaxAng_J15  81.7
#define MinAng_J16 -66.2   //首 pitch（仮値：要実機確認）
#define MaxAng_J16  33.8

// 車輪の速度指令範囲 [deg/s]（仮値：要実機確認）
// Dynamixel側のVelocity Limit以下に設定すること。
#define MinVel_J17 -150.0  //左車輪
#define MaxVel_J17  150.0
#define MinVel_J18 -150.0  //右車輪
#define MaxVel_J18  150.0

//void SetupParameter();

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
  uint8_t opMode;              // Dynamixel Operating Mode (OPMODE_xxx)
  bool    connected;           // 起動時に応答し、初期化に成功したか（false の関節は読み書きしない）
  bool    posValid;            // 直近の位置読み取りに成功したか（未接続・失敗時 false）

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
uint8_t rb_setupDynamixelArm();
void rb_allDriveGoalAngle();  // driveGoalAngle（J1～J16:位置指令[deg]、J17～J18:速度指令[deg/s]）。接続済み関節にのみ送信
bool rb_calSyncPositions(const uint8_t* ids, uint8_t id_count); //ids[]は任意の順でよい（IDからJ番号を引いて更新）
bool rb_updateAllJointPositions(); //接続済み関節の位置をSync Readで一括更新（通信線 Jn_bus ごとに分けて読む）（読めた軸だけ更新し posValid を設定）
bool rb_modulePositionsValid(uint8_t jn_s, uint8_t jn_f);   //J番号範囲の全関節が posValid か（未接続を含めば false）
bool rb_moduleConnected(uint8_t jn_s, uint8_t jn_f);        //J番号範囲の全関節が接続されているか
uint8_t rb_connectedCount();                                 //接続されている関節の数
bool rb_jointInstalled(uint8_t jn);                          //その関節のモジュールが搭載設定(USE_xxx)で有効か
void rb_calBulkPosVelCur(const uint8_t* ids, uint8_t id_count);  //全関節のpos,vel,cur態計算（ids[]はJ1から連番）
bool rb_calOneJointAngle(uint8_t jn);     //１関節のみの関節位置・速度計算
void rb_moveToGoalJointAngleWithPause(uint8_t jn, float ang_g, float ang_thres ); //目標関節位置になるまで待つ
void rb_moveToGoalJointAngle(uint8_t jn, float ang_g); //目標関節位置degまで移動(※動作未確認)
void rb_moveGoalJointAngVel(uint8_t jn, float angVel); //目標角速度deg/sで移動 (※動作未確認）
void rb_moveGoalCurrent_mA(uint8_t jn, float current_mA);// 目標電流mAで移動  (※動作未確認)
bool rb_setExtendedPositonModeWithHomingOffset(uint8_t jn, uint32_t accProfile, uint32_t velProfile, float OffsetDxlAng, float InitAng);
bool rb_setVelocityMode(uint8_t jn, uint32_t accProfile);   //速度制御モード設定（車輪用）
bool rb_setJointAngleLimit(uint8_t jn, float min_angle, float max_angle);
float rb_limitJointAngle(uint8_t jn, float target_angle);
int32_t rb_jointDegToMotorRaw(uint8_t jn, float deg);   //関節角度[deg] → モーターの Goal Position[raw]（1回転補正を反映）
bool rb_setJointVelocityLimit(uint8_t jn, float min_vel, float max_vel);
float rb_limitJointVelocity(uint8_t jn, float target_vel);

#endif // DXLROBOT_V1_0_5_H
