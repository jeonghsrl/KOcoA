/*
 * KOcoA Slave micro-ROS 通信
 * トピック構成は specKocoaSlave.md「3. ROS 2トピック」に準拠（avatarRos2Lib.h 参照）。
 */
#include <DynamixelSDK.h>
#include <micro_ros_arduino.h>
#include <stdio.h>
#include <string.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>              //timesync用
#include <rosidl_runtime_c/primitives_sequence_functions.h>

#include <std_msgs/msg/int32.h>
#include <std_msgs/msg/int32_multi_array.h>
#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>

#include <math.h>

#include "avatarRos2Lib.h"
#include "dxlrobot_v1_0_5.h"

extern DYNAMIXEL_JOINT J[];

#define ROS_DEG2RAD  (M_PI / 180.0)
#define ROS_RAD2DEG  (180.0 / M_PI)
#define DXL_PULSE_PER_REV  4096.0

// 各モジュールの関節数
#define ARM_JOINT_NUM      6
#define GRIPPER_JOINT_NUM  2   //[左(J7), 右(J14)]
#define HEAD_JOINT_NUM     2

//--全関節の指令値（J番号順、loop()でDynamixelへ送信）
//  J1～J16: 角度[deg]、J17～J18: 車輪角速度[deg/s]
int32_t allCmdDeg[Jnum] = {0};
bool has_msg_allCmdDeg = false;        //いずれかの指令が更新されたらtrue（loop()で送信）

//--micro-ros サポート用
rclc_executor_t executor;  //publisher/subscriber共通実行体
rclc_support_t support;    //サポート構造体(１個でいい）
rcl_allocator_t allocator; //動的メモリ管理用（１個でいい）
rcl_node_t node;           //node構造体
rcl_timer_t timer;         //timer構造体

int64_t time_ns;           //Agentとのtime sync用時間変数
int64_t time_ms;

//--Subscriber（指令）
//  ※micro_ros_arduinoのsubscription上限は5。グリッパー指令は1トピックに統合している。
rcl_subscription_t sub_leftArmCmdDeg;
rcl_subscription_t sub_rightArmCmdDeg;
rcl_subscription_t sub_gripperCmdDeg;
rcl_subscription_t sub_headCmdDeg;
rcl_subscription_t sub_cmdVel;

std_msgs__msg__Int32MultiArray msg_leftArmCmdDeg;
std_msgs__msg__Int32MultiArray msg_rightArmCmdDeg;
std_msgs__msg__Int32MultiArray msg_gripperCmdDeg;
std_msgs__msg__Int32MultiArray msg_headCmdDeg;
geometry_msgs__msg__Twist      msg_cmdVel;

//--Publisher（状態）
rcl_publisher_t pub_leftArmStateDeg;
rcl_publisher_t pub_rightArmStateDeg;
rcl_publisher_t pub_leftGripperStateDeg;
rcl_publisher_t pub_rightGripperStateDeg;
rcl_publisher_t pub_headStateDeg;
rcl_publisher_t pub_odom;

std_msgs__msg__Int32MultiArray msg_leftArmStateDeg;
std_msgs__msg__Int32MultiArray msg_rightArmStateDeg;
std_msgs__msg__Int32           msg_leftGripperStateDeg;
std_msgs__msg__Int32           msg_rightGripperStateDeg;
std_msgs__msg__Int32MultiArray msg_headStateDeg;
nav_msgs__msg__Odometry        msg_odom;

//--/cmd_vel タイムアウト監視
static uint32_t lastCmdVelMs = 0;
static bool     cmdVelActive = false;

//--オドメトリ状態
static char odomFrameId[] = ODOM_FRAME_ID;
static char baseFrameId[] = BASE_FRAME_ID;
static bool     odomInitialized = false;
static int32_t  odomPrevRawL = 0, odomPrevRawR = 0;
static uint32_t odomPrevMs = 0;
static double   odomX = 0.0, odomY = 0.0, odomTh = 0.0;


//============================== ユーティリティ ==============================
// 関節番号 jn から指令配列へ書き込む
static inline void setCmd(uint8_t jn, int32_t value) {
  allCmdDeg[jn - 1] = value;
}

// 現在角度[deg]を四捨五入して返す
static inline int32_t stateDeg(uint8_t jn) {
  return (int32_t)lround(J[jn].ang.n);
}

// 差動二輪：並進速度v[m/s]・旋回角速度w[rad/s] → 左右車輪角速度[deg/s]
// どちらかの車輪が速度範囲（MinVel/MaxVel_J17, J18）を超える場合は、左右を同じ比率で縮小する。
// （左右を個別に制限すると旋回半径が変わるため、比率を保って進行方向を維持する）
static void cmdVelToWheelDegPerSec(double v, double w, int32_t* left_dps, int32_t* right_dps) {
  double vL = v - w * WHEEL_TREAD_M / 2.0;   //左車輪の接地速度 [m/s]
  double vR = v + w * WHEEL_TREAD_M / 2.0;   //右車輪の接地速度 [m/s]
  double dL = vL / WHEEL_RADIUS_M * ROS_RAD2DEG;
  double dR = vR / WHEEL_RADIUS_M * ROS_RAD2DEG;

  double limL = (dL >= 0.0) ? MaxVel_J17 : -MinVel_J17;   //その方向の速度上限 [deg/s]
  double limR = (dR >= 0.0) ? MaxVel_J18 : -MinVel_J18;
  double scale = 1.0;
  if (fabs(dL) > limL && fabs(dL) > 0.0) scale = fmin(scale, limL / fabs(dL));
  if (fabs(dR) > limR && fabs(dR) > 0.0) scale = fmin(scale, limR / fabs(dR));
  if (scale < 0.0) scale = 0.0;

  *left_dps  = (int32_t)lround(dL * scale);
  *right_dps = (int32_t)lround(dR * scale);
}

// Int32MultiArray のデータ領域を確保して0で初期化
static void initInt32MultiArray(std_msgs__msg__Int32MultiArray* msg, size_t n) {
  rosidl_runtime_c__int32__Sequence__init(&msg->data, n);
  msg->data.size = n;
  for (size_t i = 0; i < n; i++) msg->data.data[i] = 0;
}

static void setRosString(rosidl_runtime_c__String* s, char* buf) {
  s->data = buf;
  s->size = strlen(buf);
  s->capacity = s->size + 1;
}


// すべての関節（アーム・グリッパー・首・車輪）の指令は、モジュール内に未接続の関節があっても受け付ける。
// 未接続の関節には rb_allDriveGoalAngle() が送信しないため、接続されている関節だけが動く。
// ※車輪が片側だけ接続されている場合、/cmd_vel を受けるとその車輪だけが回る（その場で旋回する）。
// ※micro-ROS はシリアル(USB)を通信に使うため、動作中はシリアルに警告を出さない。

//============================== Subscriber callback ==============================
//--左アーム [J1..J6]（接続されている関節だけが動く）
void sub_leftArmCmdDeg_callback(const void * msgin) {
  const std_msgs__msg__Int32MultiArray * msg = (const std_msgs__msg__Int32MultiArray *)msgin;
  if (msg->data.size < ARM_JOINT_NUM) return;   //要素不足は破棄
  for (uint8_t i = 0; i < ARM_JOINT_NUM; i++) setCmd(J1 + i, msg->data.data[i]);
  has_msg_allCmdDeg = true;
}

//--右アーム [J8..J13]（接続されている関節だけが動く）
void sub_rightArmCmdDeg_callback(const void * msgin) {
  const std_msgs__msg__Int32MultiArray * msg = (const std_msgs__msg__Int32MultiArray *)msgin;
  if (msg->data.size < ARM_JOINT_NUM) return;
  for (uint8_t i = 0; i < ARM_JOINT_NUM; i++) setCmd(J8 + i, msg->data.data[i]);
  has_msg_allCmdDeg = true;
}

//--グリッパー [左(J7), 右(J14)]（接続されている側だけが動く）
void sub_gripperCmdDeg_callback(const void * msgin) {
  const std_msgs__msg__Int32MultiArray * msg = (const std_msgs__msg__Int32MultiArray *)msgin;
  if (msg->data.size < GRIPPER_JOINT_NUM) return;
  setCmd(J7,  msg->data.data[0]);
  setCmd(J14, msg->data.data[1]);
  has_msg_allCmdDeg = true;
}

//--首 [yaw(J15), pitch(J16)]（接続されている関節だけが動く）
void sub_headCmdDeg_callback(const void * msgin) {
  const std_msgs__msg__Int32MultiArray * msg = (const std_msgs__msg__Int32MultiArray *)msgin;
  if (msg->data.size < HEAD_JOINT_NUM) return;
  setCmd(J15, msg->data.data[0]);
  setCmd(J16, msg->data.data[1]);
  has_msg_allCmdDeg = true;
}

//--移動体 /cmd_vel → 左右車輪角速度 J17, J18
void sub_cmdVel_callback(const void * msgin) {
  const geometry_msgs__msg__Twist * msg = (const geometry_msgs__msg__Twist *)msgin;
  int32_t left_dps, right_dps;
  cmdVelToWheelDegPerSec(msg->linear.x, msg->angular.z, &left_dps, &right_dps);
  setCmd(J17, left_dps);
  setCmd(J18, right_dps);
  lastCmdVelMs = millis();
  cmdVelActive = true;
  has_msg_allCmdDeg = true;
}


//============================== SETUP ==============================
void ros2Setup(){

  //--指令の初期値は現在姿勢にする（未受信モジュールが0degへ動かないように）
  //  現在角度が読めないまま進むと初期指令が0degになり、最初の指令受信時に全関節が0degへ動くため、
  //  （接続されている関節の）読み込みに失敗した場合はここで停止する（トルクONのまま現在位置を保持）。
  //  未接続の関節には指令を送らないので、読み込み対象外。
  bool pos_ok = false;
  for (uint8_t retry = 0; retry < 5 && !pos_ok; retry++) {
    pos_ok = rb_updateAllJointPositions();
    if (!pos_ok) delay(20);
  }
  if (!pos_ok) {
    Serial.println("ros2Setup: joint position read failed. Halt.");
    error_loop();
  }
  for (uint8_t jn = Jnum_Pos_S; jn <= Jnum_Pos_F; jn++) setCmd(jn, stateDeg(jn));
  for (uint8_t jn = Jnum_Wheel_S; jn <= Jnum_Wheel_F; jn++) setCmd(jn, 0);   //車輪は停止

  //--Nodeの初期設定
  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "kocoa_slave_node", "", &support));

  //--create publisher（関節状態は小さいのでbest effort、Odometryは1パケットに収まらないためreliable）
  //  搭載しないモジュール（dxlrobot_v1_0_5.h の USE_xxx = 0）のトピックは作らない。
#if USE_LEFT_ARM
  RCCHECK(rclc_publisher_init_best_effort(&pub_leftArmStateDeg,  &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "/left_arm/state_deg"));
#endif
#if USE_RIGHT_ARM
  RCCHECK(rclc_publisher_init_best_effort(&pub_rightArmStateDeg, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "/right_arm/state_deg"));
#endif
#if USE_GRIPPER
  RCCHECK(rclc_publisher_init_best_effort(&pub_leftGripperStateDeg,  &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "/left_gripper/state_deg"));
  RCCHECK(rclc_publisher_init_best_effort(&pub_rightGripperStateDeg, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "/right_gripper/state_deg"));
#endif
#if USE_HEAD
  RCCHECK(rclc_publisher_init_best_effort(&pub_headStateDeg, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "/head/state_deg"));
#endif
#if USE_MOBILE_BASE
  RCCHECK(rclc_publisher_init_default(&pub_odom, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "/odom"));
#endif

  //--create timer_callback for publisher
  RCCHECK(rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(STATE_PUB_PERIOD_MS), timer_callback));

  //--create subscriber（搭載しないモジュールの指令トピックは作らない）
#if USE_LEFT_ARM
  RCCHECK(rclc_subscription_init_default(&sub_leftArmCmdDeg,  &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "/left_arm/cmd_deg"));
#endif
#if USE_RIGHT_ARM
  RCCHECK(rclc_subscription_init_default(&sub_rightArmCmdDeg, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "/right_arm/cmd_deg"));
#endif
#if USE_GRIPPER
  RCCHECK(rclc_subscription_init_default(&sub_gripperCmdDeg, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "/gripper/cmd_deg"));
#endif
#if USE_HEAD
  RCCHECK(rclc_subscription_init_default(&sub_headCmdDeg, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "/head/cmd_deg"));
#endif
#if USE_MOBILE_BASE
  RCCHECK(rclc_subscription_init_default(&sub_cmdVel, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/cmd_vel"));
#endif

  //------------------------------message変数の初期化-------------------
  //--MultiArrayは受信・送信ともにデータ領域を確保しておく（しないとagentとうまく通信できない）
  initInt32MultiArray(&msg_leftArmCmdDeg,  ARM_JOINT_NUM);
  initInt32MultiArray(&msg_rightArmCmdDeg, ARM_JOINT_NUM);
  initInt32MultiArray(&msg_gripperCmdDeg,  GRIPPER_JOINT_NUM);
  initInt32MultiArray(&msg_headCmdDeg,     HEAD_JOINT_NUM);
  initInt32MultiArray(&msg_leftArmStateDeg,  ARM_JOINT_NUM);
  initInt32MultiArray(&msg_rightArmStateDeg, ARM_JOINT_NUM);
  initInt32MultiArray(&msg_headStateDeg,     HEAD_JOINT_NUM);
  msg_leftGripperStateDeg.data = 0;
  msg_rightGripperStateDeg.data = 0;

  //--Odometry（frame_idは静的バッファを割り当て、共分散は0のまま）
  memset(&msg_odom, 0, sizeof(msg_odom));
  setRosString(&msg_odom.header.frame_id, odomFrameId);
  setRosString(&msg_odom.child_frame_id,  baseFrameId);
  msg_odom.pose.pose.orientation.w = 1.0;

  //--timer 1個 + subscription 最大5個を1つのexecutorで処理（ハンドル数は最大値で確保）
  RCCHECK(rclc_executor_init(&executor, &support.context, 6, &allocator));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));
#if USE_LEFT_ARM
  RCCHECK(rclc_executor_add_subscription(&executor, &sub_leftArmCmdDeg,  &msg_leftArmCmdDeg,  &sub_leftArmCmdDeg_callback,  ON_NEW_DATA));
#endif
#if USE_RIGHT_ARM
  RCCHECK(rclc_executor_add_subscription(&executor, &sub_rightArmCmdDeg, &msg_rightArmCmdDeg, &sub_rightArmCmdDeg_callback, ON_NEW_DATA));
#endif
#if USE_GRIPPER
  RCCHECK(rclc_executor_add_subscription(&executor, &sub_gripperCmdDeg,  &msg_gripperCmdDeg,  &sub_gripperCmdDeg_callback,  ON_NEW_DATA));
#endif
#if USE_HEAD
  RCCHECK(rclc_executor_add_subscription(&executor, &sub_headCmdDeg,     &msg_headCmdDeg,     &sub_headCmdDeg_callback,     ON_NEW_DATA));
#endif
#if USE_MOBILE_BASE
  RCCHECK(rclc_executor_add_subscription(&executor, &sub_cmdVel,         &msg_cmdVel,         &sub_cmdVel_callback,         ON_NEW_DATA));
#endif

  // 起動時に一度だけAgentと時刻同期する。
  rmw_uros_sync_session(1000);

} //End of Setup

void ros2UpdateTimeSync() {
  static uint32_t last_sync_ms = 0;
  uint32_t now_ms = millis();

  if (now_ms - last_sync_ms >= 10000) {
    last_sync_ms = now_ms;
    rmw_uros_sync_session(10);
  }
}


//---------
void error_loop(){
  while(1){
//    delay(100);
  }
}


//============================== Odometry ==============================
// 車輪の現在位置（J17, J18 の posraw）からオドメトリを更新する。
// 車輪の前進方向は ReverseMode_J17/J18（J[].dir）で補正する。
static void updateOdometry() {
  uint32_t now_ms = millis();
  int32_t rawL = (int32_t)J[J17].posraw.n;
  int32_t rawR = (int32_t)J[J18].posraw.n;

  if (!odomInitialized) {
    odomPrevRawL = rawL;  odomPrevRawR = rawR;  odomPrevMs = now_ms;
    odomInitialized = true;
    return;
  }

  // int32のラップアラウンドを考慮した差分
  int32_t dRawL = (int32_t)((uint32_t)rawL - (uint32_t)odomPrevRawL);
  int32_t dRawR = (int32_t)((uint32_t)rawR - (uint32_t)odomPrevRawR);
  double dt = (now_ms - odomPrevMs) / 1000.0;
  odomPrevRawL = rawL;  odomPrevRawR = rawR;  odomPrevMs = now_ms;

  double dL = J[J17].dir * dRawL * (2.0 * M_PI / DXL_PULSE_PER_REV) * WHEEL_RADIUS_M;  //左車輪移動量 [m]
  double dR = J[J18].dir * dRawR * (2.0 * M_PI / DXL_PULSE_PER_REV) * WHEEL_RADIUS_M;  //右車輪移動量 [m]
  double ds  = (dL + dR) / 2.0;
  double dth = (dR - dL) / WHEEL_TREAD_M;

  odomX  += ds * cos(odomTh + dth / 2.0);
  odomY  += ds * sin(odomTh + dth / 2.0);
  odomTh += dth;

  msg_odom.pose.pose.position.x = odomX;
  msg_odom.pose.pose.position.y = odomY;
  msg_odom.pose.pose.position.z = 0.0;
  msg_odom.pose.pose.orientation.x = 0.0;
  msg_odom.pose.pose.orientation.y = 0.0;
  msg_odom.pose.pose.orientation.z = sin(odomTh / 2.0);
  msg_odom.pose.pose.orientation.w = cos(odomTh / 2.0);

  if (dt > 0.0) {
    msg_odom.twist.twist.linear.x  = ds / dt;
    msg_odom.twist.twist.angular.z = dth / dt;
  }

  if (rmw_uros_epoch_synchronized()) {
    int64_t ns = rmw_uros_epoch_nanos();
    msg_odom.header.stamp.sec     = (int32_t)(ns / 1000000000LL);
    msg_odom.header.stamp.nanosec = (uint32_t)(ns % 1000000000LL);
  }
}


//============================== publisherのtimer callback ==============================
void timer_callback(rcl_timer_t * timer, int64_t last_call_time)
{
  RCLC_UNUSED(last_call_time);

  //-- 同期処理自体はloop()で低頻度実行し、ここでは同期済み時刻だけを取得
  if(rmw_uros_epoch_synchronized()){
    time_ms = rmw_uros_epoch_millis();
    time_ns = rmw_uros_epoch_nanos();
   }

  //-- /cmd_vel が途絶えたら車輪を停止する（通信断時の暴走防止）
  if (cmdVelActive && (millis() - lastCmdVelMs > CMD_VEL_TIMEOUT_MS)) {
    setCmd(J17, 0);
    setCmd(J18, 0);
    cmdVelActive = false;
    has_msg_allCmdDeg = true;
  }

  if (timer == NULL) return;

  //-- 接続されている関節の現在位置を更新（読めた軸だけ更新し、posValid を設定）
  //   読めなかった関節を含むモジュール（未接続を含む）の状態は、その周期は publish しない。
  rb_updateAllJointPositions();

  #if defined(__pub_left_arm_state) && USE_LEFT_ARM
  if (rb_modulePositionsValid(J1, J6)) {
    for (uint8_t i = 0; i < ARM_JOINT_NUM; i++) msg_leftArmStateDeg.data.data[i] = stateDeg(J1 + i);
    RCSOFTCHECK(rcl_publish(&pub_leftArmStateDeg, &msg_leftArmStateDeg, NULL));
  }
  #endif

  #if defined(__pub_right_arm_state) && USE_RIGHT_ARM
  if (rb_modulePositionsValid(J8, J13)) {
    for (uint8_t i = 0; i < ARM_JOINT_NUM; i++) msg_rightArmStateDeg.data.data[i] = stateDeg(J8 + i);
    RCSOFTCHECK(rcl_publish(&pub_rightArmStateDeg, &msg_rightArmStateDeg, NULL));
  }
  #endif

  #if defined(__pub_left_gripper_state) && USE_GRIPPER
  if (J[J7].posValid) {
    msg_leftGripperStateDeg.data = stateDeg(J7);
    RCSOFTCHECK(rcl_publish(&pub_leftGripperStateDeg, &msg_leftGripperStateDeg, NULL));
  }
  #endif

  #if defined(__pub_right_gripper_state) && USE_GRIPPER
  if (J[J14].posValid) {
    msg_rightGripperStateDeg.data = stateDeg(J14);
    RCSOFTCHECK(rcl_publish(&pub_rightGripperStateDeg, &msg_rightGripperStateDeg, NULL));
  }
  #endif

  #if defined(__pub_head_state) && USE_HEAD
  if (rb_modulePositionsValid(J15, J16)) {
    msg_headStateDeg.data.data[0] = stateDeg(J15);   //yaw
    msg_headStateDeg.data.data[1] = stateDeg(J16);   //pitch
    RCSOFTCHECK(rcl_publish(&pub_headStateDeg, &msg_headStateDeg, NULL));
  }
  #endif

  // オドメトリは publish の有無に関わらず積算する（左右の車輪が読めた周期のみ）
  #if USE_MOBILE_BASE
  if (rb_modulePositionsValid(Jnum_Wheel_S, Jnum_Wheel_F)) {
    updateOdometry();
    #ifdef __pub_odom
    RCSOFTCHECK(rcl_publish(&pub_odom, &msg_odom, NULL));
    #endif
  }
  #endif
}
