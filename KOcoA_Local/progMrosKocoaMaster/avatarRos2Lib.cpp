/*
 * KOcoA Master micro-ROS 通信
 * Masterの関節角度から KOcoA Slave 用の指令トピックを生成して publish する（avatarRos2Lib.h 参照）。
 * トピック構成は specKocoaSlave.md「3.1 指令」と同じ。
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

#include <std_msgs/msg/int32_multi_array.h>
#include <geometry_msgs/msg/twist.h>

#include <math.h>

#include "avatarRos2Lib.h"
#include "dxlrobot_v1_0_5.h"

extern DYNAMIXEL_JOINT J[];

// 各モジュールの関節数
#define ARM_JOINT_NUM      6
#define GRIPPER_JOINT_NUM  2   //[左(J7), 右(J14)]
#define HEAD_JOINT_NUM     2

//--micro-ros サポート用
rclc_executor_t executor;  //publisher共通実行体（timerのみ）
rclc_support_t support;    //サポート構造体(１個でいい）
rcl_allocator_t allocator; //動的メモリ管理用（１個でいい）
rcl_node_t node;           //node構造体
rcl_timer_t timer;         //timer構造体

int64_t time_ns;           //Agentとのtime sync用時間変数
int64_t time_ms;

//--Publisher（Slaveへの指令）
rcl_publisher_t pub_leftArmCmdDeg;
rcl_publisher_t pub_rightArmCmdDeg;
rcl_publisher_t pub_gripperCmdDeg;
rcl_publisher_t pub_headCmdDeg;
rcl_publisher_t pub_cmdVel;

std_msgs__msg__Int32MultiArray msg_leftArmCmdDeg;
std_msgs__msg__Int32MultiArray msg_rightArmCmdDeg;
std_msgs__msg__Int32MultiArray msg_gripperCmdDeg;
std_msgs__msg__Int32MultiArray msg_headCmdDeg;
geometry_msgs__msg__Twist      msg_cmdVel;


//============================== ユーティリティ ==============================
// 現在角度[deg]を可動範囲に制限し、四捨五入して返す
static inline int32_t cmdDeg(uint8_t jn) {
  return (int32_t)lround(rb_limitJointAngle(jn, J[jn].ang.n));
}

// Int32MultiArray のデータ領域を確保して0で初期化
static void initInt32MultiArray(std_msgs__msg__Int32MultiArray* msg, size_t n) {
  rosidl_runtime_c__int32__Sequence__init(&msg->data, n);
  msg->data.size = n;
  for (size_t i = 0; i < n; i++) msg->data.data[i] = 0;
}

// ジョイスティック関節の角度 → [-1, 1] の操作量（不感帯つき、可動範囲端で ±1）
static double joystickRatio(uint8_t jn) {
  double ang = J[jn].ang.n;
  if (fabs(ang) <= JOY_DEADZONE_DEG) return 0.0;

  double full = (ang > 0.0) ? J[jn].ang.lim_max : -J[jn].ang.lim_min;   //その方向の可動範囲端 [deg]
  if (full <= JOY_DEADZONE_DEG) return 0.0;

  double ratio = (fabs(ang) - JOY_DEADZONE_DEG) / (full - JOY_DEADZONE_DEG);
  if (ratio > 1.0) ratio = 1.0;
  return (ang > 0.0) ? ratio : -ratio;
}


//============================== SETUP ==============================
void ros2Setup(){

  //--Nodeの初期設定
  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "kocoa_master_node", "", &support));

  //--create publisher（Slave側subscriptionが reliable のため default(reliable) で作成）
  //  搭載しないモジュール（dxlrobot_v1_0_5.h の USE_xxx = 0）のトピックは作らない。
#if USE_LEFT_ARM
  RCCHECK(rclc_publisher_init_default(&pub_leftArmCmdDeg,  &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "/left_arm/cmd_deg"));
#endif
#if USE_RIGHT_ARM
  RCCHECK(rclc_publisher_init_default(&pub_rightArmCmdDeg, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "/right_arm/cmd_deg"));
#endif
#if USE_GRIPPER
  RCCHECK(rclc_publisher_init_default(&pub_gripperCmdDeg,  &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "/gripper/cmd_deg"));
#endif
#if USE_HEAD
  RCCHECK(rclc_publisher_init_default(&pub_headCmdDeg,     &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "/head/cmd_deg"));
#endif
#if USE_MOBILE_BASE
  RCCHECK(rclc_publisher_init_default(&pub_cmdVel,         &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/cmd_vel"));
#endif

  //--create timer_callback for publisher
  RCCHECK(rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(CMD_PUB_PERIOD_MS), timer_callback));

  //--timerのみを executor で処理
  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));

  //------------------------------message変数の初期化-------------------
  //--MultiArrayはデータ領域を確保しておく（しないとagentとうまく通信できない）
  initInt32MultiArray(&msg_leftArmCmdDeg,  ARM_JOINT_NUM);
  initInt32MultiArray(&msg_rightArmCmdDeg, ARM_JOINT_NUM);
  initInt32MultiArray(&msg_gripperCmdDeg,  GRIPPER_JOINT_NUM);
  initInt32MultiArray(&msg_headCmdDeg,     HEAD_JOINT_NUM);
  memset(&msg_cmdVel, 0, sizeof(msg_cmdVel));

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


//============================== publisherのtimer callback ==============================
// 安全のため、モジュール内の関節が1つでも読めなかった周期は、そのモジュールの角度指令を送らない
// （Slaveは直前の指令を保持する）。起動後まだ一度も読めていないモジュールも送らない。
// /cmd_vel はジョイスティックが読めない場合、速度0を送る（Slaveの車輪を止める）。
// 搭載しないモジュール（USE_xxx = 0）のトピックは送らない（USE_MOBILE_BASE = 0 なら /cmd_vel も送らない）。
void timer_callback(rcl_timer_t * timer, int64_t last_call_time)
{
  RCLC_UNUSED(last_call_time);

  //-- 同期処理自体はloop()で低頻度実行し、ここでは同期済み時刻だけを取得
  if(rmw_uros_epoch_synchronized()){
    time_ms = rmw_uros_epoch_millis();
    time_ns = rmw_uros_epoch_nanos();
   }

  if (timer == NULL) return;

  //-- 全関節の現在位置を更新（読めた軸だけ更新し、posValidを設定）
  //   読めなかった関節を含むモジュールの指令は、下の posValid の判定で送らない。
  //   ※micro-ROS はシリアル(USB)を通信に使うため、動作中はシリアルに警告を出さない。
  rb_updateAllJointPositions();

  #if defined(__pub_left_arm_cmd) && USE_LEFT_ARM
  if (rb_modulePositionsValid(J1, J6)) {
    for (uint8_t i = 0; i < ARM_JOINT_NUM; i++) msg_leftArmCmdDeg.data.data[i] = cmdDeg(J1 + i);
    RCSOFTCHECK(rcl_publish(&pub_leftArmCmdDeg, &msg_leftArmCmdDeg, NULL));
  }
  #endif

  #if defined(__pub_right_arm_cmd) && USE_RIGHT_ARM
  if (rb_modulePositionsValid(J8, J13)) {
    for (uint8_t i = 0; i < ARM_JOINT_NUM; i++) msg_rightArmCmdDeg.data.data[i] = cmdDeg(J8 + i);
    RCSOFTCHECK(rcl_publish(&pub_rightArmCmdDeg, &msg_rightArmCmdDeg, NULL));
  }
  #endif

  #if defined(__pub_gripper_cmd) && USE_GRIPPER
  if (J[J7].posValid && J[J14].posValid) {
    msg_gripperCmdDeg.data.data[0] = cmdDeg(J7);    //左
    msg_gripperCmdDeg.data.data[1] = cmdDeg(J14);   //右
    RCSOFTCHECK(rcl_publish(&pub_gripperCmdDeg, &msg_gripperCmdDeg, NULL));
  }
  #endif

  #if defined(__pub_head_cmd) && USE_HEAD
  if (rb_modulePositionsValid(J15, J16)) {
    msg_headCmdDeg.data.data[0] = cmdDeg(J15);      //yaw
    msg_headCmdDeg.data.data[1] = cmdDeg(J16);      //pitch
    RCSOFTCHECK(rcl_publish(&pub_headCmdDeg, &msg_headCmdDeg, NULL));
  }
  #endif

  #if defined(__pub_cmd_vel) && USE_MOBILE_BASE
  if (rb_modulePositionsValid(Jnum_Joy_S, Jnum_Joy_F)) {
    msg_cmdVel.linear.x  = joystickRatio(J17) * MAX_LINEAR_MPS;     //直進
    msg_cmdVel.angular.z = joystickRatio(J18) * MAX_ANGULAR_RADPS;  //旋回
  } else {
    msg_cmdVel.linear.x  = 0.0;    //読めない場合は停止指令
    msg_cmdVel.angular.z = 0.0;
  }
  RCSOFTCHECK(rcl_publish(&pub_cmdVel, &msg_cmdVel, NULL));
  #endif
}
