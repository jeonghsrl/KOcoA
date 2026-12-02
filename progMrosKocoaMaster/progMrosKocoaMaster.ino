#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include "dynamixelSdkHsrlLib_v0_3_1.h"
#include "dxlrobot_v1_0_5.h"
#include "avatarRos2Lib.h"

// KOcoA Master
// 操作者が手で動かすMasterの関節角度を読み取り、KOcoA Slave を動かすための
// ROS 2指令トピック（/left_arm, /right_arm, /gripper, /head の cmd_deg、/cmd_vel）を publish する。
// J17, J18 はジョイスティックとして使い、Slave の /cmd_vel（直進・旋回）を生成する。

//#define __WaitSerial_ON              //SerialWait ON

//--micro-ROS 実行体（avatarRos2Lib.cpp）
extern rclc_executor_t executor;


void setup() {

 //--Serial Comm. setting
 Serial.begin(115200);    //for serial monitor
 #ifdef __WaitSerial_ON
   while(!Serial);        //Wait for Opening Serial Monitor
 #endif
  delay(10);

  set_microros_transports();   //usbでagentに接続する場合
  delay(2000);

  // Masterは読み取り専用のため、Torque OFFのまま初期化する（Homing Offset設定を含む）。
  rb_setupDynamixelArm(false);

  ros2Setup();   //※rb_setupDynamixelArm()の後に呼ぶこと

  delay(100);

}


void loop() {

  // 指令トピックは timer_callback（CMD_PUB_PERIOD_MS 周期）で publish する。
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1)));
  ros2UpdateTimeSync();

}
