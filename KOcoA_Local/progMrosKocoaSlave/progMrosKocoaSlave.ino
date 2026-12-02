#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include "dynamixelSdkHsrlLib_v0_3_1.h"
#include "dxlrobot_v1_0_5.h"
#include "avatarRos2Lib.h"

#define MicroRos
//#define __WaitSerial_ON              //SerialWait ON

//--micro-ROS 実行体（avatarRos2Lib.cpp）
extern rclc_executor_t executor;

//--各指令トピック（/left_arm, /right_arm, /gripper, /head の cmd_deg、/cmd_vel）の受信結果
extern int32_t allCmdDeg[Jnum];          //全関節の指令（J1～J16:角度[deg]、J17～J18:車輪角速度[deg/s]）
extern int32_t allDegGoals[Jnum];        //Dynamixel送信用 raw値
extern bool has_msg_allCmdDeg;          //いずれかの指令が更新されたらtrue


void setup() {

 //--Serial Comm. setting
 Serial.begin(115200);    //for serial monitor
 #ifdef __WaitSerial_ON
   while(!Serial);        //Wait for Opening Serial Monitor
 #endif
  delay(10);

#ifdef MicroRos
  set_microros_transports();   //usbでagentに接続する場合
  delay(2000);
#endif

  rb_setupDynamixelArm();  //DynamixelRobotSetting
#ifndef MicroRos
  // 初期ポーズ：J1～J16（アーム・グリッパー・首）は0deg、J17～J18（車輪）は速度0deg/s
  for (uint8_t i = 0; i < Jnum; i++) allDegGoals[i] = degreeToRaw(0);
  rb_allDriveGoalAngle();
#endif
#ifdef MicroRos
  ros2Setup();   //※rb_setupDynamixelArm()の後に呼ぶこと（現在姿勢を指令の初期値にするため）
#endif

  delay(100);

}


void loop() {

#ifdef MicroRos
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1)));
  ros2UpdateTimeSync();

  // 新しい関節角度指令を受信した場合だけDynamixelへSync Writeする。
  if (has_msg_allCmdDeg) {
    has_msg_allCmdDeg = false;
    for (uint8_t i = 0; i < Jnum; i++) {
      allDegGoals[i] = degreeToRaw(allCmdDeg[i]);
    }
    rb_allDriveGoalAngle();
  }
#endif

}
