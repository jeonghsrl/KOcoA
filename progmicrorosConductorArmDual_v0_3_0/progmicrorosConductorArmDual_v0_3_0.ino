#include <micro_ros_arduino.h>
#include <stdio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/int32_multi_array.h>
#include "dynamixelSdkHsrlLib_v0_3_0.h"
#include "dxlrobot_v0_3_0.h"
#include "EducarRos2Lib.h" 

extern DYNAMIXEL_JOINT J[Jnum+1];

#define MicroRos
//#define __WaitSerial_ON              //SerialWait ON

extern void RC100_setup();      //added 09
extern void RC100_update();
uint8_t servoOutputFlag =0;
uint32_t waitTime = 3000;
//------------
//--publisher用変数
extern std_msgs__msg__Int32MultiArray msg_rArmJointDeg;
extern rclc_executor_t executor;

//--subscribe用変数
extern int32_t rArmCmdDeg[12];            //cmdDeg
extern int32_t rArmDegGoals[12];          //raw
extern bool has_msg_rArmCmdDeg;          //subscribeされたか確認

//---------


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

  //RC100_setup();         //Robotis社のJoystick  
  rb_setupDynamixelArm();  //DynamixelRobotSetting
#ifndef MicroRos  
  rArmDegGoals[0]=degreeToRaw(10); rArmDegGoals[1]=degreeToRaw(10); rArmDegGoals[2]=degreeToRaw(10);    //Arm初期ポーズ
  rArmDegGoals[3]=degreeToRaw(30); rArmDegGoals[4]=degreeToRaw(10); rArmDegGoals[5]=degreeToRaw(10);    //Arm初期ポーズ
  rArmDegGoals[6]=degreeToRaw(10); rArmDegGoals[7]=degreeToRaw(10); rArmDegGoals[8]=degreeToRaw(10);    //Arm初期ポーズ
  rArmDegGoals[9]=degreeToRaw(30); rArmDegGoals[10]=degreeToRaw(10); rArmDegGoals[11]=degreeToRaw(10);    //Arm初期ポーズ
  rb_rArmDriveGoalAngle();
#endif  
#ifdef MicroRos
  ros2Setup();
#endif

  delay(100);
         
}


void loop() {
   
 //RC100_update();         //Joystick setup 
 //delay(10);
#ifdef MicroRos 
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1)));
  ros2UpdateTimeSync();

  // 新しい関節角度指令を受信した場合だけDynamixelへSync Writeする。
  if (has_msg_rArmCmdDeg) {
    has_msg_rArmCmdDeg = false;
    for (uint8_t i = 0; i < Jnum; i++) {
      rArmDegGoals[i] = degreeToRaw(rArmCmdDeg[i]);
    }
    rb_rArmDriveGoalAngle();
  }
 #endif
 
/*
  goals[0]=degreeToRaw(30);
  delay(waitTime);
  goals[0]=degreeToRaw(0);
  delay(waitTime);
*/
}

