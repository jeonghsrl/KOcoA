#include <micro_ros_arduino.h>
#include <stdio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/int32_multi_array.h>
#include "dynamixelSdkHsrlLib_v0_3_0.h"
#include "dxlrobot_v0_3_0.h"
#include "EducarRos2Lib_v0_3_0.h"

extern DYNAMIXEL_JOINT J[Jnum+1];

#define MicroRos
//#define __Actuation               //Comment out for Master version
//#define __WaitSerial_ON              //SerialWait ON

extern void RC100_setup();      //added 09
extern void RC100_update();
uint8_t servoOutputFlag =0;
uint32_t waitTime = 3000;
//------------
//--publisher用変数
extern std_msgs__msg__Int32MultiArray msg_rMArmJointDeg;
extern rclc_executor_t executor;

//--subscribe用変数
int32_t rMArmCmdDeg[Jnum];            //cmdDeg
extern int32_t rMArmDegGoals[Jnum];       //raw
extern bool has_msg_rMArmCmdDeg;          //subscribeされたか確認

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
  // 現在は読取り専用なのでTorque OFFのまま初期化。
  // 将来自重補償等でActuationを有効にした場合は、安全同期後にTorque ONする。
  #ifdef __Actuation
    rb_setupDynamixelArm(true);
  #else
    rb_setupDynamixelArm(false);
  #endif
/*  
  Serial.println("Go to Init Angle: ");
  rb_rMArmDriveGoalAngle();  //0に移動
  delay(5000);
  Serial.println("Done");
*/
#ifndef __Actuation    
  // for master motion 
  for(uint8_t i=Jnum_S; i<= Jnum_F; i++) {
    torqueOFF(i);
  }
#endif 
  
  
#ifdef MicroRos
  ros2Setup();
#endif

  delay(100);
         
}


void loop() {
   
 //RC100_update();         //Joystick setup 
#ifdef MicroRos 
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1)));
  ros2UpdateTimeSync();

#ifdef __Actuation
  // Actuation有効時も、新しい指令を受信した場合だけSync Writeする。
  if (has_msg_rMArmCmdDeg) {
    has_msg_rMArmCmdDeg = false;
    for(uint8_t i = 0; i < Jnum; i++) {
      rMArmDegGoals[i] = degreeToRaw(rMArmCmdDeg[i]);
    }
    rb_rMArmDriveGoalAngle();
  }
#else
  has_msg_rMArmCmdDeg = false;
#endif  
 
   
 #endif
 
 #ifndef MicroRos    //for test（割り込み内でDynamixel通信しない）
  static uint8_t test_joint = 0;
  static bool return_to_zero = false;
  static uint32_t last_test_ms = 0;
  if (millis() - last_test_ms >= waitTime) {
    last_test_ms = millis();
    rMArmDegGoals[test_joint] = degreeToRaw(return_to_zero ? 0 : 30);
    rb_rMArmDriveGoalAngle();
    test_joint++;
    if (test_joint >= Jnum) {
      test_joint = 0;
      return_to_zero = !return_to_zero;
    }
  }
#endif
}
