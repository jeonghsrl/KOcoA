/*
 */  
#include <DynamixelSDK.h>
#include <micro_ros_arduino.h>
#include <stdio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>              //timesync用
#include <rosidl_runtime_c/primitives_sequence_functions.h>  // ← これが必要！

#include <std_msgs/msg/int32_multi_array.h>


//----追加
#include <math.h>

#include "EducarRos2Lib.h"
#include "dxlrobot_v0_3_0.h"

extern DYNAMIXEL_JOINT J[];
int32_t rArmCmdDeg[Jnum] = {0};
         
//--Publisher
//--左右車輪角度と角速度のpub用変数
rcl_publisher_t pub_rArmJointDeg;                 //pub用構造体
std_msgs__msg__Int32MultiArray msg_rArmJointDeg;  //pub用message変数 
rclc_executor_t executor;                  //publisher/subscriber共通実行体

//--Subcriber
//--arm目標角度sub用変数     ------added 2025/05/08
rcl_subscription_t sub_rArmCmdDeg;              //subscribe構造体  
std_msgs__msg__Int32MultiArray msg_rArmCmdDeg;  //subscribe topic用message
bool has_msg_rArmCmdDeg = false;              //callbackでmsgがあるかチェック 

//micro-ros サポート用
rclc_support_t support;    //サポート構造体(１個でいい）
rcl_allocator_t allocator; //動的メモリ管理用（１個でいい）
rcl_node_t node;           //node構造体  
rcl_timer_t timer;         //timer構造体

int64_t time_ns;           //Agentとのtime sync用時間変数
int64_t time_ms;           

void sub_rArmCmdDeg_callback(const void * msgin)
{  
  
  const std_msgs__msg__Int32MultiArray * msg = (const std_msgs__msg__Int32MultiArray *)msgin;

   if (msg->data.size < 12 ) return; 
   for (uint8_t i = 0; i < Jnum; i++) rArmCmdDeg[i] = msg->data.data[i];
  
   has_msg_rArmCmdDeg = true;  

    //rb_moveToGoalJointAngle(J[J1].id, 10);
   
}

//--------------------------------------------

/////=======================SETUP================================
void ros2Setup(){

 //--Nodeの初期設定
  allocator = rcl_get_default_allocator();                              //動的メモリ管理
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));            //create init_options 初期オプション設定 
  RCCHECK(rclc_node_init_default(&node, "myArm_node", "", &support));   //create node
 
 //--create publisher
 RCCHECK(rclc_publisher_init_default(&pub_rArmJointDeg,&node,ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs,msg,Int32MultiArray),"rArmJointDeg")); //wheelState 

   
  //--create timer_callback for publisher
  const unsigned int timer_timeout = 20;    //publisher topicの配信時間(ms)
  RCCHECK(rclc_timer_init_default(&timer,&support,RCL_MS_TO_NS(timer_timeout),timer_callback));

  //--create subscriber 
  RCCHECK(rclc_subscription_init_default(&sub_rArmCmdDeg,&node,ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray),"rArmCmdDeg")); 
   
  //--timerとsubscriptionを1つのexecutorで処理
  RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));
  RCCHECK(rclc_executor_add_subscription(&executor, &sub_rArmCmdDeg, &msg_rArmCmdDeg, &sub_rArmCmdDeg_callback, ON_NEW_DATA));
  

  //------------------------------変数の初期化-------------------
  //--init msg_whValue (multiArrayは、これをしておかないとagentとうまく通信できない)
  msg_rArmJointDeg.data.capacity = Jnum;
  msg_rArmJointDeg.data.size = Jnum;
  msg_rArmJointDeg.data.data=(int32_t*) malloc(msg_rArmJointDeg.data.capacity * sizeof(int32_t));
  for (uint8_t i = 0; i < Jnum; i++) msg_rArmJointDeg.data.data[i] = 0;

  rosidl_runtime_c__int32__Sequence__init(&msg_rArmCmdDeg.data, Jnum);
  msg_rArmCmdDeg.data.size = Jnum;
  for (uint8_t i = 0; i < Jnum; i++) msg_rArmCmdDeg.data.data[i] = 0;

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

//-- publisherのtimer callback
void timer_callback(rcl_timer_t * timer, int64_t last_call_time)
{  
  RCLC_UNUSED(last_call_time);

  //-- 同期処理自体はloop()で低頻度実行し、ここでは同期済み時刻だけを取得
  if(rmw_uros_epoch_synchronized()){
    time_ms = rmw_uros_epoch_millis();
    time_ns = rmw_uros_epoch_nanos();  
   }
   
  #ifdef __pub_rArmJointDeg
  //--rArmJointDeg update
  
  if (!rb_updateAllJointPositions()) return;
  for(uint8_t i= Jnum_S; i <= Jnum_F ;i++) msg_rArmJointDeg.data.data[i-1] = (int32_t)J[i].ang.n;
  
  #endif

  if (timer != NULL) {         //publish 
    #ifdef __pub_rArmJointDeg
    RCSOFTCHECK(rcl_publish(&pub_rArmJointDeg, &msg_rArmJointDeg, NULL));
    #endif
  
  }

}
