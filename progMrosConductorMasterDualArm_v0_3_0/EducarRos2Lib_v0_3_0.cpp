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

#include "EducarRos2Lib_v0_3_0.h"
#include "dxlrobot_v0_3_0.h"

extern DYNAMIXEL_JOINT J[];
extern int32_t rMArmCmdDeg[];
         
//--Publisher
//--左右車輪角度と角速度のpub用変数
rcl_publisher_t pub_rMArmJointDeg;                 //pub用構造体
std_msgs__msg__Int32MultiArray msg_rMArmJointDeg;  //pub用message変数 
rclc_executor_t executor;                  //publisher/subscriber共通実行体

//--Subcriber
//--arm目標角度sub用変数     ------added 2025/05/08
rcl_subscription_t sub_rMArmCmdDeg;              //subscribe構造体  
std_msgs__msg__Int32MultiArray msg_rMArmCmdDeg;  //subscribe topic用message
bool has_msg_rMArmCmdDeg = false;              //callbackでmsgがあるかチェック 

//micro-ros サポート用
rclc_support_t support;    //サポート構造体(１個でいい）
rcl_allocator_t allocator; //動的メモリ管理用（１個でいい）
rcl_node_t node;           //node構造体  
rcl_timer_t timer;         //timer構造体

int64_t time_ns;           //Agentとのtime sync用時間変数
int64_t time_ms;           

void sub_rMArmCmdDeg_callback(const void * msgin)
{  
  
  const std_msgs__msg__Int32MultiArray * msg = (const std_msgs__msg__Int32MultiArray *)msgin;

   if (msg->data.size < Jnum) return;
   for (uint8_t i = 0; i < Jnum; i++) rMArmCmdDeg[i] = msg->data.data[i];

   // tone(BDPIN_BUZZER, 700, 150);
    has_msg_rMArmCmdDeg = true;  
 
   
}

//--------------------------------------------

/////=======================SETUP================================
void ros2Setup(){

 //--Nodeの初期設定
  allocator = rcl_get_default_allocator();                              //動的メモリ管理
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));            //create init_options 初期オプション設定 
  RCCHECK(rclc_node_init_default(&node, "myMArm_node", "", &support));   //create node
 
 //--create publisher
// RCCHECK(rclc_publisher_init_default(&pub_rMArmJointDeg,&node,ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs,msg,Int32MultiArray),"rMArmJointDeg")); //wheelState 
   RCCHECK(rclc_publisher_init_default(&pub_rMArmJointDeg,&node,ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs,msg,Int32MultiArray),"rArmCmdDeg")); 
   
  //--create timer_callback for publisher
  const unsigned int timer_timeout = 50;    //publisher topicの配信時間(ms)
  RCCHECK(rclc_timer_init_default(&timer,&support,RCL_MS_TO_NS(timer_timeout),timer_callback));

  //--create subscriber 
  RCCHECK(rclc_subscription_init_default(&sub_rMArmCmdDeg,&node,ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray),"rMArmCmdDeg")); 
   
  //--timerとsubscriptionを1つのexecutorで処理
  RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));
  RCCHECK(rclc_executor_add_subscription(&executor, &sub_rMArmCmdDeg, &msg_rMArmCmdDeg, &sub_rMArmCmdDeg_callback, ON_NEW_DATA));
  

  //------------------------------変数の初期化-------------------
  //--init msg_whValue (multiArrayは、これをしておかないとagentとうまく通信できない)
  msg_rMArmJointDeg.data.capacity = Jnum;
  msg_rMArmJointDeg.data.size = Jnum;
  msg_rMArmJointDeg.data.data=(int32_t*) malloc(msg_rMArmJointDeg.data.capacity * sizeof(int32_t));
  for (uint8_t i = 0; i < Jnum; i++) msg_rMArmJointDeg.data.data[i] = 0;

  rosidl_runtime_c__int32__Sequence__init(&msg_rMArmCmdDeg.data, Jnum);
  msg_rMArmCmdDeg.data.size = Jnum;
  for (uint8_t i = 0; i < Jnum; i++) msg_rMArmCmdDeg.data.data[i] = 0;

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

  //-- 時刻同期自体はloop()で低頻度実行
  if(rmw_uros_epoch_synchronized()){
    time_ms = rmw_uros_epoch_millis();
    time_ns = rmw_uros_epoch_nanos();  
   }
   
  #ifdef __pub_rMArmJointDeg
  //--rMArmJointDeg update

  bool all_joints_updated = rb_updateAllJointPositions();
  if (!all_joints_updated) {
    static uint32_t last_read_warning_ms = 0;
    uint32_t now_ms = millis();
    if (now_ms - last_read_warning_ms >= 1000) {
      last_read_warning_ms = now_ms;
      Serial.println("Joint read incomplete; publishing previous values for missing joints.");
    }
  }
  for(uint8_t i= Jnum_S; i <= Jnum_F ;i++) msg_rMArmJointDeg.data.data[i-1] = (int32_t)J[i].ang.n;

  /*
  msg_rMArmJointDeg.data.data[0] = (int32_t)J[J1].ang.n;    
  */
  
  #endif

  if (timer != NULL) {         //publish 
    #ifdef __pub_rMArmJointDeg
    RCSOFTCHECK(rcl_publish(&pub_rMArmJointDeg, &msg_rMArmJointDeg, NULL));
    #endif
  
  }

}
