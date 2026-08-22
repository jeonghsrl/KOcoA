
#ifndef Ros2robocar_h
#define Ros2robocar_h   

//--topicのpublishが必要無ければコメントアウト
#define __pub_rArmJointDeg


#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

void ros2Setup();
void ros2UpdateTimeSync();
void error_loop();

//-- publisherのtimer callback
void timer_callback(rcl_timer_t * timer, int64_t last_call_time);

//-- subscriberのcallback
void sub_rArmCmdDeg_callback(const void * msgin);


#endif
