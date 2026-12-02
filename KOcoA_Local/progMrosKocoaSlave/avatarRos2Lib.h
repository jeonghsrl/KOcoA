
#ifndef AVATAR_ROS2LIB_H
#define AVATAR_ROS2LIB_H

// ROS 2トピック構成（specKocoaSlave.md「3. ROS 2トピック」準拠）
//
// | モジュール   | 関節     | 指令トピック(sub)        | 型               | 状態トピック(pub)          | 型               |
// |--------------|----------|--------------------------|------------------|----------------------------|------------------|
// | 左アーム     | J1～J6   | /left_arm/cmd_deg        | Int32MultiArray  | /left_arm/state_deg        | Int32MultiArray  |
// | 右アーム     | J8～J13  | /right_arm/cmd_deg       | Int32MultiArray  | /right_arm/state_deg       | Int32MultiArray  |
// | 左グリッパー | J7       | /gripper/cmd_deg ※      | Int32MultiArray  | /left_gripper/state_deg    | Int32            |
// | 右グリッパー | J14      | （同上）                 |                  | /right_gripper/state_deg   | Int32            |
// | 首           | J15～J16 | /head/cmd_deg            | Int32MultiArray  | /head/state_deg            | Int32MultiArray  |
// | 移動体       | J17～J18 | /cmd_vel                 | geometry_msgs/Twist | /odom                   | nav_msgs/Odometry |
//
// ※グリッパーの指令は、micro_ros_arduino 2.0.7 のsubscription上限(RMW_UXRCE_MAX_SUBSCRIPTIONS=5)に収めるため、
//   /gripper/cmd_deg [左(J7), 右(J14)] の1トピックにしている（specKocoaSlave.md 3.4）。状態は左右別トピック。
//
// 配列順: 左アーム[J1..J6]、右アーム[J8..J13]、グリッパー[左(J7), 右(J14)]、首[yaw(J15), pitch(J16)]。角度の単位はdeg。
// /cmd_vel は linear.x[m/s]（前後）、angular.z[rad/s]（旋回）を左右車輪速度へ変換する。

//--状態トピックのpublishが必要無ければコメントアウト
#define __pub_left_arm_state
#define __pub_right_arm_state
#define __pub_left_gripper_state
#define __pub_right_gripper_state
#define __pub_head_state
#define __pub_odom

//--状態トピックのpublish周期 [ms]
#define STATE_PUB_PERIOD_MS   20

//--移動体（差動二輪）パラメータ（仮値：要実機確認）
#define WHEEL_RADIUS_M        0.100   //車輪半径 [m]
#define WHEEL_TREAD_M         0.455   //左右車輪間距離（トレッド） [m]
#define CMD_VEL_TIMEOUT_MS    500     //この時間 /cmd_vel が来なければ車輪を停止 [ms]

//--オドメトリのフレーム名
#define ODOM_FRAME_ID         "odom"
#define BASE_FRAME_ID         "base_link"


#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

void ros2Setup();              //※rb_setupDynamixelArm()の後に呼ぶこと（現在姿勢を初期指令にするため）
void ros2UpdateTimeSync();
void error_loop();

//-- publisherのtimer callback
void timer_callback(rcl_timer_t * timer, int64_t last_call_time);

//-- subscriberのcallback
void sub_leftArmCmdDeg_callback(const void * msgin);
void sub_rightArmCmdDeg_callback(const void * msgin);
void sub_gripperCmdDeg_callback(const void * msgin);
void sub_headCmdDeg_callback(const void * msgin);
void sub_cmdVel_callback(const void * msgin);


#endif
