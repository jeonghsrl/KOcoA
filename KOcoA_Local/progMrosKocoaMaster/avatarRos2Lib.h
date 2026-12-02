
#ifndef AVATAR_ROS2LIB_H
#define AVATAR_ROS2LIB_H

// KOcoA Master ROS 2トピック構成（specKocoaMaster.md 準拠）
// Masterの関節角度から、KOcoA Slave を動かすための指令トピックを生成して publish する。
// トピック名・型・配列順は specKocoaSlave.md「3.1 指令」と同じ。
//
// | モジュール   | Master関節 | 送信トピック(pub)   | 型                   | 内容                          |
// |--------------|------------|---------------------|----------------------|-------------------------------|
// | 左アーム     | J1～J6     | /left_arm/cmd_deg   | Int32MultiArray      | [J1..J6] [deg]                |
// | 右アーム     | J8～J13    | /right_arm/cmd_deg  | Int32MultiArray      | [J8..J13] [deg]               |
// | グリッパー   | J7, J14    | /gripper/cmd_deg    | Int32MultiArray      | [左 J7, 右 J14] [deg]         |
// | 首           | J15～J16   | /head/cmd_deg       | Int32MultiArray      | [yaw J15, pitch J16] [deg]    |
// | 移動体       | J17, J18   | /cmd_vel            | geometry_msgs/Twist  | J17→linear.x, J18→angular.z   |
//
// ※Slaveの指令subscriptionは reliable のため、Masterの publisher も reliable（default）で作成する。

//--指令トピックのpublishが必要無ければコメントアウト
#define __pub_left_arm_cmd
#define __pub_right_arm_cmd
#define __pub_gripper_cmd
#define __pub_head_cmd
#define __pub_cmd_vel

//--指令トピックのpublish周期 [ms]
//  ※Slaveは /cmd_vel を 500 ms 受信しないと車輪を停止するため、それより十分短くすること。
#define CMD_PUB_PERIOD_MS     50

//--ジョイスティック（J17:直進、J18:旋回）→ /cmd_vel 変換パラメータ（仮値：要実機確認）
//  関節角度が ±JOY_DEADZONE_DEG 以内なら 0。
//  そこから可動範囲端（dxlrobot_v1_0_5.h の MinAng/MaxAng_J17, J18）で最大速度になるよう線形に変換する。
//  ※Slaveの車輪速度上限（progMrosKocoaSlave/dxlrobot_v1_0_5.h の MaxVel_J17/J18 = 150 deg/s）と
//    車輪半径・トレッド（progMrosKocoaSlave/avatarRos2Lib.h）から、
//    MAX_LINEAR_MPS + MAX_ANGULAR_RADPS × WHEEL_TREAD_M / 2 ≦ 150deg/s × WHEEL_RADIUS_M ≒ 0.131 m/s
//    となるように設定する（超えた分はSlave側で左右同比率に縮小される）。
#define JOY_DEADZONE_DEG      3.0     //不感帯 [deg]
#define MAX_LINEAR_MPS        0.10    //最大並進速度 [m/s]（linear.x）
#define MAX_ANGULAR_RADPS     0.20    //最大旋回角速度 [rad/s]（angular.z）


#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

void ros2Setup();              //※rb_setupDynamixelArm()の後に呼ぶこと
void ros2UpdateTimeSync();
void error_loop();

//-- publisherのtimer callback
void timer_callback(rcl_timer_t * timer, int64_t last_call_time);


#endif
