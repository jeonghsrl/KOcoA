//-- dxlrobotSetup.h 
#define __TONE_ON
#define Deg2Rad      0.0174   


#define Jnum 12       //全体ジョイント数
#define Jnum_S  1     //実行したい関節の開始番号
#define Jnum_F  12     //実行したい関節の終了番号


// Joint Number
#define J1   1     //Joint 1 (XH540) //Right Arm
#define J2   2     //Joint 2 (XH540)
#define J3   3     //Joint 3 (XM430)  
#define J4   4     //Joint 4 (XM430)  
#define J5   5     //Joint 5 (XL330)
#define J6   6     //Joint 6 (XL330)  

#define J7   7     //Joint 7 (XH540) //Left Arm
#define J8   8     //Joint 8 (XH540)
#define J9   9     //Joint 9 (XM430)   
#define J10   10     //Joint 10 (XM430)  
#define J11   11     //Joint 11 (XL330)
#define J12   12     //Joint 12 (XL330)

// Dynamixel Joint ID      //整理必要
#define J1_id     1        //XH540-W150-R ( rpm, Nm) 
#define J2_id     2        //XH540-W150-R ( rpm, Nm) 
#define J3_id     3        //430-W150-R ( rpm, Nm) 
#define J4_id     4        //430-W270-R ( rpm, Nm) 
#define J5_id     5        //XL330-W150-R ( rpm, Nm) 
#define J6_id     6        //XL330-W150-R ( rpm, Nm) 

#define J7_id     7       //XH540-W270-R ( rpm, Nm) 
#define J8_id     8        //XH540-W150-R ( rpm, Nm) 
#define J9_id     9        //430-W150-R ( rpm, Nm) 
#define J10_id    10        //430-W270-R ( rpm, Nm) 
#define J11_id    11        //XL330-W150-R ( rpm, Nm) 
#define J12_id    12        //XL330-W150-R ( rpm, Nm) 


/*----homingoffsetを使ってoffset角度を任意の角度に設定する場合----------------*/
//関節を手動で望ましい姿勢にした状態で、プログラムを実行。その時の角度を記入）
#define OffsetDxlAng_J1 270 //270
#define OffsetDxlAng_J2 90 //90
#define OffsetDxlAng_J3 180 //180
#define OffsetDxlAng_J4 90 //90
#define OffsetDxlAng_J5 180 //180
#define OffsetDxlAng_J6 180 //180

#define OffsetDxlAng_J7 90 //270
#define OffsetDxlAng_J8 90 //90
#define OffsetDxlAng_J9 180 //180
#define OffsetDxlAng_J10 90 //90
#define OffsetDxlAng_J11 180 //180
#define OffsetDxlAng_J12 180 //180


//----初期姿勢角度 (上の姿勢になったときに、関節角度を何度にしたいかを記入)
#define InitAng_J1 0       
#define InitAng_J2 0
#define InitAng_J3 0
#define InitAng_J4 0 
#define InitAng_J5 0 
#define InitAng_J6 0

#define InitAng_J7 0       
#define InitAng_J8 0
#define InitAng_J9 0
#define InitAng_J10 0 
#define InitAng_J11 0 
#define InitAng_J12 0


//Reverse mode設定:-1  設定してない：1
#define ReverseMode_J1 1       
#define ReverseMode_J2 -1 
#define ReverseMode_J3 1
#define ReverseMode_J4 1 
#define ReverseMode_J5 1 
#define ReverseMode_J6 1  

#define ReverseMode_J7 -1       
#define ReverseMode_J8 1 
#define ReverseMode_J9 -1
#define ReverseMode_J10 -1 
#define ReverseMode_J11 -1 
#define ReverseMode_J12 -1

// Homing Offset適用後の関節座標系における可動範囲 [deg]
// 実機の機械的可動範囲に合わせて変更すること。
#define MinAng_J1  -180.0
#define MaxAng_J1   180.0
#define MinAng_J2  -180.0
#define MaxAng_J2   180.0
#define MinAng_J3  -180.0
#define MaxAng_J3   180.0
#define MinAng_J4  -180.0
#define MaxAng_J4   180.0
#define MinAng_J5  -180.0
#define MaxAng_J5   180.0
#define MinAng_J6  -180.0
#define MaxAng_J6   180.0
#define MinAng_J7  -180.0
#define MaxAng_J7   180.0
#define MinAng_J8  -180.0
#define MaxAng_J8   180.0
#define MinAng_J9  -180.0
#define MaxAng_J9   180.0
#define MinAng_J10 -180.0
#define MaxAng_J10  180.0
#define MinAng_J11 -180.0
#define MaxAng_J11  180.0
#define MinAng_J12 -180.0
#define MaxAng_J12  180.0


//void SetupParameter();

/* state valuable struct */
typedef struct __state{
  double statetime;           //time

  double offset;               //オフセット値
  double lim_max,lim_min;      //limitValue value
  double ori;
  double init;
  double i,i_buf;              //initial value
  double n,n_buf;              //now value
  double d,d_buf;              //desired value       
  
  double s,s_buf;              // start value
  double f,f_buf;              // final value
  double g,g_buf;              // goal value
  
}STATE;


/* Dynamixel Joint Struct */
typedef struct __dynaJoint_type{

  uint8_t jn;
  uint8_t id;           
  int8_t  dir;

  int32_t dxlHomingoffset;     //dynamixel homming offset
  STATE posraw,velraw,accRaw;         // dynamixel raw 
  STATE dxlAng,dxlVel,dxlAcc;         // dynamixel angle
  STATE curraw;                    // dynamixel current
 
  double dynPul2Deg, dynDeg2Pul;      // dynamixel pulse angle 変換係数 

  STATE curmA; 
  STATE th,dth,ddth;                  // system coord. angle [rad]        
  STATE ang,dang,ddang;               // system coord. angle [deg] 
  STATE x,dx,ddx;                     // system coord. dist  [mm]                                                    

  double gearRatio;                  // dxl to system 状態変換係数（ギア比など）    
  uint8_t revmode;                   // reverse mode 状態変数
 
  //pid 
  double kp_j, ki_j, kd_j;           /* PID gain for joint control */ 

}DYNAMIXEL_JOINT;


//----------------------------------------

void rb_setupParameter();

void rb_calBulkPosVelCur(const uint8_t* ids, uint8_t id_count);  //全関節のpos,vel,cur態計算
bool rb_calOneJointAngle(uint8_t id);     //１関節のみの関節位置・速度計算 
void rb_moveToGoalJointAngleWithPause(uint8_t id, float ang_g, float ang_thres ); //目標関節位置になるまで待つ
void rb_moveToGoalJointAngle(uint8_t id, float ang_g); //目標関節位置degまで移動(※動作未確認)
void rb_moveGoalJointAngVel(uint8_t id, float angVel); //目標角速度deg/sで移動 (※動作未確認）
void rb_moveGoalCurrent_mA(uint8_t id, float current_mA);// 目標電流mAで移動  (※動作未確認)
bool rb_setExtendedPositonModeWithHomingOffset(uint8_t jn, uint32_t accProfile, uint32_t velProfile, float OffsetDxlAng, float InitAng, bool enable_torque_after_init);
bool rb_setJointAngleLimit(uint8_t jn, float min_angle, float max_angle);
float rb_limitJointAngle(uint8_t jn, float target_angle);


bool rb_calSyncPositions(const uint8_t* ids, uint8_t id_count); //全関節のpos, vel 状態計算 (xc330がcurrentがない）20250929
bool rb_updateAllJointPositions();
void rb_setupDynamixelArm(bool enable_torque_after_init);
void rb_rMArmSyncRead();  //read all joint angle
void rb_rMArmDriveGoalAngle();  // driveGoalAngle



