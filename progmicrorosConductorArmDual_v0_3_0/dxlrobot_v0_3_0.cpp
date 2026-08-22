#include <DynamixelSDK.h>
#include "dynamixelSdkHsrlLib_v0_3_0.h"
#include "dxlrobot_v0_3_0.h"

DYNAMIXEL_JOINT J[Jnum+1];

#define __rMArm
#define __lMArm

// 使用するDynamixel ID（3つ）
const uint8_t dxlIds[] = {J1_id, J2_id, J3_id, J4_id, J5_id, J6_id, J7_id, J8_id, J9_id, J10_id, J11_id, J12_id};
const uint8_t dxlCnt = sizeof(dxlIds) / sizeof(dxlIds[0]);
const uint8_t dxlIdsRead[] = {J1_id, J2_id, J3_id, J4_id};
const uint8_t dxlCntRead = sizeof(dxlIdsRead) / sizeof(dxlIdsRead[0]);
int32_t rArmDegGoals[dxlCnt] = {0,0,0,0,0,0,0,0,0,0,0,0};
int32_t positions_out[dxlCnt]= {0,0,0,0,0,0,0,0,0,0,0,0};

uint32_t profileVel = 300;   //
uint32_t profileAcc = 50;   //

void rb_setupParameter(){

 J[J1].jn   = J1;
 J[J1].id   = J1_id;
 J[J1].dir = ReverseMode_J1; 

 J[J2].jn   = J2;
 J[J2].id   = J2_id;
 J[J2].dir = ReverseMode_J2; 

 J[J3].jn   = J3;
 J[J3].id   = J3_id;
 J[J3].dir = ReverseMode_J3; 

 J[J4].jn   = J4;
 J[J4].id   = J4_id;
 J[J4].dir = ReverseMode_J4; 

 J[J5].jn   = J5;
 J[J5].id   = J5_id;
 J[J5].dir = ReverseMode_J5; 

 J[J6].jn   = J6;
 J[J6].id   = J6_id;
 J[J6].dir = ReverseMode_J6; 

 J[J7].jn   = J7;
 J[J7].id   = J7_id;
 J[J7].dir = ReverseMode_J7; 

 J[J8].jn   = J8;
 J[J8].id   = J8_id;
 J[J8].dir = ReverseMode_J8; 

 J[J9].jn   = J9;
 J[J9].id   = J9_id;
 J[J9].dir = ReverseMode_J9; 

 J[J10].jn   = J10;
 J[J10].id   = J10_id;
 J[J10].dir = ReverseMode_J10; 

 J[J11].jn   = J11;
 J[J11].id   = J11_id;
 J[J11].dir = ReverseMode_J11; 

 J[J12].jn   = J12;
 J[J12].id   = J12_id;
 J[J12].dir = ReverseMode_J12; 
 
}

 
void rb_setupDynamixelArm(){
  bool initialization_success = true;
  
  //ジョイントセットアップ
  rb_setupParameter();
  
  //※dynamixel必ず初期化
  dynamixelInitialize();
  
  //※Dynamixelの認識(ping)
  #ifdef __rMArm
  for(int i=0; i<6; i++)  recognitionDynamixel(dxlIds[i]);
    initialization_success &= rb_setExtendedPositonModeWithHomingOffset(J[J1].jn, profileAcc, profileVel, OffsetDxlAng_J1, InitAng_J1); delay(10);
    initialization_success &= rb_setExtendedPositonModeWithHomingOffset(J[J2].jn, profileAcc, profileVel, OffsetDxlAng_J2, InitAng_J2);delay(10);
    initialization_success &= rb_setExtendedPositonModeWithHomingOffset(J[J3].jn, profileAcc, profileVel, OffsetDxlAng_J3, InitAng_J3);delay(10);
    initialization_success &= rb_setExtendedPositonModeWithHomingOffset(J[J4].jn, profileAcc, profileVel, OffsetDxlAng_J4, InitAng_J4);delay(10);
    initialization_success &= rb_setExtendedPositonModeWithHomingOffset(J[J5].jn, profileAcc, profileVel, OffsetDxlAng_J5, InitAng_J5);delay(10);
    initialization_success &= rb_setExtendedPositonModeWithHomingOffset(J[J6].jn, profileAcc, profileVel, OffsetDxlAng_J6, InitAng_J6);delay(10);
 #endif 
 #ifdef __lMArm 
  //※Dynamixelの認識(ping)
  for(int i=6; i<dxlCnt; i++)  recognitionDynamixel(dxlIds[i]);
   initialization_success &= rb_setExtendedPositonModeWithHomingOffset(J[J7].jn, profileAcc, profileVel, OffsetDxlAng_J7, InitAng_J7); delay(10);
   initialization_success &= rb_setExtendedPositonModeWithHomingOffset(J[J8].jn, profileAcc, profileVel, OffsetDxlAng_J8, InitAng_J8);delay(10);
   initialization_success &= rb_setExtendedPositonModeWithHomingOffset(J[J9].jn, profileAcc, profileVel, OffsetDxlAng_J9, InitAng_J9);delay(10);
   initialization_success &= rb_setExtendedPositonModeWithHomingOffset(J[J10].jn, profileAcc, profileVel, OffsetDxlAng_J10, InitAng_J10);delay(10);
   initialization_success &= rb_setExtendedPositonModeWithHomingOffset(J[J11].jn, profileAcc, profileVel, OffsetDxlAng_J11, InitAng_J11);delay(10);
   initialization_success &= rb_setExtendedPositonModeWithHomingOffset(J[J12].jn, profileAcc, profileVel, OffsetDxlAng_J12, InitAng_J12);delay(10);
 #endif 

  if (!initialization_success) {
    for (uint8_t i = 0; i < dxlCnt; i++) torqueOFF(dxlIds[i]);
    Serial.println("Dynamixel initialization failed. All torque disabled.");

    // 初期化失敗警告：通常の通知音と区別できる低音を3回鳴らす。
    for (uint8_t i = 0; i < 3; i++) {
      tone(BDPIN_BUZZER, 200, 400);
      delay(600);
    }

    while (1) delay(1000);
  }

  // Homing Offsetによる初期関節角度の設定後に、関節座標系の可動範囲を設定する。
  rb_setJointAngleLimit(J1,  MinAng_J1,  MaxAng_J1);
  rb_setJointAngleLimit(J2,  MinAng_J2,  MaxAng_J2);
  rb_setJointAngleLimit(J3,  MinAng_J3,  MaxAng_J3);
  rb_setJointAngleLimit(J4,  MinAng_J4,  MaxAng_J4);
  rb_setJointAngleLimit(J5,  MinAng_J5,  MaxAng_J5);
  rb_setJointAngleLimit(J6,  MinAng_J6,  MaxAng_J6);
  rb_setJointAngleLimit(J7,  MinAng_J7,  MaxAng_J7);
  rb_setJointAngleLimit(J8,  MinAng_J8,  MaxAng_J8);
  rb_setJointAngleLimit(J9,  MinAng_J9,  MaxAng_J9);
  rb_setJointAngleLimit(J10, MinAng_J10, MaxAng_J10);
  rb_setJointAngleLimit(J11, MinAng_J11, MaxAng_J11);
  rb_setJointAngleLimit(J12, MinAng_J12, MaxAng_J12);

  Serial.println("Initilizing Finish");

  if (!rb_updateAllJointPositions()) {
    Serial.println("Initial joint position read failed");
  }

  for(uint8_t i=Jnum_S;i<(Jnum_F+1);i++){
    setTimeBasedProfile(J[i].id , 0 );
  }
  
  for(uint8_t i=Jnum_S;i<(Jnum_F+1);i++){
   Serial.print("posraw.n: "); Serial.print(J[i].posraw.n);
   Serial.print("ang.n: ");Serial.print(J[i].ang.n);
   Serial.print("th.n: ");Serial.println(J[i].th.n);
   }
         
}

////////////////////
void rb_rArmDriveGoalAngle(){
    // Sync指令も送信直前に関節角度範囲へ制限する。
    for (uint8_t i = 0; i < dxlCnt; i++) {
      uint8_t jn = i + 1;
      float target_angle = rawToDegree(rArmDegGoals[i]);
      rArmDegGoals[i] = degreeToRaw(rb_limitJointAngle(jn, target_angle));
    }

    if (!writeSyncGoalPositionsCount(dxlIds, dxlCnt,rArmDegGoals)) {
     Serial.println("Failed to write goal positions");  
    }
}

//---   Homing Offset設定込みのExtendedPositionMode設定
bool rb_setExtendedPositonModeWithHomingOffset(uint8_t jn, uint32_t accProfile, uint32_t velProfile, float OffsetDxlAng, float InitAng){
    J[jn].dxlHomingoffset =
        -1 * J[jn].dir * degreeToRaw(OffsetDxlAng) + degreeToRaw(InitAng);

    return configureExtendedPositionModeWithHomingOffsetSafe(
        J[jn].id, accProfile, velProfile, J[jn].dxlHomingoffset);
}

bool rb_setJointAngleLimit(uint8_t jn, float min_angle, float max_angle) {
  if (jn < 1 || jn > Jnum || min_angle > max_angle) {
    Serial.print("Invalid joint angle limit: J");
    Serial.println(jn);
    return false;
  }

  J[jn].ang.lim_min = min_angle;
  J[jn].ang.lim_max = max_angle;
  return true;
}

float rb_limitJointAngle(uint8_t jn, float target_angle) {
  if (jn < 1 || jn > Jnum) return target_angle;
  if (target_angle < J[jn].ang.lim_min) return J[jn].ang.lim_min;
  if (target_angle > J[jn].ang.lim_max) return J[jn].ang.lim_max;
  return target_angle;
}

//------------- Interface 
bool rb_calSyncPositions(const uint8_t* ids, uint8_t id_count){

  int32_t positions[id_count];

  if (!readSyncPositionsCount(ids, id_count, positions)) return false;

  for (uint8_t i = 0; i < id_count; i++){
   J[i+1].posraw.n = positions[i];
   J[i+1].ang.n = rawToDegree(positions[i]); 
   J[i+1].th.n = J[i+1].ang.n*Deg2Rad; 
  }

  return true;
}

bool rb_updateAllJointPositions() {
  return rb_calSyncPositions(dxlIds, dxlCnt);
}


void rb_calBulkPosVelCur(const uint8_t* ids, uint8_t id_count){

  int32_t positions[id_count],velocities[id_count];
  int16_t currents[id_count];

  readBulkPosVelCur(ids, id_count, positions, velocities, currents);

  for (uint8_t i = 0; i < id_count; i++){
   J[i+1].posraw.n = positions[i];
   J[i+1].ang.n = rawToDegree(positions[i]); 
   J[i+1].th.n = J[i+1].ang.n*Deg2Rad; 
   J[i+1].velraw.n = velocities[i];
   J[i+1].dang.n = rawToDegree(velocities[i]); 
   J[i+1].dth.n = J[i+1].dang.n*Deg2Rad; 
   J[i+1].curraw.n = currents[i];
   J[i+1].curmA.n = rawToCurrentMilliAmp(currents[i]); 
  }
}


void rb_moveToGoalJointAngleWithPause(uint8_t id, float degree, float ang_thres ){

  J[id].ang.g = rb_limitJointAngle(id, degree);
  
  moveRawPosition(id,degreeToRaw(J[id].ang.g));  

  while(fabs(J[id].ang.g-J[id].ang.n) > ang_thres){
      rb_calOneJointAngle(id);    //DXLパルスから現在角度取得      
    }
    #ifdef __TONE_ON 
    tone(BDPIN_BUZZER, 700, 150);
   #endif 
   
}

void rb_moveToGoalJointAngle(uint8_t id, float degree){

  J[id].ang.g = rb_limitJointAngle(id, degree);
  
  moveRawPosition(id,degreeToRaw(J[id].ang.g));  

    #ifdef __TONE_ON 
    tone(BDPIN_BUZZER, 700, 150);
   #endif 
   
}


void rb_moveGoalJointAngVel(uint8_t id, float angVel){

  J[id].dang.g = angVel;
  
  moveRawAngVel(id,degreeToRaw(J[id].dang.g));  

    #ifdef __TONE_ON 
    tone(BDPIN_BUZZER, 700, 150);
   #endif 
   
}

void rb_moveGoalCurrent_mA(uint8_t id, float current_mA){

  J[id].curmA.g = current_mA;
  
  moveRawAngVel(id,currentMilliAmpToRaw(J[id].curmA.g));  

    #ifdef __TONE_ON 
    tone(BDPIN_BUZZER, 700, 150);
   #endif 
   
}


bool rb_calOneJointAngle(uint8_t id) {
  uint8_t dxl_error = 0;
  int32_t value = 0;
  
  readRawPosition(id,&value);

  J[id].posraw.n = value;
  J[id].ang.n = rawToDegree(value); 
  J[id].th.n = J[id].ang.n*Deg2Rad; 
 // Serial.print(J[id].ang.n);   Serial.print("ang.g"); Serial.println(J[id].ang.g);
}


 
