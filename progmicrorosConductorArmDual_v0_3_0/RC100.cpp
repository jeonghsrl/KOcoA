#include <DynamixelSDK.h>
#include <RC100.h>
#include "dxlrobot_v0_3_0.h"


RC100 Controller;
int RcvData = 0;

extern float vf_d;        //目標並進速度 m/s
extern float dphi_d;     //目標姿勢各速度 rad/s

void RC100_setup() {

  Controller.begin(2);

}

void RC100_update() {
   
  if (Controller.available()) {

    RcvData = Controller.readData();
    if      ((RcvData & RC100_BTN_2)) {  dphi_d=30*3.14/180.; }
    else if ((RcvData & RC100_BTN_4)) {  dphi_d=-30*3.14/180.; }
    else if ((RcvData & RC100_BTN_U)) {  vf_d=0.1;  dphi_d=0; }  
    else if ((RcvData & RC100_BTN_D)) {  vf_d=-0.1; dphi_d=0; } 
    else if ((RcvData & RC100_BTN_6)) { }
    else if ((RcvData & RC100_BTN_3)) { }
    else if ((RcvData & RC100_BTN_L)) { }   
    else if ((RcvData & RC100_BTN_R)) { }    
    else {  
         vf_d=0; dphi_d=0;
      }
     #ifdef __Debug_ON
     //Serial.print(vf_d); Serial.print("  "); Serial.println(omega_d); 
     #endif
    return;
  } 

     
 
}
