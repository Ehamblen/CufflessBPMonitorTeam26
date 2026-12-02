#include "DeviceState.h"
#include "BPEstimation.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static unsigned t, counts[4];
static void run(unsigned duration, int pressed) { for(unsigned i=0;i<duration;i++) counts[Button_Poll(t++,pressed)]++; }
int main(void) {
 run(50,0); run(10,1); run(50,0); assert(!counts[PRESS_SINGLE]);
 run(100,1); run(400,0); assert(counts[PRESS_SINGLE]==1);
 run(100,1); run(100,0); run(100,1); run(400,0); assert(counts[PRESS_DOUBLE]==1 && counts[PRESS_SINGLE]==1);
 run(1500,1); run(400,0); assert(counts[PRESS_LONG]==1 && counts[PRESS_SINGLE]==1);
 assert(State_Next(IDLE,PRESS_SINGLE)==PROCESSING); assert(State_Next(PROCESSING,PRESS_SINGLE)==IDLE); assert(State_Next(PROCESSING,PRESS_DOUBLE)==IDLE); assert(State_Next(IDLE,PRESS_LONG)==CALIBRATION); assert(State_Next(CALIBRATION,PRESS_SINGLE)==IDLE);
 double s,d; BP_ResetCalibration(); assert(BP_Update(70,NAN,&s,&d)==-1); assert(BP_CalibrationCount()==0);
 for(int i=0;i<3;i++) assert(BP_Update(70,40,&s,&d)==0);
 assert(BP_Update(80,50,&s,&d)==1); assert(fabs(s-124.5)<1e-8 && fabs(d-81.8)<1e-8);
 assert(BP_Update(80,0,&s,&d)==-1); BP_ResetCalibration(); assert(BP_CalibrationCount()==0);
 puts("PASS: bounce, single, double, long, transitions, calibration, model and invalid PTT");
}
