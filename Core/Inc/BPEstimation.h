#ifndef BP_ESTIMATION_H
#define BP_ESTIMATION_H
#define BP_CALIBRATION_BATCHES 3
int BP_Update(double finger_hr, double ptt_ms, double *sbp, double *dbp);
void BP_ResetCalibration(void);
int BP_CalibrationCount(void);
double BP_ReferenceHR(void);
double BP_ReferencePTT(void);
#endif
