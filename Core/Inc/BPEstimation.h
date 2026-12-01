#ifndef BP_ESTIMATION_H
#define BP_ESTIMATION_H
#define BP_CALIBRATION_BATCHES 3
/* Returns -1 for rejected input, 0 while collecting baseline, 1 for estimate.
 * The third accepted batch completes calibration but does not emit an estimate.
 * Assumed reference BP and coefficients are for experimental demonstration only. */
int BP_Update(double finger_hr, double ptt_ms, double *sbp, double *dbp);
void BP_ResetCalibration(void);
int BP_CalibrationCount(void);
double BP_ReferenceHR(void);
double BP_ReferencePTT(void);
#endif
