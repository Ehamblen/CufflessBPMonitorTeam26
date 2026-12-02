#include "BPEstimation.h"
#include <math.h>
#define REFERENCE_SBP_MMHG 120.0
#define REFERENCE_DBP_MMHG 80.0
#define SBP_HR_GAIN 0.50
#define DBP_HR_GAIN 0.20
#define SBP_PTT_GAIN (-0.05)
#define DBP_PTT_GAIN (-0.02)
#define MAX_PTT_DEVIATION_MS 30.0
static int count;
static double reference_hr, reference_ptt;
void BP_ResetCalibration(void) { count = 0; reference_hr = reference_ptt = 0.0; }
int BP_CalibrationCount(void) { return count; }
double BP_ReferenceHR(void) { return reference_hr; }
double BP_ReferencePTT(void) { return reference_ptt; }
int BP_Update(double finger_hr, double ptt_ms, double *sbp, double *dbp)
{
    if (!sbp || !dbp || !isfinite(finger_hr) || !isfinite(ptt_ms) ||
        finger_hr < 40.0 || finger_hr > 140.0 || ptt_ms < 10.0 || ptt_ms > 150.0)
        return -1;
    if (count < BP_CALIBRATION_BATCHES) {
        ++count;
        reference_hr += (finger_hr - reference_hr) / count;
        reference_ptt += (ptt_ms - reference_ptt) / count;
        return 0;
    }
    if (!isfinite(reference_hr) || !isfinite(reference_ptt) ||
        reference_hr < 40.0 || reference_hr > 140.0 ||
        reference_ptt < 10.0 || reference_ptt > 150.0 ||
        !isfinite(SBP_HR_GAIN) || !isfinite(DBP_HR_GAIN) ||
        !isfinite(SBP_PTT_GAIN) || !isfinite(DBP_PTT_GAIN) ||
        !isfinite(REFERENCE_SBP_MMHG) || !isfinite(REFERENCE_DBP_MMHG)) return -1;
    double dh = finger_hr - reference_hr;
    double dp = ptt_ms - reference_ptt;
    /* Bound PTT influence, not the reported pressure. */
    if (dp > MAX_PTT_DEVIATION_MS) dp = MAX_PTT_DEVIATION_MS;
    if (dp < -MAX_PTT_DEVIATION_MS) dp = -MAX_PTT_DEVIATION_MS;
    *sbp = REFERENCE_SBP_MMHG + SBP_HR_GAIN * dh + SBP_PTT_GAIN * dp;
    *dbp = REFERENCE_DBP_MMHG + DBP_HR_GAIN * dh + DBP_PTT_GAIN * dp;
    if (!isfinite(*sbp) || !isfinite(*dbp) || *sbp <= *dbp || *dbp <= 0.0) return -1;
    return 1;
}
