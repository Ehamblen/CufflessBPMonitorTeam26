#include "PTTCalc.h"
#include "heartbeat.h"
#include <math.h>

#define PTT_MAX_BEATS 32

double CalculateAveragePTT(const double wrist_ppg[], int wrist_samples,
                           const double finger_ppg[], int finger_samples)
{
    int wrist_beats[PTT_MAX_BEATS];
    int finger_beats[PTT_MAX_BEATS];
    double ptt_values[PTT_MAX_BEATS];
    double average = -1.0;

    if (!wrist_ppg || !finger_ppg || wrist_samples <= 0 || finger_samples <= 0)
        return -1.0;

    /* The streams are independent: do not truncate both to the shorter one. */
    int nw = FindHeartbeats(wrist_ppg, wrist_samples, PTT_SAMPLE_RATE_HZ,
                            wrist_beats, PTT_MAX_BEATS);
    int nf = FindHeartbeats(finger_ppg, finger_samples, PTT_SAMPLE_RATE_HZ,
                            finger_beats, PTT_MAX_BEATS);
    if (!CalculatePTTFromBeats(wrist_beats, nw, finger_beats, nf,
                               PTT_SAMPLE_RATE_HZ, ptt_values,
                               PTT_MAX_BEATS, &average))
        return -1.0;
    return average;
}

int CalculatePTTFromBeats(const int wrist_beats[], int num_wrist_beats,
                          const int finger_beats[], int num_finger_beats,
                          double sample_rate_hz, double ptt_values_ms[],
                          int max_values, double *average_ptt_ms)
{
    if (average_ptt_ms) *average_ptt_ms = -1.0;
    if (!wrist_beats || !finger_beats || !ptt_values_ms || !average_ptt_ms ||
        num_wrist_beats <= 0 || num_finger_beats <= 0 || max_values <= 0 ||
        !isfinite(sample_rate_hz) || sample_rate_hz <= 0.0)
        return 0;

    /* Experimental unsigned peak delay, not validated physiological PTT.
     * Match nearest available finger peak, preserving order and avoiding reuse.
     * A zero/under-resolution match is consumed but not counted. */
    int pairs = 0, f = 0;
    double sum_ms = 0.0;
    for (int w = 0; w < num_wrist_beats && pairs < max_values; ++w) {
        while (f < num_finger_beats &&
               1000.0 * ((double)finger_beats[f] - wrist_beats[w]) / sample_rate_hz < -150.0)
            ++f;
        int best = -1;
        double best_ms = 151.0;
        for (int j = f; j < num_finger_beats; ++j) {
            double dt = 1000.0 * ((double)finger_beats[j] - wrist_beats[w]) / sample_rate_hz;
            if (dt > 150.0) break;
            double magnitude = fabs(dt);
            if (magnitude < best_ms) {
                best = j;
                best_ms = magnitude;
            }
        }
        if (best < 0) continue;
        f = best + 1;
        if (best_ms < 10.0) continue;
        ptt_values_ms[pairs++] = best_ms;
        sum_ms += best_ms;
    }
    if (pairs) *average_ptt_ms = sum_ms / pairs;
    return pairs;
}
