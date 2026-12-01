#ifndef PTT_CALC_H
#define PTT_CALC_H

/* Temporary, index-based PTT estimation at the configured nominal sample rate.
 * This does not use HAL timestamps while timestamp capture is being repaired.
 */
#define PTT_SAMPLE_RATE_HZ 100.0

/* Match nearest available finger peak in either direction, without reuse.
 * Accept unsigned delays of 10–150 ms; zero delays are unresolved.
 * Nominal sample indices assume aligned acquisition; experimental only.
 * Returns matched pair count, or 0 on invalid input/no matches. */
int CalculatePTTFromBeats(const int wrist_beats[], int num_wrist_beats,
                          const int finger_beats[], int num_finger_beats,
                          double sample_rate_hz, double ptt_values_ms[],
                          int max_values, double *average_ptt_ms);

/* Legacy waveform interface retained for desktop/other caller compatibility;
 * calls the STM32 heartbeat detector directly (no CSV/file I/O).
 */
double CalculateAveragePTT(const double wrist_ppg[], int wrist_samples,
                           const double finger_ppg[], int finger_samples);

#endif
