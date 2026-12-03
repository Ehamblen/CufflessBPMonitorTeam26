/* ui.h - simple vitals screen for the cuffless BP monitor */
#ifndef __UI_H__
#define __UI_H__

#include <stdint.h>

void UI_Init(void);                      // clear screen and draw the starting layout
void UI_SetStatus(const char* text);     // top-left, e.g. "PROCESSING" (max 12 characters)
void UI_SetBattery(int percent);         // top-right, "Battery: 97%"
void UI_SetBP(int sys, int dia);         // "BP: 120/80 mmHg"
void UI_SetHR(int bpm);                  // "HR: 85 bpm"
void UI_SetPTT(int ms);                  // "PTT: 215 ms"

void UI_SetAcquisition(unsigned finger, unsigned wrist, unsigned target, uint32_t elapsed_ms);
void UI_SetLastPeak(unsigned wrist, int beat, int index, uint32_t time_ms, uint32_t raw);
void UI_SetRejectReason(const char *finger, const char *wrist);
void UI_SetBPReason(const char *reason);
void UI_ClearDiagnostics(void);

#endif // __UI_H__
