#include <stdio.h>
#include <string.h>
#include "ili9341.h"
#include "ui.h"

#define UI_FG        ILI9341_WHITE //foreground color
#define UI_BG        ILI9341_BLACK //background color

#define LINE_FONT    Font_11x18
#define LINE_CHARS   20                    // fixed width of each value line, in characters
#define LINE_GAP     8                     // pixels between value lines

#define STATUS_FONT  Font_11x18
#define STATUS_CHARS 12
#define BATT_FONT    Font_7x10
#define BATT_CHARS   12
#define MARGIN       6


//returns the y value for where data is displayed (n: 0 = BP, 1 = HR, 2 = PTT)
static uint16_t line_y(int n) {
    return 32 + n * (LINE_FONT.height + 4);
}

// creates center alignment for all data text in a fixed field of 20 chars max
static void draw_line(int n, const char* text) {
    char buf[LINE_CHARS + 1];
    int len = (int)strlen(text);
    if (len > LINE_CHARS) {
    	len = LINE_CHARS;
    }
    int left = (LINE_CHARS - len) / 2;

    memset(buf, ' ', LINE_CHARS);
    memcpy(buf + left, text, len);
    buf[LINE_CHARS] = '\0';

    uint16_t x = (ILI9341_WIDTH - LINE_CHARS * LINE_FONT.width) / 2;
    ILI9341_WriteString(x, line_y(n), buf, LINE_FONT, UI_FG, UI_BG);
}

//init UI
void UI_Init(void) {
    ILI9341_FillScreen(UI_BG);
    UI_SetStatus("IDLE");
    UI_SetBattery(-1);
    UI_SetBP(0, 0);
    UI_SetHR(0);
    UI_SetPTT(0);
    UI_ClearDiagnostics();
}

//sets status
void UI_SetStatus(const char* text) {
    char buf[STATUS_CHARS + 1];
    snprintf(buf, sizeof(buf), "%-*.*s", STATUS_CHARS, STATUS_CHARS, text);
    ILI9341_WriteString(MARGIN, MARGIN, buf, STATUS_FONT, UI_FG, UI_BG);
}

//set battery percentage
void UI_SetBattery(int percent) {
    char buf[BATT_CHARS + 1];
    if (percent < 0) {
        snprintf(buf, sizeof(buf), "Battery: --");
        ILI9341_WriteString(ILI9341_WIDTH - MARGIN - BATT_CHARS * BATT_FONT.width, MARGIN, buf, BATT_FONT, UI_FG, UI_BG);
        return;
    }
    if (percent > 100) {
    	percent = 100;
    }
    snprintf(buf, sizeof(buf), "Battery:%3d%%", percent);
    uint16_t x = ILI9341_WIDTH - MARGIN - BATT_CHARS * BATT_FONT.width; // right-aligned
    ILI9341_WriteString(x, MARGIN, buf, BATT_FONT, UI_FG, UI_BG);
}

// sets blood pressure value
void UI_SetBP(int sys, int dia) {
    char buf[32];
    if (sys > 0 && dia > 0) {
    	snprintf(buf, sizeof(buf), "Est BP: %d/%d mmHg", sys, dia);
    }
    else                    {
    	snprintf(buf, sizeof(buf), "Est BP: --/-- mmHg");
    }
    draw_line(0, buf); //draws it on the first line in data block
}

//sets heart rate value
void UI_SetHR(int bpm) {
    char buf[32];
    if (bpm > 0) {
    	snprintf(buf, sizeof(buf), "HR: %d bpm", bpm);
    }
    else         {
    	snprintf(buf, sizeof(buf), "HR: -- bpm");
    }
    draw_line(1, buf); //draws it on the 2nd line in data block
}

void UI_SetPTT(int ms) {
    char buf[32];
    if (ms > 0) {
    	snprintf(buf, sizeof(buf), "PTT: %d ms", ms);
    }
    else        {
    	snprintf(buf, sizeof(buf), "PTT: -- ms");
    }
    draw_line(2, buf); //draws it on the 3rd line in data block
}

/* Fixed-width diagnostic rows: 32 x 7 = 224 pixels on the 240px LCD. */
static void diag_line(uint16_t y, const char *text, uint16_t color)
{
    char line[33];
    snprintf(line, sizeof(line), "%-32.32s", text);
    ILI9341_WriteString(8, y, line, Font_7x10, color, UI_BG);
}

void UI_SetAcquisition(unsigned finger, unsigned wrist, unsigned target,
                       uint32_t elapsed_ms)
{
    char buf[64];
    snprintf(buf, sizeof(buf), "Finger: %u/%u samples", finger, target);
    diag_line(116, buf, UI_FG);
    snprintf(buf, sizeof(buf), "Wrist:  %u/%u samples", wrist, target);
    diag_line(130, buf, UI_FG);
    snprintf(buf, sizeof(buf), "Acq time: %lu ms", (unsigned long)elapsed_ms);
    diag_line(144, buf, UI_FG);
}

void UI_SetLastPeak(unsigned wrist, int beat, int index, uint32_t time_ms,
                    uint32_t raw)
{
    uint16_t y = wrist ? 230 : 172;
    char buf[64];
    diag_line(y, wrist ? "WRIST GREEN - LAST PEAK" : "FINGER IR - LAST PEAK", ILI9341_CYAN);
    if (beat < 0 || index < 0) {
        diag_line(y + 14, "Beat: --  Index: --", UI_FG);
        diag_line(y + 28, "Time: -- ms", UI_FG);
        diag_line(y + 42, "Raw: --", UI_FG);
        return;
    }
    snprintf(buf, sizeof(buf), "Beat: %d  Index: %d", beat, index);
    diag_line(y + 14, buf, UI_FG);
    snprintf(buf, sizeof(buf), "Time: %lu ms", (unsigned long)time_ms);
    diag_line(y + 28, buf, UI_FG);
    snprintf(buf, sizeof(buf), "Raw: %lu", (unsigned long)raw);
    diag_line(y + 42, buf, UI_FG);
}

/* Two spare rows below the wrist peak, on the portrait 240x320 UI. */
void UI_SetRejectReason(const char *finger, const char *wrist)
{
    char buf[33];
    snprintf(buf, sizeof(buf), "Finger: %s", finger ? finger : "--");
    diag_line(288, buf, finger ? ILI9341_YELLOW : UI_FG);
    snprintf(buf, sizeof(buf), "Wrist: %s", wrist ? wrist : "--");
    diag_line(302, buf, wrist ? ILI9341_YELLOW : UI_FG);
}

void UI_SetBPReason(const char *reason)
{
    diag_line(288, reason ? reason : "", ILI9341_YELLOW);
    diag_line(302, "", UI_FG);
}

void UI_ClearDiagnostics(void)
{
    UI_SetBPReason(NULL);
    diag_line(102, "ACQUISITION - LAST BATCH", ILI9341_CYAN);
    diag_line(116, "Finger: -- samples", UI_FG);
    diag_line(130, "Wrist:  -- samples", UI_FG);
    diag_line(144, "Acq time: -- ms", UI_FG);
    UI_SetLastPeak(0, -1, -1, 0, 0);
    UI_SetLastPeak(1, -1, -1, 0, 0);
}
