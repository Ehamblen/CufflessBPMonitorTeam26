#include "DeviceState.h"
static uint8_t raw, stable, pending, second, long_sent;
static uint32_t raw_since, down_since, released_at;
ButtonEvent Button_Poll(uint32_t now, uint8_t pressed)
{
    if (pressed != raw) { raw = pressed; raw_since = now; }
    /* Wait for an in-window second press to debounce before emitting single. */
    if (pending && !stable && now - released_at >= BUTTON_DOUBLE_MS &&
        !(raw && raw_since - released_at < BUTTON_DOUBLE_MS)) {
        pending = 0;
        return PRESS_SINGLE;
    }
    if (raw != stable && now - raw_since >= BUTTON_DEBOUNCE_MS) {
        stable = raw;
        if (stable) {
            down_since = now;
            long_sent = 0;
            second = pending;
            pending = 0;
        } else if (!long_sent) {
            if (second) { second = 0; return PRESS_DOUBLE; }
            pending = 1;
            released_at = now;
        }
    }
    if (stable && raw && !long_sent && now - down_since >= BUTTON_LONG_MS) {
        long_sent = 1;
        pending = second = 0;
        return PRESS_LONG;
    }
    return PRESS_NONE;
}
DeviceState State_Next(DeviceState state, ButtonEvent event)
{
    switch (event) {
    case PRESS_SINGLE: return state == IDLE ? PROCESSING : IDLE;
    case PRESS_DOUBLE: return IDLE;
    case PRESS_LONG: return CALIBRATION;
    default: return state;
    }
}
