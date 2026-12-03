#ifndef DEVICE_STATE_H
#define DEVICE_STATE_H
#include <stdint.h>
typedef enum { IDLE, PROCESSING, CALIBRATION } DeviceState;
typedef enum { PRESS_NONE, PRESS_SINGLE, PRESS_DOUBLE, PRESS_LONG } ButtonEvent;
#define BUTTON_DEBOUNCE_MS 30U
#define BUTTON_DOUBLE_MS 300U
#define BUTTON_LONG_MS 1000U
#define BUTTON_ACTIVE_LEVEL 0U /* R4 SW4 shorts PB4 to GND */
/* Call frequently with monotonic milliseconds and normalized pressed input. */
ButtonEvent Button_Poll(uint32_t now, uint8_t pressed);
DeviceState State_Next(DeviceState state, ButtonEvent event);
#endif
