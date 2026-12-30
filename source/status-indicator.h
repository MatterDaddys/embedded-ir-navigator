#ifndef STATUS_INDICATOR_H
#define STATUS_INDICATOR_H

#include <stdbool.h>

typedef enum {
    Default = 0,
    NoSteering,
    NoCam,
    Acceleration,
    Freerunning
} led_status_t;

extern volatile led_status_t current_status;
extern volatile bool isTransferCompleted;
extern volatile bool last_transfer_ok;

bool status_indicator_update_buffer(led_status_t new_status);
bool status_indicator_send_buffer(void);

#endif /* STATUS-INDICATOR_H */
