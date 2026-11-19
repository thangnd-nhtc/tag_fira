#include "timer_types.h"

timer_int_t TIMER_INT = 
{
    .REF        = 500, 
    .ACK_BLE    = 10,
    .DEFAULT    = 500,
    .REQUEST    = 200,
    .POWER_SAVE = 10000,
};

timer_t TIMER_T;