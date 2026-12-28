#include "sys_debug.h"

#if (VOTA_DEBUG_LOG)
int vota_printf(const char *fmt, ...)
{
    char buffer[VOTA_PRINTF_BUFFER_SIZE];
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);

    if (len > 0)
    {
        if (len >= (int)sizeof(buffer))
        {
            len = (int)sizeof(buffer) - 1;
        }
        SEGGER_RTT_Write(0, buffer, (unsigned)len);
    }
    return len;
}
#endif